using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading.Tasks;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Planning;

public sealed record SurfaceBuildOptions(
    float GridStep = 0.30f,
    float AnchorMinSpacing = 0.72f,
    float HeadroomHeight = 1.55f,
    float VerticalMergeThreshold = 0.25f,
    MovementProfile Profile = MovementProfile.Jog,
    bool UseRealistic758Clearance = false);

/// <summary>
/// Builds a custom 3D walkable surface graph directly from CollisionMesh without vnavmesh.
/// Includes narrow-beam centerline augmentation and marker ground anchors.
/// </summary>
public static class SurfaceGraphBuilder
{
    internal static bool IsCoveredBySteepUnwalkableFace(CollisionMesh mesh, Vector3 footPos)
    {
        return mesh.RaycastDown(footPos.X, footPos.Y + 0.50f, footPos.Z, 0.60f, out RaycastHit h, walkableOnly: false) &&
               !h.IsWalkable &&
               h.Normal.Y > 0.10f &&
               (h.Point.Y - footPos.Y) > 0.02f;
    }

    public static SurfaceGraph Build(CourseScene scene, SurfaceBuildOptions? options = null)
    {
        options ??= new SurfaceBuildOptions();
        var graph = new SurfaceGraph();
        var mesh = scene.Collision;
        var hits = new List<RaycastHit>(8);
        var nearby = new List<int>(32);

        float minX = MathF.Floor(scene.ActiveBoundsMin.X / options.GridStep) * options.GridStep;
        float maxX = scene.ActiveBoundsMax.X;
        float minZ = MathF.Floor(scene.ActiveBoundsMin.Z / options.GridStep) * options.GridStep;
        float maxZ = scene.ActiveBoundsMax.Z;
        float minY = scene.ActiveBoundsMin.Y - 2f;
        if (scene.TerritoryId != 0)
        {
            float minPoiY = MathF.Min(scene.StartPosition.Y, scene.Goal.Position.Y);
            for (int t = 0; t < scene.Trophies.Count; t++)
                minPoiY = MathF.Min(minPoiY, scene.Trophies[t].Position.Y);
            for (int u = 0; u < scene.Updrafts.Count; u++)
            {
                minPoiY = MathF.Min(minPoiY, scene.Updrafts[u].TriggerPosition.Y);
                minPoiY = MathF.Min(minPoiY, scene.Updrafts[u].DestinationPosition.Y);
            }
            minY = MathF.Max(minY, minPoiY - 6.5f);
        }
        float maxY = scene.ActiveBoundsMax.Y + 4f;

        float baseWallClearance = options.UseRealistic758Clearance ? 0.285f : 0.245f;

        // 1. Uniform XZ column multi-layer sampling (parallelized by X-slice, merged in deterministic order)
        int xCount = Math.Max(0, (int)MathF.Floor((maxX - minX) / options.GridStep) + 1);
        var sliceCandidates = new List<(Vector3 Pos, bool IsGoal)>[xCount];
        Parallel.For(0, xCount, xi =>
        {
            float x = minX + xi * options.GridStep;
            if (x > maxX)
                return;

            var localHits = new List<RaycastHit>(8);
            var localList = new List<(Vector3 Pos, bool IsGoal)>();
            for (float z = minZ; z <= maxZ; z += options.GridStep)
            {
                if (!scene.IsWithinPlayableCorridor(x, z))
                    continue;

                mesh.QueryAllFloorIntersections(x, z, maxY, minY, localHits, walkableOnly: true);
                float lastAcceptedY = float.MaxValue;
                foreach (var hit in localHits)
                {
                    if (MathF.Abs(lastAcceptedY - hit.Point.Y) < options.VerticalMergeThreshold)
                        continue;

                    if (!HasVerticalHeadroom(hit.Point, options.HeadroomHeight, mesh))
                        continue;

                    if (!HasBodyWallClearance(hit.Point, mesh, baseWallClearance, checkUpperWallSphere: options.UseRealistic758Clearance))
                        continue;

                    bool isGoal = scene.Goal.ContainsPoint(hit.Point, extraRadius: 0.10f);
                    localList.Add((hit.Point, isGoal));
                    lastAcceptedY = hit.Point.Y;
                }
            }

            if (localList.Count > 0)
                sliceCandidates[xi] = localList;
        });

        float dupRadius = options.GridStep * 0.45f;
        for (int xi = 0; xi < xCount; xi++)
        {
            var localList = sliceCandidates[xi];
            if (localList == null)
                continue;

            foreach (var (pos, isGoal) in localList)
            {
                graph.QueryNearbyNodes(pos, dupRadius, nearby);
                bool duplicate = false;
                foreach (int existingId in nearby)
                {
                    if (MathF.Abs(graph.Nodes[existingId].Position.Y - pos.Y) < options.VerticalMergeThreshold)
                    {
                        duplicate = true;
                        break;
                    }
                }

                if (!duplicate)
                    graph.AddNode(pos, isNarrowBeam: false, isGoal);
            }
        }

        // 2. Narrow-beam & thin sloped-ramp augmentation: explicitly sample centerline of thin walkable triangles
        foreach (var tri in mesh.Triangles)
        {
            if (!tri.IsWalkable || !scene.IsWithinPlayableCorridor(tri.Centroid.X, tri.Centroid.Z))
                continue;

            float e0 = Vector3.Distance(tri.V0, tri.V1);
            float e1 = Vector3.Distance(tri.V1, tri.V2);
            float e2 = Vector3.Distance(tri.V2, tri.V0);
            float minEdge = MathF.Min(e0, MathF.Min(e1, e2));
            float maxEdge = MathF.Max(e0, MathF.Max(e1, e2));
            bool isThinFlat = tri.Normal.Y >= 0.85f && minEdge <= 0.85f;
            bool isThinSlopedRamp = tri.Normal.Y >= 0.60f && minEdge <= 0.85f && maxEdge >= 0.45f;
            if (isThinFlat || isThinSlopedRamp)
            {
                Vector3 m0 = (tri.V0 + tri.V1) * 0.5f;
                Vector3 m1 = (tri.V1 + tri.V2) * 0.5f;
                Vector3 m2 = (tri.V2 + tri.V0) * 0.5f;

                Vector3 mShort = e0 <= e1 && e0 <= e2 ? m0 : (e1 <= e2 ? m1 : m2);
                Vector3 mLong = e0 >= e1 && e0 >= e2 ? m0 : (e1 >= e2 ? m1 : m2);

                TryInsertDirectSurfacePoint(tri.Centroid, scene, graph, options, nearby, minY, isNarrowBeam: isThinFlat);

                float span = Vector3.Distance(mShort, mLong);
                int steps = Math.Clamp((int)MathF.Ceiling(span / 0.28f), 1, 32);
                for (int s = 0; s <= steps; s++)
                {
                    float t = 0.05f + 0.95f * ((float)s / steps);
                    TryInsertDirectSurfacePoint(Vector3.Lerp(mShort, mLong, t), scene, graph, options, nearby, minY, isNarrowBeam: isThinFlat);
                }
            }

            if (tri.Normal.Y >= 0.85f && minEdge <= 0.85f && maxEdge <= 1.80f)
            {
                Span<Vector3> verts = [tri.V0, tri.V1, tri.V2];
                for (int vi = 0; vi < 3; vi++)
                {
                    Vector3 v = verts[vi];
                    float d = Vector3.Distance(v, tri.Centroid);
                    if (d > 0.08f)
                    {
                        float alpha = Math.Clamp(0.08f / d, 0.06f, 0.35f);
                        TryInsertDirectSurfacePoint(Vector3.Lerp(v, tri.Centroid, alpha), scene, graph, options, nearby, minY, isNarrowBeam: false);
                    }
                }
            }
        }

        // 3. Explicit marker ground anchors (Start, Goal, Trophies, Updrafts)
        SampleMarkerFootprint(scene.StartPosition, scene, graph, options, hits, nearby, radius: 0.4f);
        SampleMarkerFootprint(scene.Goal.Position, scene, graph, options, hits, nearby, radius: 0.4f);
        foreach (var trophy in scene.Trophies)
            SampleMarkerFootprint(trophy.Position, scene, graph, options, hits, nearby, radius: 0.4f);
        foreach (var updraft in scene.Updrafts)
        {
            SampleMarkerFootprint(updraft.TriggerPosition, scene, graph, options, hits, nearby, radius: 0.35f);
            SampleMarkerFootprint(updraft.DestinationPosition, scene, graph, options, hits, nearby, radius: 0.35f);
        }
        foreach (var pad in scene.SpeedBoosts)
        {
            if (!scene.IsWithinPlayableCorridor(pad.TriggerPosition.X, pad.TriggerPosition.Z))
                continue;

            float yBot = pad.TriggerPosition.Y - 1.2f;
            float yTop = pad.TriggerPosition.Y + 0.8f;
            SampleColumn(pad.TriggerPosition.X, pad.TriggerPosition.Z, yBot, yTop, scene, graph, options, hits, nearby, isNarrowBeam: false);
            for (int rIdx = 0; rIdx < 2; rIdx++)
            {
                if (rIdx == 1 && pad.TriggerRadius < 3.5f)
                    continue;
                float ringRadius = rIdx == 0 ? 1.9f : 2.6f;
                for (int k = 0; k < 8; k++)
                {
                    float a = k * (MathF.PI * 0.25f);
                    SampleColumn(
                        pad.TriggerPosition.X + MathF.Cos(a) * ringRadius,
                        pad.TriggerPosition.Z + MathF.Sin(a) * ringRadius,
                        yBot,
                        yTop,
                        scene,
                        graph,
                        options,
                        hits,
                        nearby,
                        isNarrowBeam: false);
                }
            }
        }

        // 4. Connect walkable edges (parallel validation over immutable graph/mesh, deterministic sequential append)
        float maxLinkDistXZ = options.GridStep * 1.55f;
        var edgeBuckets = new List<(int To, float Cost)>[graph.Nodes.Count];
        var pinchPrunedDegree = new int[graph.Nodes.Count];
        float baseSpeed = CharacterPhysicsSimulator.GetBaseCruiseSpeed(options.Profile);
        Parallel.For(
            0,
            graph.Nodes.Count,
            () => new List<int>(32),
            (i, _, localNearby) =>
            {
                var a = graph.Nodes[i];
                graph.QueryNearbyNodes(a.Position, maxLinkDistXZ, localNearby);
                List<(int To, float Cost)>? valid = null;

                foreach (int j in localNearby)
                {
                    if (j <= i)
                        continue;

                    var b = graph.Nodes[j];
                    float dx = a.Position.X - b.Position.X;
                    float dz = a.Position.Z - b.Position.Z;
                    float dXZ = MathF.Sqrt(dx * dx + dz * dz);
                    if (dXZ < 0.04f || dXZ > maxLinkDistXZ)
                        continue;

                    float dy = MathF.Abs(a.Position.Y - b.Position.Y);
                    float maxRampDy = dXZ * MathF.Tan(FfxivPhysicsConstants.MaxWalkableSlopeRad) + 0.02f;
                    float maxEndpointDy = MathF.Max(FfxivPhysicsConstants.MaxStepHeight, maxRampDy);
                    if (dy > maxEndpointDy)
                        continue;
                    bool isSteepRampLink = dy > FfxivPhysicsConstants.MaxStepHeight;

                    // Ensure continuous walkable floor with consecutive step-height consistency (rejects hidden >MaxStepHeight pockets
                    // while allowing tiny <=0.24y near-walkable bevel slivers that CharacterPhysicsSimulator steps across cleanly)
                    bool floorContinuous = true;
                    bool edgeHasBevel = false;
                    bool isDiagonal = dXZ > options.GridStep * 1.15f;
                    float minEndpointY = MathF.Min(a.Position.Y, b.Position.Y);
                    float maxEndpointY = MathF.Max(a.Position.Y, b.Position.Y);
                    float probeTopY = maxEndpointY + 0.52f;
                    float probeLen = dy + 0.85f;
                    float maxAllowedStep = FfxivPhysicsConstants.MaxStepHeight - 0.03f; // 0.48y safety margin under 0.51y
                    float prevSampleY = a.Position.Y;
                    float lastWalkableY = a.Position.Y;
                    int consecutiveBevelSamples = 0;
                    for (int sIdx = 1; sIdx <= 4; sIdx++)
                    {
                        Vector3 sample = Vector3.Lerp(a.Position, b.Position, sIdx * 0.20f);
                        if (!mesh.RaycastDown(sample.X, probeTopY, sample.Z, probeLen, out RaycastHit sampleHit, walkableOnly: false))
                        {
                            floorContinuous = false;
                            break;
                        }

                        bool outOfEnvelope = isSteepRampLink
                            ? MathF.Abs(sampleHit.Point.Y - sample.Y) > 0.25f
                            : (sampleHit.Point.Y < minEndpointY - 0.28f || sampleHit.Point.Y > maxEndpointY + 0.28f);
                        if (outOfEnvelope || MathF.Abs(sampleHit.Point.Y - prevSampleY) > maxAllowedStep)
                        {
                            floorContinuous = false;
                            break;
                        }

                        if (sampleHit.IsWalkable)
                        {
                            if (options.UseRealistic758Clearance &&
                                sampleHit.Point.Y - prevSampleY > 0.30f &&
                                sampleHit.Normal.Y < 0.72f)
                            {
                                floorContinuous = false;
                                break;
                            }
                            consecutiveBevelSamples = 0;
                            lastWalkableY = sampleHit.Point.Y;
                        }
                        else if (!isSteepRampLink &&
                                 sampleHit.Normal.Y >= 0.50f &&
                                 consecutiveBevelSamples < 3 &&
                                 consecutiveBevelSamples * (dXZ * 0.20f) <= 0.18f &&
                                 MathF.Abs(sampleHit.Point.Y - lastWalkableY) <= maxAllowedStep)
                        {
                            edgeHasBevel = true;
                            consecutiveBevelSamples++;
                        }
                        else
                        {
                            floorContinuous = false;
                            break;
                        }

                        prevSampleY = sampleHit.Point.Y;
                    }
                    if (floorContinuous &&
                        (MathF.Abs(b.Position.Y - prevSampleY) > maxAllowedStep ||
                         MathF.Abs(b.Position.Y - lastWalkableY) > maxAllowedStep ||
                         (options.UseRealistic758Clearance &&
                          b.Position.Y - prevSampleY > 0.30f &&
                          mesh.RaycastDown(b.Position.X, probeTopY, b.Position.Z, probeLen, out RaycastHit endHit, walkableOnly: true) &&
                          endHit.Normal.Y < 0.72f)))
                    {
                        floorContinuous = false;
                    }
                    if (!floorContinuous)
                        continue;

                    if (options.UseRealistic758Clearance &&
                        IsCapsulePinchedByNonWalkableWalls(mesh, a.Position, a.IsNarrowBeam, b.Position, b.IsNarrowBeam))
                    {
                        System.Threading.Interlocked.Increment(ref pinchPrunedDegree[i]);
                        System.Threading.Interlocked.Increment(ref pinchPrunedDegree[j]);
                        continue;
                    }

                    if (!mesh.HasLineOfSightCapsule(a.Position, b.Position, 0.26f, heightOffset: 0.80f) ||
                        !mesh.HasLineOfSightCapsule(a.Position, b.Position, 0.26f, heightOffset: 1.40f))
                        continue;

                    float cost = MathF.Max(dXZ, 0.04f) / baseSpeed;
                    if (options.UseRealistic758Clearance && edgeHasBevel)
                        cost *= 1.04f;
                    valid ??= new List<(int To, float Cost)>(8);
                    valid.Add((j, cost));
                }

                if (valid != null)
                    edgeBuckets[i] = valid;

                return localNearby;
            },
            _ => { });

        for (int i = 0; i < edgeBuckets.Length; i++)
        {
            var bucket = edgeBuckets[i];
            if (bucket == null)
                continue;

            foreach (var (to, cost) in bucket)
            {
                graph.AddWalkEdge(i, to, cost);
                graph.AddWalkEdge(to, i, cost);
            }
        }

        // 5. Assign connected PlatformIds via BFS
        AssignConnectedPlatformIds(graph);

        // 5b. Bridge adjacent platform seams validated by bidirectional 4-sphere capsule walk rollouts
        BridgeAdjacentPlatformSeamsWithCapsule(graph, mesh, options, baseSpeed);

        // 6. Identify boundary nodes, demote false narrow-beam flags on wide plateaus, re-weight cliff-rim edges inland, & select thinned jump anchors per platform
        for (int i = 0; i < graph.Nodes.Count; i++)
        {
            if (!graph.Nodes[i].IsNarrowBeam)
                continue;

            var edges = graph.WalkAdjacency[i];
            if (edges.Count >= 7)
            {
                graph.Nodes[i].IsNarrowBeam = false;
                continue;
            }

            int pid = graph.Nodes[i].PlatformId;
                if (pid >= 0 && graph.PlatformNodes.TryGetValue(pid, out var pList) && pList.Count > 28)
                {
                    for (int k = 0; k < edges.Count; k++)
                    {
                        if (graph.WalkAdjacency[edges[k].ToNodeId].Count >= 8)
                        {
                            graph.Nodes[i].IsNarrowBeam = false;
                            break;
                        }
                    }
                }
            }

            // 6b. Filter/penalize diagonal walk edges adjacent to cliff notches after narrow-beam flags are finalized
            if (options.UseRealistic758Clearance)
            {
                float diagThreshold = options.GridStep * 1.15f;
                var diagChecks = new List<(int U, int V, bool BadDiag, bool HasBevel)>[graph.Nodes.Count];
                Parallel.For(0, graph.Nodes.Count, u =>
                {
                    var aNode = graph.Nodes[u];
                    if (aNode.IsNarrowBeam)
                        return;

                    var edges = graph.WalkAdjacency[u];
                    List<(int U, int V, bool BadDiag, bool HasBevel)>? localList = null;
                    for (int k = 0; k < edges.Count; k++)
                    {
                        int v = edges[k].ToNodeId;
                        if (v <= u)
                            continue;

                        var bNode = graph.Nodes[v];
                        if (bNode.IsNarrowBeam)
                            continue;

                        float dx = bNode.Position.X - aNode.Position.X;
                        float dz = bNode.Position.Z - aNode.Position.Z;
                        float dXZ = MathF.Sqrt(dx * dx + dz * dz);
                        if (dXZ <= diagThreshold)
                            continue;

                        float minEndpointY = MathF.Min(aNode.Position.Y, bNode.Position.Y);
                        float maxEndpointY = MathF.Max(aNode.Position.Y, bNode.Position.Y);
                        float dy = maxEndpointY - minEndpointY;
                        float probeTopY = maxEndpointY + 0.52f;
                        float probeLen = dy + 0.85f;
                        float perpX = -dz / dXZ;
                        float perpZ = dx / dXZ;

                        bool badDiag = false;
                        bool hasBevel = false;

                        for (int sIdx = 1; sIdx <= 4; sIdx++)
                        {
                            Vector3 sample = Vector3.Lerp(aNode.Position, bNode.Position, sIdx * 0.20f);
                            if (!mesh.RaycastDown(sample.X, probeTopY, sample.Z, probeLen, out RaycastHit sampleHit, walkableOnly: false) ||
                                !sampleHit.IsWalkable)
                            {
                                badDiag = true;
                                break;
                            }
                        }

                        const float diagLatOffset = 0.12f;
                        for (int lIdx = 1; lIdx <= 3 && !badDiag; lIdx++)
                        {
                            Vector3 lSample = Vector3.Lerp(aNode.Position, bNode.Position, lIdx * 0.25f);
                            for (int side = -1; side <= 1; side += 2)
                            {
                                float lx = lSample.X + perpX * (diagLatOffset * side);
                                float lz = lSample.Z + perpZ * (diagLatOffset * side);
                                if (!mesh.RaycastDown(lx, probeTopY, lz, probeLen + 0.20f, out RaycastHit latHit, walkableOnly: false) ||
                                    latHit.Point.Y < minEndpointY - 0.35f ||
                                    (!latHit.IsWalkable && latHit.Normal.Y < 0.50f))
                                {
                                    badDiag = true;
                                    break;
                                }
                                if (!latHit.IsWalkable)
                                    hasBevel = true;
                            }
                        }

                        if (badDiag || hasBevel)
                        {
                            localList ??= new List<(int, int, bool, bool)>(4);
                            localList.Add((u, v, badDiag, hasBevel));
                        }
                    }

                    if (localList != null)
                        diagChecks[u] = localList;
                });

                for (int u = 0; u < diagChecks.Length; u++)
                {
                    var list = diagChecks[u];
                    if (list == null)
                        continue;

                    foreach (var (eu, ev, badDiag, hasBevel) in list)
                    {
                        if (badDiag && SharesCommonWalkNeighbor(graph, eu, ev))
                        {
                            RemoveWalkNeighbor(graph.WalkAdjacency[eu], ev);
                            RemoveWalkNeighbor(graph.WalkAdjacency[ev], eu);
                        }
                        else if (badDiag || hasBevel)
                        {
                            float mult = badDiag ? 1.08f : 1.04f;
                            ScaleWalkEdgeCost(graph.WalkAdjacency[eu], ev, mult);
                            ScaleWalkEdgeCost(graph.WalkAdjacency[ev], eu, mult);
                        }
                    }
                }
            }

        for (int i = 0; i < graph.Nodes.Count; i++)
        {
            if (graph.WalkAdjacency[i].Count + pinchPrunedDegree[i] < 6 || graph.Nodes[i].IsNarrowBeam)
                graph.Nodes[i].IsBoundary = true;
        }

        float wallComfortRadius = options.UseRealistic758Clearance ? FfxivPhysicsConstants.UpperBodyWallRadius + 0.02f : 0.38f;
        var steepCovered = new bool[graph.Nodes.Count];
        Parallel.For(0, graph.Nodes.Count, i =>
        {
            var node = graph.Nodes[i];
            if (!node.IsNarrowBeam && !HasWalkWallMargin(node.Position, mesh, wallComfortRadius))
                node.IsWallHugging = true;
            if (IsCoveredBySteepUnwalkableFace(mesh, node.Position))
                steepCovered[i] = true;
        });

        // Climbs that stall the live body stay walkable as a last resort, priced like the stall they cause.
        // Deleting them instead cuts off courses: the body does get over some of them after slowing down.
        var stoppedClimbs = new ulong[graph.Nodes.Count];
        if (options.UseRealistic758Clearance)
        {
            Parallel.For(0, graph.Nodes.Count, i =>
            {
                Vector3 p = graph.Nodes[i].Position;
                var edges = graph.WalkAdjacency[i];
                for (int k = 0; k < edges.Count && k < 64; k++)
                {
                    Vector3 q = graph.Nodes[edges[k].ToNodeId].Position;
                    if (q.Y - p.Y >= 0.10f && IsBodySphereStopped(mesh, p, q))
                        stoppedClimbs[i] |= 1UL << k;
                }
            });
        }

        for (int u = 0; u < graph.Nodes.Count; u++)
        {
            var nu = graph.Nodes[u];
            var edges = graph.WalkAdjacency[u];
            int degU = edges.Count;
            for (int k = 0; k < edges.Count; k++)
            {
                var e = edges[k];
                var nv = graph.Nodes[e.ToNodeId];
                int degV = graph.WalkAdjacency[e.ToNodeId].Count;
                float mult = 1.0f;
                bool anyWallHugging = !nu.IsNarrowBeam && !nv.IsNarrowBeam && (nu.IsWallHugging || nv.IsWallHugging);
                if (anyWallHugging)
                    mult = (nu.IsWallHugging && nv.IsWallHugging) ? 1.18f : 1.10f;
                if (!nu.IsNarrowBeam && !nv.IsNarrowBeam && (degU <= 3 || degV <= 3))
                    mult = MathF.Max(mult, 1.05f);
                else if (nu.IsBoundary || nv.IsBoundary)
                    mult = MathF.Max(mult, 1.02f);
                float dx = nv.Position.X - nu.Position.X;
                float dz = nv.Position.Z - nu.Position.Z;
                float horizDist = MathF.Sqrt(dx * dx + dz * dz);
                float capFactor = anyWallHugging ? 1.20f : 1.08f;
                float maxAllowedCost = capFactor * (MathF.Max(horizDist, 0.04f) / baseSpeed);
                float newCost = MathF.Min(e.Cost * mult, maxAllowedCost);
                if (steepCovered[u] || steepCovered[e.ToNodeId])
                    newCost += 1.50f;
                if (k < 64 && (stoppedClimbs[u] >> k & 1UL) != 0)
                    newCost += 1.50f;
                if (newCost != e.Cost)
                    edges[k] = e with { Cost = newCost };
            }
        }

        foreach (var (pid, pNodes) in graph.PlatformNodes)
        {
            var anchors = new List<int>();
            graph.PlatformAnchors[pid] = anchors;

            if (pNodes.Count == 0)
                continue;

            if (pNodes.Count == 1)
            {
                var singleNode = graph.Nodes[pNodes[0]];
                if (!singleNode.IsNarrowBeam && !singleNode.IsGoalZone)
                {
                    Vector3 p = singleNode.Position;
                    int cardinalWalkableHits = 0;
                    ReadOnlySpan<(float dx, float dz)> cardinals = [(0.15f, 0f), (-0.15f, 0f), (0f, 0.15f), (0f, -0.15f)];
                    for (int c = 0; c < cardinals.Length; c++)
                    {
                        if (mesh.RaycastDown(p.X + cardinals[c].dx, p.Y + 0.35f, p.Z + cardinals[c].dz, 0.70f, out RaycastHit h, walkableOnly: true) &&
                            MathF.Abs(h.Point.Y - p.Y) <= 0.10f &&
                            h.Normal.Y >= 0.75f)
                        {
                            cardinalWalkableHits++;
                        }
                    }
                    if (cardinalWalkableHits < 3)
                        continue;
                }
            }

            // Narrow-beam peaks first, then elevated dome crowns / terrace ridges (P2: prevents low outer rim anchors
            // from starving convex mushroom centers and internal terrace crests), then boundary and interior nodes.
            float spacing = pNodes.Count <= 20 ? 0.30f : (pNodes.Count <= 55 ? 0.45f : options.AnchorMinSpacing);
            float minPlatY = float.MaxValue;
            float maxPlatY = float.MinValue;
            var narrowNodes = new List<int>();
            foreach (int nid in pNodes)
            {
                var n = graph.Nodes[nid];
                if (n.Position.Y < minPlatY) minPlatY = n.Position.Y;
                if (n.Position.Y > maxPlatY) maxPlatY = n.Position.Y;
                if (n.IsNarrowBeam)
                    narrowNodes.Add(nid);
            }
            if (narrowNodes.Count > 0)
            {
                narrowNodes.Sort((a, b) => graph.Nodes[b].Position.Y.CompareTo(graph.Nodes[a].Position.Y));
                SelectThinnedAnchors(narrowNodes, graph, MathF.Min(spacing, 0.38f), anchors, onlyBoundary: false, onlyNarrowBeam: true);
            }

            bool hasElevationRelief = pNodes.Count > 20 && (maxPlatY - minPlatY) >= 0.35f;
            if (hasElevationRelief)
            {
                var crownNodes = new List<int>();
                foreach (int nid in pNodes)
                {
                    var n = graph.Nodes[nid];
                    if (n.IsNarrowBeam || n.IsGoalZone || n.Position.Y < minPlatY + 0.30f)
                        continue;

                    var adjEdges = graph.WalkAdjacency[nid];
                    if (adjEdges.Count == 0)
                        continue;

                    float maxNeighborY = float.MinValue;
                    for (int k = 0; k < adjEdges.Count; k++)
                    {
                        float ny = graph.Nodes[adjEdges[k].ToNodeId].Position.Y;
                        if (ny > maxNeighborY)
                            maxNeighborY = ny;
                    }

                    if (n.Position.Y >= maxNeighborY - 0.02f)
                        crownNodes.Add(nid);
                }

                if (crownNodes.Count > 0)
                {
                    crownNodes.Sort((a, b) => graph.Nodes[b].Position.Y.CompareTo(graph.Nodes[a].Position.Y));
                    SelectThinnedAnchors(crownNodes, graph, MathF.Max(0.52f, spacing * 0.88f), anchors, onlyBoundary: false);
                }
            }

            SelectThinnedAnchors(pNodes, graph, spacing, anchors, onlyBoundary: true);
            float interiorSpacing = hasElevationRelief ? spacing * 1.15f : spacing * 1.4f;
            SelectThinnedAnchors(pNodes, graph, interiorSpacing, anchors, onlyBoundary: false);
        }

        // Always mark nodes directly near Start/Goal/Trophies/Updrafts as anchors
        ForceMarkerAnchors(scene.StartPosition, graph);
        ForceMarkerAnchors(scene.Goal.Position, graph);
        foreach (var t in scene.Trophies)
            ForceMarkerAnchors(t.Position, graph);
        foreach (var u in scene.Updrafts)
        {
            ForceMarkerAnchors(u.TriggerPosition, graph);
            ForceMarkerAnchors(u.DestinationPosition, graph);
        }

        return graph;
    }

    private static bool SharesCommonWalkNeighbor(SurfaceGraph graph, int u, int v)
    {
        var adjU = graph.WalkAdjacency[u];
        var adjV = graph.WalkAdjacency[v];
        for (int i = 0; i < adjU.Count; i++)
        {
            int w = adjU[i].ToNodeId;
            if (w == v)
                continue;
            for (int j = 0; j < adjV.Count; j++)
            {
                if (adjV[j].ToNodeId == w)
                    return true;
            }
        }
        return false;
    }

    private static void RemoveWalkNeighbor(List<WalkEdge> edges, int targetNodeId)
    {
        for (int i = edges.Count - 1; i >= 0; i--)
        {
            if (edges[i].ToNodeId == targetNodeId)
                edges.RemoveAt(i);
        }
    }

    private static void ScaleWalkEdgeCost(List<WalkEdge> edges, int targetNodeId, float factor)
    {
        for (int i = 0; i < edges.Count; i++)
        {
            if (edges[i].ToNodeId == targetNodeId)
                edges[i] = edges[i] with { Cost = edges[i].Cost * factor };
        }
    }

    private static void SampleColumn(
        float x,
        float z,
        float minY,
        float maxY,
        CourseScene scene,
        SurfaceGraph graph,
        SurfaceBuildOptions options,
        List<RaycastHit> hits,
        List<int> nearby,
        bool isNarrowBeam,
        float wallClearanceRadius = 0.245f,
        bool? checkUpperWall = null)
    {
        scene.Collision.QueryAllFloorIntersections(x, z, maxY, minY, hits, walkableOnly: true);
        float lastAcceptedY = float.MaxValue;

        foreach (var hit in hits)
        {
            if (MathF.Abs(lastAcceptedY - hit.Point.Y) < options.VerticalMergeThreshold)
                continue;

            if (!HasVerticalHeadroom(hit.Point, options.HeadroomHeight, scene.Collision))
                continue;

            float clearanceR = options.UseRealistic758Clearance && !isNarrowBeam ? 0.285f : wallClearanceRadius;
            if (!HasBodyWallClearance(hit.Point, scene.Collision, clearanceR, checkUpperWallSphere: checkUpperWall ?? options.UseRealistic758Clearance))
                continue;

            if (options.UseRealistic758Clearance && !isNarrowBeam && IsPinchedSteepSliverPoint(scene.Collision, hit.Point, hit.Normal))
                continue;

            // Skip if an identical node already exists very close
            graph.QueryNearbyNodes(hit.Point, options.GridStep * 0.45f, nearby);
            bool duplicate = false;
            foreach (int existingId in nearby)
            {
                if (MathF.Abs(graph.Nodes[existingId].Position.Y - hit.Point.Y) < options.VerticalMergeThreshold)
                {
                    duplicate = true;
                    break;
                }
            }

            if (duplicate)
                continue;

            bool isGoal = scene.Goal.ContainsPoint(hit.Point, extraRadius: 0.10f);
            graph.AddNode(hit.Point, isNarrowBeam, isGoal);
            lastAcceptedY = hit.Point.Y;
        }
    }

    private static void TryInsertDirectSurfacePoint(
        Vector3 point,
        CourseScene scene,
        SurfaceGraph graph,
        SurfaceBuildOptions options,
        List<int> nearby,
        float minY,
        bool isNarrowBeam)
    {
        if (point.X < scene.ActiveBoundsMin.X || point.X > scene.ActiveBoundsMax.X ||
            point.Y < minY || point.Y > scene.ActiveBoundsMax.Y ||
            point.Z < scene.ActiveBoundsMin.Z || point.Z > scene.ActiveBoundsMax.Z ||
            !scene.IsWithinPlayableCorridor(point.X, point.Z))
        {
            return;
        }

        if (!HasVerticalHeadroom(point, options.HeadroomHeight, scene.Collision))
            return;

        if (scene.Collision.RaycastDown(point.X, point.Y + 0.50f, point.Z, 0.55f, out RaycastHit coverHit, walkableOnly: true) &&
            coverHit.Point.Y > point.Y + 0.04f)
        {
            return;
        }

        if (!HasBodyWallClearance(point, scene.Collision, 0.245f, checkUpperWallSphere: options.UseRealistic758Clearance))
            return;

        if (options.UseRealistic758Clearance &&
            !isNarrowBeam &&
            scene.Collision.RaycastDown(point.X, point.Y + 0.40f, point.Z, 0.80f, out RaycastHit slHit, walkableOnly: true) &&
            IsPinchedSteepSliverPoint(scene.Collision, slHit.Point, slHit.Normal))
        {
            return;
        }

        graph.QueryNearbyNodes(point, 0.16f, nearby);
        foreach (int id in nearby)
        {
            if (MathF.Abs(graph.Nodes[id].Position.Y - point.Y) < options.VerticalMergeThreshold)
            {
                if (isNarrowBeam)
                    graph.Nodes[id].IsNarrowBeam = true;
                return;
            }
        }

        bool isGoal = scene.Goal.ContainsPoint(point, extraRadius: 0.10f);
        graph.AddNode(point, isNarrowBeam, isGoal);
    }

    private static void SampleMarkerFootprint(
        Vector3 markerPos,
        CourseScene scene,
        SurfaceGraph graph,
        SurfaceBuildOptions options,
        List<RaycastHit> hits,
        List<int> nearby,
        float radius)
    {
        float yTop = markerPos.Y + 2.5f;
        float yBot = markerPos.Y - 4.5f;
        SampleColumn(markerPos.X, markerPos.Z, yBot, yTop, scene, graph, options, hits, nearby, isNarrowBeam: false);
        for (int k = 0; k < 4; k++)
        {
            float a = k * MathF.PI * 0.5f;
            SampleColumn(
                markerPos.X + MathF.Cos(a) * radius,
                markerPos.Z + MathF.Sin(a) * radius,
                yBot,
                yTop,
                scene,
                graph,
                options,
                hits,
                nearby,
                isNarrowBeam: false);
        }

        if (graph.FindNearestNode(markerPos, maxRadiusXZ: 0.8f, maxDeltaY: 3.5f) < 0)
        {
            SampleColumn(markerPos.X, markerPos.Z, yBot, yTop, scene, graph, options, hits, nearby, isNarrowBeam: false, wallClearanceRadius: 0.18f, checkUpperWall: false);
            for (int k = 0; k < 4; k++)
            {
                float a = k * MathF.PI * 0.5f;
                SampleColumn(
                    markerPos.X + MathF.Cos(a) * radius,
                    markerPos.Z + MathF.Sin(a) * radius,
                    yBot,
                    yTop,
                    scene,
                    graph,
                    options,
                    hits,
                    nearby,
                    isNarrowBeam: false,
                    wallClearanceRadius: 0.18f,
                    checkUpperWall: false);
            }
        }
    }

    private static bool IsPinchedSteepSliverPoint(CollisionMesh mesh, Vector3 pos, Vector3 normal)
    {
        if (normal.Y >= 0.635f)
            return false;

        float hLen = MathF.Sqrt(normal.X * normal.X + normal.Z * normal.Z);
        if (hLen < 1e-4f)
            return false;

        float cx = -normal.Z / hLen;
        float cz = normal.X / hLen;

        float dNeg = 0.60f;
        bool risingNeg = false;
        for (int ri = 1; ri <= 6; ri++)
        {
            float r = ri * 0.08f;
            if (mesh.RaycastDown(pos.X - cx * r, pos.Y + 0.75f, pos.Z - cz * r, 1.50f, out RaycastHit h, walkableOnly: false) &&
                !h.IsWalkable &&
                h.Point.Y >= pos.Y - 0.50f &&
                h.Point.Y <= pos.Y + 0.90f)
            {
                dNeg = r;
                risingNeg = h.Point.Y > pos.Y + 0.01f;
                break;
            }
        }

        float dPos = 0.60f;
        bool risingPos = false;
        for (int ri = 1; ri <= 6; ri++)
        {
            float r = ri * 0.08f;
            if (mesh.RaycastDown(pos.X + cx * r, pos.Y + 0.75f, pos.Z + cz * r, 1.50f, out RaycastHit h, walkableOnly: false) &&
                !h.IsWalkable &&
                h.Point.Y >= pos.Y - 0.50f &&
                h.Point.Y <= pos.Y + 0.90f)
            {
                dPos = r;
                risingPos = h.Point.Y > pos.Y + 0.01f;
                break;
            }
        }

        return dNeg < 0.60f && dPos < 0.60f && (dNeg + dPos) <= 0.56f && (risingNeg || risingPos);
    }

    private static bool IsCapsulePinchedByNonWalkableWalls(
        CollisionMesh mesh,
        Vector3 aPos,
        bool aNarrow,
        Vector3 bPos,
        bool bNarrow)
    {
        Vector3 lowPt = aPos.Y <= bPos.Y ? aPos : bPos;
        Vector3 highPt = aPos.Y <= bPos.Y ? bPos : aPos;
        float dx = highPt.X - lowPt.X;
        float dz = highPt.Z - lowPt.Z;
        float dXZ = MathF.Sqrt(dx * dx + dz * dz);
        if (dXZ < 0.04f)
            return false;

        float dy = highPt.Y - lowPt.Y;
        if (dy <= 0.15f)
            return false;

        float probeTopY = highPt.Y + 0.75f;
        float probeLen = dy + 1.15f;

        for (int cIdx = 0; cIdx <= 4; cIdx++)
        {
            Vector3 cs = Vector3.Lerp(lowPt, highPt, cIdx * 0.25f);
            if (mesh.RaycastDown(cs.X, probeTopY, cs.Z, probeLen, out RaycastHit ch, walkableOnly: true) &&
                ch.Normal.Y < 0.635f &&
                IsPinchedSteepSliverPoint(mesh, ch.Point, ch.Normal))
            {
                return true;
            }
        }

        return false;
    }

    internal static bool HasBodyWallClearance(Vector3 footPos, CollisionMesh mesh, float radius = 0.245f, bool checkUpperWallSphere = false)
    {
        float maxStepTop = footPos.Y + FfxivPhysicsConstants.MaxStepHeight + 0.02f;
        float waistOffset = FfxivPhysicsConstants.MaxStepHeight + FfxivPhysicsConstants.DefaultBodyRadius + 0.04f;
        if (mesh.CheckSphereOverlap(footPos + new Vector3(0f, waistOffset, 0f), radius, out SphereHit h1) &&
            !(h1.IsWalkable && h1.ContactPoint.Y <= maxStepTop))
        {
            return false;
        }

        float upperOffset = FfxivPhysicsConstants.DefaultBodyHeight - FfxivPhysicsConstants.DefaultBodyRadius - 0.05f;
        if (mesh.CheckSphereOverlap(footPos + new Vector3(0f, upperOffset, 0f), radius, out SphereHit h2) &&
            !(h2.IsWalkable && h2.ContactPoint.Y <= maxStepTop))
        {
            return false;
        }

        if (checkUpperWallSphere &&
            mesh.CheckSphereOverlap(
                footPos + new Vector3(0f, FfxivPhysicsConstants.UpperBodyWallCenterY, 0f),
                FfxivPhysicsConstants.UpperBodyWallRadius + 0.005f,
                out SphereHit hUpper) &&
            !hUpper.IsWalkable &&
            MathF.Abs(hUpper.Normal.Y) < FfxivPhysicsConstants.MinWalkableNormalY)
        {
            return false;
        }

        return true;
    }

    internal static bool HasWalkWallMargin(Vector3 footPos, CollisionMesh mesh, float radius = 0.42f)
    {
        if (!HasBodyWallClearance(footPos, mesh, 0.245f))
            return false;

        // Keep comfort spheres strictly above MaxStepHeight (0.51y) so climbable stair risers are never flagged as walls.
        float lowCenterOffset = FfxivPhysicsConstants.MaxStepHeight + radius + 0.03f;
        if (mesh.CheckSphereOverlap(
                footPos + new Vector3(0f, lowCenterOffset, 0f),
                radius,
                out _))
        {
            return false;
        }

        float upperCenterOffset = FfxivPhysicsConstants.DefaultBodyHeight - radius - 0.02f;
        if (upperCenterOffset > lowCenterOffset + 0.05f &&
            mesh.CheckSphereOverlap(
                footPos + new Vector3(0f, upperCenterOffset, 0f),
                radius,
                out _))
        {
            return false;
        }

        return true;
    }

    /// <summary>
    /// Moves the client's on-foot wall sphere (centre 1.011y above the feet, radius 0.50y) along a short walk and reports
    /// whether something stands head-on in its way. Floors within the step height never reach it, so a riser only stops the
    /// body when its lip is more than 0.51y above the feet at the moment of contact, however low the final step would be.
    /// </summary>
    internal static bool IsBodySphereStopped(CollisionMesh mesh, Vector3 from, Vector3 to, float maxFacingDot = -0.5f)
    {
        const float subStep = 0.05f;
        const float skin = 0.01f;
        const float centerY = FfxivPhysicsConstants.UpperBodyWallCenterY;
        const float radius = FfxivPhysicsConstants.UpperBodyWallRadius - skin;

        float dx = to.X - from.X;
        float dz = to.Z - from.Z;
        float len = MathF.Sqrt(dx * dx + dz * dz);
        if (len < 1e-4f)
            return false;

        // One wide probe around the whole move settles the open-ground case.
        Vector3 mid = (from + to) * 0.5f;
        float reach = radius + len * 0.5f + MathF.Abs(to.Y - from.Y) * 0.5f;
        if (!mesh.HasSphereOverlap(mid + new Vector3(0f, centerY, 0f), reach))
            return false;

        int steps = Math.Max(1, (int)MathF.Ceiling(len / subStep));
        float y = from.Y;
        for (int i = 1; i <= steps; i++)
        {
            float t = (float)i / steps;
            float x = from.X + dx * t;
            float z = from.Z + dz * t;
            Vector3 center = new(x, y + centerY, z);
            if (mesh.CheckSphereOverlap(center, radius, out SphereHit hit))
            {
                float ox = center.X - hit.ContactPoint.X;
                float oz = center.Z - hit.ContactPoint.Z;
                float oLen = MathF.Sqrt(ox * ox + oz * oz);
                if (oLen < 1e-4f || (ox * dx + oz * dz) / (oLen * len) < maxFacingDot)
                    return true;
            }

            bool walkable = mesh.RaycastDown(x, y + FfxivPhysicsConstants.MaxStepHeight, z, 1.6f, out RaycastHit floor, walkableOnly: true);
            // A short steep sliver on top of the floor carries the feet as well.
            if (mesh.RaycastDown(x, y + 0.25f, z, 1.35f, out RaycastHit sliver, walkableOnly: false) &&
                !sliver.IsWalkable && sliver.Normal.Y > 0.30f && (!walkable || sliver.Point.Y > floor.Point.Y))
            {
                y = sliver.Point.Y;
            }
            else if (walkable)
            {
                y = floor.Point.Y;
            }
            else
            {
                return false;
            }
        }

        return false;
    }

    private static bool HasVerticalHeadroom(Vector3 footPos, float headroom, CollisionMesh mesh)
    {
        // Reject floor points buried directly beneath a low (0.04..0.24y) steep non-walkable rock lip
        // that sits below the +0.20y upward raycast origin (e.g., nym 1-3 (7.80, 146.87, 129.60) +0.083y lip).
        if (mesh.RaycastDown(footPos.X, footPos.Y + 0.24f, footPos.Z, 0.22f, out RaycastHit lowCapHit, walkableOnly: false) &&
            lowCapHit.Point.Y > footPos.Y + 0.045f &&
            !lowCapHit.IsWalkable &&
            lowCapHit.Normal.Y is > 0.03f and < 0.50f)
        {
            return false;
        }

        return !mesh.Raycast(
            footPos + new Vector3(0f, 0.20f, 0f),
            Vector3.UnitY,
            headroom - 0.20f,
            out _,
            ignoreFlyThrough: true,
            walkableOnly: false,
            twoSided: false);
    }

    private static void SelectThinnedAnchors(
        List<int> platformNodes,
        SurfaceGraph graph,
        float minSpacing,
        List<int> anchors,
        bool onlyBoundary,
        bool onlyNarrowBeam = false)
    {
        float minSpacingSq = minSpacing * minSpacing;
        var nearbyAnchors = new List<int>(32);
        foreach (int id in platformNodes)
        {
            var node = graph.Nodes[id];
            if (onlyNarrowBeam && !node.IsNarrowBeam)
                continue;
            if (onlyBoundary && !node.IsBoundary)
                continue;
            if (node.IsAnchor)
                continue;

            bool tooClose = false;
            graph.QueryNearbyAnchors(node.Position, minSpacing, nearbyAnchors);
            for (int i = 0; i < nearbyAnchors.Count; i++)
            {
                int existingId = nearbyAnchors[i];
                var existing = graph.Nodes[existingId];
                if (existing.PlatformId != node.PlatformId)
                    continue;
                if (Vector3.DistanceSquared(existing.Position, node.Position) < minSpacingSq)
                {
                    tooClose = true;
                    break;
                }
            }

            if (!tooClose)
            {
                graph.RegisterAnchor(id);
                anchors.Add(id);
            }
        }
    }

    private static void AssignConnectedPlatformIds(SurfaceGraph graph)
    {
        for (int i = 0; i < graph.Nodes.Count; i++)
            graph.Nodes[i].PlatformId = -1;
        graph.PlatformNodes.Clear();

        int nextPlatformId = 0;
        var queue = new Queue<int>();
        for (int i = 0; i < graph.Nodes.Count; i++)
        {
            if (graph.Nodes[i].PlatformId >= 0)
                continue;

            int pid = nextPlatformId++;
            var pNodes = new List<int>();
            graph.PlatformNodes[pid] = pNodes;
            graph.Nodes[i].PlatformId = pid;
            queue.Enqueue(i);

            while (queue.Count > 0)
            {
                int cur = queue.Dequeue();
                pNodes.Add(cur);
                foreach (var edge in graph.WalkAdjacency[cur])
                {
                    if (graph.Nodes[edge.ToNodeId].PlatformId < 0)
                    {
                        graph.Nodes[edge.ToNodeId].PlatformId = pid;
                        queue.Enqueue(edge.ToNodeId);
                    }
                }
            }
        }
    }

    private static void BridgeAdjacentPlatformSeamsWithCapsule(
        SurfaceGraph graph,
        CollisionMesh mesh,
        SurfaceBuildOptions options,
        float baseSpeed)
    {
        const float maxBridgeXZ = 0.68f;
        const int maxCandidatesPerPair = 8;
        float maxSlopeTan = MathF.Tan(FfxivPhysicsConstants.MaxWalkableSlopeRad);
        var nearby = new List<int>(32);
        var candidatesByPair = new Dictionary<(int P1, int P2), List<(int U, int V, float DistXZ, float DistSq)>>();

        for (int u = 0; u < graph.Nodes.Count; u++)
        {
            var nodeU = graph.Nodes[u];
            if (nodeU.PlatformId < 0 || graph.WalkAdjacency[u].Count >= 8)
                continue;

            graph.QueryNearbyNodes(nodeU.Position, maxBridgeXZ, nearby);
            for (int ni = 0; ni < nearby.Count; ni++)
            {
                int v = nearby[ni];
                if (v <= u)
                    continue;

                var nodeV = graph.Nodes[v];
                if (nodeV.PlatformId < 0 || nodeV.PlatformId == nodeU.PlatformId || graph.WalkAdjacency[v].Count >= 8)
                    continue;

                float dx = nodeV.Position.X - nodeU.Position.X;
                float dz = nodeV.Position.Z - nodeU.Position.Z;
                float dSq = dx * dx + dz * dz;
                float dXZ = MathF.Sqrt(dSq);
                if (dXZ < 0.04f || dXZ > maxBridgeXZ)
                    continue;

                float absDy = MathF.Abs(nodeV.Position.Y - nodeU.Position.Y);
                float maxAllowedDy = MathF.Min(0.95f, MathF.Max(0.55f, dXZ * maxSlopeTan + 0.12f));
                if (absDy > maxAllowedDy)
                    continue;

                if (nodeU.IsGoalZone != nodeV.IsGoalZone && (dXZ > 0.50f || absDy > 0.35f))
                    continue;

                var key = (Math.Min(nodeU.PlatformId, nodeV.PlatformId), Math.Max(nodeU.PlatformId, nodeV.PlatformId));
                if (!candidatesByPair.TryGetValue(key, out var list))
                {
                    list = new List<(int U, int V, float DistXZ, float DistSq)>(16);
                    candidatesByPair[key] = list;
                }
                list.Add((u, v, dXZ, dSq));
            }
        }

        if (candidatesByPair.Count == 0)
            return;

        var pairGroups = new List<((int P1, int P2) Key, List<(int U, int V, float DistXZ, float DistSq)> Pairs)>(candidatesByPair.Count);
        foreach (var kvp in candidatesByPair)
        {
            var list = kvp.Value;
            list.Sort(static (a, b) =>
            {
                int c = a.DistSq.CompareTo(b.DistSq);
                if (c != 0)
                    return c;
                c = a.U.CompareTo(b.U);
                return c != 0 ? c : a.V.CompareTo(b.V);
            });
            if (list.Count > maxCandidatesPerPair)
                list.RemoveRange(maxCandidatesPerPair, list.Count - maxCandidatesPerPair);
            pairGroups.Add((kvp.Key, list));
        }

        pairGroups.Sort(static (a, b) =>
        {
            int c = a.Key.P1.CompareTo(b.Key.P1);
            return c != 0 ? c : a.Key.P2.CompareTo(b.Key.P2);
        });

        var acceptedPerGroup = new List<(int U, int V, float DistXZ)>?[pairGroups.Count];
        Parallel.For(0, pairGroups.Count, gi =>
        {
            var sim = new CharacterPhysicsSimulator(
                options.UseRealistic758Clearance
                    ? PhysicsConfig.Realistic758(options.Profile)
                    : new PhysicsConfig(SpeedProfile: options.Profile));
            SpeedMode cruise = CharacterPhysicsSimulator.GetBaseCruiseSpeedMode(options.Profile);
            var pairs = pairGroups[gi].Pairs;
            List<(int U, int V, float DistXZ)>? accepted = null;

            for (int pi = 0; pi < pairs.Count; pi++)
            {
                var (u, v, dXZ, _) = pairs[pi];
                Vector3 posU = graph.Nodes[u].Position;
                Vector3 posV = graph.Nodes[v].Position;

                if (options.UseRealistic758Clearance &&
                    IsCapsulePinchedByNonWalkableWalls(mesh, posU, false, posV, false))
                {
                    continue;
                }

                float minEndY = MathF.Min(posU.Y, posV.Y);
                float maxEndY = MathF.Max(posU.Y, posV.Y);
                float absDy = maxEndY - minEndY;
                bool hasContinuousSeamMesh = true;
                for (int si = 1; si <= 3; si++)
                {
                    Vector3 mid = Vector3.Lerp(posU, posV, si * 0.25f);
                    if (!mesh.RaycastDown(mid.X, maxEndY + 0.45f, mid.Z, absDy + 0.65f, out RaycastHit seamHit, walkableOnly: false) ||
                        seamHit.Point.Y < minEndY - 0.35f)
                    {
                        hasContinuousSeamMesh = false;
                        break;
                    }
                }
                if (!hasContinuousSeamMesh)
                    continue;

                bool ok = CanWalkSeamOneWay(sim, mesh, posU, posV, cruise, 1f / 60f) &&
                          CanWalkSeamOneWay(sim, mesh, posV, posU, cruise, 1f / 60f) &&
                          CanWalkSeamOneWay(sim, mesh, posU, posV, cruise, 1f / 72f) &&
                          CanWalkSeamOneWay(sim, mesh, posV, posU, cruise, 1f / 72f) &&
                          CanWalkSeamOneWay(sim, mesh, posU, posV, cruise, 1f / 30f) &&
                          CanWalkSeamOneWay(sim, mesh, posV, posU, cruise, 1f / 30f) &&
                          CanWalkSeamOneWay(sim, mesh, posU, posV, cruise, 1f / 180f) &&
                          CanWalkSeamOneWay(sim, mesh, posV, posU, cruise, 1f / 180f) &&
                          CanWalkSeamOneWay(sim, mesh, posU, posV, SpeedMode.Walk, 1f / 60f) &&
                          CanWalkSeamOneWay(sim, mesh, posV, posU, SpeedMode.Walk, 1f / 60f);

                if (ok)
                {
                    accepted ??= new List<(int U, int V, float DistXZ)>(2);
                    accepted.Add((u, v, dXZ));
                    if (accepted.Count >= 2)
                        break;
                }
            }

            if (accepted != null)
                acceptedPerGroup[gi] = accepted;
        });

        bool addedAny = false;
        for (int gi = 0; gi < acceptedPerGroup.Length; gi++)
        {
            var accepted = acceptedPerGroup[gi];
            if (accepted == null)
                continue;

            for (int ai = 0; ai < accepted.Count; ai++)
            {
                var (u, v, dXZ) = accepted[ai];
                float cost = (MathF.Max(dXZ, 0.04f) / baseSpeed) * 1.02f;
                graph.AddWalkEdge(u, v, cost);
                graph.AddWalkEdge(v, u, cost);
                addedAny = true;
            }
        }

        if (addedAny)
            AssignConnectedPlatformIds(graph);
    }

    private static bool CanWalkSeamOneWay(
        CharacterPhysicsSimulator sim,
        CollisionMesh mesh,
        Vector3 from,
        Vector3 to,
        SpeedMode mode,
        float dt)
    {
        var s = CharacterState.CreateGrounded(from);
        bool uphill = to.Y > from.Y + 0.05f;
        float minAllowedY = MathF.Min(from.Y, to.Y) - 0.15f;
        int maxTicks = (int)MathF.Ceiling(0.50f / dt);

        for (int tick = 0; tick < maxTicks; tick++)
        {
            float dx = to.X - s.Position.X;
            float dz = to.Z - s.Position.Z;
            float dXZ = MathF.Sqrt(dx * dx + dz * dz);
            float dY = MathF.Abs(to.Y - s.Position.Y);
            if (s.State == JumpState.Grounded && dXZ <= 0.12f && dY <= 0.22f)
                return true;

            Vector2 dir = dXZ > 1e-5f ? new Vector2(dx / dXZ, dz / dXZ) : Vector2.Zero;
            sim.Step(ref s, new MoveCommand(dir, mode, PressJump: false), dt, mesh);

            if (uphill && s.State != JumpState.Grounded)
                return false;
            if (!uphill && s.AirTime > 0.025f)
                return false;
            if (s.Position.Y < minAllowedY)
                return false;
        }

        return false;
    }

    private static void ForceMarkerAnchors(Vector3 pos, SurfaceGraph graph)
    {
        int id = graph.FindNearestNode(pos, maxRadiusXZ: 2.5f, maxDeltaY: 3.5f);
        if (id < 0)
            return;

        var node = graph.Nodes[id];
        if (!node.IsAnchor)
        {
            graph.RegisterAnchor(id);
            if (graph.PlatformAnchors.TryGetValue(node.PlatformId, out var list))
                list.Add(id);
        }
    }
}
