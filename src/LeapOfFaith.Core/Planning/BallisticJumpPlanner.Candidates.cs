using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Numerics;
using System.Threading.Tasks;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Planning;

public static partial class BallisticJumpPlanner
{
    private readonly record struct JumpCandidate(
        int FromId,
        int ToId,
        int FromPid,
        int ToPid,
        float DistXZ,
        float FlightTime,
        bool NeedsSprintEst,
        bool CanDropEst,
        bool CleanLandEst,
        bool IsGoalZone,
        float SavedWalkSec = 0f,
        float EffectiveAirTime = 0f);

    private static bool HasFasterWalkPath(
        SurfaceGraph graph,
        int startId,
        int targetId,
        float maxWalkCost,
        int maxVisited,
        PriorityQueue<int, float> pq,
        Dictionary<int, float> bestDist,
        float cruiseSpeed,
        out float foundWalkCost,
        bool usePureGeometricTime = true)
    {
        foundWalkCost = float.PositiveInfinity;
        pq.Clear();
        bestDist.Clear();
        Vector3 targetPos = graph.Nodes[targetId].Position;
        float invCruise = 1.0f / MathF.Max(1.0f, cruiseSpeed);
        float h0 = Vector3.Distance(graph.Nodes[startId].Position, targetPos) * invCruise;
        pq.Enqueue(startId, h0);
        bestDist[startId] = 0f;
        int visited = 0;

        while (pq.TryDequeue(out int u, out float fScore))
        {
            if (!bestDist.TryGetValue(u, out float d) || fScore > maxWalkCost + 1e-4f)
                continue;

            if (u == targetId)
            {
                foundWalkCost = d;
                return true;
            }

            if (++visited >= maxVisited)
                return false;

            Vector3 posU = graph.Nodes[u].Position;
            var edges = graph.WalkAdjacency[u];
            for (int i = 0; i < edges.Count; i++)
            {
                var edge = edges[i];
                Vector3 posV = graph.Nodes[edge.ToNodeId].Position;
                float stepTime = usePureGeometricTime
                    ? Vector3.Distance(posU, posV) * invCruise
                    : edge.Cost;
                float nd = d + stepTime;
                if (nd <= maxWalkCost && (!bestDist.TryGetValue(edge.ToNodeId, out float prev) || nd < prev))
                {
                    bestDist[edge.ToNodeId] = nd;
                    float h = Vector3.Distance(posV, targetPos) * invCruise;
                    if (nd + h <= maxWalkCost)
                        pq.Enqueue(edge.ToNodeId, nd + h);
                }
            }
        }

        return false;
    }

    private static bool HasParabolicRayClearance(CollisionMesh mesh, Vector3 a, Vector3 b, float flightTime, bool isDropOff)
    {
        Span<Vector3> pts = stackalloc Vector3[5];
        for (int k = 0; k < 5; k++)
        {
            float u = k * 0.25f;
            float x = a.X + (b.X - a.X) * u;
            float z = a.Z + (b.Z - a.Z) * u;
            float t = flightTime * u;
            float y = FfxivPhysicsConstants.ComputeAirY(
                a.Y,
                t,
                isDropOff ? 0f : FfxivPhysicsConstants.JumpInitialVelocity);
            if (k == 4)
                y = MathF.Max(y, b.Y);
            pts[k] = new Vector3(x, y + 1.00f, z);
        }

        for (int k = 0; k < 4; k++)
        {
            Vector3 d = pts[k + 1] - pts[k];
            float len = d.Length();
            if (len < 0.05f)
                continue;

            if (mesh.Raycast(pts[k], d / len, len, out RaycastHit hit, ignoreFlyThrough: true, walkableOnly: false, twoSided: false))
            {
                if (hit.IsWalkable)
                    continue;
                if (k == 0 && hit.Distance < 0.35f)
                    continue;
                if (k == 3 && hit.Distance > len - 0.35f)
                    continue;
                return false;
            }
        }

        if (!isDropOff &&
            mesh.CheckSphereOverlap(pts[2], 0.30f, out SphereHit midWall) &&
            !midWall.IsWalkable &&
            MathF.Abs(midWall.Normal.Y) < FfxivPhysicsConstants.MinWalkableNormalY &&
            midWall.ContactPoint.Y > MathF.Min(a.Y, b.Y) + FfxivPhysicsConstants.MaxStepHeight + 0.04f)
        {
            return false;
        }

        return true;
    }

    private static bool HasContinuousFlatWalkableFloor(CollisionMesh mesh, Vector3 a, Vector3 b, float distXZ)
    {
        int steps = Math.Clamp((int)MathF.Ceiling(distXZ / 0.50f), 3, 14);
        float prevY = a.Y;
        for (int s = 1; s < steps; s++)
        {
            Vector3 p = Vector3.Lerp(a, b, (float)s / steps);
            if (!mesh.RaycastDown(p.X, MathF.Max(p.Y, prevY) + 0.55f, p.Z, 1.25f, out RaycastHit hit, walkableOnly: true))
                return false;
            if (MathF.Abs(hit.Point.Y - p.Y) > 0.30f || MathF.Abs(hit.Point.Y - prevY) > 0.35f)
                return false;
            prevY = hit.Point.Y;
        }

        if (MathF.Abs(b.Y - prevY) > 0.35f)
            return false;

        return mesh.HasLineOfSightCapsule(a, b, 0.24f, heightOffset: 0.85f);
    }

    private static bool HasCandidateParabolicClearance(CourseScene scene, WalkNode a, WalkNode b, float distXZ, float flightTime)
    {
        if (HasParabolicRayClearance(scene.Collision, a.Position, b.Position, flightTime, isDropOff: false))
            return true;

        float dy = b.Position.Y - a.Position.Y;
        if (a.IsBoundary && dy <= -0.65f)
        {
            float? dropTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy, initialVy: 0f);
            if (dropTime.HasValue && dropTime.Value > 0f &&
                HasParabolicRayClearance(scene.Collision, a.Position, b.Position, dropTime.Value, isDropOff: true))
            {
                return true;
            }
        }

        return false;
    }

    private static List<JumpEdge> EvaluateAnchorsParallel(
        CourseScene scene,
        SurfaceGraph graph,
        IReadOnlyList<int> anchorIds,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        IReadOnlyDictionary<(int pFrom, int pTo), int>? existingPairCounts = null,
        IReadOnlySet<(int pFrom, int pTo)>? skipPairs = null)
    {
        var allCross = new List<JumpCandidate>();
        var allSameGroups = new List<List<JumpCandidate>>();
        object collectLock = new();
        float baseSpeed = CharacterPhysicsSimulator.GetBaseCruiseSpeed(options.Profile);
        var innerParOpts = options.MaxInnerParallelism > 0
            ? new ParallelOptions { MaxDegreeOfParallelism = options.MaxInnerParallelism }
            : new ParallelOptions();

        // Phase A: Zero-physics parallel candidate discovery, analytical reach filter, & walk-domination pruning
        Parallel.ForEach(
            anchorIds,
            innerParOpts,
            () => (
                Nearby: new List<int>(64),
                Pq: new PriorityQueue<int, float>(64),
                BestDist: new Dictionary<int, float>(64),
                SeenTargets: new HashSet<int>(64),
                Cross: new List<JumpCandidate>(64),
                SameGroups: new List<List<JumpCandidate>>(16)),
            (aId, _, local) =>
            {
                var a = graph.Nodes[aId];
                if (a.IsGoalZone)
                    return local;

                local.SeenTargets.Clear();
                float queryRadius = a.IsBoundary ? options.MaxDeepDropHorizontalDist : options.MaxJumpHorizontalDist;
                graph.QueryNearbyAnchors(a.Position, queryRadius, local.Nearby);

                List<JumpCandidate>? upwardSameList = null;
                List<JumpCandidate>? downwardSameList = null;
                List<JumpCandidate>? horizSameList = null;

                foreach (int bId in local.Nearby)
                {
                    if (bId == aId)
                        continue;

                    local.SeenTargets.Add(bId);
                    var b = graph.Nodes[bId];
                    float dy = b.Position.Y - a.Position.Y;
                    if (dy > options.MaxJumpUpDeltaY + 0.36f || dy < options.MaxDropDownDeltaY)
                        continue;
                    if (dy < -10.0f && !a.IsBoundary)
                        continue;

                    float dx = b.Position.X - a.Position.X;
                    float dz = b.Position.Z - a.Position.Z;
                    float distXZ = MathF.Sqrt(dx * dx + dz * dz);
                    if (distXZ < 0.45f || distXZ > options.MaxDeepDropHorizontalDist)
                        continue;

                    // Lip-to-lip effective vertical delta accounts for uphill takeoff lip & target lower landing lip
                    float effDy = dy > 0f ? MathF.Max(0f, dy - 0.32f) : dy;
                    float? flightTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy);
                    if (!flightTime.HasValue)
                        continue;

                    float startupBonusXZ = baseSpeed * FfxivPhysicsConstants.JumpStartupDelay;
                    float maxJumpReach = baseSpeed * flightTime.Value + startupBonusXZ + options.LandingToleranceXZ + 0.95f;
                    float maxAllowedXZ = dy <= -1.0f
                        ? MathF.Min(options.MaxDeepDropHorizontalDist, MathF.Max(maxJumpReach, options.MaxDeepDropHorizontalDist))
                        : options.MaxJumpHorizontalDist;
                    if (distXZ > maxAllowedXZ)
                        continue;

                    float maxDropReach = 0f;
                    float? dropTime = null;
                    if (a.IsBoundary && dy <= -0.65f)
                    {
                        dropTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy, initialVy: 0f);
                        if (dropTime.HasValue && dropTime.Value > 0f)
                            maxDropReach = FfxivPhysicsConstants.GetAirborneHorizontalSpeed(baseSpeed, isDropOff: true) * dropTime.Value + options.LandingToleranceXZ + 1.85f;
                    }

                    if (distXZ > MathF.Max(maxJumpReach, maxDropReach))
                        continue;

                    bool canDropEst = maxDropReach > 0f && distXZ <= maxDropReach;
                    float effAirTime = canDropEst && dropTime.HasValue ? dropTime.Value : flightTime.Value;
                    bool cleanLandEst = !b.IsBoundary || b.IsNarrowBeam || b.IsGoalZone;
                    float baseNormalReach = baseSpeed * flightTime.Value + startupBonusXZ + options.LandingToleranceXZ * 0.75f;

                    if (a.PlatformId == b.PlatformId)
                    {
                        if (skipPairs != null && skipPairs.Contains((a.PlatformId, b.PlatformId)))
                            continue;
                        bool isUpwardShortcut = dy >= 0.72f;
                        bool isDownwardShortcut = dy <= -0.95f;
                        bool isHorizontalShortcut = !isUpwardShortcut && !isDownwardShortcut;

                        if (isHorizontalShortcut && (distXZ < 1.80f || distXZ > baseNormalReach))
                            continue;

                        if (isHorizontalShortcut &&
                            MathF.Abs(dy) <= 0.55f &&
                            !b.IsGoalZone &&
                            HasContinuousFlatWalkableFloor(scene.Collision, a.Position, b.Position, distXZ))
                        {
                            continue;
                        }

                        float walkBudget = isUpwardShortcut
                            ? flightTime.Value + 0.95f
                            : (isHorizontalShortcut ? flightTime.Value + 1.10f : effAirTime + 0.50f);
                        int maxWalkVisit = isUpwardShortcut ? 360 : (isHorizontalShortcut ? 200 : 120);
                        if (HasFasterWalkPath(graph, aId, bId, walkBudget, maxWalkVisit, local.Pq, local.BestDist, baseSpeed, out float _, usePureGeometricTime: true))
                            continue;

                        // Estimate how much switchback walking time an upward terrace shortcut actually saves
                        float savedSec = 1.5f;
                        if (isUpwardShortcut)
                        {
                            if (HasFasterWalkPath(graph, aId, bId, flightTime.Value + 6.0f, 520, local.Pq, local.BestDist, baseSpeed, out float longWalkSec, usePureGeometricTime: true))
                                savedSec = MathF.Max(0.5f, longWalkSec - flightTime.Value);
                            else
                                savedSec = 5.0f;
                        }

                        bool needsSprintEst = distXZ > baseNormalReach;
                        var scCand = new JumpCandidate(aId, bId, a.PlatformId, b.PlatformId, distXZ, flightTime.Value, needsSprintEst, canDropEst, cleanLandEst, b.IsGoalZone, savedSec, effAirTime);
                        if (isUpwardShortcut)
                            (upwardSameList ??= new List<JumpCandidate>(8)).Add(scCand);
                        else if (isHorizontalShortcut)
                            (horizSameList ??= new List<JumpCandidate>(6)).Add(scCand);
                        else
                            (downwardSameList ??= new List<JumpCandidate>(6)).Add(scCand);
                    }
                    else
                    {
                        if (skipPairs != null && skipPairs.Contains((a.PlatformId, b.PlatformId)))
                            continue;
                        int pairCap = Math.Max(options.MaxEdgesPerPlatformPair, 24);
                        if (!b.IsGoalZone &&
                            existingPairCounts != null &&
                            existingPairCounts.TryGetValue((a.PlatformId, b.PlatformId), out int already) &&
                            already >= pairCap)
                        {
                            continue;
                        }

                        bool needsSprintEst = (maxDropReach <= 0f || distXZ > maxDropReach) &&
                                              distXZ > baseNormalReach;
                        local.Cross.Add(new JumpCandidate(aId, bId, a.PlatformId, b.PlatformId, distXZ, flightTime.Value, needsSprintEst, canDropEst, cleanLandEst, b.IsGoalZone, 0f, effAirTime));
                    }
                }

                // Forward multi-ray boundary Rolling DropOff target discovery (discovers non-anchor landings below cliff lips)
                if (a.IsBoundary && !a.IsGoalZone)
                {
                    ReadOnlySpan<float> dropProbeDists = [1.35f, 2.10f, 2.95f, 3.90f, 4.95f, 6.10f];
                    int pairCap = Math.Max(options.MaxEdgesPerPlatformPair, 24);
                    for (int k = 0; k < 16; k++)
                    {
                        float ang = k * (MathF.Tau / 16.0f);
                        Vector2 dirXZ = new(MathF.Sin(ang), MathF.Cos(ang));

                        // Bevel-aware 3-step cliff-lip check: outward drop iff at least one shallow probe drops off
                        bool qualifiesOutwardDrop =
                            !scene.Collision.RaycastDown(a.Position.X + dirXZ.X * 0.55f, a.Position.Y + 0.38f, a.Position.Z + dirXZ.Y * 0.55f, 0.88f, out RaycastHit _, walkableOnly: true) ||
                            !scene.Collision.RaycastDown(a.Position.X + dirXZ.X * 1.15f, a.Position.Y + 0.38f, a.Position.Z + dirXZ.Y * 1.15f, 1.03f, out RaycastHit _, walkableOnly: true) ||
                            !scene.Collision.RaycastDown(a.Position.X + dirXZ.X * 1.65f, a.Position.Y + 0.38f, a.Position.Z + dirXZ.Y * 1.65f, 1.33f, out RaycastHit _, walkableOnly: true);
                        if (!qualifiesOutwardDrop)
                            continue;

                        for (int pi = 0; pi < dropProbeDists.Length; pi++)
                        {
                            float d = dropProbeDists[pi];
                            if (!scene.Collision.RaycastDown(
                                    a.Position.X + dirXZ.X * d,
                                    a.Position.Y - 0.45f,
                                    a.Position.Z + dirXZ.Y * d,
                                    18.0f,
                                    out RaycastHit dropHit,
                                    walkableOnly: true))
                            {
                                continue;
                            }

                            float dy = dropHit.Point.Y - a.Position.Y;
                            if (dy > -0.65f || dy < options.MaxDropDownDeltaY)
                                continue;

                            float? dropTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy, initialVy: 0f);
                            if (!dropTime.HasValue || dropTime.Value <= 0f || d > FfxivPhysicsConstants.GetAirborneHorizontalSpeed(baseSpeed, isDropOff: true) * dropTime.Value + options.LandingToleranceXZ + 1.85f)
                                continue;

                            int bId = graph.FindNearestNode(dropHit.Point, maxRadiusXZ: 0.65f, maxDeltaY: 0.48f);
                            if (bId < 0 || bId == aId || !local.SeenTargets.Add(bId))
                                continue;

                            var b = graph.Nodes[bId];
                            if (b.PlatformId < 0)
                                continue;

                            float? jumpFlightTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy);
                            if (!jumpFlightTime.HasValue)
                                continue;

                            bool cleanLandEst = !b.IsBoundary || b.IsNarrowBeam || b.IsGoalZone;
                            if (b.PlatformId != a.PlatformId)
                            {
                                if (skipPairs != null && skipPairs.Contains((a.PlatformId, b.PlatformId)))
                                    continue;
                                if (!b.IsGoalZone &&
                                    existingPairCounts != null &&
                                    existingPairCounts.TryGetValue((a.PlatformId, b.PlatformId), out int already) &&
                                    already >= pairCap)
                                {
                                    continue;
                                }

                                local.Cross.Add(new JumpCandidate(
                                    aId,
                                    bId,
                                    a.PlatformId,
                                    b.PlatformId,
                                    d,
                                    jumpFlightTime.Value,
                                    NeedsSprintEst: false,
                                    CanDropEst: true,
                                    cleanLandEst,
                                    b.IsGoalZone,
                                    SavedWalkSec: 0f,
                                    EffectiveAirTime: dropTime.Value));
                            }
                            else if (dy <= -0.95f)
                            {
                                if (!HasFasterWalkPath(graph, aId, bId, dropTime.Value + 0.15f, 120, local.Pq, local.BestDist, baseSpeed, out float _, usePureGeometricTime: true))
                                {
                                    (downwardSameList ??= new List<JumpCandidate>(6)).Add(new JumpCandidate(
                                        aId,
                                        bId,
                                        a.PlatformId,
                                        b.PlatformId,
                                        d,
                                        jumpFlightTime.Value,
                                        NeedsSprintEst: false,
                                        CanDropEst: true,
                                        cleanLandEst,
                                        b.IsGoalZone,
                                        SavedWalkSec: 0f,
                                        EffectiveAirTime: dropTime.Value));
                                }
                            }
                        }
                    }
                }

                if ((upwardSameList != null && upwardSameList.Count > 0) ||
                    (downwardSameList != null && downwardSameList.Count > 0) ||
                    (horizSameList != null && horizSameList.Count > 0))
                {
                    var combinedSame = new List<JumpCandidate>(14);
                    if (upwardSameList != null && upwardSameList.Count > 0)
                    {
                        upwardSameList.Sort(CompareCandidates);
                        for (int ui = 0; ui < upwardSameList.Count && combinedSame.Count < 8; ui++)
                            combinedSame.Add(upwardSameList[ui]);
                    }
                    if (horizSameList != null && horizSameList.Count > 0)
                    {
                        horizSameList.Sort(CompareCandidates);
                        for (int hi = 0; hi < horizSameList.Count && combinedSame.Count < 11; hi++)
                            combinedSame.Add(horizSameList[hi]);
                    }
                    if (downwardSameList != null && downwardSameList.Count > 0)
                    {
                        downwardSameList.Sort(CompareCandidates);
                        for (int di = 0; di < downwardSameList.Count && combinedSame.Count < 14; di++)
                            combinedSame.Add(downwardSameList[di]);
                    }
                    local.SameGroups.Add(combinedSame);
                }

                return local;
            },
            local =>
            {
                if (local.Cross.Count == 0 && local.SameGroups.Count == 0)
                    return;

                lock (collectLock)
                {
                    allCross.AddRange(local.Cross);
                    allSameGroups.AddRange(local.SameGroups);
                }
            });

        // Group cross-platform candidates deterministically by (FromPid, ToPid)
        var crossGroupsDict = new Dictionary<(int pFrom, int pTo), List<JumpCandidate>>();
        foreach (var cand in allCross)
        {
            var key = (cand.FromPid, cand.ToPid);
            if (!crossGroupsDict.TryGetValue(key, out var groupList))
            {
                groupList = [];
                crossGroupsDict[key] = groupList;
            }
            groupList.Add(cand);
        }

        var sortedCrossGroups = new List<(int pFrom, int pTo, List<JumpCandidate> Candidates)>(crossGroupsDict.Count);
        foreach (var kv in crossGroupsDict)
            sortedCrossGroups.Add((kv.Key.pFrom, kv.Key.pTo, kv.Value));
        sortedCrossGroups.Sort((x, y) =>
        {
            int c = x.pFrom.CompareTo(y.pFrom);
            return c != 0 ? c : x.pTo.CompareTo(y.pTo);
        });

        allSameGroups.Sort((x, y) => x[0].FromId.CompareTo(y[0].FromId));

        var bag = new ConcurrentBag<JumpEdge>();

        // Phase B1: Parallel per-(pFrom, pTo) spatial round-robin & cutoff physics verification
        Parallel.ForEach(
            sortedCrossGroups,
            innerParOpts,
            () => new List<Vector3>(32),
            (group, _, scratchArc) =>
            {
                var key = (group.pFrom, group.pTo);
                bool hasGoalZone = false;
                for (int i = 0; i < group.Candidates.Count; i++)
                {
                    if (group.Candidates[i].IsGoalZone)
                    {
                        hasGoalZone = true;
                        break;
                    }
                }

                // Adaptive bidirectional spatial bucketing: bucket by landing coordinates when ToPid spans wider than FromPid
                float fromMinX = float.MaxValue, fromMaxX = float.MinValue, fromMinZ = float.MaxValue, fromMaxZ = float.MinValue;
                float toMinX = float.MaxValue, toMaxX = float.MinValue, toMinZ = float.MaxValue, toMaxZ = float.MinValue;
                for (int i = 0; i < group.Candidates.Count; i++)
                {
                    Vector3 fp = graph.Nodes[group.Candidates[i].FromId].Position;
                    if (fp.X < fromMinX) fromMinX = fp.X;
                    if (fp.X > fromMaxX) fromMaxX = fp.X;
                    if (fp.Z < fromMinZ) fromMinZ = fp.Z;
                    if (fp.Z > fromMaxZ) fromMaxZ = fp.Z;

                    Vector3 tp = graph.Nodes[group.Candidates[i].ToId].Position;
                    if (tp.X < toMinX) toMinX = tp.X;
                    if (tp.X > toMaxX) toMaxX = tp.X;
                    if (tp.Z < toMinZ) toMinZ = tp.Z;
                    if (tp.Z > toMaxZ) toMaxZ = tp.Z;
                }
                float fromSpan = MathF.Max(fromMaxX - fromMinX, fromMaxZ - fromMinZ);
                float toSpan = MathF.Max(toMaxX - toMinX, toMaxZ - toMinZ);
                bool bucketByTarget = toSpan > fromSpan + 1.5f;
                bool dualElongated = fromSpan >= 3.0f && toSpan >= 3.0f;
                float activeSpan = bucketByTarget ? toSpan : fromSpan;
                float bucketCellXZ = activeSpan > 12.0f ? 2.6f : (activeSpan <= 8.0f ? 1.35f : 1.75f);
                float secondaryCellXZ = bucketCellXZ * 1.6f;

                var bucketDict = new Dictionary<(int cx, int cy, int cz, int sHash), List<JumpCandidate>>();
                foreach (var cand in group.Candidates)
                {
                    Vector3 pPrimary = graph.Nodes[bucketByTarget ? cand.ToId : cand.FromId].Position;
                    Vector3 pSecondary = graph.Nodes[bucketByTarget ? cand.FromId : cand.ToId].Position;
                    int sHash = dualElongated
                        ? (((int)MathF.Floor(pSecondary.X / secondaryCellXZ) * 397) ^ (int)MathF.Floor(pSecondary.Z / secondaryCellXZ))
                        : 0;
                    var bKey = (
                        (int)MathF.Floor(pPrimary.X / bucketCellXZ),
                        (int)MathF.Floor(pPrimary.Y / 2.0f),
                        (int)MathF.Floor(pPrimary.Z / bucketCellXZ),
                        sHash);
                    if (!bucketDict.TryGetValue(bKey, out var bList))
                    {
                        bList = [];
                        bucketDict[bKey] = bList;
                    }
                    bList.Add(cand);
                }

                var buckets = new List<((int cx, int cy, int cz, int sHash) Key, List<JumpCandidate> List)>(bucketDict.Count);
                foreach (var kv in bucketDict)
                {
                    kv.Value.Sort(CompareCandidates);
                    buckets.Add((kv.Key, kv.Value));
                }
                buckets.Sort((x, y) =>
                {
                    int c = x.Key.cx.CompareTo(y.Key.cx);
                    if (c != 0) return c;
                    c = x.Key.cy.CompareTo(y.Key.cy);
                    if (c != 0) return c;
                    c = x.Key.cz.CompareTo(y.Key.cz);
                    return c != 0 ? c : x.Key.sHash.CompareTo(y.Key.sHash);
                });

                int fromNodeCount = graph.PlatformNodes.TryGetValue(group.pFrom, out var fromNodesList) ? fromNodesList.Count : 0;
                int toNodeCount = graph.PlatformNodes.TryGetValue(group.pTo, out var toNodesList) ? toNodesList.Count : 0;
                bool involvesSmallPlatform =
                    (fromNodeCount > 0 && fromNodeCount <= 55) ||
                    (toNodeCount > 0 && toNodeCount <= 55);
                bool bothTinyPlatforms =
                    (fromNodeCount > 0 && fromNodeCount <= 28) &&
                    (toNodeCount > 0 && toNodeCount <= 28);
                int largeThreshold = Math.Max(56, options.LargePlatformNodeThreshold);
                bool involvesLargePlatform = !hasGoalZone &&
                                             !involvesSmallPlatform &&
                                             (fromNodeCount > largeThreshold || toNodeCount > largeThreshold);
                bool bothLargePlatforms = !hasGoalZone && fromNodeCount > largeThreshold && toNodeCount > largeThreshold;
                bool wideCliffInterface = MathF.Max(fromSpan, toSpan) >= 14.0f && MathF.Min(fromSpan, toSpan) >= 5.5f;

                int maxActiveBuckets = wideCliffInterface
                    ? 22
                    : ((hasGoalZone || involvesSmallPlatform)
                        ? 20
                        : (involvesLargePlatform ? Math.Clamp(options.MaxActiveBucketsLargePlatform, 4, 20) : 16));
                int totalBuckets = buckets.Count;
                int activeBucketCount = Math.Min(totalBuckets, maxActiveBuckets);
                var bucketOrder = new List<int>(totalBuckets);
                if (totalBuckets <= maxActiveBuckets)
                {
                    for (int i = 0; i < totalBuckets; i++)
                        bucketOrder.Add(i);
                }
                else
                {
                    var picked = new bool[totalBuckets];
                    for (int i = 0; i < activeBucketCount; i++)
                    {
                        int bIdx = (int)((long)i * totalBuckets / activeBucketCount);
                        if (!picked[bIdx])
                        {
                            picked[bIdx] = true;
                            bucketOrder.Add(bIdx);
                        }
                    }
                    for (int i = 0; i < totalBuckets; i++)
                    {
                        if (!picked[i])
                            bucketOrder.Add(i);
                    }
                }

                int existing = (existingPairCounts != null && existingPairCounts.TryGetValue(key, out int ex)) ? ex : 0;
                int baseTarget = wideCliffInterface
                    ? Math.Max(options.MaxEdgesPerPlatformPair, Math.Min(22, activeBucketCount))
                    : (bothLargePlatforms
                        ? Math.Max(options.MaxEdgesPerPlatformPair, Math.Min(10, activeBucketCount))
                        : Math.Max(options.MaxEdgesPerPlatformPair, activeBucketCount));
                int targetCount = hasGoalZone
                    ? Math.Max(10, baseTarget)
                    : Math.Max(0, Math.Min(maxActiveBuckets, baseTarget) - existing);
                if (targetCount <= 0)
                    return scratchArc;

                var ordered = new List<(JumpCandidate Cand, int CovSlot, int Round)>(group.Candidates.Count + 4);
                // Direct-chord priority: guarantee the global top-4 shortest crossing / straight DropOff chords
                // run FIRST in Round 0 before spatial bucket caps can evict direct diagonal crossings.
                HashSet<(int, int)>? directKeys = null;
                if (group.Candidates.Count > 0 && activeBucketCount > 0)
                {
                    var directSorted = new List<JumpCandidate>(group.Candidates);
                    directSorted.Sort((x, y) =>
                    {
                        int c = y.CanDropEst.CompareTo(x.CanDropEst);
                        if (c != 0) return c;
                        float ax = x.EffectiveAirTime > 0f ? x.EffectiveAirTime : x.FlightTime;
                        float ay = y.EffectiveAirTime > 0f ? y.EffectiveAirTime : y.FlightTime;
                        float tx = ax + 0.25f * (x.DistXZ / FfxivPhysicsConstants.JogSpeed);
                        float ty = ay + 0.25f * (y.DistXZ / FfxivPhysicsConstants.JogSpeed);
                        c = tx.CompareTo(ty);
                        return c != 0 ? c : x.DistXZ.CompareTo(y.DistXZ);
                    });
                    directKeys = new HashSet<(int, int)>();
                    int directAdded = 0;
                    int maxDirect = Math.Min(4, activeBucketCount);
                    for (int di = 0; di < directSorted.Count && directAdded < maxDirect; di++)
                    {
                        var dc = directSorted[di];
                        if (directKeys.Add((dc.FromId, dc.ToId)))
                        {
                            ordered.Add((dc, directAdded, 0));
                            directAdded++;
                        }
                    }
                }
                int maxPrimaryLen = 0;
                for (int slot = 0; slot < activeBucketCount; slot++)
                    maxPrimaryLen = Math.Max(maxPrimaryLen, buckets[bucketOrder[slot]].List.Count);
                for (int round = 0; round < maxPrimaryLen; round++)
                {
                    for (int slot = 0; slot < activeBucketCount; slot++)
                    {
                        var listRef = buckets[bucketOrder[slot]].List;
                        if (round < listRef.Count)
                        {
                            var cand = listRef[round];
                            if (directKeys == null || !directKeys.Contains((cand.FromId, cand.ToId)))
                                ordered.Add((cand, slot, round));
                        }
                    }
                }
                if (totalBuckets > activeBucketCount)
                {
                    int maxSecondaryLen = 0;
                    for (int slot = activeBucketCount; slot < totalBuckets; slot++)
                        maxSecondaryLen = Math.Max(maxSecondaryLen, buckets[bucketOrder[slot]].List.Count);
                    for (int round = 0; round < maxSecondaryLen; round++)
                    {
                        for (int slot = activeBucketCount; slot < totalBuckets; slot++)
                        {
                            var listRef = buckets[bucketOrder[slot]].List;
                            if (round < listRef.Count)
                                ordered.Add((listRef[round], slot, round));
                        }
                    }
                }

                var bestEdges = new List<(JumpEdge Edge, bool IsClean, int CovSlot)>(targetCount);
                int cleanQuotaPerBucket = Math.Max(1, (targetCount + activeBucketCount - 1) / activeBucketCount);
                var bucketCleanCount = new int[activeBucketCount];
                int maxLargeRounds = Math.Max(1, options.MaxRoundsPerLargeBucket);
                int maxPhysicsAttempts = hasGoalZone
                    ? Math.Max(64, options.MaxCrossPlatformAttemptsPerPair * 2)
                    : (wideCliffInterface
                        ? Math.Max(options.MaxCrossPlatformAttemptsPerPair, activeBucketCount * maxLargeRounds + 16)
                        : (involvesLargePlatform
                            ? Math.Min(options.MaxCrossPlatformAttemptsPerPair, activeBucketCount * maxLargeRounds + 6)
                            : Math.Min(options.MaxCrossPlatformAttemptsPerPair + 8, Math.Max(28, activeBucketCount * 3))));
                int maxZeroEdgePhysicsAttempts = hasGoalZone
                    ? 48
                    : (bothTinyPlatforms ? 44 : (involvesSmallPlatform ? 28 : (involvesLargePlatform ? 16 : 22)));
                int maxRawScanned = hasGoalZone
                    ? 256
                    : (involvesLargePlatform ? Math.Max(96, activeBucketCount * 8) : Math.Max(128, activeBucketCount * 12));
                int largeConnectedQuota = targetCount;
                int rawScanned = 0;
                int physicsAttempts = 0;
                int stoppedAtIdx = ordered.Count;

                for (int ordIdx = 0; ordIdx < ordered.Count; ordIdx++)
                {
                    var item = ordered[ordIdx];
                    bool isPrimaryBucket = item.CovSlot < activeBucketCount;
                    bool inPrimaryRound0 = item.Round == 0 && item.CovSlot < Math.Min(totalBuckets, 20);
                    if (isPrimaryBucket && item.Round > 0 && bucketCleanCount[item.CovSlot] >= cleanQuotaPerBucket)
                        continue;

                    if (involvesLargePlatform && item.Round >= maxLargeRounds && bestEdges.Count >= largeConnectedQuota)
                    {
                        stoppedAtIdx = ordIdx;
                        break;
                    }

                    if (++rawScanned > maxRawScanned && !inPrimaryRound0)
                    {
                        stoppedAtIdx = ordIdx;
                        break;
                    }

                    if (!inPrimaryRound0)
                    {
                        int cap = bestEdges.Count > 0 ? maxPhysicsAttempts : maxZeroEdgePhysicsAttempts;
                        if (physicsAttempts >= cap)
                        {
                            stoppedAtIdx = ordIdx;
                            break;
                        }

                        if (bestEdges.Count >= targetCount)
                        {
                            int cleanCount = 0;
                            for (int i = 0; i < bestEdges.Count; i++)
                            {
                                if (bestEdges[i].IsClean)
                                    cleanCount++;
                            }
                            if (cleanCount >= targetCount)
                            {
                                stoppedAtIdx = ordIdx;
                                break;
                            }
                        }
                    }

                    var cand = item.Cand;
                    var a = graph.Nodes[cand.FromId];
                    var b = graph.Nodes[cand.ToId];
                    if (!HasCandidateParabolicClearance(scene, a, b, cand.DistXZ, cand.FlightTime))
                        continue;

                    if (!b.IsGoalZone &&
                        MathF.Abs(b.Position.Y - a.Position.Y) <= 0.55f &&
                        HasContinuousFlatWalkableFloor(scene.Collision, a.Position, b.Position, cand.DistXZ))
                    {
                        continue;
                    }

                    bool needBucketSlot = isPrimaryBucket && bucketCleanCount[item.CovSlot] < cleanQuotaPerBucket;
                    float groupCutoff = float.PositiveInfinity;
                    if (!needBucketSlot && bestEdges.Count >= targetCount)
                    {
                        groupCutoff = bestEdges[^1].Edge.Cost;
                    }
                    else if (isPrimaryBucket && bucketCleanCount[item.CovSlot] == 0 && bestEdges.Count >= targetCount)
                    {
                        // If this bucket already has a dirty edge, only accept something strictly better for this bucket
                        for (int i = bestEdges.Count - 1; i >= 0; i--)
                        {
                            if (bestEdges[i].CovSlot == item.CovSlot)
                            {
                                groupCutoff = bestEdges[i].Edge.Cost;
                                break;
                            }
                        }
                    }
                    bool bucketNeedsEdge = isPrimaryBucket
                        ? bucketCleanCount[item.CovSlot] == 0
                        : bestEdges.Count == 0;
                    var edge = TryCreateBestJumpOrDropEdge(
                        scene,
                        graph,
                        a,
                        b,
                        sim,
                        options,
                        scratchArc,
                        groupCutoff,
                        allowYawSweep: hasGoalZone || (bucketNeedsEdge && item.Round <= 1 && physicsAttempts < 16));
                    physicsAttempts++;

                    if (edge != null)
                    {
                        bool waitingForDropOff = cand.CanDropEst && edge.Kind != JumpEdgeKind.DropOff && item.Round < 6;
                        float cleanMargin = involvesSmallPlatform ? 3.25f : 2.35f;
                        bool isClean = edge.Cost <= cand.FlightTime + cleanMargin && !waitingForDropOff;
                        if (isClean && isPrimaryBucket)
                            bucketCleanCount[item.CovSlot]++;
                        InsertBestEdgeWithBucketCoverage(bestEdges, edge, isClean, item.CovSlot, targetCount, activeBucketCount, cleanQuotaPerBucket);
                    }
                }

                for (int i = 0; i < bestEdges.Count; i++)
                    bag.Add(bestEdges[i].Edge);

                return scratchArc;
            },
            _ => { });

        // Phase B2: Parallel same-platform jump evaluation (diverse directions per anchor; Q2.3b Top-K cap on large slabs)
        int sameCap = Math.Max(1, options.MaxSamePlatformEdgesPerAnchor);
        int largeSameThreshold = Math.Max(56, options.LargePlatformNodeThreshold);
        Parallel.ForEach(
            allSameGroups,
            innerParOpts,
            () => new List<Vector3>(32),
            (group, _, scratchArc) =>
            {
                int samePlatNodeCount = (group.Count > 0 && graph.PlatformNodes.TryGetValue(group[0].FromPid, out var spNodes))
                    ? spNodes.Count
                    : 0;
                bool isLargeSamePlat = group.Count > 0 &&
                                       samePlatNodeCount > largeSameThreshold &&
                                       !graph.Nodes[group[0].FromId].IsNarrowBeam;
                int localSameCap = isLargeSamePlat ? Math.Min(sameCap, 2) : sameCap;
                int localMaxAttempts = isLargeSamePlat ? 5 : 8;

                var bestEdges = new List<(JumpEdge Edge, bool IsClean, Vector2 DirXZ)>(localSameCap);
                List<JumpCandidate>? deferredSameDir = null;
                int physicsAttempts = 0;

                bool TryEvalSameCandidate(JumpCandidate cand)
                {
                    if (physicsAttempts >= localMaxAttempts)
                        return false;

                    var a = graph.Nodes[cand.FromId];
                    var b = graph.Nodes[cand.ToId];
                    if (!HasCandidateParabolicClearance(scene, a, b, cand.DistXZ, cand.FlightTime))
                        return true;

                    if (!b.IsGoalZone &&
                        MathF.Abs(b.Position.Y - a.Position.Y) <= 0.55f &&
                        HasContinuousFlatWalkableFloor(scene.Collision, a.Position, b.Position, cand.DistXZ))
                    {
                        return true;
                    }

                    float cutoff = bestEdges.Count >= localSameCap ? bestEdges[^1].Edge.Cost : float.PositiveInfinity;
                    var edge = TryCreateBestJumpOrDropEdge(
                        scene,
                        graph,
                        a,
                        b,
                        sim,
                        options,
                        scratchArc,
                        cutoff,
                        allowYawSweep: false);
                    physicsAttempts++;
                    if (edge != null)
                    {
                        bool isClean = edge.Cost <= cand.FlightTime + 2.15f;
                        Vector2 dirXZ = Vector2.Normalize(new Vector2(b.Position.X - a.Position.X, b.Position.Z - a.Position.Z));
                        InsertBestSameEdge(bestEdges, edge, isClean, dirXZ, localSameCap);
                    }
                    return true;
                }

                foreach (var cand in group)
                {
                    if (physicsAttempts >= localMaxAttempts)
                        break;

                    if (bestEdges.Count >= localSameCap)
                    {
                        int cleanCount = 0;
                        for (int i = 0; i < bestEdges.Count; i++)
                        {
                            if (bestEdges[i].IsClean)
                                cleanCount++;
                        }
                        if (cleanCount >= localSameCap)
                            break;
                    }

                    if (bestEdges.Count == 1 && localSameCap >= 2)
                    {
                        var a = graph.Nodes[cand.FromId];
                        var b = graph.Nodes[cand.ToId];
                        Vector2 candDir = Vector2.Normalize(new Vector2(b.Position.X - a.Position.X, b.Position.Z - a.Position.Z));
                        if (Vector2.Dot(bestEdges[0].DirXZ, candDir) > 0.65f)
                        {
                            deferredSameDir ??= new List<JumpCandidate>(4);
                            deferredSameDir.Add(cand);
                            continue;
                        }
                    }

                    if (!TryEvalSameCandidate(cand))
                        break;
                }

                if (deferredSameDir != null && bestEdges.Count < localSameCap && physicsAttempts < localMaxAttempts)
                {
                    foreach (var cand in deferredSameDir)
                    {
                        if (bestEdges.Count >= localSameCap && bestEdges.TrueForAll(x => x.IsClean))
                            break;
                        if (!TryEvalSameCandidate(cand))
                            break;
                    }
                }

                for (int i = 0; i < bestEdges.Count; i++)
                    bag.Add(bestEdges[i].Edge);

                return scratchArc;
            },
            _ => { });

        var list = new List<JumpEdge>(bag);
        list.Sort((x, y) =>
        {
            int c = x.Cost.CompareTo(y.Cost);
            if (c != 0) return c;
            c = x.FromNodeId.CompareTo(y.FromNodeId);
            return c != 0 ? c : x.ToNodeId.CompareTo(y.ToNodeId);
        });
        return list;
    }

    private static int CompareCandidates(JumpCandidate x, JumpCandidate y)
    {
        int c = x.NeedsSprintEst.CompareTo(y.NeedsSprintEst);
        if (c != 0) return c;
        if (x.SavedWalkSec > 0f || y.SavedWalkSec > 0f)
        {
            c = y.SavedWalkSec.CompareTo(x.SavedWalkSec);
            if (c != 0) return c;
        }
        c = y.CanDropEst.CompareTo(x.CanDropEst);
        if (c != 0) return c;
        c = y.CleanLandEst.CompareTo(x.CleanLandEst);
        if (c != 0) return c;
        // Total traversal time proxy (avoids starving slightly longer diagonal shortcuts that save metres of plank walking)
        float airX = x.EffectiveAirTime > 0f ? x.EffectiveAirTime : x.FlightTime;
        float airY = y.EffectiveAirTime > 0f ? y.EffectiveAirTime : y.FlightTime;
        float scoreX = airX + 0.35f * (x.DistXZ / FfxivPhysicsConstants.JogSpeed);
        float scoreY = airY + 0.35f * (y.DistXZ / FfxivPhysicsConstants.JogSpeed);
        c = scoreX.CompareTo(scoreY);
        if (c != 0) return c;
        c = x.FromId.CompareTo(y.FromId);
        return c != 0 ? c : x.ToId.CompareTo(y.ToId);
    }

    private static void InsertBestEdgeWithBucketCoverage(
        List<(JumpEdge Edge, bool IsClean, int CovSlot)> bestEdges,
        JumpEdge edge,
        bool isClean,
        int covSlot,
        int maxCount,
        int activeBucketCount,
        int cleanQuotaPerBucket)
    {
        if (bestEdges.Count < maxCount)
        {
            int idx = 0;
            while (idx < bestEdges.Count && bestEdges[idx].Edge.Cost <= edge.Cost)
                idx++;
            bestEdges.Insert(idx, (edge, isClean, covSlot));
            return;
        }

        int slotCount = 0;
        int worstSameSlotIdx = -1;
        for (int i = 0; i < bestEdges.Count; i++)
        {
            if (bestEdges[i].CovSlot == covSlot)
            {
                slotCount++;
                worstSameSlotIdx = i;
            }
        }

        bool isSecondarySlot = covSlot >= activeBucketCount;
        int evictIdx = -1;

        if ((isSecondarySlot && slotCount >= 1) || slotCount >= cleanQuotaPerBucket)
        {
            if (worstSameSlotIdx < 0 || edge.Cost >= bestEdges[worstSameSlotIdx].Edge.Cost)
                return;
            evictIdx = worstSameSlotIdx;
        }
        else
        {
            // Bucket needs coverage: prefer evicting worst edge from a secondary slot,
            // then worst edge from any over-represented primary slot.
            for (int i = bestEdges.Count - 1; i >= 0; i--)
            {
                if (bestEdges[i].CovSlot >= activeBucketCount)
                {
                    evictIdx = i;
                    break;
                }
            }

            if (evictIdx < 0)
            {
                int redundancyThreshold = slotCount == 0 ? 2 : cleanQuotaPerBucket + 1;
                for (int i = bestEdges.Count - 1; i >= 0; i--)
                {
                    int candSlot = bestEdges[i].CovSlot;
                    if (candSlot == covSlot)
                        continue;

                    int candCount = 0;
                    for (int j = 0; j < bestEdges.Count; j++)
                    {
                        if (bestEdges[j].CovSlot == candSlot)
                            candCount++;
                    }
                    if (candCount >= redundancyThreshold)
                    {
                        evictIdx = i;
                        break;
                    }
                }
            }

            if (evictIdx < 0)
            {
                if (edge.Cost >= bestEdges[^1].Edge.Cost)
                    return;
                evictIdx = bestEdges.Count - 1;
            }
        }

        bestEdges.RemoveAt(evictIdx);
        int insIdx = 0;
        while (insIdx < bestEdges.Count && bestEdges[insIdx].Edge.Cost <= edge.Cost)
            insIdx++;
        bestEdges.Insert(insIdx, (edge, isClean, covSlot));
    }

    private static void InsertBestSameEdge(
        List<(JumpEdge Edge, bool IsClean, Vector2 DirXZ)> bestEdges,
        JumpEdge edge,
        bool isClean,
        Vector2 dirXZ,
        int maxCount)
    {
        int idx = 0;
        while (idx < bestEdges.Count && bestEdges[idx].Edge.Cost <= edge.Cost)
            idx++;

        if (idx >= maxCount)
            return;

        bestEdges.Insert(idx, (edge, isClean, dirXZ));
        if (bestEdges.Count > maxCount)
            bestEdges.RemoveAt(bestEdges.Count - 1);
    }

    private static void MergeEdges(
        SurfaceGraph graph,
        List<JumpEdge> batchEdges,
        List<List<JumpEdge>> adj,
        Dictionary<(int pFrom, int pTo), int> pairCounts,
        Dictionary<int, int> samePlatAnchorCounts,
        JumpPlannerOptions options,
        out List<int> newlyReachedPlatforms)
    {
        newlyReachedPlatforms = [];
        var addedPlatforms = new HashSet<int>();

        foreach (var edge in batchEdges)
        {
            var a = graph.Nodes[edge.FromNodeId];
            var b = graph.Nodes[edge.ToNodeId];
            bool samePlatform = a.PlatformId == b.PlatformId;

            if (samePlatform)
            {
                samePlatAnchorCounts.TryGetValue(a.Id, out int curSame);
                if (curSame >= 5)
                    continue;
                samePlatAnchorCounts[a.Id] = curSame + 1;
            }
            else
            {
                var pairKey = (a.PlatformId, b.PlatformId);
                pairCounts.TryGetValue(pairKey, out int existingPairCount);
                int pairLimit = b.IsGoalZone ? int.MaxValue : Math.Max(options.MaxEdgesPerPlatformPair, 36);
                if (existingPairCount >= pairLimit)
                    continue;
                pairCounts[pairKey] = existingPairCount + 1;
                if (b.PlatformId >= 0 && addedPlatforms.Add(b.PlatformId))
                    newlyReachedPlatforms.Add(b.PlatformId);
            }

            adj[edge.FromNodeId].Add(edge);
        }
    }

    internal static bool HasFastParabolicClearance(CollisionMesh mesh, Vector3 a, Vector3 b, float flightTime, bool isDropOff) =>
        HasParabolicRayClearance(mesh, a, b, flightTime, isDropOff);
}
