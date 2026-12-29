using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.V3;

public enum ZeroBakePortalKind : byte
{
    Jump = 0,
    DropOff = 1,
    Updraft = 2,
    SpeedBoost = 3
}

public enum PortalSpeedTier : byte
{
    Run = 0,      // <= 6.0 y/s
    Jog = 1,      // <= 7.2 y/s
    Sprint = 2,   // <= 7.8 y/s
    Moonspore = 3 // <= 11.9 y/s
}

public sealed record ZeroBakePortal(
    int Id,
    int FromPlatformId,
    int ToPlatformId,
    int FromNodeId,
    int ToNodeId,
    ZeroBakePortalKind Kind,
    PortalSpeedTier SpeedTier,
    Vector3 FromPos,
    Vector3 ToPos,
    float RequiredGroundSpeed,
    float EstimatedFlightSeconds,
    bool PassesNearGoal,
    int UpdraftIndex = -1,
    float CyclePeriodSeconds = 0f,
    float BoostDurationSeconds = 0f,
    bool TouchesUpdraft = false);

/// <summary>
/// Tier-1 Zero-Bake course representation built on-demand from CourseScene in ~100-400ms.
/// Uses proven SurfaceGraph (preserving narrow beams, sloped ramps, and marker footprints)
/// paired with fast multi-regime analytical portals calibrated for 0.75x walk-off DropOff.
/// </summary>
public sealed class ZeroBakeCourseContext
{
    public required CourseScene Scene { get; init; }
    public required SurfaceGraph Surface { get; init; }
    public required int StartNodeId { get; init; }
    public required int StartPlatformId { get; init; }
    public required int GoalNodeId { get; init; }
    public required int GoalPlatformId { get; init; }
    public required int[] TrophyNodeIds { get; init; }
    public required int[] TrophyPlatformIds { get; init; }
    public required List<ZeroBakePortal> Portals { get; init; }
    public required Dictionary<int, List<ZeroBakePortal>> OutgoingByPlatform { get; init; }
    public required HashSet<int> GoalOverlapPlatforms { get; init; }
    public required Dictionary<int, (Vector3 Min, Vector3 Max)> PlatformBounds { get; init; }
    public required HashSet<int> LargePlatforms { get; init; }
    public required HashSet<int> ZonedPlatforms { get; init; }
    public required HashSet<int> WalkDistPlatforms { get; init; }
    public required HashSet<int> TallPlatforms { get; init; }

    public ConcurrentDictionary<(int PortalId, int SpeedBucket, bool AvoidGoal), JumpEdge?> VerifiedJumpCache { get; } = new();
    public ConcurrentDictionary<(int PortalId, int SpeedBucket, bool AvoidGoal), bool> EdgeEnsembleCache { get; } = new();
    public ConcurrentDictionary<(int FromNodeId, int ToNodeId, MovementProfile Profile, bool AllowSprint), JumpEdge?> VerifiedNodePairCache { get; } = new();
    private readonly ConcurrentDictionary<int, Dictionary<int, float>> _intraPlatDistCache = new();
    public DtScenarioProfile ActiveDtProfile { get; private set; } = DtScenarioProfile.Standard;

    public void EnsureDtProfile(DtScenarioProfile profile)
    {
        if (ActiveDtProfile != profile)
        {
            ActiveDtProfile = profile;
            VerifiedJumpCache.Clear();
            EdgeEnsembleCache.Clear();
        }
    }

    public bool IsLargePlatform(int platformId) => LargePlatforms.Contains(platformId);

    /// <summary>
    /// Landing nodes with a walkable rim 0.65..1.35y above and within 0.65y. The live body is held up by ledges up to
    /// ~0.49y from its centre, so a small takeoff error lands it on that rim instead of on this node.
    /// </summary>
    public required bool[] BesideHigherRim { get; init; }

    private static bool HasHigherRimBeside(CollisionMesh mesh, Vector3 pos)
    {
        for (int i = 0; i <= 10; i++)
        {
            float y = pos.Y + 0.65f + i * 0.07f;
            if (mesh.CheckSphereOverlap(new Vector3(pos.X, y, pos.Z), 0.65f, out SphereHit hit, walkableOnly: true) &&
                MathF.Abs(hit.ContactPoint.Y - y) <= 0.08f)
            {
                return true;
            }
        }
        return false;
    }

    public float GetIntraPlatformWalkDist(int fromNodeId, int toNodeId, Vector3 fromPos, Vector3 toPos)
    {
        if (fromNodeId == toNodeId)
            return 0f;
        float euclid = MathF.Sqrt((fromPos.X - toPos.X) * (fromPos.X - toPos.X) + (fromPos.Z - toPos.Z) * (fromPos.Z - toPos.Z));
        if (fromNodeId < 0 || toNodeId < 0)
            return euclid;

        int pid = Surface.Nodes[fromNodeId].PlatformId;
        if (pid < 0 || pid != Surface.Nodes[toNodeId].PlatformId || !WalkDistPlatforms.Contains(pid))
            return euclid;

        if (_intraPlatDistCache.TryGetValue(fromNodeId, out var fromMap))
            return fromMap.TryGetValue(toNodeId, out float d1) ? d1 : euclid * 3.5f;
        if (_intraPlatDistCache.TryGetValue(toNodeId, out var toMap))
            return toMap.TryGetValue(fromNodeId, out float d2) ? d2 : euclid * 3.5f;

        var distMap = _intraPlatDistCache.GetOrAdd(fromNodeId, src => ComputePlatformNodeDistances(pid, src));
        return distMap.TryGetValue(toNodeId, out float d) ? d : euclid * 3.5f;
    }

    private Dictionary<int, float> ComputePlatformNodeDistances(int platformId, int srcNodeId)
    {
        var dist = new Dictionary<int, float>(256) { [srcNodeId] = 0f };
        var pq = new PriorityQueue<int, float>();
        pq.Enqueue(srcNodeId, 0f);
        int expansions = 0;
        const int maxExpansions = 45000;

        while (pq.TryDequeue(out int u, out float du) && expansions++ < maxExpansions)
        {
            if (dist.TryGetValue(u, out float recorded) && du > recorded)
                continue;

            var posU = Surface.Nodes[u].Position;
            var edges = Surface.WalkAdjacency[u];
            for (int i = 0; i < edges.Count; i++)
            {
                int v = edges[i].ToNodeId;
                var nodeV = Surface.Nodes[v];
                if (nodeV.PlatformId != platformId)
                    continue;
                float gdx = posU.X - nodeV.Position.X;
                float gdz = posU.Z - nodeV.Position.Z;
                float geomXZ = MathF.Sqrt(gdx * gdx + gdz * gdz);
                float costYards = MathF.Min(geomXZ * 1.25f, MathF.Max(geomXZ, edges[i].Cost * FfxivPhysicsConstants.JogSpeed));
                float nd = du + costYards;
                if (!dist.TryGetValue(v, out float old) || nd < old)
                {
                    dist[v] = nd;
                    pq.Enqueue(v, nd);
                }
            }
        }
        return dist;
    }

    public IReadOnlyList<ZeroBakePortal> GetOutgoing(int platformId) =>
        OutgoingByPlatform.TryGetValue(platformId, out var list) ? list : Array.Empty<ZeroBakePortal>();

    public static ZeroBakeCourseContext Build(CourseScene scene, SurfaceBuildOptions? surfaceOptions = null)
    {
        ArgumentNullException.ThrowIfNull(scene);

        surfaceOptions ??= new SurfaceBuildOptions(
            GridStep: 0.30f,
            AnchorMinSpacing: 0.72f,
            HeadroomHeight: 1.55f,
            VerticalMergeThreshold: 0.25f,
            Profile: MovementProfile.Jog,
            UseRealistic758Clearance: true);

        var surface = SurfaceGraphBuilder.Build(scene, surfaceOptions);
        var mesh = scene.Collision;

        int startNode = surface.FindNearestNode(scene.StartPosition, maxRadiusXZ: 3.5f, maxDeltaY: 3.5f);
        int goalNode = surface.FindNearestNode(scene.Goal.Position, maxRadiusXZ: 3.5f, maxDeltaY: 4.5f);
        int startPlat = startNode >= 0 ? surface.Nodes[startNode].PlatformId : -1;
        int goalPlat = goalNode >= 0 ? surface.Nodes[goalNode].PlatformId : -1;

        var goalOverlap = new HashSet<int>();
        if (goalPlat >= 0)
            goalOverlap.Add(goalPlat);

        var platformBounds = new Dictionary<int, (Vector3 Min, Vector3 Max)>(surface.PlatformNodes.Count);
        var largePlatforms = new HashSet<int>();
        var zonedPlatforms = new HashSet<int>();
        var walkDistPlatforms = new HashSet<int>();
        var tallPlatforms = new HashSet<int>();
        foreach (var (pid, nodeIds) in surface.PlatformNodes)
        {
            Vector3 bMin = new(float.MaxValue);
            Vector3 bMax = new(float.MinValue);
            for (int i = 0; i < nodeIds.Count; i++)
            {
                var n = surface.Nodes[nodeIds[i]];
                bMin = Vector3.Min(bMin, n.Position);
                bMax = Vector3.Max(bMax, n.Position);
                if (n.IsGoalZone || scene.Goal.ContainsPoint(n.Position, extraRadius: 0.35f))
                    goalOverlap.Add(pid);
            }
            platformBounds[pid] = (bMin, bMax);
            float dxB = bMax.X - bMin.X;
            float dzB = bMax.Z - bMin.Z;
            float spanSq = dxB * dxB + dzB * dzB;
            if (nodeIds.Count >= 24 || spanSq >= 4.5f * 4.5f)
                walkDistPlatforms.Add(pid);
            if (nodeIds.Count >= 32 || spanSq >= 4.5f * 4.5f)
                zonedPlatforms.Add(pid);
            if (bMax.Y - bMin.Y >= 2.5f)
                tallPlatforms.Add(pid);
            if (nodeIds.Count >= 180 && spanSq >= 10.0f * 10.0f)
                largePlatforms.Add(pid);
        }

        // Collect all POI positions (Start, Goal, Trophies) and precompute anchor proximity once
        var poiPositions = new Vector3[scene.Trophies.Count + 2];
        poiPositions[0] = scene.StartPosition;
        poiPositions[1] = scene.Goal.Position;
        for (int ti = 0; ti < scene.Trophies.Count; ti++)
            poiPositions[ti + 2] = scene.Trophies[ti].Position;

        var anchorNearPoi = new bool[surface.Nodes.Count];
        var anchorCanLaunchLong = new bool[surface.Nodes.Count];
        for (int ai = 0; ai < surface.AnchorNodeIds.Count; ai++)
        {
            int nid = surface.AnchorNodeIds[ai];
            var node = surface.Nodes[nid];
            if (IsNearAnyPoi(node.Position, poiPositions, 3.5f))
                anchorNearPoi[nid] = true;

            if (node.IsBoundary || node.IsNarrowBeam)
            {
                anchorCanLaunchLong[nid] = true;
            }
            else
            {
                var adj = surface.WalkAdjacency[nid];
                for (int ei = 0; ei < adj.Count; ei++)
                {
                    if (surface.Nodes[adj[ei].ToNodeId].IsBoundary)
                    {
                        anchorCanLaunchLong[nid] = true;
                        break;
                    }
                }
            }
        }

        int[] trophyNodes = new int[scene.Trophies.Count];
        int[] trophyPlats = new int[scene.Trophies.Count];
        for (int ti = 0; ti < scene.Trophies.Count; ti++)
        {
            Vector3 tp = scene.Trophies[ti].Position;
            int nid = surface.FindNearestNode(tp, maxRadiusXZ: 2.5f, maxDeltaY: 3.5f, excludeGoal: true);
            if (nid < 0)
                nid = surface.FindNearestNode(tp, maxRadiusXZ: 3.5f, maxDeltaY: 4.0f, excludeGoal: false);
            trophyNodes[ti] = nid;
            trophyPlats[ti] = nid >= 0 ? surface.Nodes[nid].PlatformId : -1;
        }

        // Parallel analytical portal discovery across all platforms
        bool hasMoonspore = scene.SpeedBoosts.Count > 0;
        float maxCourseSpeed = hasMoonspore ? FfxivPhysicsConstants.MoonsporeSpeed : FfxivPhysicsConstants.SprintSpeed;
        float queryRadius = hasMoonspore ? 20.5f : 18.5f;
        float maxJumpHorizCap = hasMoonspore ? 14.5f : 13.0f;
        float deepDropHorizCap = hasMoonspore ? 20.0f : 18.0f;

        var platformList = surface.PlatformNodes.Keys.ToList();
        var perPlatformPortals = new List<ZeroBakePortal>[platformList.Count];

        Parallel.For(0, platformList.Count, ZeroBakeTourSolver.GetSolverParallelOptions(double.PositiveInfinity), pi =>
        {
            using var _prio = ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground();
            int fromPid = platformList[pi];
            if (!surface.PlatformAnchors.TryGetValue(fromPid, out var fromAnchors) || fromAnchors.Count == 0)
                return;

            var nearby = new List<int>(96);
            var pairBuckets = new Dictionary<(int ToPid, int FromZone, int DirSector), PairPortalAccumulator>(32);
            bool isZonedFrom = zonedPlatforms.Contains(fromPid);

            for (int ai = 0; ai < fromAnchors.Count; ai++)
            {
                int aId = fromAnchors[ai];
                var a = surface.Nodes[aId];
                if (a.IsGoalZone)
                    continue;

                bool aIsEdgeOrNarrow = a.IsBoundary || a.IsNarrowBeam;
                bool canLaunchLong = anchorCanLaunchLong[aId];
                float localQueryRadius = (aIsEdgeOrNarrow || canLaunchLong) ? queryRadius : 5.0f;

                surface.QueryNearbyAnchors(a.Position, localQueryRadius, nearby);
                for (int ni = 0; ni < nearby.Count; ni++)
                {
                    int bId = nearby[ni];
                    if (bId == aId)
                        continue;

                    var b = surface.Nodes[bId];
                    int toPid = b.PlatformId;
                    if (toPid < 0)
                        continue;

                    float dx = b.Position.X - a.Position.X;
                    float dz = b.Position.Z - a.Position.Z;
                    float dXZ = MathF.Sqrt(dx * dx + dz * dz);
                    float dy = b.Position.Y - a.Position.Y;

                    if (dXZ < 0.45f)
                        continue;
                    if (dy > FfxivPhysicsConstants.JumpMaxHeight + 0.12f || dy < -42.0f)
                        continue;

                    // Allow non-boundary rim-adjacent anchors strictly for deep drops (dy < -3.0f)
                    bool allowTakeoffForPair = aIsEdgeOrNarrow || (canLaunchLong && dy < -3.0f);
                    if (!allowTakeoffForPair && dy < 0.45f && dXZ > 4.5f)
                        continue;

                    // Same-platform shortcuts only when meaningful vertical step or long gap
                    bool isSamePlatform = toPid == fromPid;
                    bool isCreviceFork = false;
                    if (isSamePlatform &&
                        dy > -2.5f && dy < 0.85f && dXZ < 7.0f)
                    {
                        isCreviceFork =
                            dXZ >= 0.85f &&
                            aIsEdgeOrNarrow &&
                            (b.IsBoundary || b.IsNarrowBeam) &&
                            walkDistPlatforms.Contains(fromPid) &&
                            !IsWithinSamePlatformWalkBudget(surface, aId, bId, MathF.Max(dXZ + 9.0f, dXZ * 2.60f));
                        if (!isCreviceFork)
                            continue;
                    }

                    bool isNearPoi = anchorNearPoi[aId] || anchorNearPoi[bId];
                    int fromZone;
                    int dirSector;
                    if (isSamePlatform)
                    {
                        bool isUpTerrace = dy >= 0.85f;
                        bool isDownDrop = dy <= -2.5f;
                        fromZone = isZonedFrom
                            ? ((isUpTerrace || isDownDrop || isCreviceFork) ? PackSpatialBucket5m(a.Position) : PackSpatialBucket12m(a.Position))
                            : 0;
                        dirSector = isCreviceFork
                            // Keep one portal per landing zone: forks from one takeoff zone lead to different branches
                            ? 32 + QuantizeSector8(dx, dz) + 8 * (PackSpatialBucket5m(b.Position) & 0x03FFFFFF)
                            : (isUpTerrace
                                ? QuantizeSector8(dx, dz)
                                : (isDownDrop ? 8 + QuantizeSector8(dx, dz) : 16 + QuantizeSector4(dx, dz)));
                    }
                    else if (dy < -3.0f)
                    {
                        fromZone = isZonedFrom ? PackSpatialBucket5m(a.Position) : 0;
                        dirSector = 8 + QuantizeSector4(dx, dz);
                    }
                    else if (dXZ > 9.0f)
                    {
                        fromZone = isZonedFrom ? PackSpatialBucket5m(a.Position) : 0;
                        dirSector = 12 + QuantizeSector8(dx, dz);
                    }
                    else
                    {
                        fromZone = isZonedFrom ? PackSpatialBucket5m(a.Position) : 0;
                        dirSector = QuantizeSector8(dx, dz);
                    }
                    var bucketKey = (toPid, fromZone, dirSector);
                    bool allowLongSkip = dy <= -5.0f && dXZ >= 7.0f;
                    bool mayTouchGoal = !isSamePlatform && toPid == goalPlat;

                    // 1. Calibrated 0.75x DropOff check (boundary cliffs, plus rim-adjacent anchors for deep drops)
                    if ((a.IsBoundary || (canLaunchLong && dy < -3.0f)) && dy <= -0.65f)
                    {
                        float? dropTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy, initialVy: 0f);
                        if (dropTime.HasValue && dropTime.Value > 0.08f)
                        {
                            float tDrop = dropTime.Value;
                            float effDropXZ = MathF.Max(0.15f, dXZ - 0.20f);
                            float reqGroundV = effDropXZ / (tDrop * FfxivPhysicsConstants.WalkOffHorizontalSpeedRatio);
                            if (reqGroundV <= maxCourseSpeed + 0.10f)
                            {
                                float optDropScore = tDrop + reqGroundV * 0.04f - (isNearPoi ? 0.15f : 0f);
                                float optDropSkip = tDrop - dXZ * 0.11f;
                                if (!pairBuckets.TryGetValue(bucketKey, out var preDropAcc) ||
                                    preDropAcc.CouldAcceptDropOff(optDropScore, optDropSkip, allowLongSkip, isNearPoi, mayTouchGoal))
                                {
                                    if (BallisticJumpPlanner.HasFastParabolicClearance(mesh, a.Position, b.Position, tDrop, isDropOff: true))
                                    {
                                        bool nearGoal = DoesArcTouchGoal(scene.Goal, a.Position, b.Position, 0f, tDrop, b.IsGoalZone);
                                        bool touchesUpdraft = DoesLandingTouchUnintendedUpdraft(scene, a.Position, b.Position);
                                        var tier = ClassifyTier(reqGroundV);
                                        if (preDropAcc == null)
                                        {
                                            bool allowBackup = (!largePlatforms.Contains(fromPid) && !isSamePlatform) || isCreviceFork;
                                            preDropAcc = new PairPortalAccumulator(toPid == goalPlat, isSamePlatform, allowBackup);
                                            pairBuckets[bucketKey] = preDropAcc;
                                        }
                                        preDropAcc.ConsiderDropOff(new RawPortalCandidate(
                                            fromPid, toPid, aId, bId, ZeroBakePortalKind.DropOff, tier,
                                            a.Position, b.Position, reqGroundV, tDrop, nearGoal,
                                            Score: optDropScore + (nearGoal ? 50f : 0f) + (touchesUpdraft ? 12f : 0f),
                                            NearPoi: isNearPoi,
                                            TouchesUpdraft: touchesUpdraft), dXZ, dy);
                                    }
                                }
                            }
                        }
                    }

                    // 2. Normal Jump check (expanded horizontal reach for deep drops)
                    float effHorizCap = dy < -3.0f ? deepDropHorizCap : maxJumpHorizCap;
                    if (dXZ <= effHorizCap && dy >= -36.0f)
                    {
                        float effDy = dy > 0f ? MathF.Max(0f, dy - 0.24f) : dy;
                        float? jumpTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy, FfxivPhysicsConstants.JumpInitialVelocity);
                        if (jumpTime.HasValue && jumpTime.Value > 0.08f)
                        {
                            float tJump = jumpTime.Value;
                            float effJumpXZ = MathF.Max(0.15f, dXZ - (dy < -3.0f ? 1.15f : 0.25f));
                            float reqV = effJumpXZ / (tJump + FfxivPhysicsConstants.JumpStartupDelay);
                            if (reqV <= maxCourseSpeed + 0.10f)
                            {
                                var tier = ClassifyTier(reqV);
                                float optJumpScore = tJump + reqV * 0.03f - (isNearPoi ? 0.15f : 0f);
                                float optJumpSkip = (tJump + FfxivPhysicsConstants.JumpStartupDelay) - dXZ * 0.11f;
                                if (!pairBuckets.TryGetValue(bucketKey, out var preJumpAcc) ||
                                    preJumpAcc.CouldAcceptJump(optJumpScore, tier, optJumpSkip, allowLongSkip, isNearPoi, mayTouchGoal))
                                {
                                    if (BallisticJumpPlanner.HasFastParabolicClearance(mesh, a.Position, b.Position, tJump, isDropOff: false))
                                    {
                                        bool nearGoal = DoesArcTouchGoal(scene.Goal, a.Position, b.Position, FfxivPhysicsConstants.JumpInitialVelocity, tJump, b.IsGoalZone);
                                        bool touchesUpdraft = DoesLandingTouchUnintendedUpdraft(scene, a.Position, b.Position);
                                        if (preJumpAcc == null)
                                        {
                                            bool allowBackup = (!largePlatforms.Contains(fromPid) && !isSamePlatform) || isCreviceFork;
                                            preJumpAcc = new PairPortalAccumulator(toPid == goalPlat, isSamePlatform, allowBackup);
                                            pairBuckets[bucketKey] = preJumpAcc;
                                        }
                                        preJumpAcc.ConsiderJump(new RawPortalCandidate(
                                            fromPid, toPid, aId, bId, ZeroBakePortalKind.Jump, tier,
                                            a.Position, b.Position, reqV, tJump + FfxivPhysicsConstants.JumpStartupDelay, nearGoal,
                                            Score: optJumpScore + (nearGoal ? 50f : 0f) + (touchesUpdraft ? 12f : 0f),
                                            NearPoi: isNearPoi,
                                            TouchesUpdraft: touchesUpdraft), dXZ, dy);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            var outList = new List<ZeroBakePortal>(pairBuckets.Count * 4);
            foreach (var acc in pairBuckets.Values)
            {
                acc.EmitAll(outList);
            }
            if (outList.Count > 0)
                perPlatformPortals[pi] = outList;
        });

        var portals = new List<ZeroBakePortal>(2048);
        int nextId = 0;
        for (int pi = 0; pi < perPlatformPortals.Length; pi++)
        {
            var list = perPlatformPortals[pi];
            if (list == null)
                continue;
            for (int i = 0; i < list.Count; i++)
                portals.Add(list[i] with { Id = nextId++ });
        }

        AddHighStepSamples(surface, portals, ref nextId);

        // 3. Updraft portals (Belahdia/Nym launch pads & Sylphstep 10.07s red mushrooms)
        for (int ui = 0; ui < scene.Updrafts.Count; ui++)
        {
            var u = scene.Updrafts[ui];
            int fNode = surface.FindNearestNode(u.TriggerPosition, maxRadiusXZ: 4.0f, maxDeltaY: 4.5f);
            if (fNode < 0)
                fNode = surface.FindNearestNode(u.TriggerPosition, maxRadiusXZ: 6.0f, maxDeltaY: 6.0f);
            int tNode = surface.FindNearestNode(u.DestinationPosition, maxRadiusXZ: 4.0f, maxDeltaY: 4.5f);
            if (tNode < 0)
                tNode = surface.FindNearestNode(u.DestinationPosition, maxRadiusXZ: 6.0f, maxDeltaY: 6.0f);
            if (fNode < 0 || tNode < 0)
                continue;
            int fPid = surface.Nodes[fNode].PlatformId;
            int tPid = surface.Nodes[tNode].PlatformId;
            if (fPid < 0 || tPid < 0)
                continue;

            float flightSec = u.FlightSeconds > 0.2f
                ? u.FlightSeconds
                : FfxivPhysicsConstants.EstimateRedMushroomFlightSeconds(u.TriggerPosition, u.DestinationPosition);

            portals.Add(new ZeroBakePortal(
                Id: nextId++,
                FromPlatformId: fPid,
                ToPlatformId: tPid,
                FromNodeId: fNode,
                ToNodeId: tNode,
                Kind: ZeroBakePortalKind.Updraft,
                SpeedTier: PortalSpeedTier.Run,
                FromPos: u.TriggerPosition,
                ToPos: u.DestinationPosition,
                RequiredGroundSpeed: 0f,
                EstimatedFlightSeconds: flightSec,
                PassesNearGoal: false,
                UpdraftIndex: ui,
                CyclePeriodSeconds: u.CyclePeriodSeconds));
        }

        // 4. SpeedBoost portals (Sylphstep Moonspore pads)
        for (int si = 0; si < scene.SpeedBoosts.Count; si++)
        {
            var sb = scene.SpeedBoosts[si];
            int fNode = surface.FindNearestNode(sb.TriggerPosition, maxRadiusXZ: 2.5f, maxDeltaY: 3.0f);
            if (fNode < 0)
                continue;
            int fPid = surface.Nodes[fNode].PlatformId;
            if (fPid < 0)
                continue;

            portals.Add(new ZeroBakePortal(
                Id: nextId++,
                FromPlatformId: fPid,
                ToPlatformId: fPid,
                FromNodeId: fNode,
                ToNodeId: fNode,
                Kind: ZeroBakePortalKind.SpeedBoost,
                SpeedTier: PortalSpeedTier.Run,
                FromPos: sb.TriggerPosition,
                ToPos: sb.TriggerPosition,
                RequiredGroundSpeed: 0f,
                EstimatedFlightSeconds: 0.1f,
                PassesNearGoal: false,
                UpdraftIndex: si,
                CyclePeriodSeconds: sb.CyclePeriodSeconds,
                BoostDurationSeconds: sb.DurationSeconds));
        }

        var outgoing = new Dictionary<int, List<ZeroBakePortal>>(surface.PlatformNodes.Count);
        for (int i = 0; i < portals.Count; i++)
        {
            var p = portals[i];
            if (!outgoing.TryGetValue(p.FromPlatformId, out var list))
            {
                list = [];
                outgoing[p.FromPlatformId] = list;
            }
            list.Add(p);
        }

        // Computed here rather than on demand so it does not eat into the solve budget
        var besideHigherRim = new bool[surface.Nodes.Count];
        var landingNodes = portals
            .Where(p => p.Kind is ZeroBakePortalKind.Jump or ZeroBakePortalKind.DropOff && p.ToNodeId >= 0)
            .Select(p => p.ToNodeId)
            .Distinct()
            .ToArray();
        Parallel.ForEach(landingNodes, ZeroBakeTourSolver.GetSolverParallelOptions(double.PositiveInfinity), id =>
            besideHigherRim[id] = HasHigherRimBeside(mesh, surface.Nodes[id].Position));

        return new ZeroBakeCourseContext
        {
            BesideHigherRim = besideHigherRim,
            Scene = scene,
            Surface = surface,
            StartNodeId = startNode,
            StartPlatformId = startPlat,
            GoalNodeId = goalNode,
            GoalPlatformId = goalPlat,
            TrophyNodeIds = trophyNodes,
            TrophyPlatformIds = trophyPlats,
            Portals = portals,
            OutgoingByPlatform = outgoing,
            GoalOverlapPlatforms = goalOverlap,
            PlatformBounds = platformBounds,
            LargePlatforms = largePlatforms,
            ZonedPlatforms = zonedPlatforms,
            WalkDistPlatforms = walkDistPlatforms,
            TallPlatforms = tallPlatforms
        };
    }

    /// <summary>
    /// The pair accumulator keeps the shortest corridor, which on near-apex ledges (dy close to JumpMaxHeight)
    /// is exactly the one that hits the riser. Add a few longer run-ups for those platform pairs only.
    /// </summary>
    private static void AddHighStepSamples(SurfaceGraph surface, List<ZeroBakePortal> portals, ref int nextId)
    {
        const float MinRise = 1.55f;
        const int MaxPerPair = 40;
        int before = portals.Count;
        var groups = new Dictionary<(int, int), List<ZeroBakePortal>>();
        var seen = new HashSet<(int, int)>();
        for (int i = 0; i < before; i++)
        {
            var p = portals[i];
            if (p.Kind != ZeroBakePortalKind.Jump || p.FromPlatformId == p.ToPlatformId || p.ToPos.Y - p.FromPos.Y < MinRise)
                continue;
            seen.Add((p.FromNodeId, p.ToNodeId));
            var key = (p.FromPlatformId, p.ToPlatformId);
            if (!groups.TryGetValue(key, out var list))
                groups[key] = list = [];
            list.Add(p);
        }

        foreach (var kv in groups)
        {
            // Only pairs whose kept corridors are all short; longer ones already have a run-up.
            if (kv.Value.Exists(p => Dxz(p.FromPos, p.ToPos) >= 1.20f))
                continue;
            var cands = new List<(float Score, int From, int To)>();
            foreach (int f in surface.PlatformNodes[kv.Key.Item1])
            {
                Vector3 fp = surface.Nodes[f].Position;
                if (!kv.Value.Exists(p => Dxz(p.FromPos, fp) <= 2.2f))
                    continue;
                foreach (int t in surface.PlatformNodes[kv.Key.Item2])
                {
                    Vector3 tp = surface.Nodes[t].Position;
                    float d = Dxz(fp, tp), dy = tp.Y - fp.Y;
                    if (d < 0.90f || d > 2.60f || dy < MinRise || dy > FfxivPhysicsConstants.JumpMaxHeight + 0.12f)
                        continue;
                    if (!kv.Value.Exists(p => Dxz(p.ToPos, tp) <= 1.6f))
                        continue;
                    cands.Add((MathF.Abs(d - 1.35f), f, t));
                }
            }
            cands.Sort();
            var usedFrom = new Dictionary<int, int>();
            int added = 0;
            foreach (var c in cands)
            {
                if (added >= MaxPerPair)
                    break;
                usedFrom.TryGetValue(c.From, out int u);
                if (u >= 8 || !seen.Add((c.From, c.To)))
                    continue;
                usedFrom[c.From] = u + 1;
                Vector3 fp = surface.Nodes[c.From].Position, tp = surface.Nodes[c.To].Position;
                portals.Add(kv.Value[0] with { Id = nextId++, FromNodeId = c.From, ToNodeId = c.To, FromPos = fp, ToPos = tp, SpeedTier = PortalSpeedTier.Run });
                added++;
            }
        }
    }

    private static float Dxz(Vector3 a, Vector3 b) => MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));

    private static int PackSpatialBucket5m(Vector3 p)
    {
        int bx = (int)MathF.Floor(p.X / 5.0f);
        int by = (int)MathF.Floor(p.Y / 3.5f);
        int bz = (int)MathF.Floor(p.Z / 5.0f);
        return ((bx & 0x3FF) << 20) | ((by & 0x3FF) << 10) | (bz & 0x3FF);
    }

    private static int PackSpatialBucket12m(Vector3 p)
    {
        int bx = (int)MathF.Floor(p.X / 12.0f);
        int by = (int)MathF.Floor(p.Y / 5.0f);
        int bz = (int)MathF.Floor(p.Z / 12.0f);
        return ((bx & 0x3FF) << 20) | ((by & 0x3FF) << 10) | (bz & 0x3FF);
    }

    private static int QuantizeSector4(float dx, float dz)
    {
        float ang = MathF.Atan2(dz, dx);
        int sec = (int)MathF.Floor((ang + MathF.PI + MathF.PI * 0.25f) / (MathF.PI * 0.5f));
        return sec & 3;
    }

    private static int QuantizeSector8(float dx, float dz)
    {
        float ang = MathF.Atan2(dz, dx);
        int sec = (int)MathF.Floor((ang + MathF.PI + MathF.PI * 0.125f) / (MathF.PI * 0.25f));
        return sec & 7;
    }

    internal static bool DoesPointTouchUpdraft(
        CourseScene scene,
        Vector3 pt,
        float extraRadius = 0.20f,
        float maxDy = 1.45f,
        Vector3? exemptOrigin = null)
    {
        for (int i = 0; i < scene.Updrafts.Count; i++)
        {
            var pad = scene.Updrafts[i];
            if (pad.TriggerRadius <= 0.1f)
                continue;
            float r = MathF.Max(0.50f, pad.TriggerRadius) + extraRadius;
            float rSq = r * r;

            if (exemptOrigin.HasValue)
            {
                float ox = exemptOrigin.Value.X - pad.TriggerPosition.X;
                float oz = exemptOrigin.Value.Z - pad.TriggerPosition.Z;
                if (ox * ox + oz * oz <= rSq && MathF.Abs(exemptOrigin.Value.Y - pad.TriggerPosition.Y) <= maxDy)
                    continue;
            }

            float dx = pt.X - pad.TriggerPosition.X;
            float dz = pt.Z - pad.TriggerPosition.Z;
            if (dx * dx + dz * dz <= rSq && MathF.Abs(pt.Y - pad.TriggerPosition.Y) <= maxDy)
                return true;
        }
        return false;
    }

    internal static bool IsNearGoalOrTrophyXZ(CourseScene scene, Vector3 pt, float radiusXZ = 1.25f)
    {
        float rSq = radiusXZ * radiusXZ;
        float gdx = pt.X - scene.Goal.Position.X;
        float gdz = pt.Z - scene.Goal.Position.Z;
        if (gdx * gdx + gdz * gdz <= rSq && MathF.Abs(pt.Y - scene.Goal.Position.Y) <= 2.5f)
            return true;
        for (int i = 0; i < scene.Trophies.Count; i++)
        {
            var tp = scene.Trophies[i].Position;
            float dx = pt.X - tp.X;
            float dz = pt.Z - tp.Z;
            if (dx * dx + dz * dz <= rSq && MathF.Abs(pt.Y - tp.Y) <= 2.5f)
                return true;
        }
        return false;
    }

    private static bool DoesLandingTouchUnintendedUpdraft(
        CourseScene scene,
        Vector3 start,
        Vector3 end)
    {
        if (scene.Updrafts.Count == 0 || IsNearGoalOrTrophyXZ(scene, end, 1.25f))
            return false;

        return DoesPointTouchUpdraft(scene, end, extraRadius: 0.25f, maxDy: 1.50f, exemptOrigin: start);
    }

    private static bool IsWithinSamePlatformWalkBudget(
        SurfaceGraph surface,
        int startNodeId,
        int goalNodeId,
        float maxWalkYards)
    {
        if (startNodeId == goalNodeId)
            return true;
        int pid = surface.Nodes[startNodeId].PlatformId;
        if (pid < 0 || pid != surface.Nodes[goalNodeId].PlatformId)
            return false;

        Vector3 goalPos = surface.Nodes[goalNodeId].Position;
        var gScore = new Dictionary<int, float>(64) { [startNodeId] = 0f };
        var pq = new PriorityQueue<int, float>();
        pq.Enqueue(startNodeId, HorizontalDistXZ(surface.Nodes[startNodeId].Position, goalPos));
        int expansions = 0;

        while (pq.TryDequeue(out int u, out float fu) && expansions++ < 220)
        {
            if (u == goalNodeId)
                return true;
            if (fu > maxWalkYards)
                return false;

            float gu = gScore[u];
            Vector3 pu = surface.Nodes[u].Position;
            var edges = surface.WalkAdjacency[u];
            for (int i = 0; i < edges.Count; i++)
            {
                int v = edges[i].ToNodeId;
                var vn = surface.Nodes[v];
                if (vn.PlatformId != pid)
                    continue;

                float gdx = pu.X - vn.Position.X;
                float gdz = pu.Z - vn.Position.Z;
                float ng = gu + MathF.Sqrt(gdx * gdx + gdz * gdz);
                float h = HorizontalDistXZ(vn.Position, goalPos);
                if (ng + h > maxWalkYards)
                    continue;

                if (!gScore.TryGetValue(v, out float old) || ng < old)
                {
                    gScore[v] = ng;
                    pq.Enqueue(v, ng + h);
                }
            }
        }

        return false;
    }

    private static float HorizontalDistXZ(Vector3 a, Vector3 b) =>
        MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));

    private static PortalSpeedTier ClassifyTier(float reqGroundSpeed)
    {
        if (reqGroundSpeed <= FfxivPhysicsConstants.RunSpeed - 0.15f)
            return PortalSpeedTier.Run;
        if (reqGroundSpeed <= FfxivPhysicsConstants.JogSpeed - 0.15f)
            return PortalSpeedTier.Jog;
        if (reqGroundSpeed <= FfxivPhysicsConstants.SprintSpeed - 0.10f)
            return PortalSpeedTier.Sprint;
        return PortalSpeedTier.Moonspore;
    }

    private static bool IsArcClear5Seg(
        CollisionMesh mesh,
        Vector3 start,
        Vector3 end,
        float initialVy,
        float flightTime)
    {
        const int segments = 5;
        float upOff = FfxivPhysicsConstants.UpperBodyWallCenterY;
        const float r = 0.36f;

        Vector3 prev = new(start.X, start.Y + upOff, start.Z);
        for (int s = 1; s <= segments; s++)
        {
            float frac = 0.88f * s / segments;
            float t = flightTime * frac;
            Vector3 cur = new(
                start.X + (end.X - start.X) * frac,
                FfxivPhysicsConstants.ComputeAirY(start.Y, t, initialVy) + upOff,
                start.Z + (end.Z - start.Z) * frac);

            if (mesh.SweepSphere(prev, cur, r, out SphereHit hit, ignoreFlyThrough: true, walkableOnly: false, skipStart: s == 1))
            {
                if (!hit.IsWalkable || s < segments)
                    return false;
            }
            prev = cur;
        }
        return true;
    }

    private static bool DoesArcTouchGoal(
        CourseMarker goal,
        Vector3 start,
        Vector3 end,
        float initialVy,
        float flightTime,
        bool targetIsGoalZone)
    {
        if (targetIsGoalZone)
            return true;

        const int samples = 6;
        for (int s = 0; s <= samples; s++)
        {
            float frac = (float)s / samples;
            float t = flightTime * frac;
            Vector3 pt = new(
                start.X + (end.X - start.X) * frac,
                FfxivPhysicsConstants.ComputeAirY(start.Y, t, initialVy),
                start.Z + (end.Z - start.Z) * frac);
            if (goal.ContainsPoint(pt, extraRadius: 0.40f))
                return true;
        }
        return false;
    }

    private static bool IsNearAnyPoi(Vector3 pos, Vector3[] pois, float radiusXZ)
    {
        float rSq = radiusXZ * radiusXZ;
        for (int i = 0; i < pois.Length; i++)
        {
            float dx = pos.X - pois[i].X;
            float dz = pos.Z - pois[i].Z;
            if (dx * dx + dz * dz <= rSq && MathF.Abs(pos.Y - pois[i].Y) <= 4.0f)
                return true;
        }
        return false;
    }

    private readonly record struct RawPortalCandidate(
        int FromPlatformId,
        int ToPlatformId,
        int FromNodeId,
        int ToNodeId,
        ZeroBakePortalKind Kind,
        PortalSpeedTier SpeedTier,
        Vector3 FromPos,
        Vector3 ToPos,
        float RequiredGroundSpeed,
        float EstimatedFlightSeconds,
        bool PassesNearGoal,
        float Score,
        bool NearPoi = false,
        bool TouchesUpdraft = false);

    private struct TopTwoPortals
    {
        private const float DedupSq = 1.35f * 1.35f;
        public RawPortalCandidate Slot0;
        public RawPortalCandidate Slot1;
        public int Count;

        public readonly bool CouldAccept(float optimisticScore, int cap) =>
            cap <= 1
                ? (Count == 0 || optimisticScore < Slot0.Score)
                : (Count < 2 || optimisticScore < Slot1.Score);

        public void Consider(in RawPortalCandidate c, int cap)
        {
            if (cap <= 1)
            {
                if (Count == 0 || c.Score < Slot0.Score)
                {
                    Slot0 = c;
                    Count = 1;
                }
                return;
            }

            if (Count == 0)
            {
                Slot0 = c;
                Count = 1;
            }
            else if (SameCorridor(in Slot0, in c))
            {
                if (c.Score < Slot0.Score)
                    Slot0 = c;
            }
            else if (Count == 1)
            {
                if (c.Score < Slot0.Score)
                {
                    Slot1 = Slot0;
                    Slot0 = c;
                }
                else
                {
                    Slot1 = c;
                }
                Count = 2;
            }
            else if (SameCorridor(in Slot1, in c))
            {
                if (c.Score < Slot1.Score)
                {
                    Slot1 = c;
                    if (Slot1.Score < Slot0.Score)
                        (Slot0, Slot1) = (Slot1, Slot0);
                }
            }
            else if (c.Score < Slot1.Score)
            {
                Slot1 = c;
                if (Slot1.Score < Slot0.Score)
                    (Slot0, Slot1) = (Slot1, Slot0);
            }
        }

        private static bool SameCorridor(in RawPortalCandidate a, in RawPortalCandidate b) =>
            DistXZSq(a.FromPos, b.FromPos) < DedupSq && DistXZSq(a.ToPos, b.ToPos) < DedupSq;

        private static float DistXZSq(Vector3 a, Vector3 b)
        {
            float dx = a.X - b.X;
            float dz = a.Z - b.Z;
            return dx * dx + dz * dz;
        }
    }

    private sealed class PairPortalAccumulator
    {
        private readonly bool _isGoalPlatform;
        private readonly bool _isSamePlatform;
        private readonly int _slotCap;
        private TopTwoPortals _runJumps;
        private TopTwoPortals _jogJumps;
        private TopTwoPortals _dropOffs;
        private RawPortalCandidate _sprintMoonJump;
        private bool _hasSprintMoonJump;
        private RawPortalCandidate _goalDirect;
        private bool _hasGoalDirect;
        private RawPortalCandidate _poiNear;
        private bool _hasPoiNear;
        private RawPortalCandidate _longSkip;
        private float _longSkipScore = float.PositiveInfinity;
        private bool _hasLongSkip;

        public PairPortalAccumulator(bool isGoalPlatform, bool isSamePlatform, bool allowBackup)
        {
            _isGoalPlatform = isGoalPlatform;
            _isSamePlatform = isSamePlatform;
            _slotCap = allowBackup ? 2 : 1;
        }

        public void ConsiderJump(in RawPortalCandidate c, float dXZ, float dy)
        {
            if (!_isSamePlatform && _isGoalPlatform && c.PassesNearGoal)
            {
                ConsiderBest(ref _goalDirect, ref _hasGoalDirect, in c);
                return;
            }

            if (!_isSamePlatform && c.NearPoi)
                ConsiderBest(ref _poiNear, ref _hasPoiNear, in c);

            if (dy <= -5.0f && dXZ >= 7.0f)
                ConsiderLongSkip(in c, dXZ);

            if (_isSamePlatform)
            {
                _runJumps.Consider(in c, _slotCap);
                return;
            }

            if (c.SpeedTier == PortalSpeedTier.Run)
                _runJumps.Consider(in c, _slotCap);
            else if (c.SpeedTier == PortalSpeedTier.Jog)
                _jogJumps.Consider(in c, _slotCap);
            else
                ConsiderBest(ref _sprintMoonJump, ref _hasSprintMoonJump, in c);
        }

        public void ConsiderDropOff(in RawPortalCandidate c, float dXZ, float dy)
        {
            if (!_isSamePlatform && _isGoalPlatform && c.PassesNearGoal)
            {
                ConsiderBest(ref _goalDirect, ref _hasGoalDirect, in c);
                return;
            }

            if (!_isSamePlatform && c.NearPoi)
                ConsiderBest(ref _poiNear, ref _hasPoiNear, in c);

            if (dy <= -5.0f && dXZ >= 7.0f)
                ConsiderLongSkip(in c, dXZ);

            _dropOffs.Consider(in c, _slotCap);
        }

        private static void ConsiderBest(ref RawPortalCandidate slot, ref bool hasSlot, in RawPortalCandidate c)
        {
            if (!hasSlot || c.Score < slot.Score)
            {
                slot = c;
                hasSlot = true;
            }
        }

        public bool CouldAcceptDropOff(float optimisticScore, float optimisticSkipScore, bool allowLongSkip, bool isNearPoi, bool mayTouchGoal)
        {
            if (!_isSamePlatform && _isGoalPlatform && mayTouchGoal)
                return true;
            if (!_isSamePlatform && isNearPoi && (!_hasPoiNear || optimisticScore < _poiNear.Score))
                return true;
            if (allowLongSkip && (!_hasLongSkip || optimisticSkipScore < _longSkipScore))
                return true;
            return _dropOffs.CouldAccept(optimisticScore, _slotCap);
        }

        public bool CouldAcceptJump(float optimisticScore, PortalSpeedTier tier, float optimisticSkipScore, bool allowLongSkip, bool isNearPoi, bool mayTouchGoal)
        {
            if (!_isSamePlatform && _isGoalPlatform && mayTouchGoal)
                return true;
            if (!_isSamePlatform && isNearPoi && (!_hasPoiNear || optimisticScore < _poiNear.Score))
                return true;
            if (allowLongSkip && (!_hasLongSkip || optimisticSkipScore < _longSkipScore))
                return true;
            if (_isSamePlatform)
                return _runJumps.CouldAccept(optimisticScore, _slotCap);
            if (tier == PortalSpeedTier.Run)
                return _runJumps.CouldAccept(optimisticScore, _slotCap);
            if (tier == PortalSpeedTier.Jog)
                return _jogJumps.CouldAccept(optimisticScore, _slotCap);
            return !_hasSprintMoonJump || optimisticScore < _sprintMoonJump.Score;
        }

        private void ConsiderLongSkip(in RawPortalCandidate c, float dXZ)
        {
            float skipScore = c.EstimatedFlightSeconds - dXZ * 0.11f + (c.PassesNearGoal ? 50f : 0f) + (c.TouchesUpdraft ? 12f : 0f);
            if (!_hasLongSkip || skipScore < _longSkipScore)
            {
                _longSkip = c;
                _longSkipScore = skipScore;
                _hasLongSkip = true;
            }
        }

        public void EmitAll(List<ZeroBakePortal> output)
        {
            var seen = new HashSet<(int From, int To, ZeroBakePortalKind Kind)>();
            float bestNormalScore = float.PositiveInfinity;
            float bestNormalDist = 0f;
            bool hasAnyNormal = false;

            if (_runJumps.Count >= 1)
            {
                EmitOne(true, in _runJumps.Slot0, output, seen);
                TrackBest(in _runJumps.Slot0, ref bestNormalScore, ref bestNormalDist, ref hasAnyNormal);
            }
            if (_runJumps.Count >= 2)
            {
                EmitOne(true, in _runJumps.Slot1, output, seen);
                TrackBest(in _runJumps.Slot1, ref bestNormalScore, ref bestNormalDist, ref hasAnyNormal);
            }

            if (!_isSamePlatform && _jogJumps.Count >= 1)
            {
                bool skipRedundantJog = _slotCap == 1 && _runJumps.Count >= 1 &&
                                        _jogJumps.Slot0.Score >= _runJumps.Slot0.Score - 0.03f &&
                                        HorizontalDistXZ(_jogJumps.Slot0.FromPos, _runJumps.Slot0.FromPos) < 1.0f;
                if (!skipRedundantJog)
                {
                    EmitOne(true, in _jogJumps.Slot0, output, seen);
                    TrackBest(in _jogJumps.Slot0, ref bestNormalScore, ref bestNormalDist, ref hasAnyNormal);
                    if (_jogJumps.Count >= 2)
                    {
                        EmitOne(true, in _jogJumps.Slot1, output, seen);
                        TrackBest(in _jogJumps.Slot1, ref bestNormalScore, ref bestNormalDist, ref hasAnyNormal);
                    }
                }
            }

            if (!_isSamePlatform && _hasSprintMoonJump &&
                (!hasAnyNormal ||
                 _sprintMoonJump.Score < bestNormalScore - 0.10f ||
                 HorizontalDistXZ(_sprintMoonJump.FromPos, _sprintMoonJump.ToPos) > bestNormalDist + 1.5f))
            {
                EmitOne(true, in _sprintMoonJump, output, seen);
            }

            if (_dropOffs.Count >= 1)
                EmitOne(true, in _dropOffs.Slot0, output, seen);
            if (_dropOffs.Count >= 2)
                EmitOne(true, in _dropOffs.Slot1, output, seen);

            if (!_isSamePlatform)
            {
                EmitOne(_hasGoalDirect, in _goalDirect, output, seen);
                EmitOne(_hasPoiNear, in _poiNear, output, seen);
            }
            EmitOne(_hasLongSkip, in _longSkip, output, seen);
        }

        private static void TrackBest(in RawPortalCandidate c, ref float bestScore, ref float bestDist, ref bool hasAny)
        {
            float d = HorizontalDistXZ(c.FromPos, c.ToPos);
            if (!hasAny)
            {
                bestScore = c.Score;
                bestDist = d;
                hasAny = true;
                return;
            }
            if (c.Score < bestScore)
                bestScore = c.Score;
            if (d > bestDist)
                bestDist = d;
        }

        private static float HorizontalDistXZ(Vector3 a, Vector3 b) =>
            MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));

        private static void EmitOne(bool hasSlot, in RawPortalCandidate c, List<ZeroBakePortal> dst, HashSet<(int, int, ZeroBakePortalKind)> seen)
        {
            if (!hasSlot)
                return;
            if (!seen.Add((c.FromNodeId, c.ToNodeId, c.Kind)))
                return;
            dst.Add(new ZeroBakePortal(
                0, c.FromPlatformId, c.ToPlatformId, c.FromNodeId, c.ToNodeId,
                c.Kind, c.SpeedTier, c.FromPos, c.ToPos,
                c.RequiredGroundSpeed, c.EstimatedFlightSeconds, c.PassesNearGoal,
                TouchesUpdraft: c.TouchesUpdraft));
        }
    }
}
