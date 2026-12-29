using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Numerics;
using System.Threading.Tasks;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Planning;

public enum JumpEdgeKind
{
    Jump,
    DropOff,
    Updraft
}

public sealed class JumpEdge
{
    public int FromNodeId { get; init; }
    public int ToNodeId { get; init; }
    public JumpEdgeKind Kind { get; init; }
    public SpeedMode Speed { get; init; }
    public Vector3 RunwayStart { get; init; }
    public Vector3 TakeoffPoint { get; init; }
    public Vector3 LandingPoint { get; init; }
    public float HeadingRad { get; init; }
    public float Cost { get; init; }
    public List<Vector3> ArcPoints { get; init; } = [];
    public bool StandDuringStartup { get; init; }
    public bool SupportsRolling { get; init; }
    public bool RequiresPrecisionAlign { get; init; }
    public float PhysicalSeconds { get; init; }
    public float GuideCost { get; init; }
    public float FailureProbability { get; init; }
    public float TargetLiftoffSpeed { get; init; }
    public float MinLiftoffSpeed { get; init; }
    public float MaxLiftoffSpeed { get; init; }
    public float FlightTimeNom { get; init; }
    public float LandMarginFront { get; init; }
    public float LandMarginBack { get; init; }
    public float SafeLateralHalfWidth { get; init; }
    public Vector3 LipOrigin { get; init; }

    public float GetCost(RouteObjectiveMode objective) =>
        objective == RouteObjectiveMode.HumanGuide && GuideCost > 0f ? GuideCost : Cost;

    public JumpManeuverContract ToContract(int fromPlatformId = -1, int toPlatformId = -1)
    {
        Vector3 lip = LipOrigin != default ? LipOrigin : TakeoffPoint;
        Vector2 axis = new(MathF.Sin(HeadingRad), MathF.Cos(HeadingRad));
        float distXZ = Vector2.Distance(new Vector2(lip.X, lip.Z), new Vector2(LandingPoint.X, LandingPoint.Z));
        float guide = GuideCost > 0f ? GuideCost : Cost;
        return new JumpManeuverContract(
            FromNodeId: FromNodeId,
            ToNodeId: ToNodeId,
            FromPlatformId: fromPlatformId,
            ToPlatformId: toPlatformId,
            Kind: Kind,
            Mode: Speed,
            ApproachAnchor: RunwayStart,
            LipOrigin: lip,
            NominalLandingPoint: LandingPoint,
            AxisDirXZ: axis,
            TargetLiftoffSpeed: TargetLiftoffSpeed,
            MinLiftoffSpeed: MinLiftoffSpeed,
            MaxLiftoffSpeed: MaxLiftoffSpeed,
            FlightTimeNom: FlightTimeNom,
            TargetLandDistXZ: distXZ,
            LandMarginFront: LandMarginFront,
            LandMarginBack: LandMarginBack,
            SafeLateralHalfWidth: SafeLateralHalfWidth,
            FailureProbability: FailureProbability,
            PhysicalSeconds: PhysicalSeconds > 0f ? PhysicalSeconds : Cost,
            AutoExpectedCost: Cost,
            GuideExpectedCost: guide,
            WalkableTakeoffPoint: TakeoffPoint).Sanitize();
    }
}

public sealed record JumpPlannerOptions(
    float MaxJumpHorizontalDist = 7.00f,
    float MaxJumpUpDeltaY = 1.79f,
    float MaxDropDownDeltaY = -45.0f,
    float LandingToleranceXZ = 0.65f,
    float LandingToleranceY = 0.45f,
    int MaxEdgesPerPlatformPair = 14,
    float MaxDeepDropHorizontalDist = 13.5f,
    int MaxCrossPlatformAttemptsPerPair = 60,
    int MaxSamePlatformEdgesPerAnchor = 4,
    MovementProfile Profile = MovementProfile.Jog,
    int MaxInnerParallelism = -1,
    int LargePlatformNodeThreshold = 120,
    int MaxActiveBucketsLargePlatform = 18,
    int MaxRoundsPerLargeBucket = 3,
    SharedJumpSimCache? SharedCache = null,
    bool EnableConditionalSprintSkips = true);

/// <summary>
/// Generates physics-verified ballistic jump, drop-off, and updraft edges across platforms.
/// </summary>
public static partial class BallisticJumpPlanner
{
    private const float SimDt = 1.0f / 60.0f;

    /// <summary>
    /// Samples FFXIV's scripted launch-pad / updraft parabola with ease-out horizontal decay
    /// and a +10y apex clearance (matching live Sylphstep Capture telemetry).
    /// </summary>
    public static Vector3 SampleUpdraftArc(Vector3 p0, Vector3 p1, float u, float apexClearance = 10.0f)
    {
        float t = Math.Clamp(u, 0f, 1f);
        float easeXZ = 1f - MathF.Pow(1f - t, 2.2f);
        float x = p0.X + (p1.X - p0.X) * easeXZ;
        float z = p0.Z + (p1.Z - p0.Z) * easeXZ;

        float apexY = MathF.Max(p0.Y, p1.Y) + apexClearance;
        float s0 = MathF.Sqrt(MathF.Max(0.01f, apexY - p0.Y));
        float s1 = MathF.Sqrt(MathF.Max(0.01f, apexY - p1.Y));
        float uPeak = s0 / (s0 + s1);
        float k = (s0 + s1) * (s0 + s1);
        float du = t - uPeak;
        float y = apexY - k * du * du;
        return new Vector3(x, y, z);
    }

    public static bool IsRollingTakeoffEligible(
        RouteSegmentKind segKind,
        JumpEdge maneuver,
        SpeedMode activeCruise,
        Vector3 playerPos,
        Vector2 playerVelXZ,
        MovementProfile profile,
        bool hasSprint = false)
    {
        if (maneuver.StandDuringStartup ||
            maneuver.RequiresPrecisionAlign ||
            (hasSprint && maneuver.Speed is SpeedMode.Jog or SpeedMode.Run) ||
            (maneuver.Speed == SpeedMode.Sprint && !hasSprint) ||
            segKind is not (RouteSegmentKind.Jump or RouteSegmentKind.DropOff) ||
            maneuver.Speed != activeCruise ||
            maneuver.Speed is not (SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore))
        {
            return false;
        }

        if (!maneuver.SupportsRolling)
            return false;

        Vector2 jumpDir = new(MathF.Sin(maneuver.HeadingRad), MathF.Cos(maneuver.HeadingRad));
        Vector2 toRunwayXZ = new(maneuver.TakeoffPoint.X - maneuver.RunwayStart.X, maneuver.TakeoffPoint.Z - maneuver.RunwayStart.Z);
        float runwayLen = toRunwayXZ.Length();
        float maxSlopeDy = maneuver.SupportsRolling
            ? MathF.Max(0.28f, runwayLen * MathF.Tan(FfxivPhysicsConstants.MaxWalkableSlopeRad) + 0.12f)
            : MathF.Max(0.18f, runwayLen * 0.55f);
        float runwayDy = maneuver.TakeoffPoint.Y - maneuver.RunwayStart.Y;
        if (MathF.Abs(runwayDy) > maxSlopeDy)
            return false;

        if (segKind == RouteSegmentKind.Jump && !maneuver.SupportsRolling)
        {
            float minFullRunway = maneuver.Speed switch
            {
                SpeedMode.Run => 0.36f,
                SpeedMode.Moonspore => 1.35f,
                _ => 0.48f
            };
            if (runwayLen < minFullRunway)
                return false;
        }

        Vector2 fromRwXZ = new(playerPos.X - maneuver.RunwayStart.X, playerPos.Z - maneuver.RunwayStart.Z);
        float uAlong = runwayLen > 1e-3f ? Math.Clamp(Vector2.Dot(fromRwXZ, jumpDir) / runwayLen, 0f, 1f) : 0f;
        float expectedFloorY = maneuver.RunwayStart.Y + runwayDy * uAlong;
        if (MathF.Abs(playerPos.Y - expectedFloorY) > 0.45f)
            return false;

        float targetSpd = CharacterPhysicsSimulator.GetSpeedValue(maneuver.Speed, profile, hasSprint);
        float curSpd = playerVelXZ.Length();
        if (curSpd < targetSpd * 0.88f || curSpd < 1e-3f)
            return false;

        Vector2 velDir = playerVelXZ / curSpd;
        if (Vector2.Dot(velDir, jumpDir) < 0.95f)
            return false;

        float lateralErr = MathF.Abs(fromRwXZ.X * jumpDir.Y - fromRwXZ.Y * jumpDir.X);
        if (lateralErr > (maneuver.SupportsRolling ? 0.065f : 0.12f))
            return false;

        float remainAlong = Vector2.Dot(
            new Vector2(maneuver.TakeoffPoint.X - playerPos.X, maneuver.TakeoffPoint.Z - playerPos.Z),
            jumpDir);
        float maxLeadDist = segKind == RouteSegmentKind.DropOff ? 1.25f : MathF.Max(0.45f, runwayLen + 0.55f);
        float minRemain = segKind == RouteSegmentKind.DropOff ? -0.10f : 0.03f;
        return remainAlong >= minRemain && remainAlong <= maxLeadDist;
    }

    public static bool IsRollingApproachEligible(
        RouteSegment walkSeg,
        RouteSegment nextSeg,
        SpeedMode activeCruise,
        Vector3 playerPos)
    {
        if (nextSeg.Maneuver is not { } maneuver ||
            maneuver.StandDuringStartup ||
            maneuver.RequiresPrecisionAlign ||
            nextSeg.Kind is not (RouteSegmentKind.Jump or RouteSegmentKind.DropOff) ||
            maneuver.Speed != activeCruise ||
            maneuver.Speed is not (SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore))
        {
            return false;
        }

        if (!maneuver.SupportsRolling)
            return false;

        float runwayLen = MathF.Sqrt(
            (maneuver.TakeoffPoint.X - maneuver.RunwayStart.X) * (maneuver.TakeoffPoint.X - maneuver.RunwayStart.X) +
            (maneuver.TakeoffPoint.Z - maneuver.RunwayStart.Z) * (maneuver.TakeoffPoint.Z - maneuver.RunwayStart.Z));
        float maxSlopeDy = maneuver.SupportsRolling
            ? MathF.Max(0.28f, runwayLen * MathF.Tan(FfxivPhysicsConstants.MaxWalkableSlopeRad) + 0.12f)
            : MathF.Max(0.18f, runwayLen * 0.55f);
        float runwayDy = maneuver.TakeoffPoint.Y - maneuver.RunwayStart.Y;
        if (MathF.Abs(runwayDy) > maxSlopeDy)
            return false;

        if (nextSeg.Kind == RouteSegmentKind.Jump && !maneuver.SupportsRolling)
        {
            float minFullRunway = maneuver.Speed switch
            {
                SpeedMode.Run => 0.36f,
                SpeedMode.Moonspore => 1.35f,
                _ => 0.48f
            };
            if (runwayLen < minFullRunway)
                return false;
        }

        Vector2 toRwXZ = new(maneuver.RunwayStart.X - playerPos.X, maneuver.RunwayStart.Z - playerPos.Z);
        float distToRw = toRwXZ.Length();
        if (distToRw > 1.85f)
            return false;

        Vector2 jumpDir = new(MathF.Sin(maneuver.HeadingRad), MathF.Cos(maneuver.HeadingRad));
        Vector2 fromRwXZ = new(playerPos.X - maneuver.RunwayStart.X, playerPos.Z - maneuver.RunwayStart.Z);
        float uAlong = runwayLen > 1e-3f ? Math.Clamp(Vector2.Dot(fromRwXZ, jumpDir) / runwayLen, 0f, 1f) : 0f;
        float expectedFloorY = maneuver.RunwayStart.Y + runwayDy * uAlong;
        if (MathF.Abs(playerPos.Y - expectedFloorY) > 0.55f)
            return false;

        Vector2 approachDir;
        if (distToRw >= 0.15f)
        {
            approachDir = toRwXZ / distToRw;
        }
        else if (walkSeg.Waypoints.Count >= 2)
        {
            Vector3 pPrev = walkSeg.Waypoints[^2];
            Vector3 pEnd = walkSeg.Waypoints[^1];
            Vector2 d = new(pEnd.X - pPrev.X, pEnd.Z - pPrev.Z);
            float dLen = d.Length();
            if (dLen <= 1e-4f)
                return false;
            approachDir = d / dLen;
        }
        else
        {
            return false;
        }

        if (Vector2.Dot(approachDir, jumpDir) < 0.91f)
            return false;

        float lateralErr = MathF.Abs(fromRwXZ.X * jumpDir.Y - fromRwXZ.Y * jumpDir.X);
        return lateralErr <= 0.15f;
    }

    public static List<List<JumpEdge>> BuildJumpAdjacency(
        CourseScene scene,
        SurfaceGraph graph,
        CharacterPhysicsSimulator? sim = null,
        JumpPlannerOptions? options = null) =>
        BuildJumpAdjacencyInternal(scene, graph, sim, options, prePopulatedAdj: null, skipCleanPairs: null, seedAllPlatforms: false);

    internal static List<List<JumpEdge>> BuildJumpAdjacencyStaticBase(
        CourseScene scene,
        SurfaceGraph graph,
        CharacterPhysicsSimulator? sim = null,
        JumpPlannerOptions? options = null) =>
        BuildJumpAdjacencyInternal(scene, graph, sim, options, prePopulatedAdj: null, skipCleanPairs: null, seedAllPlatforms: true);

    internal static List<List<JumpEdge>> BuildJumpAdjacencyDelta(
        CourseScene scene,
        SurfaceGraph graph,
        List<List<JumpEdge>> prePopulatedAdj,
        IReadOnlySet<(int pFrom, int pTo)> skipCleanPairs,
        CharacterPhysicsSimulator? sim = null,
        JumpPlannerOptions? options = null) =>
        BuildJumpAdjacencyInternal(scene, graph, sim, options, prePopulatedAdj, skipCleanPairs, seedAllPlatforms: false);

    private static List<List<JumpEdge>> BuildJumpAdjacencyInternal(
        CourseScene scene,
        SurfaceGraph graph,
        CharacterPhysicsSimulator? sim,
        JumpPlannerOptions? options,
        List<List<JumpEdge>>? prePopulatedAdj,
        IReadOnlySet<(int pFrom, int pTo)>? skipCleanPairs,
        bool seedAllPlatforms)
    {
        sim ??= new CharacterPhysicsSimulator();
        options ??= new JumpPlannerOptions();

        List<List<JumpEdge>> adj;
        if (prePopulatedAdj != null)
        {
            adj = prePopulatedAdj;
        }
        else
        {
            adj = new List<List<JumpEdge>>(graph.Nodes.Count);
            for (int i = 0; i < graph.Nodes.Count; i++)
                adj.Add([]);
        }

        // 1. Add Updraft / Launch Pad links first so platform BFS can traverse through them
        var updraftPlatformLinks = new Dictionary<int, List<int>>();
        foreach (var updraft in scene.Updrafts)
        {
            int triggerNode = graph.FindNearestNode(updraft.TriggerPosition, maxRadiusXZ: MathF.Max(2.0f, updraft.TriggerRadius), maxDeltaY: 3.0f);
            int destNode = graph.FindNearestNode(updraft.DestinationPosition, maxRadiusXZ: 3.0f, maxDeltaY: 3.5f);
            if (triggerNode >= 0 && destNode >= 0 && triggerNode != destNode)
            {
                Vector3 p0 = graph.Nodes[triggerNode].Position;
                Vector3 p1 = graph.Nodes[destNode].Position;
                var arc = new List<Vector3>(17);
                for (int s = 0; s <= 16; s++)
                    arc.Add(SampleUpdraftArc(p0, p1, s / 16.0f));
                adj[triggerNode].Add(new JumpEdge
                {
                    FromNodeId = triggerNode,
                    ToNodeId = destNode,
                    Kind = JumpEdgeKind.Updraft,
                    Speed = SpeedMode.Stand,
                    RunwayStart = p0,
                    TakeoffPoint = p0,
                    LandingPoint = p1,
                    HeadingRad = MathF.Atan2(p1.X - p0.X, p1.Z - p0.Z),
                    Cost = updraft.FlightSeconds,
                    ArcPoints = arc
                });

                int fromPid = graph.Nodes[triggerNode].PlatformId;
                int toPid = graph.Nodes[destNode].PlatformId;
                if (fromPid >= 0 && toPid >= 0)
                {
                    if (!updraftPlatformLinks.TryGetValue(fromPid, out var destList))
                    {
                        destList = [];
                        updraftPlatformLinks[fromPid] = destList;
                    }
                    destList.Add(toPid);
                }
            }
        }

        // 2. Generate verified jump / drop-off edges (progressive platform BFS for large maps, parallel all-anchors for small maps / static base)
        var pairCounts = new Dictionary<(int pFrom, int pTo), int>();
        var samePlatAnchorCounts = new Dictionary<int, int>();
        var visitedPlatforms = new HashSet<int>();

        if (prePopulatedAdj != null)
        {
            for (int u = 0; u < adj.Count; u++)
            {
                int fromPid = graph.Nodes[u].PlatformId;
                var list = adj[u];
                for (int ei = 0; ei < list.Count; ei++)
                {
                    int toPid = graph.Nodes[list[ei].ToNodeId].PlatformId;
                    if (fromPid >= 0 && toPid >= 0 && fromPid != toPid)
                    {
                        var key = (fromPid, toPid);
                        pairCounts[key] = pairCounts.TryGetValue(key, out int c) ? c + 1 : 1;
                    }
                }
            }
        }

        int startNode = graph.FindNearestNode(scene.StartPosition, maxRadiusXZ: 4.0f, maxDeltaY: 5.0f);
        if (seedAllPlatforms || graph.AnchorNodeIds.Count <= 400 || startNode < 0 || graph.Nodes[startNode].PlatformId < 0)
        {
            var batchEdges = EvaluateAnchorsParallel(scene, graph, graph.AnchorNodeIds, sim, options, pairCounts, skipCleanPairs);
            MergeEdges(graph, batchEdges, adj, pairCounts, samePlatAnchorCounts, options, out _);
            foreach (int pid in graph.PlatformNodes.Keys)
                visitedPlatforms.Add(pid);
        }
        else
        {
            var frontier = new Queue<int>();

            void EnqueuePlatformAndUpdrafts(int pid)
            {
                if (pid < 0 || !visitedPlatforms.Add(pid))
                    return;
                frontier.Enqueue(pid);
                if (updraftPlatformLinks.TryGetValue(pid, out var destPids))
                {
                    foreach (int dPid in destPids)
                        EnqueuePlatformAndUpdrafts(dPid);
                }
                if (prePopulatedAdj != null && graph.PlatformNodes.TryGetValue(pid, out var pNodes))
                {
                    for (int ni = 0; ni < pNodes.Count; ni++)
                    {
                        var outEdges = adj[pNodes[ni]];
                        for (int ei = 0; ei < outEdges.Count; ei++)
                        {
                            int toPid = graph.Nodes[outEdges[ei].ToNodeId].PlatformId;
                            if (toPid >= 0 && !visitedPlatforms.Contains(toPid))
                                EnqueuePlatformAndUpdrafts(toPid);
                        }
                    }
                }
            }

            EnqueuePlatformAndUpdrafts(graph.Nodes[startNode].PlatformId);

            while (frontier.Count > 0)
            {
                var waveAnchors = new List<int>();
                while (frontier.Count > 0)
                {
                    int pid = frontier.Dequeue();
                    if (graph.PlatformAnchors.TryGetValue(pid, out var pAnchors))
                        waveAnchors.AddRange(pAnchors);
                }

                if (waveAnchors.Count == 0)
                    continue;

                var batchEdges = EvaluateAnchorsParallel(scene, graph, waveAnchors, sim, options, pairCounts, skipCleanPairs);
                MergeEdges(graph, batchEdges, adj, pairCounts, samePlatAnchorCounts, options, out var newlyReachedPlatforms);

                foreach (int newPid in newlyReachedPlatforms)
                    EnqueuePlatformAndUpdrafts(newPid);
            }
        }

        // 3. Optional bounded Moonspore Spurred (11.90 y/s) jump pass for courses with blue speed-boost mushrooms
        if (scene.SpeedBoosts.Count > 0)
            BuildMoonsporeBoostEdges(scene, graph, adj, sim, options, visitedPlatforms, updraftPlatformLinks);

        // 4. Optional bounded conditional Sprint (7.80 y/s) skip pass for Jog near-miss gaps and high-elevation drops
        if (options.EnableConditionalSprintSkips &&
            options.Profile == MovementProfile.Jog &&
            sim.Config.GroundAcceleration > 0f)
        {
            BuildConditionalSprintSkipEdges(scene, graph, adj, sim, options, visitedPlatforms);
        }

        return adj;
    }

    private readonly record struct SprintSkipCandidate(
        int FromId,
        int ToId,
        int FromPid,
        int ToPid,
        float DistXZ,
        float Dy,
        float JumpFlightTime,
        float EffectiveAirTime,
        bool IsHighDropSkip,
        bool CanDropEst);

    private static void BuildConditionalSprintSkipEdges(
        CourseScene scene,
        SurfaceGraph graph,
        List<List<JumpEdge>> adj,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        HashSet<int> visitedPlatforms)
    {
        var existingNonSprintEndpoints = new Dictionary<(int, int), List<(Vector3 From, Vector3 To)>>();
        for (int fromId = 0; fromId < adj.Count; fromId++)
        {
            int fromPid = graph.Nodes[fromId].PlatformId;
            if (fromPid < 0)
                continue;
            var edges = adj[fromId];
            for (int i = 0; i < edges.Count; i++)
            {
                if (edges[i].Speed == SpeedMode.Sprint)
                    continue;
                int toPid = graph.Nodes[edges[i].ToNodeId].PlatformId;
                if (toPid < 0)
                    continue;
                var key = (fromPid, toPid);
                if (!existingNonSprintEndpoints.TryGetValue(key, out var list))
                {
                    list = [];
                    existingNonSprintEndpoints[key] = list;
                }
                list.Add((edges[i].TakeoffPoint, edges[i].LandingPoint));
            }
        }

        bool HasNearbyNonSprintEdge(int fromPid, int toPid, Vector3 aPos, Vector3 bPos)
        {
            if (!existingNonSprintEndpoints.TryGetValue((fromPid, toPid), out var list))
                return false;
            const float maxDistSqXZ = 3.6f * 3.6f;
            const float maxAbsDy = 1.6f;
            for (int i = 0; i < list.Count; i++)
            {
                var (from, to) = list[i];
                if (MathF.Abs(from.Y - aPos.Y) > maxAbsDy || MathF.Abs(to.Y - bPos.Y) > maxAbsDy)
                    continue;
                float fdx = from.X - aPos.X;
                float fdz = from.Z - aPos.Z;
                if (fdx * fdx + fdz * fdz > maxDistSqXZ)
                    continue;
                float tdx = to.X - bPos.X;
                float tdz = to.Z - bPos.Z;
                if (tdx * tdx + tdz * tdz <= maxDistSqXZ)
                    return true;
            }
            return false;
        }

        var visitedList = new List<int>(visitedPlatforms);
        visitedList.Sort();
        if (visitedList.Count == 0)
            return;

        var innerParOpts = options.MaxInnerParallelism > 0
            ? new ParallelOptions { MaxDegreeOfParallelism = options.MaxInnerParallelism }
            : new ParallelOptions();

        var pairCandDict = new Dictionary<(int FromPid, int Fx, int Fz, int ToPid, int Tx, int Tz), List<SprintSkipCandidate>>();
        object collectLock = new();

        float jogStartup = FfxivPhysicsConstants.JogSpeed * FfxivPhysicsConstants.JumpStartupDelay;
        float sprintStartup = FfxivPhysicsConstants.SprintSpeed * FfxivPhysicsConstants.JumpStartupDelay;

        Parallel.ForEach(
            visitedList,
            innerParOpts,
            () => (
                Nearby: new List<int>(64),
                Found: new List<SprintSkipCandidate>(16),
                Pq: new PriorityQueue<int, float>(64),
                BestDist: new Dictionary<int, float>(64),
                SeenTargets: new HashSet<int>(64)),
            (pid, _, local) =>
            {
                if (!graph.PlatformAnchors.TryGetValue(pid, out var pAnchors) || pAnchors.Count == 0)
                    return local;

                ReadOnlySpan<float> sprintDropDists = [4.5f, 6.2f, 8.0f, 10.0f, 12.2f, 14.5f];

                foreach (int aId in pAnchors)
                {
                    var a = graph.Nodes[aId];
                    if (a.IsGoalZone || a.PlatformId < 0)
                        continue;

                    local.SeenTargets.Clear();
                    float queryRadius = a.IsBoundary
                        ? MathF.Max(options.MaxDeepDropHorizontalDist, 16.0f)
                        : MathF.Max(options.MaxJumpHorizontalDist, 8.6f);
                    graph.QueryNearbyAnchors(a.Position, queryRadius, local.Nearby);

                    foreach (int bId in local.Nearby)
                    {
                        if (bId == aId)
                            continue;

                        var b = graph.Nodes[bId];
                        if (b.PlatformId < 0)
                            continue;
                        if (!visitedPlatforms.Contains(b.PlatformId))
                            continue;
                        if (HasNearbyNonSprintEdge(a.PlatformId, b.PlatformId, a.Position, b.Position))
                            continue;

                        float dy = b.Position.Y - a.Position.Y;
                        if (dy < -22.0f || dy > options.MaxJumpUpDeltaY + 0.25f)
                            continue;

                        float dx = b.Position.X - a.Position.X;
                        float dz = b.Position.Z - a.Position.Z;
                        float distXZ = MathF.Sqrt(dx * dx + dz * dz);
                        if (distXZ < 1.50f)
                            continue;

                        bool isSamePlatform = b.PlatformId == a.PlatformId;
                        if (isSamePlatform && distXZ < 3.2f)
                            continue;

                        float effDy = dy > 0f ? MathF.Max(0f, dy - 0.32f) : dy;
                        float? jumpFlightTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy);
                        if (!jumpFlightTime.HasValue)
                            continue;

                        float tJump = jumpFlightTime.Value;
                        float maxJogJumpReach = FfxivPhysicsConstants.JogSpeed * tJump + jogStartup + options.LandingToleranceXZ;
                        float maxSprintJumpReach = FfxivPhysicsConstants.SprintSpeed * tJump + sprintStartup + options.LandingToleranceXZ + 0.45f;

                        float maxJogDropReach = 0f;
                        float maxSprintDropReach = 0f;
                        float? dropTime = null;
                        if (a.IsBoundary && dy <= -0.65f)
                        {
                            dropTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy, initialVy: 0f);
                            if (dropTime.HasValue && dropTime.Value > 0f)
                            {
                                maxJogDropReach = FfxivPhysicsConstants.GetAirborneHorizontalSpeed(FfxivPhysicsConstants.JogSpeed, isDropOff: true) * dropTime.Value + options.LandingToleranceXZ;
                                maxSprintDropReach = FfxivPhysicsConstants.GetAirborneHorizontalSpeed(FfxivPhysicsConstants.SprintSpeed, isDropOff: true) * dropTime.Value + options.LandingToleranceXZ + 0.45f;
                            }
                        }

                        bool isNearMissGap =
                            dy >= -3.0f &&
                            dy <= options.MaxJumpUpDeltaY + 0.25f &&
                            distXZ >= maxJogJumpReach - 0.10f &&
                            distXZ <= maxSprintJumpReach;

                        bool isHighDropSkip =
                            a.IsBoundary &&
                            dy <= -3.0f &&
                            dy >= -22.0f &&
                            distXZ <= MathF.Max(maxSprintJumpReach, maxSprintDropReach) &&
                            distXZ > MathF.Max(maxJogJumpReach, maxJogDropReach) - 0.30f;

                        if (!isNearMissGap && !isHighDropSkip)
                            continue;

                        if (!isHighDropSkip && isNearMissGap)
                        {
                            float estRec = ContinuousJumpRiskModel.EstimateFallRecoverySeconds(scene, graph, a, b, a.Position, b.Position);
                            if (estRec > 36.0f)
                                continue;
                        }

                        bool canDropEst = isHighDropSkip && dropTime.HasValue && distXZ <= maxSprintDropReach;
                        float effAirTime = canDropEst && dropTime.HasValue ? dropTime.Value : tJump;

                        if (isSamePlatform &&
                            HasFasterWalkPath(graph, aId, bId, effAirTime + 1.65f, 360, local.Pq, local.BestDist, FfxivPhysicsConstants.JogSpeed, out float _, usePureGeometricTime: true))
                        {
                            continue;
                        }

                        if (!local.SeenTargets.Add(bId))
                            continue;

                        local.Found.Add(new SprintSkipCandidate(
                            aId,
                            bId,
                            a.PlatformId,
                            b.PlatformId,
                            distXZ,
                            dy,
                            tJump,
                            effAirTime,
                            isHighDropSkip,
                            canDropEst));
                    }

                    if (a.IsBoundary)
                    {
                        for (int k = 0; k < 12; k++)
                        {
                            float ang = k * (MathF.Tau / 12.0f);
                            Vector2 dirXZ = new(MathF.Sin(ang), MathF.Cos(ang));

                            for (int pi = 0; pi < sprintDropDists.Length; pi++)
                            {
                                float d = sprintDropDists[pi];
                                if (!scene.Collision.RaycastDown(
                                        a.Position.X + dirXZ.X * d,
                                        a.Position.Y - 0.45f,
                                        a.Position.Z + dirXZ.Y * d,
                                        22.0f,
                                        out RaycastHit dropHit,
                                        walkableOnly: true))
                                {
                                    continue;
                                }

                                float dropDy = dropHit.Point.Y - a.Position.Y;
                                if (dropDy > -2.5f || dropDy < -22.0f)
                                    continue;

                                int bId = graph.FindNearestNode(dropHit.Point, maxRadiusXZ: 0.48f, maxDeltaY: 0.40f);
                                if (bId < 0 || bId == aId)
                                    continue;

                                var b = graph.Nodes[bId];
                                if (b.PlatformId < 0 || !visitedPlatforms.Contains(b.PlatformId))
                                    continue;
                                if (HasNearbyNonSprintEdge(a.PlatformId, b.PlatformId, a.Position, b.Position))
                                    continue;

                                float dy = b.Position.Y - a.Position.Y;
                                if (dy > -2.5f || dy < -22.0f)
                                    continue;

                                float dx = b.Position.X - a.Position.X;
                                float dz = b.Position.Z - a.Position.Z;
                                float distXZ = MathF.Sqrt(dx * dx + dz * dz);

                                float? jumpFlightTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy);
                                if (!jumpFlightTime.HasValue)
                                    continue;
                                float tJump = jumpFlightTime.Value;
                                float maxJogJumpReach = FfxivPhysicsConstants.JogSpeed * tJump + jogStartup + options.LandingToleranceXZ;
                                float maxSprintJumpReach = FfxivPhysicsConstants.SprintSpeed * tJump + sprintStartup + options.LandingToleranceXZ + 0.45f;

                                float maxJogDropReach = 0f;
                                float maxSprintDropReach = 0f;
                                float? dropTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy, initialVy: 0f);
                                if (dropTime.HasValue && dropTime.Value > 0f)
                                {
                                    maxJogDropReach = FfxivPhysicsConstants.GetAirborneHorizontalSpeed(FfxivPhysicsConstants.JogSpeed, isDropOff: true) * dropTime.Value + options.LandingToleranceXZ;
                                    maxSprintDropReach = FfxivPhysicsConstants.GetAirborneHorizontalSpeed(FfxivPhysicsConstants.SprintSpeed, isDropOff: true) * dropTime.Value + options.LandingToleranceXZ + 0.45f;
                                }

                                if (distXZ <= MathF.Max(maxJogJumpReach, maxJogDropReach) - 0.30f ||
                                    distXZ > MathF.Max(maxSprintJumpReach, maxSprintDropReach))
                                {
                                    continue;
                                }

                                bool canDropEst = dropTime.HasValue && distXZ <= maxSprintDropReach;
                                float effAirTime = canDropEst && dropTime.HasValue ? dropTime.Value : tJump;

                                if (b.PlatformId == a.PlatformId &&
                                    (distXZ < 3.2f ||
                                     HasFasterWalkPath(graph, aId, bId, effAirTime + 1.65f, 360, local.Pq, local.BestDist, FfxivPhysicsConstants.JogSpeed, out float _, usePureGeometricTime: true)))
                                {
                                    continue;
                                }

                                if (!local.SeenTargets.Add(bId))
                                    continue;

                                local.Found.Add(new SprintSkipCandidate(
                                    aId,
                                    bId,
                                    a.PlatformId,
                                    b.PlatformId,
                                    distXZ,
                                    dy,
                                    tJump,
                                    effAirTime,
                                    IsHighDropSkip: true,
                                    CanDropEst: canDropEst));
                            }
                        }
                    }
                }

                return local;
            },
            local =>
            {
                if (local.Found.Count == 0)
                    return;
                lock (collectLock)
                {
                    foreach (var cand in local.Found)
                    {
                        Vector3 aPos = graph.Nodes[cand.FromId].Position;
                        Vector3 bPos = graph.Nodes[cand.ToId].Position;
                        var key = (
                            cand.FromPid,
                            (int)MathF.Floor(aPos.X / 6f),
                            (int)MathF.Floor(aPos.Z / 6f),
                            cand.ToPid,
                            (int)MathF.Floor(bPos.X / 6f),
                            (int)MathF.Floor(bPos.Z / 6f));
                        if (!pairCandDict.TryGetValue(key, out var list))
                        {
                            list = [];
                            pairCandDict[key] = list;
                        }
                        list.Add(cand);
                    }
                }
            });

        if (pairCandDict.Count == 0)
            return;

        static int CompareSprintSkipCandidates(SprintSkipCandidate x, SprintSkipCandidate y)
        {
            int c = y.IsHighDropSkip.CompareTo(x.IsHighDropSkip);
            if (c != 0) return c;
            c = x.EffectiveAirTime.CompareTo(y.EffectiveAirTime);
            if (c != 0) return c;
            c = x.FromPid.CompareTo(y.FromPid);
            if (c != 0) return c;
            c = x.ToPid.CompareTo(y.ToPid);
            if (c != 0) return c;
            c = x.FromId.CompareTo(y.FromId);
            return c != 0 ? c : x.ToId.CompareTo(y.ToId);
        }

        // Keep top 2 candidates per 6m sub-zone pair and sort globally (high drop skips first, then shorter EffectiveAirTime)
        var shortlisted = new List<SprintSkipCandidate>();
        foreach (var kv in pairCandDict)
        {
            kv.Value.Sort(CompareSprintSkipCandidates);
            int take = Math.Min(2, kv.Value.Count);
            for (int i = 0; i < take; i++)
                shortlisted.Add(kv.Value[i]);
        }
        shortlisted.Sort(CompareSprintSkipCandidates);

        var acceptedByPair = new Dictionary<(int pFrom, int pTo), List<JumpEdge>>();
        var scratchArc = new List<Vector3>(32);
        const int maxTotalAttempts = 180;
        const int maxAcceptedPerPair = 4;
        int attempts = 0;

        float sprintAccel = sim.GetGroundAcceleration(SpeedMode.Sprint);
        float sprintVTrig = MathF.Max(0f, FfxivPhysicsConstants.SprintSpeed - sprintAccel * FfxivPhysicsConstants.JumpStartupDelay);
        float sprintFullRunway = sprintAccel > 0f
            ? (sprintVTrig * sprintVTrig) / (2f * sprintAccel) + 0.14f
            : 1.05f;
        float jumpRunwayBack = MathF.Max(1.05f, sprintFullRunway);
        Span<Vector3> fallbackTrigs = stackalloc Vector3[2];

        for (int i = 0; i < shortlisted.Count && attempts < maxTotalAttempts; i++)
        {
            var cand = shortlisted[i];
            var pairKey = (cand.FromPid, cand.ToPid);
            acceptedByPair.TryGetValue(pairKey, out var pairAccepted);
            if (pairAccepted != null && pairAccepted.Count >= maxAcceptedPerPair)
                continue;

            var a = graph.Nodes[cand.FromId];
            var b = graph.Nodes[cand.ToId];
            if (!HasCandidateParabolicClearance(scene, a, b, cand.DistXZ, cand.JumpFlightTime))
                continue;

            Vector2 deltaXZ = new(b.Position.X - a.Position.X, b.Position.Z - a.Position.Z);
            if (deltaXZ.LengthSquared() < 1e-6f)
                continue;
            Vector2 dirXZ = Vector2.Normalize(deltaXZ);
            float heading = MathF.Atan2(dirXZ.X, dirXZ.Y);
            float cutoff = (pairAccepted != null && pairAccepted.Count >= maxAcceptedPerPair) ? pairAccepted[^1].Cost : float.PositiveInfinity;

            void RecordAccepted(JumpEdge edge)
            {
                if (edge.FailureProbability > ContinuousJumpRiskModel.AutoPilotMaxFailureProb)
                    return;
                if (pairAccepted == null)
                {
                    pairAccepted = new List<JumpEdge>(maxAcceptedPerPair);
                    acceptedByPair[pairKey] = pairAccepted;
                }
                int ins = 0;
                while (ins < pairAccepted.Count && pairAccepted[ins].Cost <= edge.Cost)
                    ins++;
                if (ins < maxAcceptedPerPair)
                {
                    pairAccepted.Insert(ins, edge);
                    if (pairAccepted.Count > maxAcceptedPerPair)
                        pairAccepted.RemoveAt(maxAcceptedPerPair);
                }
            }

            if (a.IsBoundary && cand.Dy <= -0.65f && attempts < maxTotalAttempts)
            {
                Vector3 dropRw = a.Position;
                ReadOnlySpan<float> dropBackDists = [1.20f, 0.90f, 0.65f];
                for (int dbi = 0; dbi < dropBackDists.Length; dbi++)
                {
                    Vector2 backXZ = new(a.Position.X - dirXZ.X * dropBackDists[dbi], a.Position.Z - dirXZ.Y * dropBackDists[dbi]);
                    if (TraceWalkableRunway(scene, graph, a, a.Position, backXZ, sim, out Vector3 snappedDropRw))
                    {
                        dropRw = snappedDropRw;
                        break;
                    }
                }

                attempts++;
                var dropEdge = ValidateSimulatedManeuver(
                    scene,
                    graph,
                    a,
                    b,
                    JumpEdgeKind.DropOff,
                    SpeedMode.Sprint,
                    runwayStart: dropRw,
                    takeoffTriggerPos: dropRw,
                    dirXZ,
                    heading,
                    sim,
                    options,
                    standDuringStartup: false,
                    maxAcceptableCost: cutoff,
                    scratchArc: scratchArc,
                    runwayAlreadyValidated: true);
                if (dropEdge != null)
                {
                    RecordAccepted(dropEdge);
                    cutoff = (pairAccepted != null && pairAccepted.Count >= maxAcceptedPerPair) ? pairAccepted[^1].Cost : float.PositiveInfinity;
                }
            }

            if (attempts < maxTotalAttempts)
            {
                Vector3 trigPos = a.Position;
                Vector2 trigPlusXZ = new(a.Position.X - dirXZ.X * (sprintStartup + 0.06f), a.Position.Z - dirXZ.Y * (sprintStartup + 0.06f));
                Vector2 trigExactXZ = new(a.Position.X - dirXZ.X * sprintStartup, a.Position.Z - dirXZ.Y * sprintStartup);
                if (TraceWalkableRunway(scene, graph, a, a.Position, trigPlusXZ, sim, out Vector3 snappedPlus))
                    trigPos = snappedPlus;
                else if (TraceWalkableRunway(scene, graph, a, a.Position, trigExactXZ, sim, out Vector3 snappedExact))
                    trigPos = snappedExact;

                Vector3 rwPos = FindMaxWalkableBackRunway(scene, graph, a, trigPos, dirXZ, jumpRunwayBack, sim);

                attempts++;
                var jumpEdge = ValidateSimulatedManeuver(
                    scene,
                    graph,
                    a,
                    b,
                    JumpEdgeKind.Jump,
                    SpeedMode.Sprint,
                    runwayStart: rwPos,
                    takeoffTriggerPos: trigPos,
                    dirXZ,
                    heading,
                    sim,
                    options,
                    standDuringStartup: false,
                    maxAcceptableCost: cutoff,
                    scratchArc: scratchArc,
                    runwayAlreadyValidated: true);

                if (jumpEdge == null && attempts < maxTotalAttempts)
                {
                    float midBack = MathF.Max(0.18f, sprintStartup * 0.45f);
                    Vector2 trigMidXZ = new(a.Position.X - dirXZ.X * midBack, a.Position.Z - dirXZ.Y * midBack);
                    int fallbackCount = 0;
                    if (TraceWalkableRunway(scene, graph, a, a.Position, trigMidXZ, sim, out Vector3 snappedMid))
                        fallbackTrigs[fallbackCount++] = snappedMid;
                    fallbackTrigs[fallbackCount++] = a.Position;

                    Vector3 lastTrig = trigPos;
                    for (int fi = 0; fi < fallbackCount && jumpEdge == null && attempts < maxTotalAttempts; fi++)
                    {
                        Vector3 candTrig = fallbackTrigs[fi];
                        float dTrigSq = (candTrig.X - lastTrig.X) * (candTrig.X - lastTrig.X) +
                                        (candTrig.Z - lastTrig.Z) * (candTrig.Z - lastTrig.Z);
                        if (dTrigSq < 0.04f * 0.04f)
                            continue;
                        lastTrig = candTrig;

                        Vector3 fbRwPos = FindMaxWalkableBackRunway(scene, graph, a, candTrig, dirXZ, jumpRunwayBack, sim);
                        attempts++;
                        jumpEdge = ValidateSimulatedManeuver(
                            scene,
                            graph,
                            a,
                            b,
                            JumpEdgeKind.Jump,
                            SpeedMode.Sprint,
                            runwayStart: fbRwPos,
                            takeoffTriggerPos: candTrig,
                            dirXZ,
                            heading,
                            sim,
                            options,
                            standDuringStartup: false,
                            maxAcceptableCost: cutoff,
                            scratchArc: scratchArc,
                            runwayAlreadyValidated: true);
                    }
                }

                if (jumpEdge != null)
                    RecordAccepted(jumpEdge);
            }
        }

        var orderedPairs = new List<((int pFrom, int pTo) Key, List<JumpEdge> Edges)>(acceptedByPair.Count);
        foreach (var kv in acceptedByPair)
            orderedPairs.Add((kv.Key, kv.Value));
        orderedPairs.Sort((x, y) =>
        {
            int c = x.Key.pFrom.CompareTo(y.Key.pFrom);
            return c != 0 ? c : x.Key.pTo.CompareTo(y.Key.pTo);
        });

        foreach (var (_, edges) in orderedPairs)
        {
            foreach (var edge in edges)
                adj[edge.FromNodeId].Add(edge);
        }
    }

    private static void BuildMoonsporeBoostEdges(
        CourseScene scene,
        SurfaceGraph graph,
        List<List<JumpEdge>> adj,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        HashSet<int> normalVisitedPlatforms,
        Dictionary<int, List<int>> updraftPlatformLinks)
    {
        var nearbyBuf = new List<int>(64);
        var hubCenters = new List<(int Pid, Vector3 PadPos)>();
        var seenHubPids = new HashSet<int>();

        foreach (var pad in scene.SpeedBoosts)
        {
            float queryR = MathF.Max(1.2f, pad.TriggerRadius);
            float maxDistSq = MathF.Max(0.8f, pad.TriggerRadius - 0.3f);
            maxDistSq *= maxDistSq;

            graph.QueryNearbyNodes(pad.TriggerPosition, queryR + 1.0f, nearbyBuf);
            foreach (int nid in nearbyBuf)
            {
                var node = graph.Nodes[nid];
                if (node.PlatformId < 0)
                    continue;
                if (MathF.Abs(node.Position.Y - pad.TriggerPosition.Y) > 0.65f)
                    continue;
                float dx = node.Position.X - pad.TriggerPosition.X;
                float dz = node.Position.Z - pad.TriggerPosition.Z;
                if (dx * dx + dz * dz <= maxDistSq && seenHubPids.Add(node.PlatformId))
                    hubCenters.Add((node.PlatformId, pad.TriggerPosition));
            }
        }

        if (hubCenters.Count == 0)
            return;

        var moonVisited = new HashSet<int>();
        var waveQueue = new Queue<(int Pid, Vector3 PadPos)>();
        foreach (var hc in hubCenters)
        {
            if (moonVisited.Add(hc.Pid))
                waveQueue.Enqueue(hc);
        }

        const int MaxMoonsporeWaves = 8;
        const int MaxNormalExpansions = 24;
        int normalExpandedCount = 0;

        for (int wave = 0; wave < MaxMoonsporeWaves && waveQueue.Count > 0; wave++)
        {
            var waveList = new List<(int Pid, Vector3 PadPos)>();
            while (waveQueue.Count > 0)
                waveList.Add(waveQueue.Dequeue());

            var candLists = new Dictionary<(int pFrom, int pTo), (Vector3 PadPos, List<JumpCandidate> List)>();
            object lockObj = new();

            Parallel.ForEach(
                waveList,
                () => new List<int>(64),
                (item, _, localNearby) =>
                {
                    if (!graph.PlatformAnchors.TryGetValue(item.Pid, out var pAnchors) || pAnchors.Count == 0)
                        return localNearby;

                    var padPos = item.PadPos;
                    foreach (int aId in pAnchors)
                    {
                        var a = graph.Nodes[aId];
                        if (a.IsGoalZone)
                            continue;

                        graph.QueryNearbyAnchors(a.Position, 14.0f, localNearby);
                        foreach (int bId in localNearby)
                        {
                            if (bId == aId)
                                continue;

                            var b = graph.Nodes[bId];
                            if (b.PlatformId == a.PlatformId || b.PlatformId < 0)
                                continue;

                            float bDxPad = b.Position.X - padPos.X;
                            float bDzPad = b.Position.Z - padPos.Z;
                            if (bDxPad * bDxPad + bDzPad * bDzPad > 110f * 110f ||
                                b.Position.Y < padPos.Y - 12.0f ||
                                b.Position.Y > padPos.Y + 46.0f)
                            {
                                continue;
                            }

                            float dy = b.Position.Y - a.Position.Y;
                            if (dy > options.MaxJumpUpDeltaY + 0.42f || dy < -14.0f)
                                continue;

                            float dx = b.Position.X - a.Position.X;
                            float dz = b.Position.Z - a.Position.Z;
                            float distXZ = MathF.Sqrt(dx * dx + dz * dz);
                            if (distXZ < 0.85f || distXZ > 13.5f)
                                continue;

                            float effDy = dy > 0f ? MathF.Max(0f, dy - 0.36f) : dy;
                            float? flightTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy);
                            if (!flightTime.HasValue)
                                continue;

                            float moonReach = FfxivPhysicsConstants.MoonsporeSpeed * (flightTime.Value + FfxivPhysicsConstants.JumpStartupDelay) + options.LandingToleranceXZ + 0.65f;
                            if (distXZ < 1.20f || distXZ > moonReach)
                                continue;

                            bool cleanLandEst = !b.IsBoundary || b.IsNarrowBeam || b.IsGoalZone;
                            var cand = new JumpCandidate(aId, bId, a.PlatformId, b.PlatformId, distXZ, flightTime.Value, false, false, cleanLandEst, b.IsGoalZone);
                            var pairKey = (a.PlatformId, b.PlatformId);
                            lock (lockObj)
                            {
                                if (!candLists.TryGetValue(pairKey, out var entry))
                                {
                                    entry = (padPos, []);
                                    candLists[pairKey] = entry;
                                }
                                entry.List.Add(cand);
                            }
                        }
                    }

                    return localNearby;
                },
                _ => { });

            if (candLists.Count == 0)
                break;

            var sortedPairs = new List<(int pFrom, int pTo, Vector3 PadPos, List<JumpCandidate> List)>(candLists.Count);
            foreach (var kv in candLists)
                sortedPairs.Add((kv.Key.pFrom, kv.Key.pTo, kv.Value.PadPos, kv.Value.List));
            sortedPairs.Sort((x, y) =>
            {
                int c = x.pFrom.CompareTo(y.pFrom);
                return c != 0 ? c : x.pTo.CompareTo(y.pTo);
            });

            var verifiedBag = new ConcurrentBag<(JumpEdge Edge, Vector3 PadPos)>();
            Parallel.ForEach(
                sortedPairs,
                () => new List<Vector3>(32),
                (group, _, scratchArc) =>
                {
                    group.List.Sort(CompareCandidates);
                    var bestEdges = new List<JumpEdge>(6);
                    int attempts = 0;
                    int zeroEdgeAttempts = 0;
                    int limit = Math.Min(group.List.Count, 28);

                    for (int i = 0; i < limit; i++)
                    {
                        if (attempts >= 18 || (bestEdges.Count == 0 && zeroEdgeAttempts >= 12))
                            break;
                        if (bestEdges.Count >= 6 && bestEdges[^1].Cost <= group.List[i].FlightTime + 2.2f)
                            break;

                        var cand = group.List[i];
                        var a = graph.Nodes[cand.FromId];
                        var b = graph.Nodes[cand.ToId];
                        if (!HasParabolicRayClearance(scene.Collision, a.Position, b.Position, cand.FlightTime, isDropOff: false))
                            continue;

                        float cutoff = bestEdges.Count >= 6 ? bestEdges[^1].Cost : float.PositiveInfinity;
                        var edge = TryCreateMoonsporeJumpEdge(scene, graph, a, b, sim, options, scratchArc, cutoff);
                        attempts++;
                        if (bestEdges.Count == 0)
                            zeroEdgeAttempts++;

                        if (edge != null)
                        {
                            int ins = 0;
                            while (ins < bestEdges.Count && bestEdges[ins].Cost <= edge.Cost)
                                ins++;
                            if (ins < 6)
                            {
                                bestEdges.Insert(ins, edge);
                                if (bestEdges.Count > 6)
                                    bestEdges.RemoveAt(6);
                            }
                        }
                    }

                    foreach (var edge in bestEdges)
                        verifiedBag.Add((edge, group.PadPos));

                    return scratchArc;
                },
                _ => { });

            var sortedVerified = new List<(JumpEdge Edge, Vector3 PadPos)>(verifiedBag);
            sortedVerified.Sort((x, y) =>
            {
                int c = x.Edge.Cost.CompareTo(y.Edge.Cost);
                if (c != 0) return c;
                c = x.Edge.FromNodeId.CompareTo(y.Edge.FromNodeId);
                return c != 0 ? c : x.Edge.ToNodeId.CompareTo(y.Edge.ToNodeId);
            });

            var newlyReached = new Queue<(int Pid, Vector3 PadPos)>();
            foreach (var (edge, padPos) in sortedVerified)
            {
                adj[edge.FromNodeId].Add(edge);
                int toPid = graph.Nodes[edge.ToNodeId].PlatformId;
                if (toPid >= 0 && moonVisited.Add(toPid))
                {
                    waveQueue.Enqueue((toPid, padPos));
                    if (!normalVisitedPlatforms.Contains(toPid))
                        newlyReached.Enqueue((toPid, padPos));
                }
            }

            // Connect newly discovered Moonspore landings to neighboring platforms via normal Jog/DropOff edges
            while (newlyReached.Count > 0 && normalExpandedCount < MaxNormalExpansions)
            {
                var (nPid, padPos) = newlyReached.Dequeue();
                if (!normalVisitedPlatforms.Add(nPid))
                    continue;
                normalExpandedCount++;

                var linked = ExpandFromPlatform(scene, graph, adj, nPid, sim, options);
                foreach (int lPid in linked)
                {
                    if (moonVisited.Add(lPid))
                        waveQueue.Enqueue((lPid, padPos));
                    if (!normalVisitedPlatforms.Contains(lPid))
                        newlyReached.Enqueue((lPid, padPos));
                }
                if (updraftPlatformLinks.TryGetValue(nPid, out var uDests))
                {
                    foreach (int uPid in uDests)
                    {
                        if (!normalVisitedPlatforms.Contains(uPid))
                            newlyReached.Enqueue((uPid, padPos));
                    }
                }
            }
        }
    }

    /// <summary>
    /// On-the-fly fallback: evaluates outgoing jumps/drop-offs from a previously unexpanded or isolated platform.
    /// </summary>
    public static List<int> ExpandFromPlatform(
        CourseScene scene,
        SurfaceGraph graph,
        List<List<JumpEdge>> adj,
        int platformId,
        CharacterPhysicsSimulator? sim = null,
        JumpPlannerOptions? options = null)
    {
        var linkedPlatforms = new List<int>();
        if (platformId < 0)
            return linkedPlatforms;

        sim ??= new CharacterPhysicsSimulator();
        options ??= new JumpPlannerOptions();

        IReadOnlyList<int>? sourceIds = null;
        if (graph.PlatformAnchors.TryGetValue(platformId, out var pAnchors) && pAnchors.Count > 0)
            sourceIds = pAnchors;
        else if (graph.PlatformNodes.TryGetValue(platformId, out var pNodes) && pNodes.Count > 0)
            sourceIds = pNodes;

        if (sourceIds == null || sourceIds.Count == 0)
            return linkedPlatforms;

        var batchEdges = EvaluateAnchorsParallel(scene, graph, sourceIds, sim, options);
        var addedTargets = new HashSet<int>();
        foreach (var edge in batchEdges)
        {
            var outList = adj[edge.FromNodeId];
            bool duplicate = false;
            for (int i = 0; i < outList.Count; i++)
            {
                if (outList[i].ToNodeId == edge.ToNodeId)
                {
                    duplicate = true;
                    break;
                }
            }
            if (duplicate)
                continue;

            outList.Add(edge);
            int targetPid = graph.Nodes[edge.ToNodeId].PlatformId;
            if (targetPid >= 0 && targetPid != platformId && addedTargets.Add(targetPid))
                linkedPlatforms.Add(targetPid);
        }

        return linkedPlatforms;
    }
}
