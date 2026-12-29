using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using System.Text.Json.Serialization;
using System.Threading.Tasks;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Planning;

public sealed record MacroPoiSlot(
    int SlotIndex,
    uint InstanceId,
    string Label,
    float[] Position,
    float[] Scale,
    bool HasFloorAnchor,
    bool ReachableFromStart,
    bool CanReachGoal,
    string Reason)
{
    [JsonIgnore]
    public Vector3 PositionVec => new(Position[0], Position[1], Position[2]);

    [JsonIgnore]
    public bool IsReachable => ReachableFromStart && CanReachGoal;
}

public sealed record MacroJumpData(
    int FromNodeId,
    int ToNodeId,
    JumpEdgeKind Kind,
    SpeedMode Speed,
    float[] RunwayStart,
    float[] TakeoffPoint,
    float[] LandingPoint,
    float HeadingRad,
    float Cost,
    List<float[]> ArcPoints,
    bool StandDuringStartup = false,
    bool SupportsRolling = false,
    bool RequiresPrecisionAlign = false,
    float PhysicalSeconds = 0f,
    float GuideCost = 0f,
    float FailureProbability = 0f,
    float TargetLiftoffSpeed = 0f,
    float MinLiftoffSpeed = 0f,
    float MaxLiftoffSpeed = 0f,
    float FlightTimeNom = 0f,
    float LandMarginFront = 0f,
    float LandMarginBack = 0f,
    float SafeLateralHalfWidth = 0f,
    float[]? LipOrigin = null)
{
    public static MacroJumpData FromJumpEdge(JumpEdge e) => new(
        e.FromNodeId,
        e.ToNodeId,
        e.Kind,
        e.Speed,
        [e.RunwayStart.X, e.RunwayStart.Y, e.RunwayStart.Z],
        [e.TakeoffPoint.X, e.TakeoffPoint.Y, e.TakeoffPoint.Z],
        [e.LandingPoint.X, e.LandingPoint.Y, e.LandingPoint.Z],
        e.HeadingRad,
        e.Cost,
        e.ArcPoints.ConvertAll(p => new[] { p.X, p.Y, p.Z }),
        e.StandDuringStartup,
        e.SupportsRolling,
        e.RequiresPrecisionAlign,
        e.PhysicalSeconds,
        e.GuideCost,
        e.FailureProbability,
        e.TargetLiftoffSpeed,
        e.MinLiftoffSpeed,
        e.MaxLiftoffSpeed,
        e.FlightTimeNom,
        e.LandMarginFront,
        e.LandMarginBack,
        e.SafeLateralHalfWidth,
        e.LipOrigin != default ? [e.LipOrigin.X, e.LipOrigin.Y, e.LipOrigin.Z] : null);

    public JumpEdge ToJumpEdge() => new()
    {
        FromNodeId = FromNodeId,
        ToNodeId = ToNodeId,
        Kind = Kind,
        Speed = Speed,
        RunwayStart = new Vector3(RunwayStart[0], RunwayStart[1], RunwayStart[2]),
        TakeoffPoint = new Vector3(TakeoffPoint[0], TakeoffPoint[1], TakeoffPoint[2]),
        LandingPoint = new Vector3(LandingPoint[0], LandingPoint[1], LandingPoint[2]),
        HeadingRad = HeadingRad,
        Cost = Cost,
        ArcPoints = ArcPoints.ConvertAll(p => new Vector3(p[0], p[1], p[2])),
        StandDuringStartup = StandDuringStartup,
        SupportsRolling = SupportsRolling,
        RequiresPrecisionAlign = RequiresPrecisionAlign,
        PhysicalSeconds = PhysicalSeconds,
        GuideCost = GuideCost,
        FailureProbability = FailureProbability,
        TargetLiftoffSpeed = TargetLiftoffSpeed,
        MinLiftoffSpeed = MinLiftoffSpeed,
        MaxLiftoffSpeed = MaxLiftoffSpeed,
        FlightTimeNom = FlightTimeNom,
        LandMarginFront = LandMarginFront,
        LandMarginBack = LandMarginBack,
        SafeLateralHalfWidth = SafeLateralHalfWidth,
        LipOrigin = LipOrigin != null && LipOrigin.Length == 3
            ? new Vector3(LipOrigin[0], LipOrigin[1], LipOrigin[2])
            : default
    };
}

public sealed record MacroSegmentData(
    RouteSegmentKind Kind,
    List<float[]> Waypoints,
    MacroJumpData? Maneuver,
    float EstimatedSeconds)
{
    public static MacroSegmentData FromRouteSegment(RouteSegment seg) => new(
        seg.Kind,
        seg.Waypoints.ConvertAll(p => new[] { p.X, p.Y, p.Z }),
        seg.Maneuver != null ? MacroJumpData.FromJumpEdge(seg.Maneuver) : null,
        seg.EstimatedSeconds);

    public RouteSegment ToRouteSegment() => new()
    {
        Kind = Kind,
        Waypoints = Waypoints.ConvertAll(p => new Vector3(p[0], p[1], p[2])),
        Maneuver = Maneuver?.ToJumpEdge(),
        EstimatedSeconds = EstimatedSeconds
    };
}

/// <summary>
/// Precomputed shortest valid route leg between two Macro POIs (0 = Start, 1..N = Trophy slot i-1, N+1 = Goal).
/// </summary>
public sealed record MacroPoiLeg(
    int FromPoi,
    int ToPoi,
    float EstimatedSeconds,
    List<MacroSegmentData> Segments);

public sealed record RecoveryPlatformNode(
    int PlatformId,
    float[] Center,
    float RadiusXZ,
    float MinY,
    float MaxY,
    int NearestPoi)
{
    [JsonIgnore]
    public Vector3 CenterVec => new(Center[0], Center[1], Center[2]);
}

public sealed record RecoveryPlatformEdge(
    int FromPlatformId,
    int ToPlatformId,
    float Cost,
    MacroJumpData? Jump = null,
    List<float[]>? WalkWaypoints = null);

public sealed record MacroBakeMetrics(
    int TotalTriangles,
    int WalkableTriangles,
    int SurfaceNodes,
    int Platforms,
    int Anchors,
    int JumpEdges,
    int ReachableTrophies,
    int TotalTrophies,
    bool GoalReachable,
    long BakeMs);

public sealed record MacroLegSpan(
    int FromPoi,
    int ToPoi,
    int StartSegmentIndex,
    int SegmentCount,
    float EstimatedSeconds);

public sealed record MacroSolveResult(
    PlannedRoute Route,
    List<int> RequestedSlots,
    List<int> PlannedSlots,
    int SkippedSlots,
    double SolveMicroseconds,
    List<MacroLegSpan>? LegSpans = null);

/// <summary>
/// Offline-baked 18x18 Macro POI routing table for a fixed Leap of Faith course preset.
/// Enables sub-millisecond optimal tour resolution for any runtime server-spawned trophy subset.
/// </summary>
public sealed class MacroPoiTable
{
    public required string Name { get; init; }
    public required uint TerritoryId { get; init; }
    public required string VariantCode { get; init; }
    public MovementProfile Profile { get; init; } = MovementProfile.Jog;
    public required float[] StartPosition { get; init; }
    public required float[] GoalPosition { get; init; }
    public required float[] GoalScale { get; init; }
    public required float[] GoalFloorPosition { get; init; }
    public required int UpdraftCount { get; init; }
    public required List<MacroPoiSlot> Slots { get; init; }
    public required List<MacroPoiLeg> Legs { get; init; }
    public required MacroBakeMetrics Metrics { get; init; }
    public List<RecoveryPlatformNode> RecoveryNodes { get; init; } = [];
    public List<RecoveryPlatformEdge> RecoveryEdges { get; init; } = [];

    [JsonIgnore]
    public int GoalPoiIndex => Slots.Count + 1;

    [JsonIgnore]
    public Vector3 StartVec => new(StartPosition[0], StartPosition[1], StartPosition[2]);

    [JsonIgnore]
    public Vector3 GoalVec => new(GoalPosition[0], GoalPosition[1], GoalPosition[2]);

    [JsonIgnore]
    public Vector3 GoalFloorVec => new(GoalFloorPosition[0], GoalFloorPosition[1], GoalFloorPosition[2]);

    private Dictionary<(int FromPoi, int ToPoi), MacroPoiLeg>? _legIndex;
    private CoarsenedPortalGraph? _portalGraph;
    private readonly object _portalLock = new();
    private bool? _hasSprintSkips;

    [JsonIgnore]
    public bool HasConditionalSprintSkips =>
        _hasSprintSkips ??= RecoveryEdges.Any(e => e.Jump is { Speed: SpeedMode.Sprint });

    public CoarsenedPortalGraph GetOrBuildPortalGraph()
    {
        if (_portalGraph != null)
            return _portalGraph;
        lock (_portalLock)
        {
            _portalGraph ??= CoarsenedPortalGraph.BuildFromMacroTable(this);
            return _portalGraph;
        }
    }

    public void SaveJson(string path, bool indented = false)
    {
        string? dir = Path.GetDirectoryName(Path.GetFullPath(path));
        if (!string.IsNullOrEmpty(dir))
            Directory.CreateDirectory(dir);

        var opts = indented ? IndentedJsonOpts : CompactJsonOpts;
        File.WriteAllText(path, JsonSerializer.Serialize(this, opts));
    }

    public static MacroPoiTable LoadJson(string path)
    {
        string json = File.ReadAllText(path);
        var table = JsonSerializer.Deserialize<MacroPoiTable>(json, CompactJsonOpts)
                    ?? throw new InvalidDataException($"Failed to deserialize MacroPoiTable from '{path}'.");
        table.EnsureIndex();
        return table;
    }

    internal void EnsureIndex()
    {
        if (_legIndex != null)
            return;

        var idx = new Dictionary<(int, int), MacroPoiLeg>(Legs.Count);
        foreach (var leg in Legs)
            idx[(leg.FromPoi, leg.ToPoi)] = leg;
        _legIndex = idx;
    }

    public bool TryGetLeg(int fromPoi, int toPoi, out MacroPoiLeg? leg)
    {
        EnsureIndex();
        return _legIndex!.TryGetValue((fromPoi, toPoi), out leg);
    }

    /// <summary>
    /// Solves the optimal visit order and full maneuver sequence for a runtime subset of active 0-based trophy slots.
    /// When no active slots are requested (or reachable), returns the direct linear Start -> Goal route.
    /// </summary>
    public MacroSolveResult SolveSubset(IReadOnlyList<int> activeSlotIndices) =>
        SolveSubsetFromPoi(0, activeSlotIndices);

    /// <summary>
    /// Fast platform-level Dijkstra recovery from any reachable non-POI intermediate platform
    /// to the nearest uncollected trophy / Goal / Start POI anchor.
    /// </summary>
    public bool TryBuildPlatformRecoveryRoute(
        Vector3 playerPos,
        IReadOnlyList<int> remainingSlotIndices,
        out PlannedRoute? recoveryRoute,
        out int startPlatformId,
        out int targetPoi)
    {
        recoveryRoute = null;
        startPlatformId = -1;
        targetPoi = -1;
        if (RecoveryNodes.Count == 0)
            return false;

        int bestNodeIdx = -1;
        float bestVertErr = float.MaxValue;
        float bestHorizErr = float.MaxValue;
        for (int i = 0; i < RecoveryNodes.Count; i++)
        {
            var rn = RecoveryNodes[i];
            if (playerPos.Y < rn.MinY - 0.85f || playerPos.Y > rn.MaxY + 1.15f)
                continue;
            float dx = playerPos.X - rn.Center[0];
            float dz = playerPos.Z - rn.Center[2];
            float dXZ = MathF.Sqrt(dx * dx + dz * dz);
            if (dXZ > rn.RadiusXZ + 1.5f)
                continue;
            float vErr = MathF.Max(0f, MathF.Max(rn.MinY - playerPos.Y, playerPos.Y - rn.MaxY));
            if (vErr < bestVertErr - 0.05f || (MathF.Abs(vErr - bestVertErr) <= 0.05f && dXZ < bestHorizErr))
            {
                bestVertErr = vErr;
                bestHorizErr = dXZ;
                bestNodeIdx = i;
            }
        }
        if (bestNodeIdx < 0)
            return false;

        var startNode = RecoveryNodes[bestNodeIdx];
        startPlatformId = startNode.PlatformId;

        var allowedPois = new HashSet<int> { 0 };
        if (remainingSlotIndices.Count == 0)
            allowedPois.Add(GoalPoiIndex);
        for (int i = 0; i < remainingSlotIndices.Count; i++)
            allowedPois.Add(remainingSlotIndices[i] + 1);

        // Primary safe recovery: solve directly on the surface-verified CoarsenedPortalGraph (zero unvalidated Euclidean chords!)
        var defaultTimeline = Profile == MovementProfile.Run
            ? new PlayerSpeedTimeline(HasJog: false, HasSprint: false, SprintRemainingSec: 0f, CanUseSprint: false, SprintCooldownRemainingSec: 60f, AllowAutonomousSprint: false)
            : PlayerSpeedTimeline.DefaultJog;
        if (GetOrBuildPortalGraph().TrySolveDynamicRoute(
                playerPos,
                playerHeadingRad: 0f,
                remainingSlotIndices,
                in defaultTimeline,
                blacklist: null,
                out PlannedRoute portalRecRoute,
                out var portalSpans,
                out _) &&
            portalRecRoute.GoalReachable &&
            portalRecRoute.Segments.Count > 0)
        {
            targetPoi = portalSpans.Count > 0 ? portalSpans[0].ToPoi : GoalPoiIndex;
            recoveryRoute = portalRecRoute;
            return true;
        }

        // Strict micro-seam fallback (only permits straight stitch when <= 0.60y XZ and <= MaxStepHeight Y — never 4.5y across cliffs!)
        const float MaxSafeMicroStitchXZ = 0.60f;
        float maxSafeStitchY = FfxivPhysicsConstants.MaxStepHeight + 0.04f;

        if (startNode.NearestPoi >= 0 && allowedPois.Contains(startNode.NearestPoi))
        {
            targetPoi = startNode.NearestPoi;
            if (targetPoi == GoalPoiIndex)
            {
                float dGoalXZ = MathF.Sqrt((GoalFloorVec.X - playerPos.X) * (GoalFloorVec.X - playerPos.X) + (GoalFloorVec.Z - playerPos.Z) * (GoalFloorVec.Z - playerPos.Z));
                if (dGoalXZ <= MaxSafeMicroStitchXZ + 0.90f && MathF.Abs(playerPos.Y - GoalFloorVec.Y) <= maxSafeStitchY)
                {
                    float dGoal = Vector3.Distance(playerPos, GoalFloorVec);
                    float gSec = dGoal / MathF.Max(1.0f, CharacterPhysicsSimulator.GetBaseCruiseSpeed(Profile));
                    recoveryRoute = new PlannedRoute
                    {
                        GoalReachable = true,
                        Segments = [new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [playerPos, GoalFloorVec], EstimatedSeconds = gSec }],
                        TotalEstimatedSeconds = gSec
                    };
                    return true;
                }
            }
            else
            {
                bool isUncollectedTrophy = targetPoi >= 1 &&
                                           targetPoi <= Slots.Count &&
                                           remainingSlotIndices.Contains(targetPoi - 1);
                var directTail = SolveSubsetFromPoi(targetPoi, remainingSlotIndices).Route;
                if (directTail.GoalReachable && directTail.Segments.Count > 0)
                {
                    Vector3 firstPt = directTail.Segments[0].Waypoints.Count > 0
                        ? directTail.Segments[0].Waypoints[0]
                        : (directTail.Segments[0].Maneuver?.RunwayStart ?? playerPos);
                    if (isUncollectedTrophy)
                    {
                        Vector3 trophyPos = Slots[targetPoi - 1].PositionVec;
                        float dTrophyXZ = MathF.Sqrt((trophyPos.X - playerPos.X) * (trophyPos.X - playerPos.X) + (trophyPos.Z - playerPos.Z) * (trophyPos.Z - playerPos.Z));
                        float dTrophyToFirstXZ = MathF.Sqrt((firstPt.X - trophyPos.X) * (firstPt.X - trophyPos.X) + (firstPt.Z - trophyPos.Z) * (firstPt.Z - trophyPos.Z));
                        if (MathF.Abs(trophyPos.Y - playerPos.Y) <= maxSafeStitchY &&
                            dTrophyXZ <= MaxSafeMicroStitchXZ &&
                            MathF.Abs(firstPt.Y - trophyPos.Y) <= maxSafeStitchY &&
                            dTrophyToFirstXZ <= MaxSafeMicroStitchXZ)
                        {
                            var directSegs = new List<RouteSegment>();
                            float dSpeed = MathF.Max(1.0f, CharacterPhysicsSimulator.GetBaseCruiseSpeed(Profile));
                            float dEst = 0f;
                            if (dTrophyXZ > 0.15f)
                            {
                                float wSec = Vector3.Distance(playerPos, trophyPos) / dSpeed;
                                directSegs.Add(new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [playerPos, trophyPos], EstimatedSeconds = wSec });
                                dEst += wSec;
                            }
                            if (dTrophyToFirstXZ > 0.15f)
                            {
                                float wSec2 = Vector3.Distance(trophyPos, firstPt) / dSpeed;
                                directSegs.Add(new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [trophyPos, firstPt], EstimatedSeconds = wSec2 });
                                dEst += wSec2;
                            }
                            directSegs.AddRange(directTail.Segments);
                            dEst += directTail.TotalEstimatedSeconds;
                            recoveryRoute = new PlannedRoute
                            {
                                GoalReachable = true,
                                Segments = directSegs,
                                TotalEstimatedSeconds = dEst,
                                TrophyOrder = directTail.TrophyOrder,
                                ReachableTrophyIndices = directTail.ReachableTrophyIndices
                            };
                            return true;
                        }
                    }
                    else
                    {
                        float dH = MathF.Sqrt((firstPt.X - playerPos.X) * (firstPt.X - playerPos.X) + (firstPt.Z - playerPos.Z) * (firstPt.Z - playerPos.Z));
                        if (MathF.Abs(firstPt.Y - playerPos.Y) <= maxSafeStitchY && dH <= MaxSafeMicroStitchXZ)
                        {
                            var directSegs = new List<RouteSegment>();
                            float dSpeed = MathF.Max(1.0f, CharacterPhysicsSimulator.GetBaseCruiseSpeed(Profile));
                            float dEst = 0f;
                            if (dH > 0.15f)
                            {
                                float wSec = Vector3.Distance(playerPos, firstPt) / dSpeed;
                                directSegs.Add(new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [playerPos, firstPt], EstimatedSeconds = wSec });
                                dEst += wSec;
                            }
                            directSegs.AddRange(directTail.Segments);
                            dEst += directTail.TotalEstimatedSeconds;
                            recoveryRoute = new PlannedRoute
                            {
                                GoalReachable = true,
                                Segments = directSegs,
                                TotalEstimatedSeconds = dEst,
                                TrophyOrder = directTail.TrophyOrder,
                                ReachableTrophyIndices = directTail.ReachableTrophyIndices
                            };
                            return true;
                        }
                    }
                }
            }
        }

        var nodeByPid = new Dictionary<int, RecoveryPlatformNode>(RecoveryNodes.Count);
        foreach (var rn in RecoveryNodes)
            nodeByPid[rn.PlatformId] = rn;

        var adj = new Dictionary<int, List<RecoveryPlatformEdge>>();
        foreach (var re in RecoveryEdges)
        {
            if (!adj.TryGetValue(re.FromPlatformId, out var list))
            {
                list = [];
                adj[re.FromPlatformId] = list;
            }
            list.Add(re);
        }

        var dist = new Dictionary<int, float> { [startPlatformId] = 0f };
        var prevEdge = new Dictionary<int, RecoveryPlatformEdge>();
        var pq = new PriorityQueue<int, float>();
        pq.Enqueue(startPlatformId, 0f);

        int foundPid = -1;
        while (pq.TryDequeue(out int pid, out float d))
        {
            if (dist.TryGetValue(pid, out float cur) && d > cur)
                continue;

            if (pid != startPlatformId &&
                nodeByPid.TryGetValue(pid, out var pNode) &&
                pNode.NearestPoi >= 0 &&
                allowedPois.Contains(pNode.NearestPoi))
            {
                foundPid = pid;
                targetPoi = pNode.NearestPoi;
                break;
            }

            if (!adj.TryGetValue(pid, out var edges))
                continue;
            for (int i = 0; i < edges.Count; i++)
            {
                var e = edges[i];
                float nd = d + e.Cost;
                if (!dist.TryGetValue(e.ToPlatformId, out float old) || nd < old)
                {
                    dist[e.ToPlatformId] = nd;
                    prevEdge[e.ToPlatformId] = e;
                    pq.Enqueue(e.ToPlatformId, nd);
                }
            }
        }

        if (foundPid < 0 || targetPoi < 0)
            return false;

        var chain = new List<RecoveryPlatformEdge>();
        int walkPid = foundPid;
        while (walkPid != startPlatformId && prevEdge.TryGetValue(walkPid, out var e))
        {
            chain.Add(e);
            walkPid = e.FromPlatformId;
        }
        chain.Reverse();

        var segs = new List<RouteSegment>();
        Vector3 curPos = playerPos;
        float speed = MathF.Max(1.0f, CharacterPhysicsSimulator.GetBaseCruiseSpeed(Profile));
        float estTotal = 0f;

        for (int i = 0; i < chain.Count; i++)
        {
            var re = chain[i];
            if (re.Jump == null)
            {
                if (re.WalkWaypoints == null || re.WalkWaypoints.Count < 2)
                    return false;

                var walkPts = ConvertFloatTriples(re.WalkWaypoints);
                TrimLeadingPolylineToPoint(walkPts, curPos, maxDeltaY: 1.25f);
                if (walkPts.Count == 0)
                    continue;
                if (MathF.Abs(walkPts[0].Y - curPos.Y) > maxSafeStitchY ||
                    Vector2.Distance(new Vector2(curPos.X, curPos.Z), new Vector2(walkPts[0].X, walkPts[0].Z)) > MaxSafeMicroStitchXZ)
                {
                    return false;
                }
                if (Vector3.Distance(curPos, walkPts[0]) > 0.18f)
                    walkPts.Insert(0, curPos);
                AppendWalkPolyline(segs, walkPts, speed, ref estTotal);
                curPos = walkPts[^1];
                continue;
            }

            var je = re.Jump.ToJumpEdge();
            if (re.WalkWaypoints != null && re.WalkWaypoints.Count >= 2)
            {
                var approachPts = ConvertFloatTriples(re.WalkWaypoints);
                TrimLeadingPolylineToPoint(approachPts, curPos, maxDeltaY: maxSafeStitchY);
                if (approachPts.Count > 0)
                {
                    if (MathF.Abs(approachPts[0].Y - curPos.Y) > maxSafeStitchY ||
                        Vector2.Distance(new Vector2(curPos.X, curPos.Z), new Vector2(approachPts[0].X, approachPts[0].Z)) > MaxSafeMicroStitchXZ)
                    {
                        return false;
                    }
                    if (Vector3.Distance(curPos, approachPts[0]) > 0.18f)
                        approachPts.Insert(0, curPos);
                    if (Vector3.Distance(approachPts[^1], je.RunwayStart) > 0.12f)
                    {
                        if (MathF.Abs(je.RunwayStart.Y - approachPts[^1].Y) > maxSafeStitchY ||
                            Vector2.Distance(new Vector2(approachPts[^1].X, approachPts[^1].Z), new Vector2(je.RunwayStart.X, je.RunwayStart.Z)) > MaxSafeMicroStitchXZ)
                        {
                            return false;
                        }
                        approachPts.Add(je.RunwayStart);
                    }
                    AppendWalkPolyline(segs, approachPts, speed, ref estTotal);
                }
            }
            else
            {
                float dToRwXZ = Vector2.Distance(new Vector2(curPos.X, curPos.Z), new Vector2(je.RunwayStart.X, je.RunwayStart.Z));
                if (dToRwXZ > 0.18f)
                {
                    if (dToRwXZ > MaxSafeMicroStitchXZ || MathF.Abs(je.RunwayStart.Y - curPos.Y) > maxSafeStitchY)
                        return false;
                    AppendWalkPolyline(segs, [curPos, je.RunwayStart], speed, ref estTotal);
                }
            }

            var kind = je.Kind switch
            {
                JumpEdgeKind.DropOff => RouteSegmentKind.DropOff,
                JumpEdgeKind.Updraft => RouteSegmentKind.Updraft,
                _ => RouteSegmentKind.Jump
            };
            float jSec = je.PhysicalSeconds > 0f ? je.PhysicalSeconds : je.Cost;
            segs.Add(new RouteSegment { Kind = kind, Maneuver = je, EstimatedSeconds = jSec });
            estTotal += jSec;
            curPos = je.LandingPoint;
        }

        PlannedRoute tailRoute;
        if (targetPoi == GoalPoiIndex)
        {
            if (MathF.Abs(GoalFloorVec.Y - curPos.Y) > 1.35f)
                return false;
            float dGoal = Vector3.Distance(curPos, GoalFloorVec);
            float gSec = dGoal / speed;
            tailRoute = new PlannedRoute
            {
                GoalReachable = true,
                Segments = [new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [curPos, GoalFloorVec], EstimatedSeconds = gSec }],
                TotalEstimatedSeconds = gSec
            };
        }
        else
        {
            tailRoute = SolveSubsetFromPoi(targetPoi, remainingSlotIndices).Route;
            if (!tailRoute.GoalReachable)
                return false;
        }

        if (tailRoute.Segments.Count > 0)
        {
            Vector3 firstTailPt = tailRoute.Segments[0].Waypoints.Count > 0
                ? tailRoute.Segments[0].Waypoints[0]
                : (tailRoute.Segments[0].Maneuver?.RunwayStart ?? curPos);
            bool isUncollectedTargetTrophy = targetPoi >= 1 &&
                                             targetPoi <= Slots.Count &&
                                             remainingSlotIndices.Contains(targetPoi - 1);
            if (isUncollectedTargetTrophy)
            {
                Vector3 trophyPos = Slots[targetPoi - 1].PositionVec;
                float dToTrophyXZ = Vector2.Distance(new Vector2(curPos.X, curPos.Z), new Vector2(trophyPos.X, trophyPos.Z));
                if (dToTrophyXZ > 0.35f)
                {
                    if (dToTrophyXZ > MaxSafeMicroStitchXZ || MathF.Abs(trophyPos.Y - curPos.Y) > maxSafeStitchY)
                        return false;
                    AppendWalkPolyline(segs, [curPos, trophyPos], speed, ref estTotal, allowMerge: false);
                    curPos = trophyPos;
                }
            }

            float dConnXZ = Vector2.Distance(new Vector2(curPos.X, curPos.Z), new Vector2(firstTailPt.X, firstTailPt.Z));
            if (dConnXZ > 0.18f)
            {
                if (dConnXZ > MaxSafeMicroStitchXZ || MathF.Abs(firstTailPt.Y - curPos.Y) > maxSafeStitchY)
                    return false;
                AppendWalkPolyline(segs, [curPos, firstTailPt], speed, ref estTotal, allowMerge: !isUncollectedTargetTrophy);
            }
            segs.AddRange(tailRoute.Segments);
            estTotal += tailRoute.TotalEstimatedSeconds;
        }

        recoveryRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments = segs,
            TotalEstimatedSeconds = estTotal,
            TrophyOrder = tailRoute.TrophyOrder,
            ReachableTrophyIndices = tailRoute.ReachableTrophyIndices
        };
        return true;
    }

    private static List<Vector3> ConvertFloatTriples(List<float[]> triples)
    {
        var pts = new List<Vector3>(triples.Count);
        for (int i = 0; i < triples.Count; i++)
            pts.Add(new Vector3(triples[i][0], triples[i][1], triples[i][2]));
        return pts;
    }

    private static void TrimLeadingPolylineToPoint(List<Vector3> pts, Vector3 curPos, float maxDeltaY) =>
        PolylineGeometry.TrimLeadingPolylineToPoint(pts, curPos, maxDeltaY);

    private static void AppendWalkPolyline(List<RouteSegment> segs, List<Vector3> pts, float speed, ref float estTotal, bool allowMerge = true)
    {
        if (pts.Count < 2)
            return;

        float segLen = 0f;
        for (int i = 0; i + 1 < pts.Count; i++)
            segLen += Vector3.Distance(pts[i], pts[i + 1]);
        float segSec = segLen / MathF.Max(1.0f, speed);

        if (allowMerge && segs.Count > 0 && segs[^1].Kind == RouteSegmentKind.Walk)
        {
            var prev = segs[^1];
            int startIdx = Vector3.Distance(prev.Waypoints[^1], pts[0]) <= 0.12f ? 1 : 0;
            if (startIdx < pts.Count)
            {
                var merged = new List<Vector3>(prev.Waypoints.Count + pts.Count - startIdx);
                merged.AddRange(prev.Waypoints);
                for (int i = startIdx; i < pts.Count; i++)
                    merged.Add(pts[i]);
                segs[^1] = new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = merged,
                    EstimatedSeconds = prev.EstimatedSeconds + segSec
                };
                estTotal += segSec;
            }
            return;
        }

        segs.Add(new RouteSegment
        {
            Kind = RouteSegmentKind.Walk,
            Waypoints = pts,
            EstimatedSeconds = segSec
        });
        estTotal += segSec;
    }

    /// <summary>
    /// Solves the optimal visit order and full maneuver sequence starting from <paramref name="fromPoi"/>
    /// (0 = Start, 1..Slots.Count = 1-based trophy slot) for the requested 0-based active trophy slots.
    /// </summary>
    public MacroSolveResult SolveSubsetFromPoi(int fromPoi, IReadOnlyList<int> activeSlotIndices)
    {
        EnsureIndex();
        if (fromPoi < 0 || fromPoi > Slots.Count)
            throw new ArgumentOutOfRangeException(nameof(fromPoi), $"fromPoi must be in [0, {Slots.Count}].");

        long startStamp = Stopwatch.GetTimestamp();

        var uniqueRequested = new List<int>(activeSlotIndices.Count);
        var seen = new HashSet<int>();
        foreach (int s in activeSlotIndices)
        {
            if (fromPoi >= 1 && s + 1 == fromPoi)
                continue;
            if (s >= 0 && s < Slots.Count && seen.Add(s))
                uniqueRequested.Add(s);
        }

        var diagnostics = new List<TrophyReachabilityDiagnostic>(uniqueRequested.Count);
        var activeReachable = new List<int>(uniqueRequested.Count);
        int goalPoi = GoalPoiIndex;

        foreach (int t in uniqueRequested)
        {
            var slot = Slots[t];
            bool hasLegs = _legIndex!.ContainsKey((fromPoi, t + 1)) && _legIndex.ContainsKey((t + 1, goalPoi));
            diagnostics.Add(new TrophyReachabilityDiagnostic(
                t,
                slot.Label,
                slot.PositionVec,
                slot.HasFloorAnchor,
                slot.ReachableFromStart,
                slot.CanReachGoal,
                slot.Reason));

            if (slot.IsReachable && hasLegs)
                activeReachable.Add(t);
        }

        if (activeReachable.Count == 0)
        {
            if (!_legIndex!.TryGetValue((fromPoi, goalPoi), out var directLeg))
            {
                return new MacroSolveResult(
                    new PlannedRoute { GoalReachable = false, Diagnostics = diagnostics },
                    uniqueRequested,
                    [],
                    uniqueRequested.Count,
                    ElapsedMicroseconds(startStamp),
                    []);
            }

            var directSegments = ExpandLegSegments(directLeg);
            RouteSolver.AppendGoalWalkIn(directSegments, GoalFloorVec);
            var directSpans = new List<MacroLegSpan>(1)
            {
                new(fromPoi, goalPoi, 0, directSegments.Count, directLeg.EstimatedSeconds)
            };
            return new MacroSolveResult(
                new PlannedRoute
                {
                    GoalReachable = true,
                    Diagnostics = diagnostics,
                    Segments = directSegments,
                    TotalEstimatedSeconds = directLeg.EstimatedSeconds
                },
                uniqueRequested,
                [],
                uniqueRequested.Count,
                ElapsedMicroseconds(startStamp),
                directSpans);
        }

        int k = activeReachable.Count;
        var startToT = new float[k];
        var tToT = new float[k, k];
        var tToGoal = new float[Slots.Count];
        Array.Fill(tToGoal, float.PositiveInfinity);

        for (int i = 0; i < k; i++)
        {
            int ti = activeReachable[i];
            startToT[i] = _legIndex!.TryGetValue((fromPoi, ti + 1), out var sLeg)
                ? sLeg.EstimatedSeconds
                : float.PositiveInfinity;
            tToGoal[ti] = _legIndex.TryGetValue((ti + 1, goalPoi), out var gLeg)
                ? gLeg.EstimatedSeconds
                : float.PositiveInfinity;

            for (int j = 0; j < k; j++)
            {
                if (i == j)
                {
                    tToT[i, j] = 0f;
                    continue;
                }
                int tj = activeReachable[j];
                tToT[i, j] = _legIndex.TryGetValue((ti + 1, tj + 1), out var pairLeg)
                    ? pairLeg.EstimatedSeconds
                    : float.PositiveInfinity;
            }
        }

        List<int> localOrder = k <= 16
            ? RouteSolver.SolveHeldKarp(k, startToT, tToT, activeReachable, tToGoal, out float totalCost)
            : RouteSolver.SolveGreedy2Opt(k, startToT, tToT, activeReachable, tToGoal, out totalCost);

        if (localOrder.Count == 0 && k > 0)
            localOrder = RouteSolver.SolveGreedyFallbackSubset(k, startToT, tToT, activeReachable, tToGoal, out totalCost);

        if (localOrder.Count == 0)
        {
            if (_legIndex!.TryGetValue((fromPoi, goalPoi), out var directLeg))
            {
                var directSegments = ExpandLegSegments(directLeg);
                RouteSolver.AppendGoalWalkIn(directSegments, GoalFloorVec);
                var directSpans = new List<MacroLegSpan>(1)
                {
                    new(fromPoi, goalPoi, 0, directSegments.Count, directLeg.EstimatedSeconds)
                };
                return new MacroSolveResult(
                    new PlannedRoute
                    {
                        GoalReachable = true,
                        ReachableTrophyIndices = activeReachable,
                        Diagnostics = diagnostics,
                        Segments = directSegments,
                        TotalEstimatedSeconds = directLeg.EstimatedSeconds
                    },
                    uniqueRequested,
                    [],
                    uniqueRequested.Count,
                    ElapsedMicroseconds(startStamp),
                    directSpans);
            }

            return new MacroSolveResult(
                new PlannedRoute { GoalReachable = false, ReachableTrophyIndices = activeReachable, Diagnostics = diagnostics },
                uniqueRequested,
                [],
                uniqueRequested.Count,
                ElapsedMicroseconds(startStamp),
                []);
        }

        var plannedSlots = new List<int>(localOrder.Count);
        foreach (int idx in localOrder)
            plannedSlots.Add(activeReachable[idx]);

        var segments = new List<RouteSegment>();
        var legSpans = new List<MacroLegSpan>(plannedSlots.Count + 1);

        void AppendLeg(MacroPoiLeg leg)
        {
            int startSegIdx = segments.Count;
            var expanded = ExpandLegSegments(leg);
            segments.AddRange(expanded);
            legSpans.Add(new MacroLegSpan(leg.FromPoi, leg.ToPoi, startSegIdx, expanded.Count, leg.EstimatedSeconds));
        }

        AppendLeg(_legIndex![(fromPoi, plannedSlots[0] + 1)]);
        for (int i = 0; i + 1 < plannedSlots.Count; i++)
            AppendLeg(_legIndex[(plannedSlots[i] + 1, plannedSlots[i + 1] + 1)]);
        AppendLeg(_legIndex[(plannedSlots[^1] + 1, goalPoi)]);

        BridgeTrophySeamWalks(segments, legSpans);
        RouteSolver.CleanAssembledRouteWaypoints(segments);
        RouteSolver.AppendGoalWalkIn(segments, GoalFloorVec);
        if (legSpans.Count > 0)
        {
            var last = legSpans[^1];
            legSpans[^1] = last with { SegmentCount = segments.Count - last.StartSegmentIndex };
        }

        var route = new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = plannedSlots,
            ReachableTrophyIndices = activeReachable,
            Diagnostics = diagnostics,
            Segments = segments,
            TotalEstimatedSeconds = totalCost
        };

        return new MacroSolveResult(
            route,
            uniqueRequested,
            plannedSlots,
            uniqueRequested.Count - plannedSlots.Count,
            ElapsedMicroseconds(startStamp),
            legSpans);
    }

    /// <summary>
    /// Maps runtime server-spawned world positions to the nearest fixed POI slots and solves the tour.
    /// </summary>
    public MacroSolveResult SolveFromSpawnedPositions(IReadOnlyList<Vector3> spawnedPositions, float maxSnapDistance = 2.5f)
    {
        float maxSq = maxSnapDistance * maxSnapDistance;
        var mapped = new List<int>(spawnedPositions.Count);
        var used = new HashSet<int>();

        foreach (var p in spawnedPositions)
        {
            int bestSlot = -1;
            float bestDistSq = maxSq;
            for (int i = 0; i < Slots.Count; i++)
            {
                if (used.Contains(i))
                    continue;
                float dSq = Vector3.DistanceSquared(p, Slots[i].PositionVec);
                if (dSq <= bestDistSq)
                {
                    bestDistSq = dSq;
                    bestSlot = i;
                }
            }
            if (bestSlot >= 0)
            {
                used.Add(bestSlot);
                mapped.Add(bestSlot);
            }
        }

        return SolveSubset(mapped);
    }

    private void BridgeTrophySeamWalks(List<RouteSegment> segments, List<MacroLegSpan> legSpans)
    {
        for (int s = 0; s + 1 < legSpans.Count; s++)
        {
            int poiIdx = legSpans[s].ToPoi - 1;
            if (poiIdx < 0 || poiIdx >= Slots.Count)
                continue;

            int inEndSegIdx = legSpans[s].StartSegmentIndex + legSpans[s].SegmentCount - 1;
            int outStartSegIdx = legSpans[s + 1].StartSegmentIndex;
            if (inEndSegIdx < 0 || outStartSegIdx >= segments.Count || inEndSegIdx >= outStartSegIdx)
                continue;

            var segIn = segments[inEndSegIdx];
            var segOut = segments[outStartSegIdx];
            if (segIn.Kind != RouteSegmentKind.Walk || segOut.Kind != RouteSegmentKind.Walk ||
                segIn.Waypoints.Count == 0 || segOut.Waypoints.Count == 0)
            {
                continue;
            }

            Vector3 pIn = segIn.Waypoints[^1];
            Vector3 pOut = segOut.Waypoints[0];
            Vector3 mid = 0.5f * (pIn + pOut);
            Vector3 tPos = Slots[poiIdx].PositionVec;
            float dx = mid.X - tPos.X;
            float dz = mid.Z - tPos.Z;
            if (Vector3.Distance(pIn, pOut) > 0.04f &&
                MathF.Abs(pIn.Y - pOut.Y) <= 0.18f &&
                (dx * dx + dz * dz) <= 0.28f * 0.28f)
            {
                segIn.Waypoints[^1] = mid;
                segOut.Waypoints[0] = mid;
            }
        }
    }

    private static List<RouteSegment> ExpandLegSegments(MacroPoiLeg leg)
    {
        var list = new List<RouteSegment>(leg.Segments.Count);
        foreach (var seg in leg.Segments)
            list.Add(seg.ToRouteSegment());
        return list;
    }

    private static double ElapsedMicroseconds(long startStamp) =>
        (Stopwatch.GetTimestamp() - startStamp) * 1_000_000.0 / Stopwatch.Frequency;

    private static readonly JsonSerializerOptions CompactJsonOpts = new()
    {
        WriteIndented = false,
        Converters = { new JsonStringEnumConverter() }
    };

    private static readonly JsonSerializerOptions IndentedJsonOpts = new()
    {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() }
    };
}

