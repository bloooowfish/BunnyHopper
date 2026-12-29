using System;
using System.Buffers;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading.Tasks;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Core.V3;

public readonly record struct UpdraftClockObservation(
    float LastPulseTimeSec,
    float PeriodSec = FfxivPhysicsConstants.MushroomCyclePeriodSec,
    float ActiveLaunchWindowSec = 0.85f)
{
    public float ComputeWaitSeconds(float arrivalTimeSec)
    {
        if (PeriodSec <= 0.1f)
            return 0f;

        float phase = (arrivalTimeSec - LastPulseTimeSec) % PeriodSec;
        if (phase < 0f)
            phase += PeriodSec;

        return phase <= ActiveLaunchWindowSec ? 0f : (PeriodSec - phase);
    }
}

public sealed record ZeroBakeSolveReport(
    PlannedRoute Route,
    double TotalSolveMs,
    int LazyPasses,
    int VerifiedPortalCount,
    int RejectedPortalCount,
    int PlannedSprintActivations);

/// <summary>
/// Tier-1 Zero-Bake Time-State Portal Held-Karp / Beam tour solver with parallel lazy
/// 60Hz+180Hz physics verification and BVH line-of-sight string-pulled walking.
/// </summary>
public static class ZeroBakeTourSolver
{
    public const int ExactHeldKarpMaxTrophies = 10;
    private const float MinDistForProactiveSprint = 13.5f;

    private const float UnoptimizedTourSlackSec = 1.0f;

    internal static ParallelOptions GetSolverParallelOptions(double solveBudgetMs) => new()
    {
        MaxDegreeOfParallelism = ZeroBakeExecutionContext.IsLiveBackground
            ? ZeroBakeExecutionContext.GetLiveMaxDegreeOfParallelism()
            : (solveBudgetMs <= 1000.0
                ? Math.Max(2, Environment.ProcessorCount / 2)
                : Math.Max(2, (Environment.ProcessorCount * 3) / 4))
    };

    private readonly record struct PlatformLegResult(
        float ArrivalSec,
        bool HasJog,
        float SprintRemSec,
        float SprintCdRemSec,
        bool FiredSprint,
        int UsedRegime,
        List<ZeroBakePortal>? Portals);

    private readonly record struct PrecomputedLeg(
        bool Reachable,
        float BaseDurationSec,
        float TimeToFirstPeriodicUpdraftSec,
        float FirstPeriodicUpdraftPeriodSec,
        List<ZeroBakePortal>? Portals);

    // Exact lower-bound pruning index for RunSingleSourcePlatformDijkstra.
    // Never skips a relaxation that could strictly improve bestTime for a destination state.
    private struct PortalLbEntry
    {
        public float X;
        public float Z;
        public int Id;
        public int StateIdx;
    }

    private sealed class LbIndex
    {
        public Dictionary<int, PortalLbEntry[]> OutgoingByPlat = new();
        public Dictionary<(int Plat, int Zone, bool InUpdraft), int> StateToIdx = new();
        public float[] LowerBoundByPortalId = [];
        public float[] EstFlightByPortalId = [];
        public ZeroBakePortal?[] PortalById = [];
    }

    private static readonly ConditionalWeakTable<ZeroBakeCourseContext, LbIndex> _lbCache = new();

    private static LbIndex GetLbIndex(ZeroBakeCourseContext ctx)
    {
        lock (_lbCache)
        {
            if (_lbCache.TryGetValue(ctx, out var existing))
                return existing;

            var ix = new LbIndex();
            int maxId = 0;
            foreach (var p in ctx.Portals)
                maxId = Math.Max(maxId, p.Id);
            foreach (var list in ctx.OutgoingByPlatform.Values)
            {
                foreach (var p in list)
                    maxId = Math.Max(maxId, p.Id);
            }

            ix.LowerBoundByPortalId = new float[maxId + 1];
            ix.EstFlightByPortalId = new float[maxId + 1];
            ix.PortalById = new ZeroBakePortal?[maxId + 1];
            foreach (var kv in ctx.OutgoingByPlatform)
            {
                var arr = new PortalLbEntry[kv.Value.Count];
                for (int i = 0; i < arr.Length; i++)
                {
                    var p = kv.Value[i];
                    bool dstLargeOrTall = ctx.IsLargePlatform(p.ToPlatformId) ||
                                          ctx.TallPlatforms.Contains(p.ToPlatformId) ||
                                          ctx.WalkDistPlatforms.Contains(p.ToPlatformId);
                    var key = (
                        p.ToPlatformId,
                        PackZoneKey(p.ToPlatformId, p.ToPos, dstLargeOrTall),
                        p.Kind != ZeroBakePortalKind.Updraft && p.TouchesUpdraft);
                    if (!ix.StateToIdx.TryGetValue(key, out int stateIdx))
                    {
                        stateIdx = ix.StateToIdx.Count;
                        ix.StateToIdx[key] = stateIdx;
                    }

                    arr[i] = new PortalLbEntry
                    {
                        X = p.FromPos.X,
                        Z = p.FromPos.Z,
                        Id = p.Id,
                        StateIdx = stateIdx
                    };
                    ix.PortalById[p.Id] = p;
                    ix.EstFlightByPortalId[p.Id] = p.EstimatedFlightSeconds;
                    ix.LowerBoundByPortalId[p.Id] = p.EstimatedFlightSeconds;
                }

                ix.OutgoingByPlat[kv.Key] = arr;
            }

            _lbCache.Add(ctx, ix);
            return ix;
        }
    }

    private static void UpdateLbIndex(ZeroBakeCourseContext ctx)
    {
        var ix = GetLbIndex(ctx);
        foreach (var kv in ctx.VerifiedJumpCache)
        {
            var edge = kv.Value;
            if (edge == null)
                continue;

            int id = kv.Key.PortalId;
            float phys = edge.PhysicalSeconds > 0.05f ? edge.PhysicalSeconds : ix.EstFlightByPortalId[id];
            var portal = id >= 0 && id < ix.PortalById.Length ? ix.PortalById[id] : null;
            if (portal != null &&
                portal.FromPlatformId == portal.ToPlatformId &&
                ctx.WalkDistPlatforms.Contains(portal.ToPlatformId))
            {
                float landShift = HorizontalDist(portal.ToPos, edge.LandingPoint);
                phys -= (landShift * 1.05f) / FfxivPhysicsConstants.RunSpeed;
            }
            if (phys < ix.LowerBoundByPortalId[id])
                ix.LowerBoundByPortalId[id] = phys;

            // An edge touching an unintended updraft changes its destination InUpdraft state key; disable pruning for it.
            if (OnlineJumpSynthesizerV3.DoesEdgeTouchUnintendedUpdraft(ctx.Scene, edge))
                ix.LowerBoundByPortalId[id] = -1e9f;
        }
    }

    private sealed class PairwiseMatrix
    {
        public required int PoiCount { get; init; } // 0 = origin, 1..k = slots, k+1 = Goal
        public required int[] PoiNodes { get; init; }
        public required int[] PoiPlats { get; init; }
        public required Vector3[] PoiPositions { get; init; }
        public required int BaseRegime { get; init; } // 0=Run, 1=Jog, 2=Sprint, 3=Moonspore
        public required PrecomputedLeg[,,,] Legs { get; init; } // [regime 0..3, avoidGoal 0..1, src, dst]
        public required bool[] RegimeComputed { get; init; }

        public PrecomputedLeg Get(int regime, bool avoidGoal, int srcPoi, int dstPoi) =>
            Legs[regime, avoidGoal ? 1 : 0, srcPoi, dstPoi];
    }

    internal readonly record struct TourStep(
        int TrophySlot, // -1 for Goal
        int DstNodeId,
        int DstPlatformId,
        Vector3 DstPos,
        bool FiredSprint,
        bool HasJogAfter,
        float SprintRemAfter,
        int UsedRegime,
        float ArrivalSec,
        List<ZeroBakePortal> Portals);

    public static ZeroBakeSolveReport Solve(
        ZeroBakeCourseContext ctx,
        Vector3 playerPos,
        IReadOnlyList<int> activeTrophySlots,
        in PlayerSpeedTimeline speedTimeline,
        UpdraftClockObservation? updraftClock = null,
        FailedManeuverBlacklist? externalBlacklist = null,
        float currentSessionTimeSec = 0f,
        int maxLazyPasses = 80,
        DtScenarioProfile dtProfile = DtScenarioProfile.Standard,
        double solveBudgetMs = 3400.0,
        bool enableRouteEnsemble = true,
        bool allowEarlyGoalPass = false,
        bool enableEdgeEnsemble = true)
    {
        var sw = Stopwatch.StartNew();
        ctx.EnsureDtProfile(dtProfile);

        bool IsEdgeAccepted((int PortalId, int SpeedBucket, bool AvoidGoal) k, ZeroBakePortal p, JumpEdge edge, MovementProfile prof, bool hasSp, bool hasMn)
        {
            if (!enableEdgeEnsemble || edge.Kind == JumpEdgeKind.Updraft)
                return true;
            return ctx.EdgeEnsembleCache.GetOrAdd(k, key =>
            {
                bool allowGoalLand = p.ToNodeId == ctx.GoalNodeId || ctx.GoalOverlapPlatforms.Contains(p.ToPlatformId);
                return OnlineJumpSynthesizerV3.PassesEdgeEnsemble(
                    ctx, edge, p.ToPlatformId, allowGoalLand, prof, hasSp, hasMn, key.AvoidGoal);
            });
        }
        if (HorizontalDist(playerPos, ctx.Scene.StartPosition) <= 0.25f &&
            MathF.Abs(playerPos.Y - ctx.Scene.StartPosition.Y) <= 1.5f &&
            ctx.Scene.Collision.RaycastDown(ctx.Scene.StartPosition.X, ctx.Scene.StartPosition.Y + 1.5f, ctx.Scene.StartPosition.Z, 4.0f, out RaycastHit startSnapHit, walkableOnly: true))
        {
            playerPos = startSnapHit.Point;
        }
        int originNode = FindReachableOriginNode(ctx, playerPos);
        if (originNode < 0)
            originNode = ctx.StartNodeId;
        int originPlat = originNode >= 0 ? ctx.Surface.Nodes[originNode].PlatformId : -1;

        if (originNode < 0 || originPlat < 0 || ctx.GoalNodeId < 0 || ctx.GoalPlatformId < 0)
        {
            sw.Stop();
            return new ZeroBakeSolveReport(
                new PlannedRoute { GoalReachable = false, TotalEstimatedSeconds = float.PositiveInfinity },
                sw.Elapsed.TotalMilliseconds, 0, 0, 0, 0);
        }

        Vector3 originNodePos = ctx.Surface.Nodes[originNode].Position;
        Vector3 originPos = (HorizontalDist(playerPos, originNodePos) <= 0.12f &&
                             MathF.Abs(playerPos.Y - originNodePos.Y) <= 0.25f) ||
                            (HorizontalDist(playerPos, originNodePos) <= 2.0f &&
                             MathF.Abs(playerPos.Y - originNodePos.Y) <= 1.0f &&
                             IsOriginChordClear(ctx.Scene, playerPos, originNodePos))
            ? playerPos
            : originNodePos;

        // Filter active trophies to valid anchored slots
        var validSlots = new List<int>(activeTrophySlots.Count);
        for (int i = 0; i < activeTrophySlots.Count; i++)
        {
            int s = activeTrophySlots[i];
            if (s >= 0 && s < ctx.TrophyNodeIds.Length && ctx.TrophyNodeIds[s] >= 0 && ctx.TrophyPlatformIds[s] >= 0 && !validSlots.Contains(s))
                validSlots.Add(s);
        }

        var rejectedKeys = new HashSet<(int PortalId, int Regime, bool AvoidGoal)>();
        if (externalBlacklist != null && externalBlacklist.Count > 0)
        {
            for (int i = 0; i < ctx.Portals.Count; i++)
            {
                var p = ctx.Portals[i];
                if (externalBlacklist.IsBlacklisted(new JumpEdge { TakeoffPoint = p.FromPos, LandingPoint = p.ToPos }))
                {
                    for (int r = 0; r < 4; r++)
                    {
                        rejectedKeys.Add((p.Id, r, false));
                        rejectedKeys.Add((p.Id, r, true));
                    }
                }
            }

            foreach (var kv in ctx.VerifiedJumpCache)
            {
                if (kv.Value != null && externalBlacklist.IsBlacklisted(kv.Value))
                {
                    for (int r = 0; r < 4; r++)
                    {
                        rejectedKeys.Add((kv.Key.PortalId, r, false));
                        rejectedKeys.Add((kv.Key.PortalId, r, true));
                    }
                }
            }
        }

        int verifiedCount = 0;
        int lazyPass = 0;
        List<TourStep>? winningSteps = null;
        float winningTotalSec = float.PositiveInfinity;
        int winningSprints = 0;

        bool initJog = speedTimeline.HasJog || speedTimeline.HasSprint;
        float initSpRem = speedTimeline.HasSprint ? speedTimeline.SprintRemainingSec : 0f;
        float initSpCd = speedTimeline.CanUseSprint ? 0f : speedTimeline.SprintCooldownRemainingSec;
        bool initMoon = speedTimeline.HasMoonspore && speedTimeline.MoonsporeRemainingSec > 0.2f;
        bool allowAutoSprint = speedTimeline.AllowAutonomousSprint;

        List<RouteSegment>? assembledSegments = null;
        PairwiseMatrix? matrix = null;
        var dirtyPortalIds = new HashSet<int>();
        var siblingTried = new ConcurrentDictionary<(int PortalId, int Regime, bool AvoidGoal), byte>();
        var walkFailedOutgoingByIncoming = new Dictionary<int, HashSet<int>>();
        var tracker = new ElasticTrajectoryOptimizerV3.BestCandidateTracker();
        bool hasExternalBlacklist = externalBlacklist != null && externalBlacklist.Count > 0;
        double hardNoSolutionBudgetMs = hasExternalBlacklist
            ? Math.Max(150.0, solveBudgetMs)
            : (solveBudgetMs >= 30000.0 ? solveBudgetMs : Math.Max(solveBudgetMs * 2.5, 4600.0));

        for (lazyPass = 1; lazyPass <= Math.Max(1, maxLazyPasses); lazyPass++)
        {
            double elapsedMs = sw.Elapsed.TotalMilliseconds;
            if ((elapsedMs >= solveBudgetMs && tracker.BestSegments != null) ||
                (lazyPass > 1 && elapsedMs >= hardNoSolutionBudgetMs))
            {
                winningSteps = null;
                break;
            }
            if (matrix == null)
            {
                matrix = BuildPairwiseMatrix(
                    ctx, originNode, originPlat, originPos, validSlots,
                    initJog, initSpRem, initMoon, allowAutoSprint, rejectedKeys);
            }
            else if (dirtyPortalIds.Count > 0)
            {
                RefreshDirtyMatrixRows(ctx, matrix, rejectedKeys, dirtyPortalIds);
                dirtyPortalIds.Clear();
            }

            var candidateSteps = SolveCoarseTourFromMatrix(
                ctx, matrix,
                currentSessionTimeSec, validSlots,
                initJog, initSpRem, initSpCd, initMoon, allowAutoSprint,
                updraftClock, allowEarlyGoalPass,
                out winningTotalSec, out winningSprints);

            if ((candidateSteps == null || candidateSteps.Count == 0) &&
                allowAutoSprint && !initMoon && !matrix.RegimeComputed[2])
            {
                EnsureSprintRegimeComputed(ctx, matrix, rejectedKeys);
                candidateSteps = SolveCoarseTourFromMatrix(
                    ctx, matrix,
                    currentSessionTimeSec, validSlots,
                    initJog, initSpRem, initSpCd, initMoon, allowAutoSprint,
                    updraftClock, allowEarlyGoalPass,
                    out winningTotalSec, out winningSprints);
            }

            if (candidateSteps == null || candidateSteps.Count == 0)
            {
                winningSteps = null;
                break;
            }

            // Collect all unverified unique portals in the winning coarse tour
            var toVerify = new List<(ZeroBakePortal Portal, int SpeedBucket, MovementProfile Prof, bool HasSprint, bool HasMoon, bool AvoidGoal)>();
            var seenKeys = new HashSet<(int, int, bool)>();
            bool anyCachedFail = false;

            for (int si = 0; si < candidateSteps.Count; si++)
            {
                var step = candidateSteps[si];
                bool avoidGoal = step.TrophySlot >= 0 && !allowEarlyGoalPass;
                int spdBucket = step.UsedRegime;
                bool useSprint = spdBucket == 2;
                bool useMoon = spdBucket == 3;
                MovementProfile prof = spdBucket == 0 ? MovementProfile.Run : MovementProfile.Jog;

                for (int pi = 0; pi < step.Portals.Count; pi++)
                {
                    var p = step.Portals[pi];
                    var key = (p.Id, spdBucket, avoidGoal);
                    if (ctx.VerifiedJumpCache.TryGetValue(key, out var cached))
                    {
                        if (cached == null)
                        {
                            rejectedKeys.Add(key);
                            dirtyPortalIds.Add(p.Id);
                            anyCachedFail = true;
                        }
                        else if (externalBlacklist != null && externalBlacklist.IsBlacklisted(cached))
                        {
                            for (int r = 0; r < 4; r++)
                            {
                                rejectedKeys.Add((p.Id, r, false));
                                rejectedKeys.Add((p.Id, r, true));
                            }
                            dirtyPortalIds.Add(p.Id);
                            anyCachedFail = true;
                        }
                        else if (enableEdgeEnsemble && !IsEdgeAccepted(key, p, cached, prof, useSprint, useMoon))
                        {
                            rejectedKeys.Add(key);
                            dirtyPortalIds.Add(p.Id);
                            anyCachedFail = true;
                        }
                        continue;
                    }

                    if (seenKeys.Add(key))
                        toVerify.Add((p, spdBucket, prof, useSprint, useMoon, avoidGoal));
                }
            }

            if (toVerify.Count > 0)
            {
                var newlyRejected = new ConcurrentBag<(int PortalId, int Regime, bool AvoidGoal)>();
                var newlyDirty = new ConcurrentBag<int>();
                int repricedByRisk = 0;

                Parallel.ForEach(toVerify, GetSolverParallelOptions(solveBudgetMs), item =>
                {
                    using var _prio = ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground();
                    bool ok = OnlineJumpSynthesizerV3.TrySynthesizeVerifiedManeuver(
                        ctx, item.Portal, item.Prof, item.HasSprint, item.HasMoon, item.AvoidGoal, out var builtEdge);

                    if (ok && externalBlacklist != null && externalBlacklist.IsBlacklisted(builtEdge))
                    {
                        for (int r = 0; r < 4; r++)
                        {
                            newlyRejected.Add((item.Portal.Id, r, false));
                            newlyRejected.Add((item.Portal.Id, r, true));
                        }
                        newlyDirty.Add(item.Portal.Id);
                        return;
                    }

                    var key = (item.Portal.Id, item.SpeedBucket, item.AvoidGoal);
                    bool isSamePlatFork = item.Portal.FromPlatformId == item.Portal.ToPlatformId &&
                                          ctx.WalkDistPlatforms.Contains(item.Portal.FromPlatformId);
                    if (ok)
                    {
                        var chosenEdge = builtEdge;
                        bool retargeted = false;
                        bool rejected = false;
                        if (enableEdgeEnsemble && !IsEdgeAccepted(key, item.Portal, builtEdge, item.Prof, item.HasSprint, item.HasMoon))
                        {
                            // A jump that works at one frame timing usually has a steady neighbour; one that never works rarely does.
                            if (!item.HasMoon &&
                                OnlineJumpSynthesizerV3.TryRetargetUnstableEdge(
                                    ctx, item.Portal, item.Prof, item.HasSprint, item.AvoidGoal, out var steadyEdge) &&
                                (externalBlacklist == null || !externalBlacklist.IsBlacklisted(steadyEdge)))
                            {
                                chosenEdge = steadyEdge;
                                retargeted = true;
                            }
                            else
                            {
                                rejected = true;
                            }
                        }
                        else if (isSamePlatFork &&
                                 !item.HasMoon &&
                                 OnlineJumpSynthesizerV3.LowClearancePenaltySec(builtEdge) >= 5.0f &&
                                 OnlineJumpSynthesizerV3.TryRetargetUnstableEdge(
                                     ctx, item.Portal, item.Prof, item.HasSprint, item.AvoidGoal, out var cleanerEdge) &&
                                 (externalBlacklist == null || !externalBlacklist.IsBlacklisted(cleanerEdge)))
                        {
                            chosenEdge = cleanerEdge;
                            retargeted = true;
                        }

                        ctx.VerifiedJumpCache[key] = chosenEdge;
                        ctx.VerifiedJumpCache[(item.Portal.Id, item.SpeedBucket, false)] = chosenEdge;
                        bool touchesGoal = OnlineJumpSynthesizerV3.DoesEdgeTouchGoal(ctx.Scene.Goal, chosenEdge);
                        if (!touchesGoal)
                            ctx.VerifiedJumpCache[(item.Portal.Id, item.SpeedBucket, true)] = chosenEdge;
                        if (item.SpeedBucket == 2 && chosenEdge.Speed != SpeedMode.Sprint)
                        {
                            ctx.VerifiedJumpCache[(item.Portal.Id, 1, item.AvoidGoal)] = chosenEdge;
                            if (retargeted)
                                ctx.VerifiedJumpCache[(item.Portal.Id, 1, false)] = chosenEdge;
                        }

                        if (retargeted)
                        {
                            ctx.EdgeEnsembleCache[key] = true;
                            ctx.EdgeEnsembleCache[(item.Portal.Id, item.SpeedBucket, false)] = true;
                            if (!touchesGoal)
                                ctx.EdgeEnsembleCache[(item.Portal.Id, item.SpeedBucket, true)] = true;
                            if (item.SpeedBucket == 2 && chosenEdge.Speed != SpeedMode.Sprint)
                            {
                                ctx.EdgeEnsembleCache[(item.Portal.Id, 1, item.AvoidGoal)] = true;
                                ctx.EdgeEnsembleCache[(item.Portal.Id, 1, false)] = true;
                            }
                            Interlocked.Increment(ref repricedByRisk);
                            newlyDirty.Add(item.Portal.Id);
                        }
                        else if (rejected)
                        {
                            newlyRejected.Add(key);
                            newlyDirty.Add(item.Portal.Id);
                        }

                        float physSec = chosenEdge.PhysicalSeconds > 0.05f ? chosenEdge.PhysicalSeconds : item.Portal.EstimatedFlightSeconds;
                        float riskPen = MathF.Min(OnlineJumpSynthesizerV3.MaxRiskPenaltySec, chosenEdge.FailureProbability * OnlineJumpSynthesizerV3.RiskPenaltySecPerUnit);
                        if (MathF.Abs((physSec + riskPen) - item.Portal.EstimatedFlightSeconds) > 0.12f)
                            newlyDirty.Add(item.Portal.Id);
                        if (OnlineJumpSynthesizerV3.LowClearancePenaltySec(chosenEdge) > 0f)
                            Interlocked.Increment(ref repricedByRisk);
                    }
                    else
                    {
                        if (isSamePlatFork &&
                            !item.HasMoon &&
                            OnlineJumpSynthesizerV3.TryRetargetUnstableEdge(
                                ctx, item.Portal, item.Prof, item.HasSprint, item.AvoidGoal, out var recoveredEdge) &&
                            (externalBlacklist == null || !externalBlacklist.IsBlacklisted(recoveredEdge)))
                        {
                            ctx.VerifiedJumpCache[key] = recoveredEdge;
                            ctx.VerifiedJumpCache[(item.Portal.Id, item.SpeedBucket, false)] = recoveredEdge;
                            bool touchesGoalRec = OnlineJumpSynthesizerV3.DoesEdgeTouchGoal(ctx.Scene.Goal, recoveredEdge);
                            if (!touchesGoalRec)
                                ctx.VerifiedJumpCache[(item.Portal.Id, item.SpeedBucket, true)] = recoveredEdge;
                            ctx.EdgeEnsembleCache[key] = true;
                            ctx.EdgeEnsembleCache[(item.Portal.Id, item.SpeedBucket, false)] = true;
                            if (!touchesGoalRec)
                                ctx.EdgeEnsembleCache[(item.Portal.Id, item.SpeedBucket, true)] = true;
                            if (item.SpeedBucket == 2 && recoveredEdge.Speed != SpeedMode.Sprint)
                            {
                                ctx.VerifiedJumpCache[(item.Portal.Id, 1, item.AvoidGoal)] = recoveredEdge;
                                ctx.VerifiedJumpCache[(item.Portal.Id, 1, false)] = recoveredEdge;
                                ctx.EdgeEnsembleCache[(item.Portal.Id, 1, item.AvoidGoal)] = true;
                                ctx.EdgeEnsembleCache[(item.Portal.Id, 1, false)] = true;
                            }
                            Interlocked.Increment(ref repricedByRisk);
                            newlyDirty.Add(item.Portal.Id);
                            return;
                        }

                        ctx.VerifiedJumpCache[key] = null;
                        newlyRejected.Add(key);
                        newlyDirty.Add(item.Portal.Id);

                        // Propagate physics impossibility across avoidGoal and slower regimes
                        if (!item.HasMoon &&
                            ctx.VerifiedNodePairCache.TryGetValue((item.Portal.FromNodeId, item.Portal.ToNodeId, item.Prof, item.HasSprint), out var baseEdge) &&
                            baseEdge == null)
                        {
                            for (int r = 0; r <= item.SpeedBucket; r++)
                            {
                                ctx.VerifiedJumpCache[(item.Portal.Id, r, false)] = null;
                                ctx.VerifiedJumpCache[(item.Portal.Id, r, true)] = null;
                                newlyRejected.Add((item.Portal.Id, r, false));
                                newlyRejected.Add((item.Portal.Id, r, true));
                            }
                        }

                        // Parallel sibling pre-verification: immediately probe up to 2 uncached siblings for the same platform pair
                        var outs = ctx.GetOutgoing(item.Portal.FromPlatformId);
                        int siblingsChecked = 0;
                        for (int oi = 0; oi < outs.Count && siblingsChecked < 2; oi++)
                        {
                            var sib = outs[oi];
                            if (sib.Id == item.Portal.Id || sib.ToPlatformId != item.Portal.ToPlatformId || sib.Kind == ZeroBakePortalKind.SpeedBoost)
                                continue;
                            var sibKey = (sib.Id, item.SpeedBucket, item.AvoidGoal);
                            if (ctx.VerifiedJumpCache.ContainsKey(sibKey) || !siblingTried.TryAdd(sibKey, 1))
                                continue;

                            siblingsChecked++;
                            bool sibOk = OnlineJumpSynthesizerV3.TrySynthesizeVerifiedManeuver(
                                ctx, sib, item.Prof, item.HasSprint, item.HasMoon, item.AvoidGoal, out var sibEdge);
                            if (sibOk)
                            {
                                if (externalBlacklist != null && externalBlacklist.IsBlacklisted(sibEdge))
                                {
                                    for (int r = 0; r < 4; r++)
                                    {
                                        newlyRejected.Add((sib.Id, r, false));
                                        newlyRejected.Add((sib.Id, r, true));
                                    }
                                    newlyDirty.Add(sib.Id);
                                }
                                else
                                {
                                    ctx.VerifiedJumpCache[sibKey] = sibEdge;
                                    ctx.VerifiedJumpCache[(sib.Id, item.SpeedBucket, false)] = sibEdge;
                                    if (!OnlineJumpSynthesizerV3.DoesEdgeTouchGoal(ctx.Scene.Goal, sibEdge))
                                        ctx.VerifiedJumpCache[(sib.Id, item.SpeedBucket, true)] = sibEdge;
                                    if (enableEdgeEnsemble && !IsEdgeAccepted(sibKey, sib, sibEdge, item.Prof, item.HasSprint, item.HasMoon))
                                    {
                                        newlyRejected.Add(sibKey);
                                        newlyDirty.Add(sib.Id);
                                    }
                                }
                            }
                            else
                            {
                                ctx.VerifiedJumpCache[sibKey] = null;
                                newlyRejected.Add(sibKey);
                                newlyDirty.Add(sib.Id);
                                if (!item.HasMoon &&
                                    ctx.VerifiedNodePairCache.TryGetValue((sib.FromNodeId, sib.ToNodeId, item.Prof, item.HasSprint), out var sibBase) &&
                                    sibBase == null)
                                {
                                    for (int r = 0; r <= item.SpeedBucket; r++)
                                    {
                                        ctx.VerifiedJumpCache[(sib.Id, r, false)] = null;
                                        ctx.VerifiedJumpCache[(sib.Id, r, true)] = null;
                                        newlyRejected.Add((sib.Id, r, false));
                                        newlyRejected.Add((sib.Id, r, true));
                                    }
                                }
                            }
                        }
                    }
                });

                verifiedCount += toVerify.Count;
                foreach (var badKey in newlyRejected)
                {
                    rejectedKeys.Add(badKey);
                    anyCachedFail = true;
                }
                foreach (int dId in newlyDirty)
                    dirtyPortalIds.Add(dId);
                // A verified edge can turn out risky without being rejected; search again so an alternative can win.
                // Each portal is verified once per regime, so this adds a bounded number of passes.
                if (repricedByRisk > 0)
                    anyCachedFail = true;
            }

            if (!anyCachedFail)
            {
                if (ElasticTrajectoryOptimizerV3.OptimizeAndAssemble(
                        ctx, originNode, originPos, candidateSteps, validSlots, in speedTimeline, externalBlacklist,
                        out var segs, out float optTotalSec, out var assemblyFailKey, out bool rejectAllRegimes,
                        walkFailedOutgoingByIncoming: walkFailedOutgoingByIncoming, allowEarlyGoalPass, sw, solveBudgetMs, dtProfile, enableRouteEnsemble, tracker))
                {
                    float updraftWaitSum = 0f;
                    if (updraftClock.HasValue)
                    {
                        float tCursor = currentSessionTimeSec;
                        for (int si = 0; si < segs.Count; si++)
                        {
                            var seg = segs[si];
                            if (seg.Kind == RouteSegmentKind.Updraft)
                                updraftWaitSum += updraftClock.Value.ComputeWaitSeconds(tCursor);
                            tCursor += seg.EstimatedSeconds;
                        }
                    }
                    float totalCandSec = optTotalSec + updraftWaitSum;
                    if (enableRouteEnsemble &&
                        tracker.BestSegments != null &&
                        tracker.BestPassCount >= DtScenarioSet.GetRouteScenarioCount(dtProfile) &&
                        tracker.BestTotalSec < optTotalSec)
                    {
                        winningSteps = null;
                        break;
                    }
                    winningSteps = candidateSteps;
                    assembledSegments = segs;
                    winningTotalSec = totalCandSec;
                    break;
                }

                if (sw.Elapsed.TotalMilliseconds >= solveBudgetMs && tracker.BestSegments != null)
                {
                    winningSteps = null;
                    break;
                }

                // Pass-0 un-relocated coarse tour fallback before rejecting the tour
                if (TryAssemblePlannedSegments(
                        ctx, originNode, originPos, initJog, initMoon, candidateSteps, externalBlacklist,
                        out var rawSegs, out var rawFailKey, out bool rawRejectAll, walkFailedOutgoingByIncoming: walkFailedOutgoingByIncoming, allowEarlyGoalPass))
                {
                    var rawOrder = candidateSteps.Where(s => s.TrophySlot >= 0).Select(s => s.TrophySlot).ToList();
                    float rawSec = 0f;
                    for (int ri = 0; ri < rawSegs.Count; ri++)
                        rawSec += rawSegs[ri].EstimatedSeconds;
                    var rawRoute = new PlannedRoute
                    {
                        GoalReachable = true,
                        TrophyOrder = rawOrder,
                        ReachableTrophyIndices = [.. rawOrder],
                        Segments = rawSegs,
                        TotalEstimatedSeconds = rawSec
                    };
                    var rawCert = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(
                        ctx, rawRoute, originPos, validSlots, in speedTimeline, simDt: OnlineJumpSynthesizerV3.CanonicalSimDt);
                    if (rawCert.Passed)
                    {
                        if (!enableRouteEnsemble || sw.Elapsed.TotalMilliseconds >= solveBudgetMs)
                        {
                            tracker.Consider(0, rawSec, rawSegs, candidateSteps);
                            if (!enableRouteEnsemble)
                            {
                                float updraftWaitSum = 0f;
                                if (updraftClock.HasValue)
                                {
                                    float tCursor = currentSessionTimeSec;
                                    for (int si = 0; si < rawSegs.Count; si++)
                                    {
                                        var seg = rawSegs[si];
                                        if (seg.Kind == RouteSegmentKind.Updraft)
                                            updraftWaitSum += updraftClock.Value.ComputeWaitSeconds(tCursor);
                                        tCursor += seg.EstimatedSeconds;
                                    }
                                }
                                winningSteps = candidateSteps;
                                assembledSegments = rawSegs;
                                winningTotalSec = rawSec + updraftWaitSum;
                            }
                            break;
                        }

                        int rawEnsN = DtScenarioSet.GetRouteScenarioCount(dtProfile);
                        int rawPass = 0;
                        var tlRaw = speedTimeline;
                        Parallel.For(0, rawEnsN, GetSolverParallelOptions(solveBudgetMs), ei =>
                        {
                            using var _prio = ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground();
                            var rr = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(
                                ctx, rawRoute, originPos, validSlots, in tlRaw,
                                simDt: OnlineJumpSynthesizerV3.CanonicalSimDt,
                                dtProvider: DtScenarioSet.CreateRouteScenario(dtProfile, ei));
                            if (rr.Passed)
                                Interlocked.Increment(ref rawPass);
                        });
                        // An unoptimized tour is a safe fallback, not the winner, while a clearly faster one may still certify.
                        bool keepSearching = assemblyFailKey.HasValue &&
                                             tracker.BestSegments != null &&
                                             tracker.BestTotalSec + UnoptimizedTourSlackSec < rawSec &&
                                             sw.Elapsed.TotalMilliseconds < solveBudgetMs;
                        tracker.Consider(rawPass, rawSec, rawSegs, candidateSteps);
                        if (rawPass == rawEnsN && !keepSearching)
                        {
                            float updraftWaitSum = 0f;
                            if (updraftClock.HasValue)
                            {
                                float tCursor = currentSessionTimeSec;
                                for (int si = 0; si < rawSegs.Count; si++)
                                {
                                    var seg = rawSegs[si];
                                    if (seg.Kind == RouteSegmentKind.Updraft)
                                        updraftWaitSum += updraftClock.Value.ComputeWaitSeconds(tCursor);
                                    tCursor += seg.EstimatedSeconds;
                                }
                            }
                            winningSteps = candidateSteps;
                            assembledSegments = rawSegs;
                            winningTotalSec = rawSec + updraftWaitSum;
                            break;
                        }
                    }
                    if (!assemblyFailKey.HasValue && rawFailKey.HasValue)
                    {
                        assemblyFailKey = rawFailKey;
                        rejectAllRegimes |= rawRejectAll;
                    }
                }
                else if (!assemblyFailKey.HasValue && rawFailKey.HasValue)
                {
                    assemblyFailKey = rawFailKey;
                    rejectAllRegimes |= rawRejectAll;
                }

                if (assemblyFailKey.HasValue)
                {
                    var fk = assemblyFailKey.Value;
                    bool added = false;
                    if (rejectAllRegimes)
                    {
                        for (int r = 0; r < 4; r++)
                        {
                            added |= rejectedKeys.Add((fk.PortalId, r, false));
                            added |= rejectedKeys.Add((fk.PortalId, r, true));
                        }
                    }
                    else
                    {
                        added = rejectedKeys.Add(fk);
                    }
                    dirtyPortalIds.Add(fk.PortalId);
                    if (added)
                        continue;
                }

                if (allowAutoSprint && !initMoon && !matrix.RegimeComputed[2])
                {
                    EnsureSprintRegimeComputed(ctx, matrix, rejectedKeys);
                    continue;
                }

                winningSteps = null;
                break;
            }
        }

        if ((winningSteps == null || assembledSegments == null) && tracker.BestSegments != null && tracker.BestSteps != null)
        {
            winningSteps = tracker.BestSteps;
            assembledSegments = tracker.BestSegments;
            float updraftWaitSum = 0f;
            if (updraftClock.HasValue)
            {
                float tCursor = currentSessionTimeSec;
                for (int si = 0; si < assembledSegments.Count; si++)
                {
                    var seg = assembledSegments[si];
                    if (seg.Kind == RouteSegmentKind.Updraft)
                        updraftWaitSum += updraftClock.Value.ComputeWaitSeconds(tCursor);
                    tCursor += seg.EstimatedSeconds;
                }
            }
            winningTotalSec = tracker.BestTotalSec + updraftWaitSum;
        }

        sw.Stop();
        if (winningSteps == null || assembledSegments == null)
        {
            bool skipRetriesForBlacklistBudget = hasExternalBlacklist && sw.Elapsed.TotalMilliseconds >= hardNoSolutionBudgetMs;
            if (!skipRetriesForBlacklistBudget && enableEdgeEnsemble)
            {
                var retry = Solve(
                    ctx, playerPos, activeTrophySlots, in speedTimeline, updraftClock, externalBlacklist,
                    currentSessionTimeSec,
                    maxLazyPasses: maxLazyPasses,
                    dtProfile: dtProfile,
                    solveBudgetMs: 2800.0,
                    enableRouteEnsemble: enableRouteEnsemble,
                    allowEarlyGoalPass: allowEarlyGoalPass,
                    enableEdgeEnsemble: false);
                if (retry.Route.GoalReachable)
                    return retry with { TotalSolveMs = sw.Elapsed.TotalMilliseconds + retry.TotalSolveMs };
            }
            if (!skipRetriesForBlacklistBudget && !allowEarlyGoalPass && validSlots.Count > 0)
            {
                var retry2 = Solve(
                    ctx, playerPos, activeTrophySlots, in speedTimeline, updraftClock, externalBlacklist,
                    currentSessionTimeSec,
                    maxLazyPasses: Math.Min(24, maxLazyPasses),
                    dtProfile: dtProfile,
                    solveBudgetMs: 1800.0,
                    enableRouteEnsemble: enableRouteEnsemble,
                    allowEarlyGoalPass: true,
                    enableEdgeEnsemble: false);
                return retry2 with { TotalSolveMs = sw.Elapsed.TotalMilliseconds + retry2.TotalSolveMs };
            }
            var reachableFromOrigin = new List<int>();
            if (matrix != null && validSlots.Count > 0)
            {
                int goalPoi = validSlots.Count + 1;
                for (int i = 0; i < validSlots.Count; i++)
                {
                    int poi = i + 1;
                    bool fromOriginOk = false;
                    bool toGoalOk = false;
                    for (int r = 0; r < 4; r++)
                    {
                        if (!matrix.RegimeComputed[r])
                            continue;
                        if (!fromOriginOk && matrix.Get(r, avoidGoal: false, 0, poi).Reachable)
                            fromOriginOk = true;
                        if (!toGoalOk && matrix.Get(r, avoidGoal: false, poi, goalPoi).Reachable)
                            toGoalOk = true;
                        if (fromOriginOk && toGoalOk)
                        {
                            reachableFromOrigin.Add(validSlots[i]);
                            break;
                        }
                    }
                }
            }
            return new ZeroBakeSolveReport(
                new PlannedRoute
                {
                    GoalReachable = false,
                    TrophyOrder = [],
                    ReachableTrophyIndices = reachableFromOrigin,
                    Segments = [],
                    TotalEstimatedSeconds = float.PositiveInfinity
                },
                sw.Elapsed.TotalMilliseconds, lazyPass, verifiedCount, rejectedKeys.Count, 0);
        }

        var order = winningSteps.Where(s => s.TrophySlot >= 0).Select(s => s.TrophySlot).ToList();

        return new ZeroBakeSolveReport(
            new PlannedRoute
            {
                GoalReachable = true,
                TrophyOrder = order,
                ReachableTrophyIndices = [.. order],
                Segments = assembledSegments,
                TotalEstimatedSeconds = winningTotalSec
            },
            sw.Elapsed.TotalMilliseconds, lazyPass, verifiedCount, rejectedKeys.Count, winningSprints);
    }

    private static List<TourStep>? SolveCoarseTourFromMatrix(
        ZeroBakeCourseContext ctx,
        PairwiseMatrix matrix,
        float t0,
        List<int> slots,
        bool initJog,
        float initSpRem,
        float initSpCd,
        bool initMoon,
        bool allowAutoSprint,
        UpdraftClockObservation? updraftClock,
        bool allowEarlyGoalPass,
        out float totalSeconds,
        out int totalSprints)
    {
        totalSeconds = float.PositiveInfinity;
        totalSprints = 0;

        int k = slots.Count;
        int goalPoi = k + 1;
        Vector3 goalPos = matrix.PoiPositions[goalPoi];

        if (k == 0)
        {
            var gLeg = EvaluateTransitionFromMatrix(
                matrix, 0, goalPoi, t0, initJog, initSpRem, initSpCd, initMoon, allowAutoSprint,
                avoidGoal: false, updraftClock);
            if (!float.IsFinite(gLeg.ArrivalSec))
                return null;

            totalSeconds = gLeg.ArrivalSec - t0;
            totalSprints = gLeg.FiredSprint ? 1 : 0;
            return [new TourStep(-1, ctx.GoalNodeId, ctx.GoalPlatformId, goalPos, gLeg.FiredSprint, gLeg.HasJog, gLeg.SprintRemSec, gLeg.UsedRegime, gLeg.ArrivalSec, gLeg.Portals ?? [])];
        }

        if (k > ExactHeldKarpMaxTrophies)
        {
            return SolveBeamTour(
                ctx, matrix, t0, slots,
                initJog, initSpRem, initSpCd, initMoon, allowAutoSprint,
                updraftClock, allowEarlyGoalPass, beamWidth: 96,
                out totalSeconds, out totalSprints);
        }

        int maskCount = 1 << k;
        int totalStates = maskCount * k;
        var dpArr = new float[totalStates];
        var dpJog = new bool[totalStates];
        var dpSpRem = new float[totalStates];
        var dpSpCd = new float[totalStates];
        var dpSpCnt = new int[totalStates];
        var dpFired = new bool[totalStates];
        var dpRegime = new int[totalStates];
        var dpPrev = new int[totalStates];
        var dpPortals = new List<ZeroBakePortal>?[totalStates];
        Array.Fill(dpArr, float.PositiveInfinity);
        Array.Fill(dpPrev, -1);

        // Base transitions: Start (0) -> Slot i (poi = i + 1)
        for (int i = 0; i < k; i++)
        {
            var leg = EvaluateTransitionFromMatrix(
                matrix, 0, i + 1, t0, initJog, initSpRem, initSpCd, initMoon, allowAutoSprint,
                avoidGoal: !allowEarlyGoalPass, updraftClock);
            if (!float.IsFinite(leg.ArrivalSec))
                continue;

            int idx = ((1 << i) * k) + i;
            dpArr[idx] = leg.ArrivalSec;
            dpJog[idx] = leg.HasJog;
            dpSpRem[idx] = leg.SprintRemSec;
            dpSpCd[idx] = leg.SprintCdRemSec;
            dpSpCnt[idx] = leg.FiredSprint ? 1 : 0;
            dpFired[idx] = leg.FiredSprint;
            dpRegime[idx] = leg.UsedRegime;
            dpPortals[idx] = leg.Portals;
        }

        // Held-Karp exact DP using O(1) pairwise matrix lookups
        for (int mask = 1; mask < maskCount; mask++)
        {
            for (int last = 0; last < k; last++)
            {
                if ((mask & (1 << last)) == 0)
                    continue;
                int curIdx = (mask * k) + last;
                if (!float.IsFinite(dpArr[curIdx]))
                    continue;

                float curArr = dpArr[curIdx];
                bool curJog = dpJog[curIdx];
                float curSpRem = dpSpRem[curIdx];
                float curSpCd = dpSpCd[curIdx];
                int curSpCnt = dpSpCnt[curIdx];
                int srcPoi = last + 1;

                for (int nxt = 0; nxt < k; nxt++)
                {
                    if ((mask & (1 << nxt)) != 0)
                        continue;

                    var leg = EvaluateTransitionFromMatrix(
                        matrix, srcPoi, nxt + 1, curArr, curJog, curSpRem, curSpCd, initMoon, allowAutoSprint,
                        avoidGoal: !allowEarlyGoalPass, updraftClock);
                    if (!float.IsFinite(leg.ArrivalSec))
                        continue;

                    int nxtIdx = ((mask | (1 << nxt)) * k) + nxt;
                    if (leg.ArrivalSec < dpArr[nxtIdx])
                    {
                        dpArr[nxtIdx] = leg.ArrivalSec;
                        dpJog[nxtIdx] = leg.HasJog;
                        dpSpRem[nxtIdx] = leg.SprintRemSec;
                        dpSpCd[nxtIdx] = leg.SprintCdRemSec;
                        dpSpCnt[nxtIdx] = curSpCnt + (leg.FiredSprint ? 1 : 0);
                        dpFired[nxtIdx] = leg.FiredSprint;
                        dpRegime[nxtIdx] = leg.UsedRegime;
                        dpPrev[nxtIdx] = curIdx;
                        dpPortals[nxtIdx] = leg.Portals;
                    }
                }
            }
        }

        // Full mask -> Goal
        int fullMask = maskCount - 1;
        int bestFinal = -1;
        PlatformLegResult bestGoalLeg = new(float.PositiveInfinity, false, 0f, 0f, false, 0, null);

        for (int last = 0; last < k; last++)
        {
            int curIdx = (fullMask * k) + last;
            if (!float.IsFinite(dpArr[curIdx]))
                continue;

            var gLeg = EvaluateTransitionFromMatrix(
                matrix, last + 1, goalPoi, dpArr[curIdx], dpJog[curIdx], dpSpRem[curIdx], dpSpCd[curIdx], initMoon, allowAutoSprint,
                avoidGoal: false, updraftClock);
            if (gLeg.ArrivalSec < bestGoalLeg.ArrivalSec)
            {
                bestGoalLeg = gLeg;
                bestFinal = curIdx;
            }
        }

        if (bestFinal < 0 || !float.IsFinite(bestGoalLeg.ArrivalSec))
            return null;

        var steps = new List<TourStep>(k + 1);
        int trace = bestFinal;
        while (trace >= 0)
        {
            int local = trace % k;
            int slot = slots[local];
            int nid = ctx.TrophyNodeIds[slot];
            steps.Add(new TourStep(
                slot, nid, ctx.TrophyPlatformIds[slot], ctx.Surface.Nodes[nid].Position,
                dpFired[trace], dpJog[trace], dpSpRem[trace], dpRegime[trace], dpArr[trace], dpPortals[trace] ?? []));
            trace = dpPrev[trace];
        }
        steps.Reverse();
        steps.Add(new TourStep(
            -1, ctx.GoalNodeId, ctx.GoalPlatformId, goalPos,
            bestGoalLeg.FiredSprint, bestGoalLeg.HasJog, bestGoalLeg.SprintRemSec, bestGoalLeg.UsedRegime,
            bestGoalLeg.ArrivalSec, bestGoalLeg.Portals ?? []));

        totalSeconds = bestGoalLeg.ArrivalSec - t0;
        totalSprints = dpSpCnt[bestFinal] + (bestGoalLeg.FiredSprint ? 1 : 0);
        return steps;
    }

    private static List<TourStep>? SolveBeamTour(
        ZeroBakeCourseContext ctx,
        PairwiseMatrix matrix,
        float t0,
        List<int> slots,
        bool initJog,
        float initSpRem,
        float initSpCd,
        bool initMoon,
        bool allowAutoSprint,
        UpdraftClockObservation? updraftClock,
        bool allowEarlyGoalPass,
        int beamWidth,
        out float totalSeconds,
        out int totalSprints)
    {
        totalSeconds = float.PositiveInfinity;
        totalSprints = 0;

        int k = slots.Count;
        int goalPoi = k + 1;
        var beam = new List<(int Mask, int Poi, float Time, bool Jog, float SpRem, float SpCd, int SpCnt, List<TourStep> Steps)>
        {
            (0, 0, t0, initJog, initSpRem, initSpCd, 0, [])
        };

        for (int depth = 0; depth < k && beam.Count > 0; depth++)
        {
            var next = new List<(int Mask, int Poi, float Time, bool Jog, float SpRem, float SpCd, int SpCnt, List<TourStep> Steps)>(beam.Count * 4);
            for (int bi = 0; bi < beam.Count; bi++)
            {
                var b = beam[bi];
                for (int i = 0; i < k; i++)
                {
                    if ((b.Mask & (1 << i)) != 0)
                        continue;

                    int slot = slots[i];
                    int nid = ctx.TrophyNodeIds[slot];
                    int dPlat = ctx.TrophyPlatformIds[slot];
                    Vector3 dPos = ctx.Surface.Nodes[nid].Position;

                    var leg = EvaluateTransitionFromMatrix(
                        matrix, b.Poi, i + 1, b.Time, b.Jog, b.SpRem, b.SpCd, initMoon, allowAutoSprint,
                        avoidGoal: !allowEarlyGoalPass, updraftClock);
                    if (!float.IsFinite(leg.ArrivalSec))
                        continue;

                    var newSteps = new List<TourStep>(b.Steps)
                    {
                        new(slot, nid, dPlat, dPos, leg.FiredSprint, leg.HasJog, leg.SprintRemSec, leg.UsedRegime, leg.ArrivalSec, leg.Portals ?? [])
                    };
                    next.Add((b.Mask | (1 << i), i + 1, leg.ArrivalSec, leg.HasJog, leg.SprintRemSec, leg.SprintCdRemSec, b.SpCnt + (leg.FiredSprint ? 1 : 0), newSteps));
                }
            }

            next.Sort((a, b) => a.Time.CompareTo(b.Time));
            if (next.Count > beamWidth)
                next.RemoveRange(beamWidth, next.Count - beamWidth);
            beam = next;
        }

        if (beam.Count == 0)
            return null;

        Vector3 goalPos = matrix.PoiPositions[goalPoi];
        List<TourStep>? bestSteps = null;
        float bestArr = float.PositiveInfinity;
        int bestSp = 0;

        foreach (var b in beam)
        {
            var gLeg = EvaluateTransitionFromMatrix(
                matrix, b.Poi, goalPoi, b.Time, b.Jog, b.SpRem, b.SpCd, initMoon, allowAutoSprint,
                avoidGoal: false, updraftClock);
            if (gLeg.ArrivalSec < bestArr)
            {
                bestArr = gLeg.ArrivalSec;
                bestSp = b.SpCnt + (gLeg.FiredSprint ? 1 : 0);
                bestSteps = new List<TourStep>(b.Steps)
                {
                    new(-1, ctx.GoalNodeId, ctx.GoalPlatformId, goalPos, gLeg.FiredSprint, gLeg.HasJog, gLeg.SprintRemSec, gLeg.UsedRegime, gLeg.ArrivalSec, gLeg.Portals ?? [])
                };
            }
        }

        if (bestSteps == null)
            return null;

        totalSeconds = bestArr - t0;
        totalSprints = bestSp;
        return bestSteps;
    }

    private static PairwiseMatrix BuildPairwiseMatrix(
        ZeroBakeCourseContext ctx,
        int originNode,
        int originPlat,
        Vector3 originPos,
        List<int> slots,
        bool initJog,
        float initSpRem,
        bool initMoon,
        bool allowAutoSprint,
        HashSet<(int PortalId, int Regime, bool AvoidGoal)> rejectedKeys)
    {
        UpdateLbIndex(ctx);
        int k = slots.Count;
        int m = k + 2; // 0=origin, 1..k=slots, k+1=Goal
        var poiNodes = new int[m];
        var poiPlats = new int[m];
        var poiPositions = new Vector3[m];

        poiNodes[0] = originNode;
        poiPlats[0] = originPlat;
        poiPositions[0] = originPos;

        for (int i = 0; i < k; i++)
        {
            int s = slots[i];
            int nid = ctx.TrophyNodeIds[s];
            poiNodes[i + 1] = nid;
            poiPlats[i + 1] = ctx.TrophyPlatformIds[s];
            poiPositions[i + 1] = ctx.Surface.Nodes[nid].Position;
        }

        poiNodes[k + 1] = ctx.GoalNodeId;
        poiPlats[k + 1] = ctx.GoalPlatformId;
        poiPositions[k + 1] = ctx.Surface.Nodes[ctx.GoalNodeId].Position;

        int baseRegime = initJog ? 1 : 0;
        var regimeComputed = new bool[4];
        var regimes = new List<int>(3) { baseRegime };
        if (allowAutoSprint && !initJog)
            regimes.Add(1);
        if (initSpRem > 0.25f || (allowAutoSprint && !initJog))
            regimes.Add(2);
        foreach (int r in regimes)
            regimeComputed[r] = true;

        var legs = new PrecomputedLeg[4, 2, m, m];

        // Parallelize across (srcPoi in 0..k, regime, avoidGoal)
        var tasks = new List<(int SrcPoi, int Regime, bool AvoidGoal)>(regimes.Count * (k + 1) * 2);
        for (int ri = 0; ri < regimes.Count; ri++)
        {
            int r = regimes[ri];
            for (int src = 0; src <= k; src++)
            {
                if (k > 0)
                    tasks.Add((src, r, true));
                tasks.Add((src, r, false));
            }
        }

        Parallel.For(0, tasks.Count, GetSolverParallelOptions(double.PositiveInfinity), ti =>
        {
            using var _prio = ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground();
            var (src, r, avoidGoal) = tasks[ti];
            RunSingleSourcePlatformDijkstra(
                ctx, src, r, avoidGoal, poiNodes, poiPlats, poiPositions, rejectedKeys, legs);
        });

        return new PairwiseMatrix
        {
            PoiCount = m,
            PoiNodes = poiNodes,
            PoiPlats = poiPlats,
            PoiPositions = poiPositions,
            BaseRegime = baseRegime,
            Legs = legs,
            RegimeComputed = regimeComputed
        };
    }

    private static void EnsureSprintRegimeComputed(
        ZeroBakeCourseContext ctx,
        PairwiseMatrix matrix,
        HashSet<(int PortalId, int Regime, bool AvoidGoal)> rejectedKeys)
    {
        UpdateLbIndex(ctx);
        int m = matrix.PoiCount;
        int k = m - 2;
        matrix.RegimeComputed[2] = true;
        var tasks = new List<(int SrcPoi, bool AvoidGoal)>((k + 1) * 2);
        for (int src = 0; src <= k; src++)
        {
            if (k > 0)
                tasks.Add((src, true));
            tasks.Add((src, false));
        }

        Parallel.For(0, tasks.Count, GetSolverParallelOptions(double.PositiveInfinity), ti =>
        {
            using var _prio = ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground();
            var (src, avoidGoal) = tasks[ti];
            RunSingleSourcePlatformDijkstra(
                ctx, src, regime: 2, avoidGoal, matrix.PoiNodes, matrix.PoiPlats, matrix.PoiPositions, rejectedKeys, matrix.Legs);
        });
    }

    private static void RefreshDirtyMatrixRows(
        ZeroBakeCourseContext ctx,
        PairwiseMatrix matrix,
        HashSet<(int PortalId, int Regime, bool AvoidGoal)> rejectedKeys,
        HashSet<int> dirtyPortalIds)
    {
        int m = matrix.PoiCount;
        int k = m - 2;
        var dirtyTasks = new List<(int SrcPoi, int Regime, bool AvoidGoal)>();

        for (int r = 0; r < 4; r++)
        {
            if (!matrix.RegimeComputed[r])
                continue;
            for (int avoidIdx = 0; avoidIdx <= 1; avoidIdx++)
            {
                if (avoidIdx == 1 && k == 0)
                    continue;
                for (int src = 0; src <= k; src++)
                {
                    bool rowDirty = false;
                    for (int dst = 0; dst < m && !rowDirty; dst++)
                    {
                        var portals = matrix.Legs[r, avoidIdx, src, dst].Portals;
                        if (portals == null)
                            continue;
                        for (int pi = 0; pi < portals.Count; pi++)
                        {
                            if (dirtyPortalIds.Contains(portals[pi].Id))
                            {
                                rowDirty = true;
                                break;
                            }
                        }
                    }
                    if (rowDirty)
                        dirtyTasks.Add((src, r, avoidIdx == 1));
                }
            }
        }

        if (dirtyTasks.Count == 0)
            return;

        UpdateLbIndex(ctx);
        Parallel.For(0, dirtyTasks.Count, GetSolverParallelOptions(double.PositiveInfinity), ti =>
        {
            using var _prio = ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground();
            var (src, r, avoidGoal) = dirtyTasks[ti];
            RunSingleSourcePlatformDijkstra(
                ctx, src, r, avoidGoal, matrix.PoiNodes, matrix.PoiPlats, matrix.PoiPositions, rejectedKeys, matrix.Legs);
        });
    }

    private static int FindReachableOriginNode(ZeroBakeCourseContext ctx, Vector3 playerPos)
    {
        var nearby = new List<int>(64);
        ctx.Surface.QueryNearbyNodes(playerPos, radiusXZ: 4.5f, nearby);
        if (nearby.Count == 0)
            return ctx.Surface.FindNearestNode(playerPos, maxRadiusXZ: 4.5f, maxDeltaY: 4.5f);

        var cands = new List<(int NodeId, float DistSq, float dXZ, float dY)>(nearby.Count);
        for (int i = 0; i < nearby.Count; i++)
        {
            int nid = nearby[i];
            var np = ctx.Surface.Nodes[nid].Position;
            float dY = MathF.Abs(np.Y - playerPos.Y);
            if (dY > 2.5f)
                continue;
            float dXZ = HorizontalDist(playerPos, np);
            cands.Add((nid, Vector3.DistanceSquared(playerPos, np), dXZ, dY));
        }

        if (cands.Count == 0)
            return ctx.Surface.FindNearestNode(playerPos, maxRadiusXZ: 4.5f, maxDeltaY: 4.5f);

        cands.Sort((a, b) =>
        {
            int ya = a.dY <= 0.65f ? 0 : 1;
            int yb = b.dY <= 0.65f ? 0 : 1;
            int c = ya.CompareTo(yb);
            return c != 0 ? c : a.DistSq.CompareTo(b.DistSq);
        });
        for (int i = 0; i < cands.Count && i < 64; i++)
        {
            var c = cands[i];
            if (c.dXZ <= 0.12f && c.dY <= 0.25f)
                return c.NodeId;
            if (IsOriginChordClear(ctx.Scene, playerPos, ctx.Surface.Nodes[c.NodeId].Position))
                return c.NodeId;
        }
        return cands[0].NodeId;
    }

    private static bool IsOriginChordClear(CourseScene scene, Vector3 a, Vector3 b)
    {
        float dXZ = HorizontalDist(a, b);
        if (dXZ <= 0.15f)
            return MathF.Abs(b.Y - a.Y) <= FfxivPhysicsConstants.MaxStepHeight * 0.85f;

        int steps = Math.Max(2, (int)MathF.Ceiling(dXZ / 0.18f));
        float maxSampleStep = FfxivPhysicsConstants.MaxStepHeight * 0.85f;
        var mesh = scene.Collision;
        float prevY = a.Y;
        Vector3 prevBody = new(a.X, a.Y + 0.90f, a.Z);

        for (int i = 1; i <= steps; i++)
        {
            float t = (float)i / steps;
            float x = a.X + (b.X - a.X) * t;
            float z = a.Z + (b.Z - a.Z) * t;

            if (!mesh.RaycastDown(x, prevY + FfxivPhysicsConstants.MaxStepHeight + 0.25f, z, FfxivPhysicsConstants.MaxStepHeight * 2.0f + 0.45f, out RaycastHit hit, walkableOnly: true))
                return false;
            if (MathF.Abs(hit.Point.Y - prevY) > maxSampleStep)
                return false;
            // Skip wall clearance check on step 1 so standing flush against a pillar allows walking away from it
            if ((i >= 2 || i == steps) &&
                !SurfaceGraphBuilder.HasBodyWallClearance(hit.Point, mesh, radius: 0.32f, checkUpperWallSphere: true))
            {
                return false;
            }

            Vector3 curBody = new(hit.Point.X, hit.Point.Y + 0.90f, hit.Point.Z);
            if (mesh.SweepSphere(prevBody, curBody, 0.30f, out _, ignoreFlyThrough: true, walkableOnly: false, skipStart: i == 1))
                return false;

            prevY = hit.Point.Y;
            prevBody = curBody;
        }
        return MathF.Abs(b.Y - prevY) <= FfxivPhysicsConstants.MaxStepHeight * 0.85f + 0.10f;
    }

    private static int PackZoneKey(int platformId, Vector3 pos, bool isLargeOrTall)
    {
        if (!isLargeOrTall)
            return 0;
        int zx = (int)MathF.Floor(pos.X / 1.35f);
        int zy = (int)MathF.Floor(pos.Y / 2.0f);
        int zz = (int)MathF.Floor(pos.Z / 1.35f);
        return ((zx & 0x3FF) << 20) | ((zy & 0x3FF) << 10) | (zz & 0x3FF);
    }

    private static void RunSingleSourcePlatformDijkstra(
        ZeroBakeCourseContext ctx,
        int srcPoi,
        int regime,
        bool avoidGoal,
        int[] poiNodes,
        int[] poiPlats,
        Vector3[] poiPositions,
        HashSet<(int PortalId, int Regime, bool AvoidGoal)> rejectedKeys,
        PrecomputedLeg[,,,] legs)
    {
        int avoidIdx = avoidGoal ? 1 : 0;
        int srcNode = poiNodes[srcPoi];
        int srcPlat = poiPlats[srcPoi];
        Vector3 srcPos = poiPositions[srcPoi];
        int m = poiPlats.Length;

        float vAvail = regime switch
        {
            3 => FfxivPhysicsConstants.MoonsporeSpeed,
            2 => FfxivPhysicsConstants.SprintSpeed,
            1 => FfxivPhysicsConstants.JogSpeed,
            _ => FfxivPhysicsConstants.RunSpeed
        };

        // Group destination POIs by platform for O(1) settlement checks
        var poisByPlat = new Dictionary<int, List<int>>(m);
        for (int dp = 0; dp < m; dp++)
        {
            if (dp == srcPoi)
                continue;
            int dPlat = poiPlats[dp];
            if (!poisByPlat.TryGetValue(dPlat, out var list))
            {
                list = new List<int>(2);
                poisByPlat[dPlat] = list;
            }
            list.Add(dp);
        }

        var bestPoiTime = new float[m];
        var bestPoiState = new (int Plat, int Zone, bool InUpdraft)[m];
        var bestPoiHasState = new bool[m];
        Array.Fill(bestPoiTime, float.PositiveInfinity);

        // Initialize direct same-platform walk times (so DropOff shortcuts compete directly against walking)
        if (poisByPlat.TryGetValue(srcPlat, out var samePlatPois))
        {
            for (int i = 0; i < samePlatPois.Count; i++)
            {
                int dp = samePlatPois[i];
                float d = ctx.GetIntraPlatformWalkDist(srcNode, poiNodes[dp], srcPos, poiPositions[dp]);
                bestPoiTime[dp] = (d / vAvail) * 1.05f;
            }
        }

        bool srcLargeOrTall = ctx.IsLargePlatform(srcPlat) || ctx.TallPlatforms.Contains(srcPlat) || ctx.WalkDistPlatforms.Contains(srcPlat);
        var startKey = (srcPlat, PackZoneKey(srcPlat, srcPos, srcLargeOrTall), false);

        var bestTime = new Dictionary<(int Plat, int Zone, bool InUpdraft), float>(192) { [startKey] = 0f };
        var curPos = new Dictionary<(int Plat, int Zone, bool InUpdraft), Vector3>(192) { [startKey] = srcPos };
        var curNode = new Dictionary<(int Plat, int Zone, bool InUpdraft), int>(192) { [startKey] = srcNode };
        var curInDir = new Dictionary<(int Plat, int Zone, bool InUpdraft), Vector2>(192);
        var prevState = new Dictionary<(int Plat, int Zone, bool InUpdraft), (int Plat, int Zone, bool InUpdraft)>(192);
        var viaPortal = new Dictionary<(int Plat, int Zone, bool InUpdraft), ZeroBakePortal>(192);

        LbIndex ix = GetLbIndex(ctx);
        float[] bestArr = ArrayPool<float>.Shared.Rent(ix.StateToIdx.Count + 1);
        Array.Fill(bestArr, float.PositiveInfinity);
        if (ix.StateToIdx.TryGetValue(startKey, out int startIdx))
            bestArr[startIdx] = 0f;

        try
        {
            var pq = new PriorityQueue<(int Plat, int Zone, bool InUpdraft), float>();
            pq.Enqueue(startKey, 0f);

            while (pq.TryDequeue(out var uKey, out float tU))
            {
                if (bestTime.TryGetValue(uKey, out float recorded) && tU > recorded)
                    continue;

                int uPlat = uKey.Plat;
                int uNode = curNode[uKey];
                Vector3 pU = curPos[uKey];

                // Evaluate direct walk to any destination POI located on uPlat
                if (poisByPlat.TryGetValue(uPlat, out var herePois))
                {
                    for (int hi = 0; hi < herePois.Count; hi++)
                    {
                        int dp = herePois[hi];
                        if (uKey.InUpdraft && HorizontalDist(pU, poiPositions[dp]) > 1.25f)
                            continue;
                        float tailDist = ctx.GetIntraPlatformWalkDist(uNode, poiNodes[dp], pU, poiPositions[dp]);
                        float candPoiTime = tU + (tailDist / vAvail) * 1.05f;
                        if (tailDist > 1.5f && curInDir.TryGetValue(uKey, out var landDir) && landDir != Vector2.Zero)
                        {
                            float odx = poiPositions[dp].X - pU.X;
                            float odz = poiPositions[dp].Z - pU.Z;
                            float oLen = MathF.Sqrt(odx * odx + odz * odz);
                            if (oLen > 1e-3f)
                            {
                                float cosOut = Vector2.Dot(landDir, new Vector2(odx / oLen, odz / oLen));
                                if (cosOut < 0.85f)
                                    candPoiTime += (0.85f - cosOut) * (cosOut < 0.25f ? 0.26f : 0.12f);
                            }
                        }
                        if (candPoiTime < bestPoiTime[dp])
                        {
                            bestPoiTime[dp] = candPoiTime;
                            bestPoiState[dp] = uKey;
                            bestPoiHasState[dp] = true;
                        }
                    }
                }

                ix.OutgoingByPlat.TryGetValue(uPlat, out PortalLbEntry[]? pes);
                var outs = ctx.GetOutgoing(uPlat);
                for (int i = 0; i < outs.Count; i++)
                {
                    if (pes != null)
                    {
                        ref readonly var pe = ref pes[i];
                        float bx = pe.X - pU.X;
                        float bz = pe.Z - pU.Z;
                        float eu = MathF.Max(0f, MathF.Sqrt(bx * bx + bz * bz) - 0.35f);
                        if (tU + (eu / vAvail) * 1.05f + ix.LowerBoundByPortalId[pe.Id] > bestArr[pe.StateIdx] + 1e-4f)
                            continue;
                    }

                    var p = outs[i];
                    if (p.Kind == ZeroBakePortalKind.SpeedBoost)
                        continue;
                    if (uKey.InUpdraft && (p.Kind != ZeroBakePortalKind.Updraft || HorizontalDist(pU, p.FromPos) > 4.5f))
                        continue;
                    if (rejectedKeys.Contains((p.Id, regime, avoidGoal)))
                        continue;
                    if (avoidGoal && p.PassesNearGoal)
                        continue;
                    if (avoidGoal && p.ToNodeId >= 0 && ctx.Surface.Nodes[p.ToNodeId].IsGoalZone)
                        continue;
                    float speedSlack = regime == 0 ? 0.05f : 0.25f;
                    if (p.Kind != ZeroBakePortalKind.Updraft && p.RequiredGroundSpeed > vAvail + speedSlack)
                        continue;

                    // Use physical duration + bounded risk penalty (never raw AutoExpectedCost which inflates to 3..25s!)
                    float walkDist = ctx.GetIntraPlatformWalkDist(uNode, p.FromNodeId, pU, p.FromPos);
                    float flightSec = p.EstimatedFlightSeconds;
                    float transitionPen = p.Kind == ZeroBakePortalKind.DropOff
                        ? 0.04f
                        : (p.Kind == ZeroBakePortalKind.Jump ? 0.08f : 0f);
                    Vector2 launchDir = Vector2.Zero;
                    float ldx = p.ToPos.X - p.FromPos.X;
                    float ldz = p.ToPos.Z - p.FromPos.Z;
                    float lLen = MathF.Sqrt(ldx * ldx + ldz * ldz);
                    if (lLen > 1e-3f)
                        launchDir = new Vector2(ldx / lLen, ldz / lLen);
                    if (curInDir.TryGetValue(uKey, out var inDir) && inDir != Vector2.Zero && launchDir != Vector2.Zero)
                    {
                        float cosTurn = Vector2.Dot(inDir, launchDir);
                        if (cosTurn < 0.85f)
                            transitionPen += (0.85f - cosTurn) * (walkDist < 2.5f ? 0.35f : 0.16f);
                    }
                    // Tie-breaker only: prefer an equally fast landing that a small takeoff error cannot turn into another layer
                    if (p.Kind is ZeroBakePortalKind.Jump or ZeroBakePortalKind.DropOff && p.ToNodeId >= 0 && ctx.BesideHigherRim[p.ToNodeId])
                        transitionPen += 0.10f;
                    JumpEdge? cachedEdge = null;
                    bool isSamePlatFork = p.FromPlatformId == p.ToPlatformId && ctx.WalkDistPlatforms.Contains(p.ToPlatformId);
                    int actualLandNode = p.ToNodeId;
                    Vector3 actualLandPos = p.ToPos;
                    if (ctx.VerifiedJumpCache.TryGetValue((p.Id, regime, avoidGoal), out cachedEdge))
                    {
                        if (cachedEdge == null)
                            continue;
                        float physSec = cachedEdge.PhysicalSeconds > 0.05f ? cachedEdge.PhysicalSeconds : flightSec;
                        float riskPen = MathF.Min(OnlineJumpSynthesizerV3.MaxRiskPenaltySec, cachedEdge.FailureProbability * OnlineJumpSynthesizerV3.RiskPenaltySecPerUnit);
                        flightSec = physSec + riskPen;
                        if (isSamePlatFork)
                        {
                            flightSec += MathF.Min(6.0f, OnlineJumpSynthesizerV3.LowClearancePenaltySec(cachedEdge));
                            int rwNode = ctx.Surface.FindNearestNode(cachedEdge.RunwayStart, maxRadiusXZ: 1.2f, maxDeltaY: 0.8f, requiredPlatformId: p.FromPlatformId);
                            if (rwNode >= 0)
                            {
                                float actualWalkToRw = ctx.GetIntraPlatformWalkDist(uNode, rwNode, pU, cachedEdge.RunwayStart);
                                walkDist = MathF.Max(walkDist, actualWalkToRw);
                            }
                            int ln = ctx.Surface.FindNearestNode(cachedEdge.LandingPoint, maxRadiusXZ: 1.2f, maxDeltaY: 0.8f, requiredPlatformId: p.ToPlatformId);
                            if (ln >= 0)
                            {
                                actualLandNode = ln;
                                actualLandPos = cachedEdge.LandingPoint;
                            }
                        }
                        if (cachedEdge.RequiresPrecisionAlign)
                            transitionPen += 0.25f;
                        if (cachedEdge.StandDuringStartup)
                            transitionPen += 0.45f;
                        if (!cachedEdge.SupportsRolling && p.Kind == ZeroBakePortalKind.Jump)
                            transitionPen += 0.25f;
                        if (cachedEdge.Speed == SpeedMode.Walk && regime >= 1)
                            transitionPen += 0.30f;
                    }

                    float tAtPad = tU + (walkDist / vAvail) * 1.05f;
                    if (p.Kind != ZeroBakePortalKind.Updraft &&
                        prevState.TryGetValue(uKey, out var parentKey) &&
                        parentKey.Plat == p.ToPlatformId)
                    {
                        transitionPen += 0.35f;
                    }
                    float tArrive = tAtPad + flightSec + transitionPen;

                    bool dstInUpdraft = p.Kind != ZeroBakePortalKind.Updraft &&
                                        (p.TouchesUpdraft || (cachedEdge != null && OnlineJumpSynthesizerV3.DoesEdgeTouchUnintendedUpdraft(ctx.Scene, cachedEdge)));
                    bool dstLargeOrTall = ctx.IsLargePlatform(p.ToPlatformId) || ctx.TallPlatforms.Contains(p.ToPlatformId) || ctx.WalkDistPlatforms.Contains(p.ToPlatformId);
                    var dstKey = (p.ToPlatformId, PackZoneKey(p.ToPlatformId, p.ToPos, dstLargeOrTall), dstInUpdraft);
                    if (!bestTime.TryGetValue(dstKey, out float existing) || tArrive < existing)
                    {
                        bestTime[dstKey] = tArrive;
                        float lbSafeArrive = isSamePlatFork && actualLandPos != p.ToPos
                            ? tArrive + (HorizontalDist(p.ToPos, actualLandPos) * 1.05f) / FfxivPhysicsConstants.RunSpeed
                            : tArrive;
                        if (ix.StateToIdx.TryGetValue(dstKey, out int dstIdx) && lbSafeArrive < bestArr[dstIdx])
                            bestArr[dstIdx] = lbSafeArrive;
                        curPos[dstKey] = actualLandPos;
                        curNode[dstKey] = actualLandNode;
                        curInDir[dstKey] = (isSamePlatFork && cachedEdge != null)
                            ? new Vector2(MathF.Sin(cachedEdge.HeadingRad), MathF.Cos(cachedEdge.HeadingRad))
                            : launchDir;
                        prevState[dstKey] = uKey;
                        viaPortal[dstKey] = p;
                        pq.Enqueue(dstKey, tArrive);
                    }
                }
            }
        }
        finally
        {
            ArrayPool<float>.Shared.Return(bestArr);
        }

        for (int dstPoi = 0; dstPoi < m; dstPoi++)
        {
            if (dstPoi == srcPoi)
            {
                legs[regime, avoidIdx, srcPoi, dstPoi] = new PrecomputedLeg(true, 0f, 0f, 0f, []);
                continue;
            }

            if (!float.IsFinite(bestPoiTime[dstPoi]))
            {
                legs[regime, avoidIdx, srcPoi, dstPoi] = default;
                continue;
            }

            if (!bestPoiHasState[dstPoi])
            {
                legs[regime, avoidIdx, srcPoi, dstPoi] = new PrecomputedLeg(true, bestPoiTime[dstPoi], 0f, 0f, []);
                continue;
            }

            var seq = new List<ZeroBakePortal>();
            var trace = bestPoiState[dstPoi];
            while (trace != startKey && prevState.TryGetValue(trace, out var pp))
            {
                seq.Add(viaPortal[trace]);
                trace = pp;
            }
            seq.Reverse();

            float firstPeriodicAt = 0f;
            float firstPeriodicPeriod = 0f;
            float walkAccum = 0f;
            Vector3 trackPos = srcPos;
            int trackNode = srcNode;
            for (int si = 0; si < seq.Count; si++)
            {
                var p = seq[si];
                walkAccum += (ctx.GetIntraPlatformWalkDist(trackNode, p.FromNodeId, trackPos, p.FromPos) / vAvail) * 1.05f;
                if (firstPeriodicPeriod <= 0.1f && p.Kind == ZeroBakePortalKind.Updraft && p.CyclePeriodSeconds > 0.5f)
                {
                    firstPeriodicAt = walkAccum;
                    firstPeriodicPeriod = p.CyclePeriodSeconds;
                }
                walkAccum += p.EstimatedFlightSeconds;
                trackPos = p.ToPos;
                trackNode = p.ToNodeId;
            }

            legs[regime, avoidIdx, srcPoi, dstPoi] = new PrecomputedLeg(
                Reachable: true,
                BaseDurationSec: bestPoiTime[dstPoi],
                TimeToFirstPeriodicUpdraftSec: firstPeriodicAt,
                FirstPeriodicUpdraftPeriodSec: firstPeriodicPeriod,
                Portals: seq);
        }
    }

    private static PlatformLegResult EvaluateTransitionFromMatrix(
        PairwiseMatrix matrix,
        int srcPoi,
        int dstPoi,
        float tStart,
        bool hasJog,
        float sprintRem,
        float sprintCd,
        bool hasMoon,
        bool allowAutoSprint,
        bool avoidGoal,
        UpdraftClockObservation? updraftClock)
    {
        float ComputeDuration(in PrecomputedLeg leg, float legStartT)
        {
            if (!leg.Reachable)
                return float.PositiveInfinity;
            float waitSec = 0f;
            if (updraftClock.HasValue && leg.FirstPeriodicUpdraftPeriodSec > 0.5f)
                waitSec = updraftClock.Value.ComputeWaitSeconds(legStartT + leg.TimeToFirstPeriodicUpdraftSec);
            return leg.BaseDurationSec + waitSec;
        }

        int fallbackRegime = hasJog && matrix.RegimeComputed[1] ? 1 : 0;
        int passiveRegime = (hasMoon && matrix.RegimeComputed[3]) ? 3 : fallbackRegime;
        if (passiveRegime == 3 && !float.IsFinite(ComputeDuration(matrix.Get(3, avoidGoal, srcPoi, dstPoi), tStart)))
            passiveRegime = fallbackRegime;
        const float TrophyDwellOverheadSec = 0.45f;
        float dwellSec = srcPoi > 0 ? TrophyDwellOverheadSec : 0f;

        if (!hasMoon && sprintRem > 0.25f && matrix.RegimeComputed[2])
        {
            var spPassiveLeg = matrix.Get(2, avoidGoal, srcPoi, dstPoi);
            float spPassiveDur = ComputeDuration(in spPassiveLeg, tStart);
            if (float.IsFinite(spPassiveDur) && sprintRem >= dwellSec + spPassiveDur + 1.15f)
                passiveRegime = 2;
        }
        var passiveLeg = matrix.Get(passiveRegime, avoidGoal, srcPoi, dstPoi);
        float passiveDur = ComputeDuration(in passiveLeg, tStart);

        var passiveRes = float.IsFinite(passiveDur)
            ? new PlatformLegResult(
                tStart + passiveDur, hasJog,
                MathF.Max(0f, sprintRem - passiveDur - dwellSec),
                MathF.Max(0f, sprintCd - passiveDur - dwellSec),
                false, passiveRegime, passiveLeg.Portals)
            : new PlatformLegResult(float.PositiveInfinity, hasJog, 0f, 0f, false, passiveRegime, null);

        bool canFireSprint = allowAutoSprint && !hasMoon && matrix.RegimeComputed[2] && sprintRem <= 0.05f && sprintCd <= 0.05f;
        if (canFireSprint)
        {
            float dXZ = HorizontalDist(matrix.PoiPositions[srcPoi], matrix.PoiPositions[dstPoi]);
            if (!hasJog || !float.IsFinite(passiveRes.ArrivalSec))
            {
                var spLeg = matrix.Get(2, avoidGoal, srcPoi, dstPoi);
                float spDur = ComputeDuration(in spLeg, tStart);
                if (float.IsFinite(spDur) &&
                    (!float.IsFinite(passiveRes.ArrivalSec) ||
                     (FfxivPhysicsConstants.SprintDurationSec >= spDur - 0.35f && tStart + spDur + 0.35f < passiveRes.ArrivalSec)))
                {
                    return new PlatformLegResult(
                        tStart + spDur,
                        true,
                        MathF.Max(0f, FfxivPhysicsConstants.SprintDurationSec - spDur),
                        MathF.Max(0f, FfxivPhysicsConstants.SprintCooldownSec - spDur),
                        true, 2, spLeg.Portals);
                }
            }
        }

        if (!float.IsFinite(passiveRes.ArrivalSec) && allowAutoSprint && !hasMoon && sprintCd > 0.05f && matrix.RegimeComputed[2])
        {
            var spLeg = matrix.Get(2, avoidGoal, srcPoi, dstPoi);
            float waitStart = tStart + sprintCd;
            float spDur = ComputeDuration(in spLeg, waitStart);
            if (float.IsFinite(spDur))
            {
                return new PlatformLegResult(
                    waitStart + spDur,
                    true,
                    MathF.Max(0f, FfxivPhysicsConstants.SprintDurationSec - spDur),
                    MathF.Max(0f, FfxivPhysicsConstants.SprintCooldownSec - spDur),
                    true, 2, spLeg.Portals);
            }
        }

        return passiveRes;
    }

    private static bool TryAssemblePlannedSegments(
        ZeroBakeCourseContext ctx,
        int originNode,
        Vector3 originPos,
        bool initJog,
        bool initMoon,
        List<TourStep> steps,
        FailedManeuverBlacklist? externalBlacklist,
        out List<RouteSegment> segments,
        out (int PortalId, int Regime, bool AvoidGoal)? failedKey,
        out bool rejectAllRegimes,
        Dictionary<int, HashSet<int>>? walkFailedOutgoingByIncoming = null,
        bool allowEarlyGoalPass = false)
    {
        segments = new List<RouteSegment>(steps.Count * 3);
        failedKey = null;
        rejectAllRegimes = false;
        int curNode = originNode;
        Vector3 curPos = originPos;
        int prevPortalId = -1;
        int prevSpeedBucket = 0;
        bool prevAvoidGoal = false;

        foreach (var step in steps)
        {
            bool avoidGoal = step.TrophySlot >= 0 && !allowEarlyGoalPass;
            int spdBucket = step.UsedRegime;
            bool useSprint = spdBucket == 2;
            bool useMoon = spdBucket == 3;
            MovementProfile prof = spdBucket == 0 ? MovementProfile.Run : MovementProfile.Jog;
            float walkSpeed = useMoon ? FfxivPhysicsConstants.MoonsporeSpeed : (useSprint ? FfxivPhysicsConstants.SprintSpeed : CharacterPhysicsSimulator.GetBaseCruiseSpeed(prof));
            ZeroBakePortal? lastPortal = null;

            for (int pi = 0; pi < step.Portals.Count; pi++)
            {
                var p = step.Portals[pi];
                var edge = ctx.VerifiedJumpCache.TryGetValue((p.Id, spdBucket, avoidGoal), out var cached)
                    ? cached
                    : null;
                if (edge == null)
                {
                    if (!OnlineJumpSynthesizerV3.TrySynthesizeVerifiedManeuver(ctx, p, prof, useSprint, useMoon, avoidGoal, out edge))
                    {
                        ctx.VerifiedJumpCache[(p.Id, spdBucket, avoidGoal)] = null;
                        failedKey = (p.Id, spdBucket, avoidGoal);
                        return false;
                    }
                    ctx.VerifiedJumpCache[(p.Id, spdBucket, avoidGoal)] = edge;
                }

                if (externalBlacklist != null && externalBlacklist.IsBlacklisted(edge))
                {
                    failedKey = (p.Id, spdBucket, avoidGoal);
                    rejectAllRegimes = true;
                    return false;
                }

                // Intra-platform walk to maneuver start
                Vector3 walkTarget = edge.RunwayStart;
                if (HorizontalDist(curPos, walkTarget) > 0.14f || MathF.Abs(curPos.Y - walkTarget.Y) > 0.35f)
                {
                    int wStart = ctx.Surface.FindNearestNode(curPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: p.FromPlatformId);
                    if (wStart < 0) wStart = curNode;
                    int wGoal = ctx.Surface.FindNearestNode(walkTarget, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: p.FromPlatformId);
                    if (wGoal < 0) wGoal = p.FromNodeId;
                    if (!TryBuildStringPulledWalkPath(ctx, wStart, wGoal, curPos, walkTarget, avoidGoal, avoidUpdrafts: p.Kind != ZeroBakePortalKind.Updraft, out var walkPts, prof))
                    {
                        if (prevPortalId >= 0 &&
                            ElasticTrajectoryOptimizerV3.RecordAndShouldBlameIncomingPortal(walkFailedOutgoingByIncoming, prevPortalId, p.Id))
                        {
                            failedKey = (prevPortalId, prevSpeedBucket, prevAvoidGoal);
                        }
                        else
                        {
                            failedKey = (p.Id, spdBucket, avoidGoal);
                        }
                        return false;
                    }
                    float wDist = ComputePolylineLengthXZ(walkPts);
                    segments.Add(new RouteSegment
                    {
                        Kind = RouteSegmentKind.Walk,
                        Waypoints = walkPts,
                        EstimatedSeconds = wDist / MathF.Max(1.0f, walkSpeed)
                    });
                }

                segments.Add(new RouteSegment
                {
                    Kind = edge.Kind switch
                    {
                        JumpEdgeKind.DropOff => RouteSegmentKind.DropOff,
                        JumpEdgeKind.Updraft => RouteSegmentKind.Updraft,
                        _ => RouteSegmentKind.Jump
                    },
                    Waypoints = [edge.RunwayStart, edge.LandingPoint],
                    Maneuver = edge,
                    EstimatedSeconds = edge.PhysicalSeconds > 0f ? edge.PhysicalSeconds : edge.Cost
                });

                int landNode = ctx.Surface.FindNearestNode(edge.LandingPoint, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: p.ToPlatformId);
                curNode = landNode >= 0 ? landNode : p.ToNodeId;
                curPos = edge.LandingPoint;
                lastPortal = p;
                prevPortalId = p.Id;
                prevSpeedBucket = spdBucket;
                prevAvoidGoal = avoidGoal;
            }

            // Final walk to trophy center (exact 0.0y, inside 0.50y server pickup trigger) or Goal
            if (HorizontalDist(curPos, step.DstPos) > 0.10f || MathF.Abs(curPos.Y - step.DstPos.Y) > 0.35f)
            {
                if (!TryBuildStringPulledWalkPath(ctx, curNode, step.DstNodeId, curPos, step.DstPos, avoidGoal, avoidUpdrafts: true, out var tailPts, prof))
                {
                    if (lastPortal != null)
                        failedKey = (lastPortal.Id, spdBucket, avoidGoal);
                    return false;
                }
                float tDist = ComputePolylineLengthXZ(tailPts);
                segments.Add(new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = tailPts,
                    EstimatedSeconds = tDist / MathF.Max(1.0f, walkSpeed)
                });
            }

            curNode = step.DstNodeId;
            curPos = step.DstPos;
        }

        return true;
    }

    internal static bool TryBuildStringPulledWalkPath(
        ZeroBakeCourseContext ctx,
        int startNodeId,
        int goalNodeId,
        Vector3 exactStart,
        Vector3 exactGoal,
        bool avoidGoal,
        bool avoidUpdrafts,
        out List<Vector3> result,
        MovementProfile profile = MovementProfile.Jog)
    {
        if (HorizontalDist(exactStart, exactGoal) <= 0.18f && MathF.Abs(exactStart.Y - exactGoal.Y) <= 0.35f)
        {
            result = [exactStart, exactGoal];
            return true;
        }

        Vector3 initPos = exactStart;
        if (ctx.Scene.Collision.RaycastDown(exactStart.X, exactStart.Y + 0.35f, exactStart.Z, 0.75f, out RaycastHit sh, walkableOnly: true) &&
            MathF.Abs(sh.Point.Y - exactStart.Y) <= 0.40f)
        {
            initPos = sh.Point;
        }
        var initState = CharacterState.CreateGrounded(initPos);

        // Fast 1-rollout direct chord check using the physics oracle
        if (HorizontalDist(exactStart, exactGoal) <= 48.0f &&
            TrySimulateDirectWalkChord(ctx.Scene, in initState, exactGoal, isFinalGoal: true, avoidGoal, avoidUpdrafts, profile, out _, isShortcut: true))
        {
            result = [exactStart, exactGoal];
            return true;
        }

        int startPlat = ctx.Surface.Nodes[startNodeId].PlatformId;
        int goalPlat = ctx.Surface.Nodes[goalNodeId].PlatformId;

        // The cheapest path can hug an inner corner the body cannot take, so the goal-directed one is tried before giving up.
        for (int attempt = 0; attempt < 2; attempt++)
        {
            bool goalDirected = attempt == 1;
            if (!TryRunSurfaceAStar(ctx, startNodeId, goalNodeId, exactStart, exactGoal, avoidGoal, avoidUpdrafts, restrictPlats: true, startPlat, goalPlat, out var parent, boundaryPenalty: 0.08f, goalDirected) &&
                !TryRunSurfaceAStar(ctx, startNodeId, goalNodeId, exactStart, exactGoal, avoidGoal, avoidUpdrafts, restrictPlats: false, startPlat, goalPlat, out parent, boundaryPenalty: 0.08f, goalDirected))
            {
                break;
            }

            var raw = new List<Vector3>(32);
            int trace = goalNodeId;
            while (trace != startNodeId && parent.TryGetValue(trace, out int p))
            {
                raw.Add(ctx.Surface.Nodes[trace].Position);
                trace = p;
            }
            raw.Add(exactStart);
            raw.Reverse();
            raw[0] = exactStart;
            raw[^1] = exactGoal;

            if (TryShortcutRawWithPhysics(ctx.Scene, raw, in initState, avoidGoal, avoidUpdrafts, profile, out var shortcut))
            {
                result = TightenWalkCornersWithPhysics(ctx.Scene, shortcut, in initState, avoidGoal, avoidUpdrafts, profile);
                return true;
            }
        }

        return TryBuildSafeInteriorWalkPath(ctx, startNodeId, goalNodeId, exactStart, exactGoal, avoidGoal, avoidUpdrafts, profile, out result);
    }

    private static bool TrySimulateDirectWalkChord(
        CourseScene scene,
        in CharacterState startState,
        Vector3 chordGoal,
        bool isFinalGoal,
        bool avoidGoal,
        bool avoidUpdrafts,
        MovementProfile profile,
        out CharacterState endState,
        bool isShortcut = false)
    {
        endState = startState;
        Vector3 originPos = startState.Position;
        float chordLenXZ = HorizontalDist(originPos, chordGoal);
        if (chordLenXZ <= 0.16f && MathF.Abs(originPos.Y - chordGoal.Y) <= 0.45f)
            return true;

        float invLen = 1.0f / MathF.Max(1e-4f, chordLenXZ);
        float cdx = (chordGoal.X - originPos.X) * invLen;
        float cdz = (chordGoal.Z - originPos.Z) * invLen;
        float nx = -cdz;
        float nz = cdx;

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        SpeedMode cruiseSpd = profile == MovementProfile.Run ? SpeedMode.Run : SpeedMode.Jog;
        var s = startState;
        const float dt = OnlineJumpSynthesizerV3.CanonicalSimDt;
        float arriveTol = isFinalGoal ? 0.18f : 0.22f;
        float arriveDy = isFinalGoal ? 0.55f : 0.70f;
        float segMinY = MathF.Min(originPos.Y, chordGoal.Y);
        bool checkUpdrafts = avoidUpdrafts &&
                             scene.Updrafts.Count > 0 &&
                             !ZeroBakeCourseContext.DoesPointTouchUpdraft(scene, chordGoal, extraRadius: 0.15f, maxDy: 1.40f);
        int maxTicks = Math.Max(24, (int)MathF.Ceiling((chordLenXZ / 2.2f + 1.4f) / dt));
        float bestDistXZ = chordLenXZ;
        float stallSec = 0f;
        var mesh = scene.Collision;
        Vector3 lastPos = s.Position;
        Vector3 lastClearancePos = s.Position;
        bool hasLastPos = false;

        for (int k = 0; k < maxTicks; k++)
        {
            float dXZ = HorizontalDist(s.Position, chordGoal);
            float sweptDXZ = hasLastPos ? DistancePointToSegmentXZ(chordGoal, lastPos, s.Position) : dXZ;
            float dY = MathF.Abs(chordGoal.Y - s.Position.Y);
            if (sweptDXZ <= arriveTol && dY <= arriveDy && s.State != JumpState.Falling)
            {
                endState = s;
                return true;
            }

            if (dXZ < bestDistXZ - 0.015f)
            {
                bestDistXZ = dXZ;
                stallSec = 0f;
            }
            else if ((stallSec += dt) > 0.25f)
            {
                return false;
            }

            Vector2 dir = dXZ > 1e-4f
                ? new Vector2((chordGoal.X - s.Position.X) / dXZ, (chordGoal.Z - s.Position.Z) / dXZ)
                : Vector2.Zero;
            bool finalFlatTail = isFinalGoal && dXZ < 0.28f && (chordGoal.Y - s.Position.Y) <= 0.20f;
            SpeedMode cmdSpd = finalFlatTail ? SpeedMode.Walk : cruiseSpd;

            Vector3 prevPos = s.Position;
            sim.Step(ref s, new MoveCommand(dir, cmdSpd, PressJump: false), dt, mesh);
            lastPos = prevPos;
            hasLastPos = true;

            if (s.State == JumpState.Falling && (s.AirTime > 0.24f || (s.AirTime > 0.10f && s.Position.Y < segMinY - 0.45f)))
                return false;
            if (s.Position.Y < segMinY - 1.20f)
                return false;
            float maxChordLat = (isShortcut && startState.Velocity.LengthSquared() > 0.5f && HorizontalDist(originPos, s.Position) <= 1.30f)
                ? 0.48f
                : 0.28f;
            if (DistancePointToSegmentXZ(s.Position, originPos, chordGoal) > maxChordLat)
                return false;
            if (avoidGoal && scene.Goal.ContainsPoint(s.Position, extraRadius: 0.28f))
                return false;
            if (checkUpdrafts && ZeroBakeCourseContext.DoesPointTouchUpdraft(scene, s.Position, extraRadius: 0.15f, maxDy: 1.40f, exemptOrigin: originPos))
                return false;

            if (!mesh.RaycastDown(s.Position.X, s.Position.Y + 0.45f, s.Position.Z, 1.05f, out RaycastHit cHit, walkableOnly: false) ||
                s.Position.Y - cHit.Point.Y > 0.55f)
            {
                return false;
            }
            if (!cHit.IsWalkable && cHit.Normal.Y < 0.45f && cHit.Point.Y > prevPos.Y + 0.25f)
                return false;

            if (!HasContinuousWalkSubSteps(mesh, prevPos, s.Position, checkPinchedSteep: true))
                return false;
            if (SurfaceGraphBuilder.IsBodySphereStopped(mesh, prevPos, s.Position, maxFacingDot: -0.2f))
                return false;

            if (s.Position.Y > prevPos.Y + 0.015f && cHit.Normal.Y < 0.635f &&
                IsPinchedSteepCorridor(mesh, s.Position, cHit.Normal))
            {
                return false;
            }

            if (isShortcut &&
                HorizontalDist(originPos, s.Position) >= 0.30f &&
                HorizontalDist(s.Position, chordGoal) >= 0.30f &&
                SurfaceGraphBuilder.IsCoveredBySteepUnwalkableFace(mesh, s.Position))
            {
                return false;
            }

            if (isShortcut &&
                HorizontalDist(originPos, s.Position) >= 0.45f &&
                HorizontalDist(s.Position, chordGoal) >= 0.45f)
            {
                if (prevPos.Y - cHit.Point.Y > 0.46f || prevPos.Y - s.Position.Y > 0.46f)
                    return false;
                if (HorizontalDist(lastClearancePos, s.Position) >= 0.20f)
                {
                    if (!SurfaceGraphBuilder.HasBodyWallClearance(s.Position, mesh, radius: 0.36f, checkUpperWallSphere: true))
                        return false;
                    Vector3 prevBody = new(lastClearancePos.X, lastClearancePos.Y + 0.90f, lastClearancePos.Z);
                    Vector3 curBody = new(s.Position.X, s.Position.Y + 0.90f, s.Position.Z);
                    if (mesh.SweepSphere(prevBody, curBody, 0.34f, out _, ignoreFlyThrough: true, walkableOnly: false))
                        return false;
                    lastClearancePos = s.Position;
                }
            }

            {
                bool supL = HasFloorOrRaisedWall(mesh, s.Position.X + nx * 0.19f, s.Position.Z + nz * 0.19f, s.Position.Y);
                bool supR = HasFloorOrRaisedWall(mesh, s.Position.X - nx * 0.19f, s.Position.Z - nz * 0.19f, s.Position.Y);
                if (supL != supR)
                {
                    float cliffSign = supL ? -1f : 1f;
                    if (!HasFloorOrRaisedWall(mesh, s.Position.X + nx * cliffSign * 0.15f, s.Position.Z + nz * cliffSign * 0.15f, s.Position.Y))
                        return false;
                }
            }
        }

        return false;
    }

    private static bool HasFloorOrRaisedWall(CollisionMesh m, float px, float pz, float refY)
    {
        if (!m.RaycastDown(px, refY + 0.45f, pz, 1.05f, out RaycastHit h, walkableOnly: false))
            return false;
        return (h.IsWalkable && refY - h.Point.Y <= 0.55f) ||
               (!h.IsWalkable && h.Point.Y >= refY - 0.10f);
    }

    private static bool IsPinchedSteepCorridor(CollisionMesh mesh, Vector3 pos, Vector3 surfaceNormal)
    {
        float hLen = MathF.Sqrt(surfaceNormal.X * surfaceNormal.X + surfaceNormal.Z * surfaceNormal.Z);
        if (hLen < 1e-4f)
            return false;
        float cx = -surfaceNormal.Z / hLen;
        float cz = surfaceNormal.X / hLen;
        float probeTopY = pos.Y + 0.75f;
        float dPos = 0.60f;
        float dNeg = 0.60f;
        bool risingPos = false;
        bool risingNeg = false;
        for (int ri = 1; ri <= 6; ri++)
        {
            float r = ri * 0.08f;
            if (dPos >= 0.60f &&
                mesh.RaycastDown(pos.X + cx * r, probeTopY, pos.Z + cz * r, 1.35f, out RaycastHit hPos, walkableOnly: false) &&
                !hPos.IsWalkable && hPos.Point.Y >= pos.Y - 0.50f && hPos.Point.Y <= pos.Y + 0.90f)
            {
                dPos = r;
                risingPos = hPos.Point.Y > pos.Y + 0.01f;
            }
            if (dNeg >= 0.60f &&
                mesh.RaycastDown(pos.X - cx * r, probeTopY, pos.Z - cz * r, 1.35f, out RaycastHit hNeg, walkableOnly: false) &&
                !hNeg.IsWalkable && hNeg.Point.Y >= pos.Y - 0.50f && hNeg.Point.Y <= pos.Y + 0.90f)
            {
                dNeg = r;
                risingNeg = hNeg.Point.Y > pos.Y + 0.01f;
            }
            if (dPos < 0.60f && dNeg < 0.60f)
                break;
        }
        return dNeg < 0.60f && dPos < 0.60f && (dNeg + dPos) <= 0.56f && (risingNeg || risingPos);
    }

    private static bool HasContinuousWalkSubSteps(
        CollisionMesh mesh,
        Vector3 prevPos,
        Vector3 curPos,
        bool checkPinchedSteep)
    {
        float stepXZ = HorizontalDist(prevPos, curPos);
        if (stepXZ <= 0.08f)
            return true;

        int subSteps = Math.Max(2, (int)MathF.Ceiling(stepXZ / 0.08f));
        float maxStepY = MathF.Max(prevPos.Y, curPos.Y);
        bool rising = curPos.Y > prevPos.Y + 0.015f;

        for (int si = 1; si < subSteps; si++)
        {
            float t = (float)si / subSteps;
            float px = prevPos.X + (curPos.X - prevPos.X) * t;
            float pz = prevPos.Z + (curPos.Z - prevPos.Z) * t;
            if (!mesh.RaycastDown(px, maxStepY + 0.45f, pz, 1.05f, out RaycastHit mHit, walkableOnly: false) ||
                maxStepY - mHit.Point.Y > 0.55f)
            {
                return false;
            }
            if (!mHit.IsWalkable && mHit.Normal.Y < 0.45f && mHit.Point.Y > prevPos.Y + 0.25f)
                return false;
            if (!mHit.IsWalkable && mHit.Point.Y < prevPos.Y - 0.08f)
                return false;
            if (checkPinchedSteep && rising && mHit.Normal.Y < 0.635f &&
                IsPinchedSteepCorridor(mesh, mHit.Point, mHit.Normal))
            {
                return false;
            }
        }
        return true;
    }

    private static bool TrySimulateMicroGridStep(
        CourseScene scene,
        in CharacterState startState,
        Vector3 stepGoal,
        bool isFinalGoal,
        bool avoidGoal,
        bool avoidUpdrafts,
        MovementProfile profile,
        out CharacterState endState)
    {
        endState = startState;
        Vector3 originPos = startState.Position;
        float d = HorizontalDist(originPos, stepGoal);
        if (d <= 0.16f && MathF.Abs(originPos.Y - stepGoal.Y) <= 0.45f)
            return true;

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        SpeedMode cruiseSpd = profile == MovementProfile.Run ? SpeedMode.Run : SpeedMode.Jog;
        var s = startState;
        const float dt = OnlineJumpSynthesizerV3.CanonicalSimDt;
        float arriveTol = isFinalGoal ? 0.24f : 0.28f;
        float arriveDy = isFinalGoal ? 0.65f : 0.90f;
        float minAllowedY = MathF.Min(originPos.Y, stepGoal.Y) - 1.35f;
        int maxTicks = Math.Max(30, (int)MathF.Ceiling((d / 1.8f + 1.8f) / dt));
        var mesh = scene.Collision;

        for (int k = 0; k < maxTicks; k++)
        {
            float dXZ = HorizontalDist(s.Position, stepGoal);
            float dY = MathF.Abs(stepGoal.Y - s.Position.Y);
            if (dXZ <= arriveTol && dY <= arriveDy)
            {
                endState = s;
                return true;
            }

            Vector2 dir = dXZ > 1e-4f
                ? new Vector2((stepGoal.X - s.Position.X) / dXZ, (stepGoal.Z - s.Position.Z) / dXZ)
                : Vector2.Zero;
            SpeedMode cmdSpd = (isFinalGoal && dXZ < 0.30f && (stepGoal.Y - s.Position.Y) <= 0.20f) ? SpeedMode.Walk : cruiseSpd;

            sim.Step(ref s, new MoveCommand(dir, cmdSpd, PressJump: false), dt, mesh);
            if (s.Position.Y < minAllowedY)
                return false;
            if (avoidGoal && scene.Goal.ContainsPoint(s.Position, extraRadius: 0.25f))
                return false;
        }

        return false;
    }

    private static bool TryShortcutRawWithPhysics(
        CourseScene scene,
        List<Vector3> raw,
        in CharacterState initState,
        bool avoidGoal,
        bool avoidUpdrafts,
        MovementProfile profile,
        out List<Vector3> result)
    {
        var pts = new List<Vector3>(12) { raw[0] };
        var curState = initState;
        int anchor = 0;
        int last = raw.Count - 1;
        var probes = new List<int>(9);

        while (anchor < last)
        {
            if (TrySimulateDirectWalkChord(scene, in curState, raw[last], isFinalGoal: true, avoidGoal, avoidUpdrafts, profile, out _, isShortcut: true))
            {
                pts.Add(raw[last]);
                break;
            }

            probes.Clear();
            int span = last - anchor;
            void AddProbe(int idx)
            {
                if (idx > anchor && idx < last && !probes.Contains(idx))
                    probes.Add(idx);
            }

            AddProbe(anchor + (span * 3) / 4);
            AddProbe(anchor + span / 2);
            AddProbe(anchor + span / 4);
            AddProbe(Math.Min(last - 1, anchor + 24));
            AddProbe(Math.Min(last - 1, anchor + 12));
            AddProbe(Math.Min(last - 1, anchor + 6));
            AddProbe(Math.Min(last - 1, anchor + 3));
            AddProbe(Math.Min(last - 1, anchor + 2));
            AddProbe(anchor + 1);
            probes.Sort((a, b) => b.CompareTo(a));

            int highFail = last;
            int lowPass = -1;
            CharacterState lowState = default;

            for (int pi = 0; pi < probes.Count; pi++)
            {
                int p = probes[pi];
                if (TrySimulateDirectWalkChord(scene, in curState, raw[p], isFinalGoal: p == last, avoidGoal, avoidUpdrafts, profile, out var st, isShortcut: true))
                {
                    lowPass = p;
                    lowState = st;
                    break;
                }
                highFail = p;
            }

            if (lowPass > anchor)
            {
                int bIter = 0;
                while (highFail - lowPass > 1 && bIter++ < 4)
                {
                    int mid = (lowPass + highFail) / 2;
                    if (TrySimulateDirectWalkChord(scene, in curState, raw[mid], isFinalGoal: mid == last, avoidGoal, avoidUpdrafts, profile, out var midSt, isShortcut: true))
                    {
                        lowPass = mid;
                        lowState = midSt;
                    }
                    else
                    {
                        highFail = mid;
                    }
                }

                pts.Add(raw[lowPass]);
                curState = lowState;
                anchor = lowPass;
            }
            else
            {
                if (!TrySimulateMicroGridStep(scene, in curState, raw[anchor + 1], isFinalGoal: anchor + 1 == last, avoidGoal, avoidUpdrafts, profile, out var microSt))
                {
                    result = [];
                    return false;
                }
                pts.Add(raw[anchor + 1]);
                curState = microSt;
                anchor++;
            }
        }

        result = pts;
        return true;
    }

    internal static bool TryBuildSafeInteriorWalkPath(
        ZeroBakeCourseContext ctx,
        int startNodeId,
        int goalNodeId,
        Vector3 exactStart,
        Vector3 exactGoal,
        bool avoidGoal,
        bool avoidUpdrafts,
        MovementProfile profile,
        out List<Vector3> result,
        bool useSprint = false)
    {
        return TryBuildSafeInteriorWalkPath(ctx, startNodeId, goalNodeId, exactStart, exactGoal, avoidGoal, avoidUpdrafts, profile, out result, useSprint, goalDirected: false) ||
               TryBuildSafeInteriorWalkPath(ctx, startNodeId, goalNodeId, exactStart, exactGoal, avoidGoal, avoidUpdrafts, profile, out result, useSprint, goalDirected: true);
    }

    private static bool TryBuildSafeInteriorWalkPath(
        ZeroBakeCourseContext ctx,
        int startNodeId,
        int goalNodeId,
        Vector3 exactStart,
        Vector3 exactGoal,
        bool avoidGoal,
        bool avoidUpdrafts,
        MovementProfile profile,
        out List<Vector3> result,
        bool useSprint,
        bool goalDirected)
    {
        if (HorizontalDist(exactStart, exactGoal) <= 0.18f && MathF.Abs(exactStart.Y - exactGoal.Y) <= 0.35f)
        {
            result = [exactStart, exactGoal];
            return true;
        }

        Vector3 initPos = exactStart;
        if (ctx.Scene.Collision.RaycastDown(exactStart.X, exactStart.Y + 0.35f, exactStart.Z, 0.75f, out RaycastHit sh, walkableOnly: true) &&
            MathF.Abs(sh.Point.Y - exactStart.Y) <= 0.40f)
        {
            initPos = sh.Point;
        }
        var initState = CharacterState.CreateGrounded(initPos);

        int startPlat = ctx.Surface.Nodes[startNodeId].PlatformId;
        int goalPlat = ctx.Surface.Nodes[goalNodeId].PlatformId;

        const float safeBoundaryPen = 1.60f;
        if (!TryRunSurfaceAStar(ctx, startNodeId, goalNodeId, exactStart, exactGoal, avoidGoal, avoidUpdrafts, restrictPlats: true, startPlat, goalPlat, out var parent, boundaryPenalty: safeBoundaryPen, goalDirected) &&
            !TryRunSurfaceAStar(ctx, startNodeId, goalNodeId, exactStart, exactGoal, avoidGoal, avoidUpdrafts, restrictPlats: false, startPlat, goalPlat, out parent, boundaryPenalty: safeBoundaryPen, goalDirected))
        {
            result = [];
            return false;
        }

        var raw = new List<Vector3>(32);
        int trace = goalNodeId;
        while (trace != startNodeId && parent.TryGetValue(trace, out int p))
        {
            raw.Add(ctx.Surface.Nodes[trace].Position);
            trace = p;
        }
        raw.Add(exactStart);
        raw.Reverse();
        raw[0] = exactStart;
        raw[^1] = exactGoal;

        var pts = new List<Vector3>(16) { raw[0] };
        var curState = initState;
        int anchor = 0;
        int last = raw.Count - 1;
        var probes = new List<int>(8);

        while (anchor < last)
        {
            probes.Clear();
            void AddProbe(int idx)
            {
                if (idx > anchor && idx <= last && !probes.Contains(idx))
                    probes.Add(idx);
            }

            AddProbe(last);
            AddProbe(Math.Min(last, anchor + 14));
            AddProbe(Math.Min(last, anchor + 10));
            AddProbe(Math.Min(last, anchor + 6));
            AddProbe(Math.Min(last, anchor + 4));
            AddProbe(Math.Min(last, anchor + 2));
            AddProbe(anchor + 1);
            probes.Sort((a, b) => b.CompareTo(a));

            int chosen = -1;
            CharacterState chosenState = default;
            for (int pi = 0; pi < probes.Count; pi++)
            {
                int p = probes[pi];
                if (TrySimulateSafeInteriorChord(ctx.Scene, in curState, raw[p], isFinalGoal: p == last, avoidGoal, avoidUpdrafts, profile, out var st, useSprint))
                {
                    chosen = p;
                    chosenState = st;
                    break;
                }
            }

            if (chosen > anchor)
            {
                pts.Add(raw[chosen]);
                curState = chosenState;
                anchor = chosen;
            }
            else
            {
                if (!TrySimulateMicroGridStep(ctx.Scene, in curState, raw[anchor + 1], isFinalGoal: anchor + 1 == last, avoidGoal, avoidUpdrafts, profile, out var microSt))
                {
                    result = [];
                    return false;
                }
                pts.Add(raw[anchor + 1]);
                curState = microSt;
                anchor++;
            }
        }

        result = pts;
        return true;
    }

    private static bool TrySimulateSafeInteriorChord(
        CourseScene scene,
        in CharacterState startState,
        Vector3 chordGoal,
        bool isFinalGoal,
        bool avoidGoal,
        bool avoidUpdrafts,
        MovementProfile profile,
        out CharacterState endState,
        bool useSprint = false)
    {
        endState = startState;
        Vector3 originPos = startState.Position;
        float chordLenXZ = HorizontalDist(originPos, chordGoal);
        if (chordLenXZ > 4.2f)
            return false;
        if (chordLenXZ <= 0.16f && MathF.Abs(originPos.Y - chordGoal.Y) <= 0.45f)
            return true;

        float invLen = 1.0f / MathF.Max(1e-4f, chordLenXZ);
        float nx = -(chordGoal.Z - originPos.Z) * invLen;
        float nz = (chordGoal.X - originPos.X) * invLen;

        SpeedMode cruiseSpd = useSprint ? SpeedMode.Sprint : (profile == MovementProfile.Run ? SpeedMode.Run : SpeedMode.Jog);
        float arriveTol = isFinalGoal ? 0.12f : 0.18f;
        float arriveDy = isFinalGoal ? 0.55f : 0.70f;
        float segMinY = MathF.Min(originPos.Y, chordGoal.Y);
        bool checkUpdrafts = avoidUpdrafts &&
                             scene.Updrafts.Count > 0 &&
                             !ZeroBakeCourseContext.DoesPointTouchUpdraft(scene, chordGoal, extraRadius: 0.15f, maxDy: 1.40f);
        var mesh = scene.Collision;
        const float simDt = OnlineJumpSynthesizerV3.CanonicalSimDt;
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        var s = startState;
        int maxTicks = Math.Max(24, (int)MathF.Ceiling((chordLenXZ / 2.2f + 1.4f) / simDt));
        float bestDistXZ = chordLenXZ;
        float stallSec = 0f;
        Vector3 lastPos = s.Position;
        bool hasLastPos = false;

        for (int k = 0; k < maxTicks; k++)
        {
            float dXZ = HorizontalDist(s.Position, chordGoal);
            float sweptDXZ = hasLastPos ? DistancePointToSegmentXZ(chordGoal, lastPos, s.Position) : dXZ;
            float dY = MathF.Abs(chordGoal.Y - s.Position.Y);
            if (sweptDXZ <= arriveTol && dY <= arriveDy && s.State != JumpState.Falling)
            {
                endState = s;
                return true;
            }

            if (dXZ < bestDistXZ - 0.015f)
            {
                bestDistXZ = dXZ;
                stallSec = 0f;
            }
            else if ((stallSec += simDt) > 0.25f)
            {
                return false;
            }

            Vector2 dir = dXZ > 1e-4f
                ? new Vector2((chordGoal.X - s.Position.X) / dXZ, (chordGoal.Z - s.Position.Z) / dXZ)
                : Vector2.Zero;
            bool finalFlatTail = isFinalGoal && dXZ < 0.28f && (chordGoal.Y - s.Position.Y) <= 0.20f;
            SpeedMode cmdSpd = finalFlatTail ? SpeedMode.Walk : cruiseSpd;

            Vector3 prevPos = s.Position;
            sim.Step(ref s, new MoveCommand(dir, cmdSpd, PressJump: false), simDt, mesh);
            lastPos = prevPos;
            hasLastPos = true;

            if (s.State == JumpState.Falling && (s.AirTime > 0.20f || (s.AirTime > 0.10f && s.Position.Y < segMinY - 0.45f)))
                return false;
            if (s.Position.Y < segMinY - 1.20f)
                return false;
            if (DistancePointToSegmentXZ(s.Position, originPos, chordGoal) > 0.20f)
                return false;
            if (avoidGoal && scene.Goal.ContainsPoint(s.Position, extraRadius: 0.28f))
                return false;
            if (checkUpdrafts && ZeroBakeCourseContext.DoesPointTouchUpdraft(scene, s.Position, extraRadius: 0.15f, maxDy: 1.40f, exemptOrigin: originPos))
                return false;

            if (!mesh.RaycastDown(s.Position.X, s.Position.Y + 0.45f, s.Position.Z, 1.05f, out RaycastHit cHit, walkableOnly: false) ||
                s.Position.Y - cHit.Point.Y > 0.55f)
            {
                return false;
            }
            if (!cHit.IsWalkable && cHit.Normal.Y < 0.45f && cHit.Point.Y > prevPos.Y + 0.25f)
                return false;

            if (!HasContinuousWalkSubSteps(mesh, prevPos, s.Position, checkPinchedSteep: true))
                return false;
            if (SurfaceGraphBuilder.IsBodySphereStopped(mesh, prevPos, s.Position, maxFacingDot: -0.2f))
                return false;

            if (s.Position.Y > prevPos.Y + 0.015f && cHit.Normal.Y < 0.635f &&
                IsPinchedSteepCorridor(mesh, s.Position, cHit.Normal))
            {
                return false;
            }

            bool supL = HasFloorOrRaisedWall(mesh, s.Position.X + nx * 0.24f, s.Position.Z + nz * 0.24f, s.Position.Y);
            bool supR = HasFloorOrRaisedWall(mesh, s.Position.X - nx * 0.24f, s.Position.Z - nz * 0.24f, s.Position.Y);
            if (supL != supR)
            {
                float cliffSign = supL ? -1f : 1f;
                if (!HasFloorOrRaisedWall(mesh, s.Position.X + nx * cliffSign * 0.20f, s.Position.Z + nz * cliffSign * 0.20f, s.Position.Y))
                    return false;
            }
        }

        return false;
    }

    private static bool TrySimulateCollinearSpanWithPhysics(
        CourseScene scene,
        in CharacterState startState,
        Vector3 chordGoal,
        bool isFinalGoal,
        bool avoidGoal,
        bool avoidUpdrafts,
        MovementProfile profile,
        out CharacterState endState)
    {
        endState = startState;
        Vector3 originPos = startState.Position;
        float chordLenXZ = HorizontalDist(originPos, chordGoal);
        if (chordLenXZ <= 0.16f && MathF.Abs(originPos.Y - chordGoal.Y) <= 0.45f)
            return true;

        float invLen = 1.0f / MathF.Max(1e-4f, chordLenXZ);
        float nx = -(chordGoal.Z - originPos.Z) * invLen;
        float nz = (chordGoal.X - originPos.X) * invLen;

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        SpeedMode cruiseSpd = profile == MovementProfile.Run ? SpeedMode.Run : SpeedMode.Jog;
        var s = startState;
        const float dt = OnlineJumpSynthesizerV3.CanonicalSimDt;
        float arriveTol = isFinalGoal ? 0.18f : 0.24f;
        float arriveDy = isFinalGoal ? 0.55f : 0.75f;
        float segMinY = MathF.Min(originPos.Y, chordGoal.Y);
        bool checkUpdrafts = avoidUpdrafts &&
                             scene.Updrafts.Count > 0 &&
                             !ZeroBakeCourseContext.DoesPointTouchUpdraft(scene, chordGoal, extraRadius: 0.15f, maxDy: 1.40f);
        int maxTicks = Math.Max(24, (int)MathF.Ceiling((chordLenXZ / 2.2f + 1.4f) / dt));
        float bestDistXZ = chordLenXZ;
        float stallSec = 0f;
        var mesh = scene.Collision;
        Vector3 lastPos = s.Position;
        Vector3 lastClearancePos = s.Position;
        bool hasLastPos = false;

        for (int k = 0; k < maxTicks; k++)
        {
            float dXZ = HorizontalDist(s.Position, chordGoal);
            float sweptDXZ = hasLastPos ? DistancePointToSegmentXZ(chordGoal, lastPos, s.Position) : dXZ;
            float dY = MathF.Abs(chordGoal.Y - s.Position.Y);
            if (sweptDXZ <= arriveTol && dY <= arriveDy && s.State != JumpState.Falling)
            {
                endState = s;
                return true;
            }

            if (dXZ < bestDistXZ - 0.015f)
            {
                bestDistXZ = dXZ;
                stallSec = 0f;
            }
            else if ((stallSec += dt) > 0.25f)
            {
                return false;
            }

            Vector2 dir = dXZ > 1e-4f
                ? new Vector2((chordGoal.X - s.Position.X) / dXZ, (chordGoal.Z - s.Position.Z) / dXZ)
                : Vector2.Zero;
            bool finalFlatTail = isFinalGoal && dXZ < 0.28f && (chordGoal.Y - s.Position.Y) <= 0.20f;
            SpeedMode cmdSpd = finalFlatTail ? SpeedMode.Walk : cruiseSpd;

            Vector3 prevPos = s.Position;
            sim.Step(ref s, new MoveCommand(dir, cmdSpd, PressJump: false), dt, mesh);
            lastPos = prevPos;
            hasLastPos = true;

            if (s.State == JumpState.Falling && (s.AirTime > 0.24f || (s.AirTime > 0.10f && s.Position.Y < segMinY - 0.45f)))
                return false;
            if (s.Position.Y < segMinY - 1.20f)
                return false;
            if (DistancePointToSegmentXZ(s.Position, originPos, chordGoal) > 0.26f)
                return false;
            if (avoidGoal && scene.Goal.ContainsPoint(s.Position, extraRadius: 0.28f))
                return false;
            if (checkUpdrafts && ZeroBakeCourseContext.DoesPointTouchUpdraft(scene, s.Position, extraRadius: 0.15f, maxDy: 1.40f, exemptOrigin: originPos))
                return false;

            if (!mesh.RaycastDown(s.Position.X, s.Position.Y + 0.45f, s.Position.Z, 1.05f, out RaycastHit cHit, walkableOnly: false) ||
                s.Position.Y - cHit.Point.Y > 0.55f)
            {
                return false;
            }
            if (!cHit.IsWalkable && cHit.Normal.Y < 0.45f && cHit.Point.Y > prevPos.Y + 0.25f)
                return false;

            if (!HasContinuousWalkSubSteps(mesh, prevPos, s.Position, checkPinchedSteep: true))
                return false;
            if (SurfaceGraphBuilder.IsBodySphereStopped(mesh, prevPos, s.Position, maxFacingDot: -0.2f))
                return false;

            if (s.Position.Y > prevPos.Y + 0.015f && cHit.Normal.Y < 0.635f &&
                IsPinchedSteepCorridor(mesh, s.Position, cHit.Normal))
            {
                return false;
            }

            {
                bool supL = HasFloorOrRaisedWall(mesh, s.Position.X + nx * 0.18f, s.Position.Z + nz * 0.18f, s.Position.Y);
                bool supR = HasFloorOrRaisedWall(mesh, s.Position.X - nx * 0.18f, s.Position.Z - nz * 0.18f, s.Position.Y);
                if (supL != supR)
                {
                    float cliffSign = supL ? -1f : 1f;
                    if (!HasFloorOrRaisedWall(mesh, s.Position.X + nx * cliffSign * 0.08f, s.Position.Z + nz * cliffSign * 0.08f, s.Position.Y))
                        return false;
                }
            }
        }

        return false;
    }

    private static List<Vector3> TightenWalkCornersWithPhysics(
        CourseScene scene,
        List<Vector3> inputPts,
        in CharacterState initState,
        bool avoidGoal,
        bool avoidUpdrafts,
        MovementProfile profile)
    {
        if (inputPts.Count < 3 || inputPts.Count > 64)
            return inputPts;

        var pts = new List<Vector3>(inputPts);
        var mesh = scene.Collision;
        ReadOnlySpan<float> alphas = [0.70f, 0.40f];

        CharacterState[] RebuildStates(List<Vector3> list, in CharacterState start)
        {
            var states = new CharacterState[list.Count];
            states[0] = start;
            for (int si = 1; si < list.Count; si++)
            {
                bool isFinal = si == list.Count - 1;
                if (!TrySimulateDirectWalkChord(scene, in states[si - 1], list[si], isFinal, avoidGoal, avoidUpdrafts, profile, out var nextSt) &&
                    !TrySimulateCollinearSpanWithPhysics(scene, in states[si - 1], list[si], isFinal, avoidGoal, avoidUpdrafts, profile, out nextSt) &&
                    !TrySimulateMicroGridStep(scene, in states[si - 1], list[si], isFinal, avoidGoal, avoidUpdrafts, profile, out nextSt))
                {
                    nextSt = CharacterState.CreateGrounded(list[si]);
                }
                states[si] = nextSt;
            }
            return states;
        }

        var states = RebuildStates(pts, in initState);

        for (int pass = 0; pass < 3; pass++)
        {
            bool changed = false;
            for (int i = 1; i < pts.Count - 1; i++)
            {
                Vector3 a = pts[i - 1];
                Vector3 cur = pts[i];
                Vector3 b = pts[i + 1];
                bool bIsLast = i + 1 == pts.Count - 1;

                float d1x = cur.X - a.X;
                float d1z = cur.Z - a.Z;
                float l1 = MathF.Sqrt(d1x * d1x + d1z * d1z);
                float d2x = b.X - cur.X;
                float d2z = b.Z - cur.Z;
                float l2 = MathF.Sqrt(d2x * d2x + d2z * d2z);
                float dot = (l1 > 1e-4f && l2 > 1e-4f) ? (d1x * d2x + d1z * d2z) / (l1 * l2) : -1f;

                bool isCollinearMicro = dot >= 0.998f && HorizontalDist(a, b) <= 2.60f;

                bool CanChainNext(in CharacterState stAfterB)
                {
                    if (i + 2 >= pts.Count)
                        return true;
                    Vector3 nxt = pts[i + 2];
                    bool nxtIsLast = i + 2 == pts.Count - 1;
                    if (TrySimulateDirectWalkChord(scene, in stAfterB, nxt, nxtIsLast, avoidGoal, avoidUpdrafts, profile, out _))
                        return true;
                    float abx0 = b.X - a.X;
                    float abz0 = b.Z - a.Z;
                    float lab = MathF.Sqrt(abx0 * abx0 + abz0 * abz0);
                    float dnx = nxt.X - b.X;
                    float dnz = nxt.Z - b.Z;
                    float lnxt = MathF.Sqrt(dnx * dnx + dnz * dnz);
                    float dotNext = (lab > 1e-4f && lnxt > 1e-4f) ? (abx0 * dnx + abz0 * dnz) / (lab * lnxt) : -1f;
                    if (dotNext >= 0.998f && lnxt <= 2.60f &&
                        TrySimulateCollinearSpanWithPhysics(scene, in stAfterB, nxt, nxtIsLast, avoidGoal, avoidUpdrafts, profile, out _))
                    {
                        return true;
                    }
                    return lnxt <= 0.65f &&
                           TrySimulateMicroGridStep(scene, in stAfterB, nxt, nxtIsLast, avoidGoal, avoidUpdrafts, profile, out _);
                }

                // 1. Try deleting interior vertex i
                bool deleted =
                    (TrySimulateDirectWalkChord(scene, in states[i - 1], b, bIsLast, avoidGoal, avoidUpdrafts, profile, out var skipSt, isShortcut: true) &&
                     CanChainNext(in skipSt)) ||
                    (isCollinearMicro &&
                     TrySimulateCollinearSpanWithPhysics(scene, in states[i - 1], b, bIsLast, avoidGoal, avoidUpdrafts, profile, out var colSt) &&
                     CanChainNext(in colSt));
                if (deleted)
                {
                    pts.RemoveAt(i);
                    states = RebuildStates(pts, in initState);
                    i--;
                    changed = true;
                    continue;
                }

                // 2. Try pulling vertex i toward chord (a -> b)
                float abx = b.X - a.X;
                float abz = b.Z - a.Z;
                float abLenSq = abx * abx + abz * abz;
                if (abLenSq < 1e-4f)
                    continue;

                float tProj = Math.Clamp(((cur.X - a.X) * abx + (cur.Z - a.Z) * abz) / abLenSq, 0.20f, 0.80f);
                Vector3 chordPt = a + (b - a) * tProj;
                float oldLen = HorizontalDist(a, cur) + HorizontalDist(cur, b);

                for (int ai = 0; ai < alphas.Length; ai++)
                {
                    Vector3 cand = cur + (chordPt - cur) * alphas[ai];
                    if (!mesh.RaycastDown(cand.X, cand.Y + 0.65f, cand.Z, 1.30f, out RaycastHit ch, walkableOnly: true))
                        continue;
                    if (MathF.Abs(ch.Point.Y - cur.Y) > 0.65f)
                        continue;
                    if (!SurfaceGraphBuilder.HasBodyWallClearance(ch.Point, mesh, radius: 0.36f, checkUpperWallSphere: true))
                        continue;

                    float newLen = HorizontalDist(a, ch.Point) + HorizontalDist(ch.Point, b);
                    if (oldLen - newLen <= 0.02f)
                        continue;

                    if (TrySimulateDirectWalkChord(scene, in states[i - 1], ch.Point, isFinalGoal: false, avoidGoal, avoidUpdrafts, profile, out var midSt, isShortcut: true) &&
                        TrySimulateDirectWalkChord(scene, in midSt, b, bIsLast, avoidGoal, avoidUpdrafts, profile, out var endSt, isShortcut: true) &&
                        CanChainNext(in endSt))
                    {
                        pts[i] = ch.Point;
                        states = RebuildStates(pts, in initState);
                        changed = true;
                        break;
                    }
                }
            }

            // Multi-hop greedy string-pull pass: collapse open-ground multi-bend curves to straight chords
            for (int i = 0; i < pts.Count - 2; i++)
            {
                for (int j = pts.Count - 1; j >= i + 2; j--)
                {
                    if (HorizontalDist(pts[i], pts[j]) > 42.0f)
                        continue;
                    bool jIsLast = j == pts.Count - 1;
                    if (!TrySimulateDirectWalkChord(scene, in states[i], pts[j], jIsLast, avoidGoal, avoidUpdrafts, profile, out var spanSt, isShortcut: true))
                        continue;
                    if (!jIsLast && !TrySimulateDirectWalkChord(scene, in spanSt, pts[j + 1], j + 1 == pts.Count - 1, avoidGoal, avoidUpdrafts, profile, out _))
                        continue;

                    pts.RemoveRange(i + 1, j - i - 1);
                    states = RebuildStates(pts, in initState);
                    changed = true;
                    break;
                }
            }

            if (!changed)
                break;
        }

        return pts;
    }

    private static float DistancePointToSegmentXZ(Vector3 p, Vector3 a, Vector3 b)
    {
        float abx = b.X - a.X;
        float abz = b.Z - a.Z;
        float lenSq = abx * abx + abz * abz;
        if (lenSq < 1e-6f)
            return HorizontalDist(p, a);
        float t = Math.Clamp(((p.X - a.X) * abx + (p.Z - a.Z) * abz) / lenSq, 0f, 1f);
        float qx = a.X + abx * t;
        float qz = a.Z + abz * t;
        float dx = p.X - qx;
        float dz = p.Z - qz;
        return MathF.Sqrt(dx * dx + dz * dz);
    }

    internal static bool TryRunSurfaceAStar(
        ZeroBakeCourseContext ctx,
        int startNodeId,
        int goalNodeId,
        Vector3 exactStart,
        Vector3 exactGoal,
        bool avoidGoal,
        bool avoidUpdrafts,
        bool restrictPlats,
        int startPlat,
        int goalPlat,
        out Dictionary<int, int> parent,
        float boundaryPenalty = 0.35f,
        bool goalDirected = false)
    {
        var gScore = new Dictionary<int, float>(64) { [startNodeId] = 0f };
        parent = new Dictionary<int, int>(64);
        var pq = new PriorityQueue<int, float>();
        // Edge costs are seconds (horizontal yards / Jog speed), so the heuristic must be seconds too.
        // goalDirected weighs the remaining yards as seconds: a wider, not cheapest, path for bodies the cheapest one snags.
        float Remaining(Vector3 pos) => goalDirected
            ? Vector3.Distance(pos, exactGoal)
            : HorizontalDist(pos, exactGoal) / FfxivPhysicsConstants.JogSpeed;
        pq.Enqueue(startNodeId, Remaining(ctx.Surface.Nodes[startNodeId].Position));

        bool checkUpdrafts = avoidUpdrafts && ctx.Scene.Updrafts.Count > 0;
        int maxExp = restrictPlats ? 120000 : 160000;
        int expansions = 0;

        while (pq.TryDequeue(out int u, out _) && expansions++ < maxExp)
        {
            if (u == goalNodeId)
                return true;

            float gu = gScore[u];
            var edges = ctx.Surface.WalkAdjacency[u];
            for (int i = 0; i < edges.Count; i++)
            {
                int v = edges[i].ToNodeId;
                var vn = ctx.Surface.Nodes[v];
                if (restrictPlats && vn.PlatformId != startPlat && vn.PlatformId != goalPlat)
                    continue;
                if (avoidGoal && v != goalNodeId && v != startNodeId && vn.IsGoalZone)
                    continue;

                float extraPen = 0f;
                if (v != goalNodeId && v != startNodeId)
                {
                    if (vn.IsBoundary && !vn.IsNarrowBeam)
                        extraPen += boundaryPenalty;
                    if (checkUpdrafts &&
                        ZeroBakeCourseContext.DoesPointTouchUpdraft(ctx.Scene, vn.Position, extraRadius: 0.15f, maxDy: 1.40f, exemptOrigin: exactStart) &&
                        !ZeroBakeCourseContext.DoesPointTouchUpdraft(ctx.Scene, exactGoal, extraRadius: 0.15f, maxDy: 1.40f))
                    {
                        extraPen += 100.0f;
                    }
                }

                float ng = gu + edges[i].Cost + extraPen;
                if (!gScore.TryGetValue(v, out float old) || ng < old)
                {
                    gScore[v] = ng;
                    parent[v] = u;
                    pq.Enqueue(v, ng + Remaining(vn.Position));
                }
            }
        }
        return false;
    }

    private static int ComputeSpeedBucket(MovementProfile profile, bool hasSprint, bool hasMoon) =>
        hasMoon ? 3 : (hasSprint ? 2 : (profile == MovementProfile.Jog ? 1 : 0));

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));

    private static float ComputePolylineLengthXZ(List<Vector3> pts)
    {
        float sum = 0f;
        for (int i = 1; i < pts.Count; i++)
            sum += HorizontalDist(pts[i - 1], pts[i]);
        return sum;
    }
}
