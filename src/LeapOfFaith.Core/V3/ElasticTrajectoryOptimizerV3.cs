using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading.Tasks;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.V3;

/// <summary>
/// Post-tour continuous elastic trajectory optimizer and closed-loop contract certifier.
/// Performs same-platform branch skips, 2-hop platform skips, 3-segment lip/landing relocation,
/// corner-cut walk assembly, and single-pass canonical 60Hz closed-loop verification.
/// </summary>
internal static class ElasticTrajectoryOptimizerV3
{
    private const float SamePlatSkipMinWalkXZ = 4.0f;
    private const float SamePlatLaunchSearchRadius = 3.5f;
    private const float SamePlatLandSearchRadius = 18.5f;
    private const float SamePlatSkipMinSavingSec = 0.25f;

    private const float TwoHopSkipMinSavingSec = 0.20f;
    private const float TwoHopDeepDropReachCap = 18.0f;
    private const float TwoHopLevelReachCap = 13.5f;

    private const float ElasticSearchRadius = 4.5f;
    private const float WideElasticSearchRadius = 10.5f;
    private const float ElasticSurrogateMinSavingSec = 0.05f;
    private const float ElasticTrueMinSavingSec = 0.03f;
    private const int MaxCandidatesPerHop = 6;

    private sealed class WorkingHop
    {
        public required int FromPlat { get; set; }
        public required int ToPlat { get; set; }
        public required int OriginalPortalId { get; set; }
        public required int OriginalFromNodeId { get; set; }
        public required int OriginalToNodeId { get; set; }
        public required bool IsUpdraft { get; set; }
        public required JumpEdge Edge { get; set; }
        public JumpEdge? OriginalEdge { get; set; }
        public List<WorkingHop>? RevertedPair { get; set; }
        public bool WasModified => OriginalEdge != null || RevertedPair != null;
        public List<Vector3>? CertifiedWalkPts { get; set; }
        public float CertifiedWalkSec { get; set; }
        public Vector3 CertifiedStartPos { get; set; }
        public JumpEdge? CertifiedEdge { get; set; }
    }

    private sealed class WorkingLeg
    {
        public required ZeroBakeTourSolver.TourStep Step { get; init; }
        public required bool AvoidGoal { get; init; }
        public required int SpeedBucket { get; init; }
        public required bool UseSprint { get; init; }
        public required bool UseMoon { get; init; }
        public required MovementProfile Profile { get; init; }
        public required float WalkSpeed { get; init; }
        public required Vector3 StartPos { get; init; }
        public required int StartNodeId { get; init; }
        public required Vector3 EndPos { get; init; }
        public required int EndNodeId { get; init; }
        public required bool PrecededByTrophyDwellStop { get; init; }
        public required List<WorkingHop> Hops { get; init; }
        public List<Vector3>? CachedTailPts { get; set; }
        public float CachedTailSec { get; set; }
        public Vector3 CachedTailStartPos { get; set; }
    }

    private readonly record struct AnchorPairCandidate(
        Vector3 FromPos,
        Vector3 ToPos,
        float FlightTime,
        bool IsDropOff,
        float SurrogateCost);

    internal sealed class BestCandidateTracker
    {
        public int BestPassCount = -1;
        public float BestTotalSec = float.PositiveInfinity;
        public List<RouteSegment>? BestSegments;
        public List<ZeroBakeTourSolver.TourStep>? BestSteps;

        public void Consider(int passCount, float totalSec, List<RouteSegment> segments, List<ZeroBakeTourSolver.TourStep> steps)
        {
            if (passCount > BestPassCount || (passCount == BestPassCount && totalSec < BestTotalSec))
            {
                BestPassCount = passCount;
                BestTotalSec = totalSec;
                BestSegments = new List<RouteSegment>(segments.Count);
                for (int i = 0; i < segments.Count; i++)
                {
                    var q = segments[i];
                    BestSegments.Add(new RouteSegment
                    {
                        Kind = q.Kind,
                        Waypoints = [.. q.Waypoints],
                        Maneuver = q.Maneuver,
                        EstimatedSeconds = q.EstimatedSeconds
                    });
                }
                BestSteps = [.. steps];
            }
        }
    }

    internal static bool RecordAndShouldBlameIncomingPortal(
        Dictionary<int, HashSet<int>>? walkFailedOutgoingByIncoming,
        int incomingPortalId,
        int outgoingPortalId)
    {
        if (walkFailedOutgoingByIncoming == null ||
            incomingPortalId < 0 ||
            outgoingPortalId < 0 ||
            incomingPortalId == outgoingPortalId)
        {
            return false;
        }

        if (!walkFailedOutgoingByIncoming.TryGetValue(incomingPortalId, out var failedOut))
        {
            failedOut = new HashSet<int>();
            walkFailedOutgoingByIncoming[incomingPortalId] = failedOut;
        }
        return failedOut.Add(outgoingPortalId) && failedOut.Count >= 4;
    }

    public static bool OptimizeAndAssemble(
        ZeroBakeCourseContext ctx,
        int originNode,
        Vector3 originPos,
        List<ZeroBakeTourSolver.TourStep> steps,
        IReadOnlyList<int> activeSlots,
        in PlayerSpeedTimeline speedTimeline,
        FailedManeuverBlacklist? externalBlacklist,
        out List<RouteSegment> segments,
        out float totalSeconds,
        out (int PortalId, int Regime, bool AvoidGoal)? failedKey,
        out bool rejectAllRegimes,
        Dictionary<int, HashSet<int>>? walkFailedOutgoingByIncoming = null,
        bool allowEarlyGoalPass = false,
        Stopwatch? solveClock = null,
        double solveBudgetMs = double.PositiveInfinity,
        DtScenarioProfile dtProfile = DtScenarioProfile.Standard,
        bool enableRouteEnsemble = false,
        BestCandidateTracker? tracker = null)
    {
        segments = new List<RouteSegment>(steps.Count * 3);
        totalSeconds = 0f;
        failedKey = null;
        rejectAllRegimes = false;
        var initTimeline = speedTimeline;

        var legs = new List<WorkingLeg>(steps.Count);
        int curNode = originNode;
        Vector3 curPos = originPos;

        for (int si = 0; si < steps.Count; si++)
        {
            var step = steps[si];
            bool avoidGoal = step.TrophySlot >= 0 && !allowEarlyGoalPass;
            int spdBucket = step.UsedRegime;
            bool useSprint = spdBucket == 2;
            bool useMoon = spdBucket == 3;
            MovementProfile prof = spdBucket == 0 ? MovementProfile.Run : MovementProfile.Jog;
            float walkSpeed = useMoon
                ? FfxivPhysicsConstants.MoonsporeSpeed
                : (useSprint ? FfxivPhysicsConstants.SprintSpeed : CharacterPhysicsSimulator.GetBaseCruiseSpeed(prof));

            var hops = new List<WorkingHop>(step.Portals.Count);
            Vector3 legTrackPos = curPos;
            int legTrackNode = curNode;

            for (int pi = 0; pi < step.Portals.Count; pi++)
            {
                var p = step.Portals[pi];
                JumpEdge? edge = ctx.VerifiedJumpCache.TryGetValue((p.Id, spdBucket, avoidGoal), out var cached)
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

                hops.Add(new WorkingHop
                {
                    FromPlat = p.FromPlatformId,
                    ToPlat = p.ToPlatformId,
                    OriginalPortalId = p.Id,
                    OriginalFromNodeId = p.FromNodeId,
                    OriginalToNodeId = p.ToNodeId,
                    IsUpdraft = p.Kind == ZeroBakePortalKind.Updraft || edge.Kind == JumpEdgeKind.Updraft,
                    Edge = edge
                });

                int landNode = ctx.Surface.FindNearestNode(edge.LandingPoint, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: p.ToPlatformId);
                legTrackNode = landNode >= 0 ? landNode : p.ToNodeId;
                legTrackPos = edge.LandingPoint;
            }

            legs.Add(new WorkingLeg
            {
                Step = step,
                AvoidGoal = avoidGoal,
                SpeedBucket = spdBucket,
                UseSprint = useSprint,
                UseMoon = useMoon,
                Profile = prof,
                WalkSpeed = walkSpeed,
                StartPos = curPos,
                StartNodeId = curNode,
                EndPos = step.DstPos,
                EndNodeId = step.DstNodeId,
                PrecededByTrophyDwellStop = si > 0,
                Hops = hops
            });

            curNode = step.DstNodeId;
            curPos = step.DstPos;
        }

        // Pass 0: Sequential coarse tour feasibility pre-check & closed-loop certification BEFORE Pass 1/2 (non-fatal).
        curNode = originNode;
        curPos = originPos;
        for (int li = 0; li < legs.Count; li++)
        {
            var leg = legs[li];
            bool precededByDwell = leg.PrecededByTrophyDwellStop;
            WorkingHop? lastHop = null;

            for (int hi = 0; hi < leg.Hops.Count; hi++)
            {
                var hop = leg.Hops[hi];
                Vector3 walkTarget = hop.Edge.RunwayStart;
                List<Vector3>? walkPts = null;
                float walkSec = 0f;

                bool needWalk = HorizontalDist(curPos, walkTarget) > 0.14f || MathF.Abs(curPos.Y - walkTarget.Y) > 0.35f;
                if (needWalk)
                {
                    int wStart = ctx.Surface.FindNearestNode(curPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: hop.FromPlat);
                    if (wStart < 0) wStart = curNode;
                    int wGoal = ctx.Surface.FindNearestNode(walkTarget, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: hop.FromPlat);
                    if (wGoal < 0) wGoal = hop.OriginalFromNodeId;

                    if (!ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                            ctx, wStart, wGoal, curPos, walkTarget, leg.AvoidGoal, avoidUpdrafts: !hop.IsUpdraft, out walkPts, leg.Profile))
                    {
                        hop.CertifiedEdge = null;
                        hop.CertifiedWalkPts = null;
                        int failLand = ctx.Surface.FindNearestNode(hop.Edge.LandingPoint, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: hop.ToPlat);
                        curNode = failLand >= 0 ? failLand : hop.OriginalToNodeId;
                        curPos = hop.Edge.LandingPoint;
                        precededByDwell = false;
                        lastHop = hop;
                        continue;
                    }
                    walkSec = ComputePolylineLengthXZ(walkPts) / MathF.Max(1.0f, leg.WalkSpeed);
                }

                JumpEdge certEdge = hop.Edge;
                if (!hop.IsUpdraft)
                {
                    float totalWalkLen = walkPts != null ? ComputePolylineLengthXZ(walkPts) : HorizontalDist(curPos, walkTarget);
                    Vector3 approachOrigin = walkTarget;
                    if (walkPts != null && walkPts.Count >= 2)
                    {
                        float accumBack = 0f;
                        approachOrigin = walkPts[0];
                        for (int wi = walkPts.Count - 1; wi >= 1; wi--)
                        {
                            accumBack += HorizontalDist(walkPts[wi - 1], walkPts[wi]);
                            if (accumBack >= 0.45f)
                            {
                                approachOrigin = walkPts[wi - 1];
                                break;
                            }
                        }
                    }

                    Vector2 inDir = HorizontalDir(approachOrigin, walkTarget);
                    Vector2 jumpAxis = new(MathF.Sin(hop.Edge.HeadingRad), MathF.Cos(hop.Edge.HeadingRad));
                    float minRollWalk = precededByDwell ? 0.90f : 0.28f;
                    bool canRoll = totalWalkLen >= minRollWalk &&
                                   inDir != Vector2.Zero &&
                                   Vector2.Dot(inDir, jumpAxis) >= 0.75f;

                    Vector3 approachStartPos = (walkPts != null && totalWalkLen >= 0.16f) ? approachOrigin : hop.Edge.RunwayStart;
                    Vector2 incomingVel = canRoll ? inDir * leg.WalkSpeed : Vector2.Zero;
                    bool allowGoal = !leg.AvoidGoal &&
                                     (hop.ToPlat == ctx.GoalPlatformId ||
                                      ctx.GoalOverlapPlatforms.Contains(hop.ToPlat) ||
                                      ctx.Scene.Goal.ContainsPoint(hop.Edge.LandingPoint, extraRadius: 0.35f));

                    JumpEdge? certified = OnlineJumpSynthesizerV3.VerifyEdgeWithClosedLoopDriver(
                        ctx,
                        hop.Edge,
                        hop.ToPlat,
                        allowGoal,
                        leg.Profile,
                        leg.UseSprint,
                        leg.UseMoon,
                        leg.AvoidGoal,
                        approachStartPos,
                        incomingVel,
                        allowRollingEntry: canRoll);

                    if (certified == null)
                    {
                        if (TryResynthesizeHopForContext(
                                ctx, leg, hop, curPos, curNode, precededByDwell, inDir, externalBlacklist,
                                out var rsWalkPts, out float rsWalkSec, out var rsEdge, out bool rsBlacklisted))
                        {
                            walkPts = rsWalkPts;
                            walkSec = rsWalkSec;
                            certified = rsEdge!;
                        }
                        else if (rsBlacklisted)
                        {
                            failedKey = (hop.OriginalPortalId, leg.SpeedBucket, leg.AvoidGoal);
                            rejectAllRegimes = true;
                            return false;
                        }
                    }

                    if (certified == null)
                    {
                        hop.CertifiedEdge = null;
                        hop.CertifiedWalkPts = null;
                        int failLand = ctx.Surface.FindNearestNode(hop.Edge.LandingPoint, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: hop.ToPlat);
                        curNode = failLand >= 0 ? failLand : hop.OriginalToNodeId;
                        curPos = hop.Edge.LandingPoint;
                        precededByDwell = false;
                        lastHop = hop;
                        continue;
                    }

                    if (externalBlacklist != null && externalBlacklist.IsBlacklisted(certified))
                    {
                        failedKey = (hop.OriginalPortalId, leg.SpeedBucket, leg.AvoidGoal);
                        rejectAllRegimes = true;
                        return false;
                    }

                    certEdge = certified;
                    hop.Edge = certified;
                }

                hop.CertifiedWalkPts = walkPts;
                hop.CertifiedWalkSec = walkSec;
                hop.CertifiedStartPos = curPos;
                hop.CertifiedEdge = certEdge;

                int landNode = ctx.Surface.FindNearestNode(certEdge.LandingPoint, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: hop.ToPlat);
                curNode = landNode >= 0 ? landNode : hop.OriginalToNodeId;
                curPos = certEdge.LandingPoint;
                precededByDwell = false;
                lastHop = hop;
            }

            if (HorizontalDist(curPos, leg.EndPos) > 0.10f || MathF.Abs(curPos.Y - leg.EndPos.Y) > 0.35f)
            {
                if (!ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                        ctx, curNode, leg.EndNodeId, curPos, leg.EndPos, leg.AvoidGoal, avoidUpdrafts: true, out var tailPts, leg.Profile))
                {
                    leg.CachedTailPts = null;
                }
                else
                {
                    leg.CachedTailPts = tailPts;
                    leg.CachedTailSec = ComputePolylineLengthXZ(tailPts) / MathF.Max(1.0f, leg.WalkSpeed);
                    leg.CachedTailStartPos = curPos;
                }
            }

            curNode = leg.EndNodeId;
            curPos = leg.EndPos;
        }

        // Precompute anchor lists per platform only for platforms visited by legs.
        var platAnchorsCache = new Dictionary<int, List<Vector3>>();
        var platLaunchAnchorsCache = new Dictionary<int, List<Vector3>>();

        // Pass 1: Same-platform forward branch skip & 2-hop platform skip (per leg so trophies are never skipped).
        for (int li = 0; li < legs.Count; li++)
        {
            var leg = legs[li];
            RunSamePlatformBranchSkips(ctx, leg, externalBlacklist, platLaunchAnchorsCache, platAnchorsCache);
            for (int skipPass = 0; skipPass < 2; skipPass++)
            {
                int before = leg.Hops.Count;
                RunTwoHopPlatformSkips(ctx, leg, externalBlacklist, platLaunchAnchorsCache, platAnchorsCache);
                if (leg.Hops.Count == before)
                    break;
            }
            RunSamePlatformWalkDetourSkips(ctx, leg, externalBlacklist, platLaunchAnchorsCache, platAnchorsCache);
            RunSamePlatformStoppedClimbJumps(ctx, leg, externalBlacklist);
        }

        // Pass 2: Continuous 3-segment elastic lip & landing relocation (up to 2 sweeps per leg).
        for (int li = 0; li < legs.Count; li++)
        {
            RunElasticRelocation(ctx, legs[li], externalBlacklist, platAnchorsCache);
        }

        // Pass 3 + Pass 4: Sequential walk assembly, single-pass canonical 60Hz certification, and targeted repair loop.
        var repairedWalkOverrides = new Dictionary<(int LegIdx, int HopIdx, bool IsTailWalk), List<Vector3>>();
        var repairedWalkTried = new HashSet<(int LegIdx, int HopIdx, bool IsTailWalk)>();
        var repairedWalkSprint = new HashSet<(int LegIdx, int HopIdx, bool IsTailWalk)>();
        var derolledHops = new HashSet<(int LegIdx, int HopIdx)>();
        var routeOrder = new List<int>(steps.Count);
        for (int si = 0; si < steps.Count; si++)
        {
            if (steps[si].TrophySlot >= 0)
                routeOrder.Add(steps[si].TrophySlot);
        }

        bool TryStripAnySyntheticDetourHops()
        {
            bool removed = false;
            for (int lIdx = 0; lIdx < legs.Count; lIdx++)
            {
                var lObj = legs[lIdx];
                if (lObj.Hops.RemoveAll(h => h.OriginalPortalId < 0) > 0)
                {
                    lObj.CachedTailPts = null;
                    removed = true;
                }
            }
            if (removed)
            {
                repairedWalkOverrides.Clear();
                repairedWalkTried.Clear();
                repairedWalkSprint.Clear();
                derolledHops.Clear();
            }
            return removed;
        }

        bool TryFindPrecedingHop(int fromLegIdx, out (int LegIdx, int HopIdx, bool IsTailWalk) hopProv)
        {
            for (int pl = Math.Min(fromLegIdx, legs.Count - 1); pl >= 0; pl--)
            {
                if (legs[pl].Hops.Count > 0)
                {
                    hopProv = (pl, legs[pl].Hops.Count - 1, false);
                    return true;
                }
            }
            hopProv = default;
            return false;
        }

        bool TryApplyRepair(
            in RouteRolloutResult fault,
            List<RouteSegment> curSegs,
            List<(int LegIdx, int HopIdx, bool IsTailWalk)> provList,
            out (int PortalId, int Regime, bool AvoidGoal)? abortKey,
            out bool shouldAbort)
        {
            abortKey = null;
            shouldAbort = false;
            bool escalatedFromWalkFault = false;
            if (curSegs.Count == 0 || provList.Count != curSegs.Count)
                return false;

            int fIdx = Math.Clamp(fault.FaultSegmentIndex, 0, curSegs.Count - 1);
            var fSeg = curSegs[fIdx];
            var prov = provList[fIdx];

            if (fSeg.Kind == RouteSegmentKind.Walk)
            {
                // If the preceding jump landed wildly off-target, blame that jump instead of the walk.
                if (fault.LastJumpSegmentIndex >= 0 && fault.LastJumpSegmentIndex < curSegs.Count)
                {
                    var lj = curSegs[fault.LastJumpSegmentIndex];
                    if (lj.Maneuver != null)
                    {
                        float dY = MathF.Abs(fault.FaultSegmentEntryPos.Y - lj.Maneuver.LandingPoint.Y);
                        float dXZ = HorizontalDist(fault.FaultSegmentEntryPos, lj.Maneuver.LandingPoint);
                        if (dY > 1.10f || dXZ > 2.20f)
                        {
                            prov = provList[fault.LastJumpSegmentIndex];
                            fSeg = lj;
                            goto HandleManeuverFault;
                        }
                    }
                }

                // A1: Safe interior walk override from entry pos to walk end.
                bool canRetryWalkOverride = !repairedWalkTried.Contains(prov) ||
                                            (fault.HadSprintAtFaultEntry && !repairedWalkSprint.Contains(prov));
                if (canRetryWalkOverride && fSeg.Waypoints.Count >= 2)
                {
                    var legObj = legs[prov.LegIdx];
                    Vector3 wStartPos = fault.FaultSegmentEntryPos;
                    Vector3 wEndPos = fSeg.Waypoints[^1];
                    int targetPlat = (!prov.IsTailWalk && prov.HopIdx >= 0 && prov.HopIdx < legObj.Hops.Count)
                        ? legObj.Hops[prov.HopIdx].FromPlat
                        : ctx.Surface.Nodes[legObj.EndNodeId].PlatformId;
                    int sNode = ctx.Surface.FindNearestNode(wStartPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: targetPlat);
                    if (sNode < 0) sNode = ctx.Surface.FindNearestNode(wStartPos, maxRadiusXZ: 2.0f, maxDeltaY: 1.5f);
                    int gNode = ctx.Surface.FindNearestNode(wEndPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: targetPlat);
                    if (gNode < 0) gNode = prov.IsTailWalk ? legObj.EndNodeId : legObj.Hops[prov.HopIdx].OriginalFromNodeId;

                    if (sNode >= 0 && gNode >= 0 &&
                        ZeroBakeTourSolver.TryBuildSafeInteriorWalkPath(
                            ctx, sNode, gNode, wStartPos, wEndPos, legObj.AvoidGoal, avoidUpdrafts: true, legObj.Profile, out var safePts, useSprint: fault.HadSprintAtFaultEntry) &&
                        safePts.Count >= 2)
                    {
                        if (HorizontalDist(fSeg.Waypoints[0], wStartPos) <= 0.45f &&
                            HorizontalDist(fSeg.Waypoints[0], safePts[0]) > 0.08f)
                        {
                            safePts.Insert(0, fSeg.Waypoints[0]);
                        }
                        repairedWalkOverrides[prov] = safePts;
                        repairedWalkTried.Add(prov);
                        if (fault.HadSprintAtFaultEntry)
                            repairedWalkSprint.Add(prov);
                        if (!prov.IsTailWalk && prov.HopIdx >= 0 && prov.HopIdx < legObj.Hops.Count)
                            derolledHops.Add((prov.LegIdx, prov.HopIdx));
                        return true;
                    }
                }

                // A2: Escalate to adjacent maneuver hop when walk repair is already applied or unavailable.
                var escLeg = legs[prov.LegIdx];
                if (!prov.IsTailWalk && prov.HopIdx >= 0 && prov.HopIdx < escLeg.Hops.Count)
                {
                    escalatedFromWalkFault = true;
                    fSeg = curSegs[fIdx];
                    goto HandleManeuverFault;
                }
                if (prov.IsTailWalk && escLeg.Hops.Count > 0)
                {
                    escalatedFromWalkFault = true;
                    prov = (prov.LegIdx, escLeg.Hops.Count - 1, false);
                    goto HandleManeuverFault;
                }
                if (prov.IsTailWalk && TryFindPrecedingHop(prov.LegIdx - 1, out prov))
                {
                    escalatedFromWalkFault = true;
                    goto HandleManeuverFault;
                }
                return false;
            }

        HandleManeuverFault:
            int bLeg = prov.LegIdx;
            int bHop = prov.HopIdx;
            if (bLeg < 0 || bLeg >= legs.Count || bHop < 0 || bHop >= legs[bLeg].Hops.Count)
                return false;

            var bLegObj = legs[bLeg];
            var bHopObj = bLegObj.Hops[bHop];
            bHopObj.CertifiedEdge = null;
            bLegObj.CachedTailPts = null;

            // B1: Revert Pass 1/2 modified hop back to original verified hop(s).
            if (bHopObj.WasModified && TryRevertModifiedHop(bLegObj.Hops, bHop))
            {
                repairedWalkOverrides.Clear();
                repairedWalkTried.Clear();
                repairedWalkSprint.Clear();
                return true;
            }

            // B2: De-roll and re-synthesize / re-verify as a stopped/aligned maneuver.
            if (!bHopObj.IsUpdraft && derolledHops.Add((bLeg, bHop)))
            {
                bool useSp = bLegObj.UseSprint || fault.HadSprintAtFaultEntry;
                bool useMn = bLegObj.UseMoon || fault.HadMoonsporeAtFaultEntry;
                Vector2 jDir = HorizontalDir(bHopObj.Edge.TakeoffPoint, bHopObj.Edge.LandingPoint);
                bool allowGoal = !bLegObj.AvoidGoal &&
                                 (bHopObj.ToPlat == ctx.GoalPlatformId ||
                                  ctx.GoalOverlapPlatforms.Contains(bHopObj.ToPlat) ||
                                  ctx.Scene.Goal.ContainsPoint(bHopObj.Edge.LandingPoint, extraRadius: 0.35f));

                if (OnlineJumpSynthesizerV3.TrySynthesizeDirectManeuver(
                        ctx, bHopObj.FromPlat, bHopObj.ToPlat,
                        bHopObj.Edge.TakeoffPoint, bHopObj.Edge.LandingPoint,
                        bLegObj.Profile, useSp, useMn, bLegObj.AvoidGoal,
                        jDir, allowRollingEntry: false, out var stoppedEdge) &&
                    (externalBlacklist == null || !externalBlacklist.IsBlacklisted(stoppedEdge)))
                {
                    bHopObj.Edge = stoppedEdge;
                    return true;
                }

                var reVerified = OnlineJumpSynthesizerV3.VerifyEdgeWithClosedLoopDriver(
                    ctx, bHopObj.Edge, bHopObj.ToPlat, allowGoal,
                    bLegObj.Profile, useSp, useMn, bLegObj.AvoidGoal,
                    bHopObj.Edge.RunwayStart, Vector2.Zero, allowRollingEntry: false);
                if (reVerified != null && (externalBlacklist == null || !externalBlacklist.IsBlacklisted(reVerified)))
                {
                    bHopObj.Edge = reVerified;
                    return true;
                }
            }

            // B3: Escalate failing portal key to outer Dijkstra lazy-rejection loop.
            if (bHopObj.OriginalPortalId < 0)
            {
                bLegObj.Hops.RemoveAt(bHop);
                bLegObj.CachedTailPts = null;
                repairedWalkOverrides.Clear();
                repairedWalkTried.Clear();
                repairedWalkSprint.Clear();
                return true;
            }
            if (escalatedFromWalkFault && walkFailedOutgoingByIncoming != null)
            {
                int ppid = -1;
                int pSpeedBucket = bLegObj.SpeedBucket;
                bool pAvoidGoal = bLegObj.AvoidGoal;
                if (bHop > 0 && bLegObj.Hops[bHop - 1].OriginalPortalId >= 0)
                {
                    ppid = bLegObj.Hops[bHop - 1].OriginalPortalId;
                }
                else if (bHop == 0 && TryFindPrecedingHop(bLeg - 1, out var pHop) &&
                         legs[pHop.LegIdx].Hops[pHop.HopIdx].OriginalPortalId >= 0)
                {
                    var pLegObj = legs[pHop.LegIdx];
                    ppid = pLegObj.Hops[pHop.HopIdx].OriginalPortalId;
                    pSpeedBucket = pLegObj.SpeedBucket;
                    pAvoidGoal = pLegObj.AvoidGoal;
                }

                if (RecordAndShouldBlameIncomingPortal(walkFailedOutgoingByIncoming, ppid, bHopObj.OriginalPortalId))
                {
                    abortKey = (ppid, pSpeedBucket, pAvoidGoal);
                    shouldAbort = true;
                    return false;
                }
            }
            abortKey = (bHopObj.OriginalPortalId, bLegObj.SpeedBucket, bLegObj.AvoidGoal);
            shouldAbort = true;
            return false;
        }

        for (int repairIter = 0; repairIter < 7; repairIter++)
        {
            segments = new List<RouteSegment>(steps.Count * 3);
            var segProvenance = new List<(int LegIdx, int HopIdx, bool IsTailWalk)>(steps.Count * 3);
            curNode = originNode;
            curPos = originPos;
            float accumSec = 0f;
            bool assemblyOk = true;
            bool strippedAndRetry = false;

            for (int li = 0; li < legs.Count && assemblyOk; li++)
            {
                var leg = legs[li];
                bool precededByDwell = leg.PrecededByTrophyDwellStop;
                WorkingHop? lastHop = null;

                for (int hi = 0; hi < leg.Hops.Count && assemblyOk; hi++)
                {
                    var hop = leg.Hops[hi];
                    bool assembledHop = false;
                    var hopProv = (li, hi, false);

                    while (!assembledHop)
                    {
                        bool isDerolled = derolledHops.Contains((li, hi));
                        bool hasWalkOverride = repairedWalkOverrides.TryGetValue(hopProv, out var ovWalkPts);
                        List<Vector3>? walkPts;
                        float walkSec;
                        JumpEdge finalEdge;

                        if (!isDerolled &&
                            !hasWalkOverride &&
                            !hop.WasModified &&
                            hop.CertifiedEdge != null &&
                            HorizontalDist(curPos, hop.CertifiedStartPos) <= 0.02f &&
                            MathF.Abs(curPos.Y - hop.CertifiedStartPos.Y) <= 0.05f)
                        {
                            walkPts = hop.CertifiedWalkPts;
                            walkSec = hop.CertifiedWalkSec;
                            finalEdge = hop.CertifiedEdge;
                        }
                        else
                        {
                            Vector3 walkTarget = hop.Edge.RunwayStart;
                            walkPts = null;
                            walkSec = 0f;

                            if (hasWalkOverride && ovWalkPts != null && ovWalkPts.Count >= 2)
                            {
                                walkPts = ovWalkPts;
                                walkSec = ComputePolylineLengthXZ(walkPts) / MathF.Max(1.0f, leg.WalkSpeed);
                            }
                            else
                            {
                                bool needWalk = HorizontalDist(curPos, walkTarget) > 0.14f || MathF.Abs(curPos.Y - walkTarget.Y) > 0.35f;
                                if (needWalk)
                                {
                                    int wStart = ctx.Surface.FindNearestNode(curPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: hop.FromPlat);
                                    if (wStart < 0) wStart = curNode;
                                    int wGoal = ctx.Surface.FindNearestNode(walkTarget, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: hop.FromPlat);
                                    if (wGoal < 0) wGoal = hop.OriginalFromNodeId;

                                    if (!ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                                            ctx, wStart, wGoal, curPos, walkTarget, leg.AvoidGoal, avoidUpdrafts: !hop.IsUpdraft, out walkPts, leg.Profile))
                                    {
                                        if (TryRevertModifiedHop(leg.Hops, hi))
                                        {
                                            if (hi >= leg.Hops.Count)
                                                break;
                                            hop = leg.Hops[hi];
                                            continue;
                                        }
                                        if (hop.OriginalPortalId < 0 && repairIter < 6 && TryStripAnySyntheticDetourHops())
                                        {
                                            strippedAndRetry = true;
                                            assemblyOk = false;
                                            break;
                                        }
                                        bool blamedPrev = false;
                                        if (walkFailedOutgoingByIncoming != null)
                                        {
                                            if (hi > 0 && leg.Hops[hi - 1].OriginalPortalId >= 0)
                                            {
                                                int ppid = leg.Hops[hi - 1].OriginalPortalId;
                                                if (RecordAndShouldBlameIncomingPortal(walkFailedOutgoingByIncoming, ppid, hop.OriginalPortalId))
                                                {
                                                    failedKey = (ppid, leg.SpeedBucket, leg.AvoidGoal);
                                                    blamedPrev = true;
                                                }
                                            }
                                            else if (hi == 0 && TryFindPrecedingHop(li - 1, out var pProvWalk) &&
                                                     legs[pProvWalk.LegIdx].Hops[pProvWalk.HopIdx].OriginalPortalId >= 0)
                                            {
                                                var pLegWalk = legs[pProvWalk.LegIdx];
                                                int ppid = pLegWalk.Hops[pProvWalk.HopIdx].OriginalPortalId;
                                                if (RecordAndShouldBlameIncomingPortal(walkFailedOutgoingByIncoming, ppid, hop.OriginalPortalId))
                                                {
                                                    failedKey = (ppid, pLegWalk.SpeedBucket, pLegWalk.AvoidGoal);
                                                    blamedPrev = true;
                                                }
                                            }
                                        }
                                        if (!blamedPrev && hop.OriginalPortalId >= 0)
                                            failedKey = (hop.OriginalPortalId, leg.SpeedBucket, leg.AvoidGoal);
                                        return false;
                                    }
                                    float wDist = ComputePolylineLengthXZ(walkPts);
                                    walkSec = wDist / MathF.Max(1.0f, leg.WalkSpeed);
                                }
                            }

                            finalEdge = hop.Edge;
                            if (!hop.IsUpdraft)
                            {
                                float totalWalkLen = walkPts != null ? ComputePolylineLengthXZ(walkPts) : HorizontalDist(curPos, walkTarget);
                                Vector3 approachOrigin = walkTarget;
                                if (walkPts != null && walkPts.Count >= 2)
                                {
                                    float accumBack = 0f;
                                    approachOrigin = walkPts[0];
                                    for (int wi = walkPts.Count - 1; wi >= 1; wi--)
                                    {
                                        accumBack += HorizontalDist(walkPts[wi - 1], walkPts[wi]);
                                        if (accumBack >= 0.45f)
                                        {
                                            approachOrigin = walkPts[wi - 1];
                                            break;
                                        }
                                    }
                                }

                                Vector2 inDir = HorizontalDir(approachOrigin, walkTarget);
                                Vector2 jumpAxis = new(MathF.Sin(hop.Edge.HeadingRad), MathF.Cos(hop.Edge.HeadingRad));
                                float minRollWalk = precededByDwell ? 0.90f : 0.28f;
                                bool canRoll = !isDerolled &&
                                               totalWalkLen >= minRollWalk &&
                                               inDir != Vector2.Zero &&
                                               Vector2.Dot(inDir, jumpAxis) >= 0.75f;

                                Vector3 approachStartPos = (!isDerolled && walkPts != null && totalWalkLen >= 0.16f) ? approachOrigin : hop.Edge.RunwayStart;
                                Vector2 incomingVel = canRoll ? inDir * leg.WalkSpeed : Vector2.Zero;
                                bool allowGoal = !leg.AvoidGoal &&
                                                 (hop.ToPlat == ctx.GoalPlatformId ||
                                                  ctx.GoalOverlapPlatforms.Contains(hop.ToPlat) ||
                                                  ctx.Scene.Goal.ContainsPoint(hop.Edge.LandingPoint, extraRadius: 0.35f));

                                JumpEdge? certified = OnlineJumpSynthesizerV3.VerifyEdgeWithClosedLoopDriver(
                                    ctx,
                                    hop.Edge,
                                    hop.ToPlat,
                                    allowGoal,
                                    leg.Profile,
                                    leg.UseSprint,
                                    leg.UseMoon,
                                    leg.AvoidGoal,
                                    approachStartPos,
                                    incomingVel,
                                    allowRollingEntry: canRoll);

                                if (certified == null)
                                {
                                    if (TryRevertModifiedHop(leg.Hops, hi))
                                    {
                                        if (hi >= leg.Hops.Count)
                                            break;
                                        hop = leg.Hops[hi];
                                        continue;
                                    }
                                    if (TryResynthesizeHopForContext(
                                            ctx, leg, hop, curPos, curNode, precededByDwell || isDerolled, inDir, externalBlacklist,
                                            out var rsWalkPts, out float rsWalkSec, out var rsEdge, out bool rsBlacklisted))
                                    {
                                        walkPts = rsWalkPts;
                                        walkSec = rsWalkSec;
                                        finalEdge = rsEdge!;
                                    }
                                    else
                                    {
                                        if (hop.OriginalPortalId < 0 && repairIter < 6 && TryStripAnySyntheticDetourHops())
                                        {
                                            strippedAndRetry = true;
                                            assemblyOk = false;
                                            break;
                                        }
                                        if (hop.OriginalPortalId >= 0)
                                            failedKey = (hop.OriginalPortalId, leg.SpeedBucket, leg.AvoidGoal);
                                        if (rsBlacklisted)
                                            rejectAllRegimes = true;
                                        return false;
                                    }
                                }
                                else if (externalBlacklist != null && externalBlacklist.IsBlacklisted(certified))
                                {
                                    if (TryRevertModifiedHop(leg.Hops, hi))
                                    {
                                        if (hi >= leg.Hops.Count)
                                            break;
                                        hop = leg.Hops[hi];
                                        continue;
                                    }
                                    if (hop.OriginalPortalId < 0 && repairIter < 6 && TryStripAnySyntheticDetourHops())
                                    {
                                        strippedAndRetry = true;
                                        assemblyOk = false;
                                        break;
                                    }
                                    if (hop.OriginalPortalId >= 0)
                                        failedKey = (hop.OriginalPortalId, leg.SpeedBucket, leg.AvoidGoal);
                                    rejectAllRegimes = true;
                                    return false;
                                }
                                else
                                {
                                    finalEdge = certified;
                                }
                            }
                        }

                        if (walkPts != null && walkPts.Count >= 2)
                        {
                            segments.Add(new RouteSegment
                            {
                                Kind = RouteSegmentKind.Walk,
                                Waypoints = walkPts,
                                EstimatedSeconds = walkSec
                            });
                            segProvenance.Add(hopProv);
                            accumSec += walkSec;
                        }

                        float manSec = GetEdgeSeconds(finalEdge);
                        segments.Add(new RouteSegment
                        {
                            Kind = finalEdge.Kind switch
                            {
                                JumpEdgeKind.DropOff => RouteSegmentKind.DropOff,
                                JumpEdgeKind.Updraft => RouteSegmentKind.Updraft,
                                _ => RouteSegmentKind.Jump
                            },
                            Waypoints = [finalEdge.RunwayStart, finalEdge.LandingPoint],
                            Maneuver = finalEdge,
                            EstimatedSeconds = manSec
                        });
                        segProvenance.Add(hopProv);
                        accumSec += manSec;

                        int landNode = ctx.Surface.FindNearestNode(finalEdge.LandingPoint, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: hop.ToPlat);
                        curNode = landNode >= 0 ? landNode : hop.OriginalToNodeId;
                        curPos = finalEdge.LandingPoint;
                        precededByDwell = false;
                        lastHop = hop;
                        assembledHop = true;
                    }
                }

                if (HorizontalDist(curPos, leg.EndPos) > 0.10f || MathF.Abs(curPos.Y - leg.EndPos.Y) > 0.35f)
                {
                    var tailProv = (li, -1, true);
                    List<Vector3> tailPts;
                    float tailSec;
                    if (repairedWalkOverrides.TryGetValue(tailProv, out var ovTail) && ovTail.Count >= 2)
                    {
                        tailPts = ovTail;
                        tailSec = ComputePolylineLengthXZ(tailPts) / MathF.Max(1.0f, leg.WalkSpeed);
                    }
                    else if (leg.CachedTailPts != null &&
                             HorizontalDist(curPos, leg.CachedTailStartPos) <= 0.02f &&
                             MathF.Abs(curPos.Y - leg.CachedTailStartPos.Y) <= 0.05f)
                    {
                        tailPts = leg.CachedTailPts;
                        tailSec = leg.CachedTailSec;
                    }
                    else
                    {
                        if (!ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                                ctx, curNode, leg.EndNodeId, curPos, leg.EndPos, leg.AvoidGoal, avoidUpdrafts: true, out tailPts, leg.Profile))
                        {
                            int blamePid = lastHop != null
                                ? lastHop.OriginalPortalId
                                : (TryFindPrecedingHop(li - 1, out var prevHopProv)
                                    ? legs[prevHopProv.LegIdx].Hops[prevHopProv.HopIdx].OriginalPortalId
                                    : -999);
                            if (blamePid == -1 && repairIter < 6 && TryStripAnySyntheticDetourHops())
                            {
                                strippedAndRetry = true;
                                assemblyOk = false;
                                break;
                            }
                            if (lastHop != null && lastHop.OriginalPortalId >= 0)
                                failedKey = (lastHop.OriginalPortalId, leg.SpeedBucket, leg.AvoidGoal);
                            else if (TryFindPrecedingHop(li - 1, out var pProv) &&
                                     legs[pProv.LegIdx].Hops[pProv.HopIdx].OriginalPortalId >= 0)
                                failedKey = (legs[pProv.LegIdx].Hops[pProv.HopIdx].OriginalPortalId, legs[pProv.LegIdx].SpeedBucket, legs[pProv.LegIdx].AvoidGoal);
                            return false;
                        }
                        tailSec = ComputePolylineLengthXZ(tailPts) / MathF.Max(1.0f, leg.WalkSpeed);
                    }
                    segments.Add(new RouteSegment
                    {
                        Kind = RouteSegmentKind.Walk,
                        Waypoints = tailPts,
                        EstimatedSeconds = tailSec
                    });
                    segProvenance.Add(tailProv);
                    accumSec += tailSec;
                }

                curNode = leg.EndNodeId;
                curPos = leg.EndPos;
            }

            if (!assemblyOk)
            {
                if (strippedAndRetry)
                    continue;
                return false;
            }

            var candRoute = new PlannedRoute
            {
                GoalReachable = true,
                TrophyOrder = routeOrder,
                ReachableTrophyIndices = [.. routeOrder],
                Segments = segments,
                TotalEstimatedSeconds = accumSec
            };

            // Pass 4: Single-pass canonical 60Hz zero-fall closed-loop rollout certification,
            // followed by multi-dt ensemble certification with time-budget & best-route retention.
            var cert = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(
                ctx, candRoute, originPos, activeSlots, in initTimeline, simDt: OnlineJumpSynthesizerV3.CanonicalSimDt);
            if (cert.Passed)
            {
                if (!enableRouteEnsemble)
                {
                    tracker?.Consider(0, accumSec, segments, steps);
                    totalSeconds = accumSec;
                    return true;
                }

                if (solveClock != null && solveClock.Elapsed.TotalMilliseconds >= solveBudgetMs)
                {
                    if (tracker != null && tracker.BestPassCount < 0)
                        tracker.Consider(0, accumSec, segments, steps);
                    failedKey = null;
                    return false;
                }

                int ensN = DtScenarioSet.GetRouteScenarioCount(dtProfile);
                var results = new RouteRolloutResult[ensN];
                var tlCopy = initTimeline;
                Parallel.For(0, ensN, ZeroBakeTourSolver.GetSolverParallelOptions(solveBudgetMs), ei =>
                {
                    using var _prio = ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground();
                    var seq = DtScenarioSet.CreateRouteScenario(dtProfile, ei);
                    results[ei] = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(
                        ctx, candRoute, originPos, activeSlots, in tlCopy,
                        simDt: OnlineJumpSynthesizerV3.CanonicalSimDt, dtProvider: seq);
                });

                int passCount = 0;
                Dictionary<int, int>? failCounts = null;
                int worstSeg = -1;
                int worstSegCount = 0;
                for (int ei = 0; ei < ensN; ei++)
                {
                    if (results[ei].Passed)
                    {
                        passCount++;
                    }
                    else
                    {
                        failCounts ??= new Dictionary<int, int>(4);
                        int fs = results[ei].FaultSegmentIndex;
                        int nc = failCounts.TryGetValue(fs, out int prevC) ? prevC + 1 : 1;
                        failCounts[fs] = nc;
                        if (nc > worstSegCount)
                        {
                            worstSegCount = nc;
                            worstSeg = fs;
                        }
                    }
                }

                tracker?.Consider(passCount, accumSec, segments, steps);

                if (passCount == ensN)
                {
                    totalSeconds = accumSec;
                    return true;
                }

                if (solveClock != null && solveClock.Elapsed.TotalMilliseconds >= solveBudgetMs)
                {
                    failedKey = null;
                    return false;
                }

                for (int ei = 0; ei < ensN; ei++)
                {
                    if (!results[ei].Passed && results[ei].FaultSegmentIndex == worstSeg)
                    {
                        cert = results[ei];
                        break;
                    }
                }
            }

            (int PortalId, int Regime, bool AvoidGoal)? abortKey = null;
            bool shouldAbort = false;
            bool repairApplied = TryApplyRepair(in cert, segments, segProvenance, out abortKey, out shouldAbort);
            if (repairIter < 6 && repairApplied && !shouldAbort)
                continue;
            if ((abortKey == null || abortKey.Value.PortalId < 0) && repairIter < 6 && TryStripAnySyntheticDetourHops())
                continue;
            if (abortKey == null || abortKey.Value.PortalId < 0)
            {
                int blameSeg = Math.Clamp(cert.FaultSegmentIndex, 0, Math.Max(0, segProvenance.Count - 1));
                int[] candSegs = cert.LastJumpSegmentIndex >= 0 && cert.LastJumpSegmentIndex < segProvenance.Count
                    ? [blameSeg, cert.LastJumpSegmentIndex]
                    : [blameSeg];
                for (int csi = 0; csi < candSegs.Length && (abortKey == null || abortKey.Value.PortalId < 0); csi++)
                {
                    if (segProvenance.Count == 0)
                        break;
                    var bp = segProvenance[candSegs[csi]];
                    if (bp.LegIdx < 0 || bp.LegIdx >= legs.Count)
                        continue;
                    var bLeg = legs[bp.LegIdx];
                    if (bp.HopIdx >= 0 && bp.HopIdx < bLeg.Hops.Count && bLeg.Hops[bp.HopIdx].OriginalPortalId >= 0)
                    {
                        abortKey = (bLeg.Hops[bp.HopIdx].OriginalPortalId, bLeg.SpeedBucket, bLeg.AvoidGoal);
                        break;
                    }
                    for (int hi = bLeg.Hops.Count - 1; hi >= 0; hi--)
                    {
                        if (bLeg.Hops[hi].OriginalPortalId >= 0)
                        {
                            abortKey = (bLeg.Hops[hi].OriginalPortalId, bLeg.SpeedBucket, bLeg.AvoidGoal);
                            break;
                        }
                    }
                    if ((abortKey == null || abortKey.Value.PortalId < 0) &&
                        TryFindPrecedingHop(bp.LegIdx - 1, out var prevProv) &&
                        legs[prevProv.LegIdx].Hops[prevProv.HopIdx].OriginalPortalId >= 0)
                    {
                        var pLeg = legs[prevProv.LegIdx];
                        abortKey = (pLeg.Hops[prevProv.HopIdx].OriginalPortalId, pLeg.SpeedBucket, pLeg.AvoidGoal);
                    }
                }
            }
            failedKey = abortKey;
            return false;
        }

        return false;
    }

    private static bool TryResynthesizeHopForContext(
        ZeroBakeCourseContext ctx,
        WorkingLeg leg,
        WorkingHop hop,
        Vector3 curPos,
        int curNode,
        bool precededByDwell,
        Vector2 inDirHint,
        FailedManeuverBlacklist? externalBlacklist,
        out List<Vector3>? walkPts,
        out float walkSec,
        out JumpEdge? certifiedEdge,
        out bool blacklisted)
    {
        walkPts = null;
        walkSec = 0f;
        certifiedEdge = null;
        blacklisted = false;

        if (!OnlineJumpSynthesizerV3.TrySynthesizeDirectManeuver(
                ctx,
                hop.FromPlat,
                hop.ToPlat,
                hop.Edge.TakeoffPoint,
                hop.Edge.LandingPoint,
                leg.Profile,
                leg.UseSprint,
                leg.UseMoon,
                leg.AvoidGoal,
                inDirHint,
                allowRollingEntry: false,
                out var resynth))
        {
            return false;
        }

        if (OnlineJumpSynthesizerV3.DoesEdgeTouchUnintendedUpdraft(ctx.Scene, resynth))
            return false;
        if (leg.AvoidGoal && OnlineJumpSynthesizerV3.DoesEdgeTouchGoal(ctx.Scene.Goal, resynth))
            return false;
        if (externalBlacklist != null && externalBlacklist.IsBlacklisted(resynth))
        {
            blacklisted = true;
            return false;
        }

        Vector3 walkTarget = resynth.RunwayStart;
        bool needWalk = HorizontalDist(curPos, walkTarget) > 0.14f || MathF.Abs(curPos.Y - walkTarget.Y) > 0.35f;
        if (needWalk)
        {
            int wStart = ctx.Surface.FindNearestNode(curPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: hop.FromPlat);
            if (wStart < 0) wStart = curNode;
            int wGoal = ctx.Surface.FindNearestNode(walkTarget, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: hop.FromPlat);
            if (wGoal < 0) wGoal = hop.OriginalFromNodeId;

            if (!ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                    ctx, wStart, wGoal, curPos, walkTarget, leg.AvoidGoal, avoidUpdrafts: !hop.IsUpdraft, out walkPts, leg.Profile))
            {
                return false;
            }
            walkSec = ComputePolylineLengthXZ(walkPts) / MathF.Max(1.0f, leg.WalkSpeed);
        }

        float totalWalkLen = walkPts != null ? ComputePolylineLengthXZ(walkPts) : HorizontalDist(curPos, walkTarget);
        Vector3 approachOrigin = walkTarget;
        if (walkPts != null && walkPts.Count >= 2)
        {
            float accumBack = 0f;
            approachOrigin = walkPts[0];
            for (int wi = walkPts.Count - 1; wi >= 1; wi--)
            {
                accumBack += HorizontalDist(walkPts[wi - 1], walkPts[wi]);
                if (accumBack >= 0.45f)
                {
                    approachOrigin = walkPts[wi - 1];
                    break;
                }
            }
        }

        Vector2 inDir = HorizontalDir(approachOrigin, walkTarget);
        Vector2 jumpAxis = new(MathF.Sin(resynth.HeadingRad), MathF.Cos(resynth.HeadingRad));
        float minRollWalk = precededByDwell ? 0.90f : 0.28f;
        bool canRoll = totalWalkLen >= minRollWalk &&
                       inDir != Vector2.Zero &&
                       Vector2.Dot(inDir, jumpAxis) >= 0.75f;

        Vector3 approachStartPos = (walkPts != null && totalWalkLen >= 0.16f) ? approachOrigin : resynth.RunwayStart;
        Vector2 incomingVel = canRoll ? inDir * leg.WalkSpeed : Vector2.Zero;
        bool allowGoal = !leg.AvoidGoal &&
                         (hop.ToPlat == ctx.GoalPlatformId ||
                          ctx.GoalOverlapPlatforms.Contains(hop.ToPlat) ||
                          ctx.Scene.Goal.ContainsPoint(resynth.LandingPoint, extraRadius: 0.35f));

        JumpEdge? certified = OnlineJumpSynthesizerV3.VerifyEdgeWithClosedLoopDriver(
            ctx,
            resynth,
            hop.ToPlat,
            allowGoal,
            leg.Profile,
            leg.UseSprint,
            leg.UseMoon,
            leg.AvoidGoal,
            approachStartPos,
            incomingVel,
            allowRollingEntry: canRoll);

        if (certified == null)
            return false;
        if (externalBlacklist != null && externalBlacklist.IsBlacklisted(certified))
        {
            blacklisted = true;
            return false;
        }

        certifiedEdge = certified;
        return true;
    }

    private static bool TryRevertModifiedHop(List<WorkingHop> hops, int index)
    {
        if (index < 0 || index >= hops.Count)
            return false;
        var hop = hops[index];
        if (hop.RevertedPair != null)
        {
            var pair = hop.RevertedPair;
            hops.RemoveAt(index);
            hops.InsertRange(index, pair);
            return true;
        }
        if (hop.OriginalEdge != null)
        {
            hop.Edge = hop.OriginalEdge;
            hop.OriginalEdge = null;
            return true;
        }
        return false;
    }

    private static void RunSamePlatformBranchSkips(
        ZeroBakeCourseContext ctx,
        WorkingLeg leg,
        FailedManeuverBlacklist? externalBlacklist,
        Dictionary<int, List<Vector3>> launchCache,
        Dictionary<int, List<Vector3>> anchorCache)
    {
        Vector3 curEntry = leg.StartPos;
        float vWalk = MathF.Max(1.0f, leg.WalkSpeed);

        for (int i = 0; i < leg.Hops.Count; i++)
        {
            var hop = leg.Hops[i];
            if (hop.IsUpdraft)
            {
                curEntry = hop.Edge.LandingPoint;
                continue;
            }

            float walkToRw = EstimateWalkDist(ctx, hop.FromPlat, curEntry, hop.Edge.RunwayStart);
            Vector3 nextTarget = i + 1 < leg.Hops.Count ? leg.Hops[i + 1].Edge.RunwayStart : leg.EndPos;
            float walkOutCur = EstimateWalkDist(ctx, hop.ToPlat, nextTarget, hop.Edge.LandingPoint);
            float euclidOutCur = HorizontalDist(hop.Edge.LandingPoint, nextTarget);
            float euclidEntryToNext = HorizontalDist(curEntry, nextTarget);
            Vector2 stepToRwDir = ResolveWalkDepartureDir(ctx, hop.FromPlat, curEntry, hop.Edge.RunwayStart, walkToRw);
            Vector2 curJumpDir = HorizontalDir(hop.Edge.TakeoffPoint, hop.Edge.LandingPoint);
            bool backwardStepToRw = walkToRw >= 0.30f &&
                                    stepToRwDir != Vector2.Zero &&
                                    curJumpDir != Vector2.Zero &&
                                    Vector2.Dot(stepToRwDir, curJumpDir) < -0.20f;
            Vector2 outWalkDirCur = ResolveWalkDepartureDir(ctx, hop.ToPlat, hop.Edge.LandingPoint, nextTarget, walkOutCur);
            bool vForkBacktrackJump = (walkToRw + walkOutCur > euclidEntryToNext + 0.55f) ||
                                      (walkOutCur >= 2.0f &&
                                       curJumpDir != Vector2.Zero &&
                                       outWalkDirCur != Vector2.Zero &&
                                       Vector2.Dot(curJumpDir, outWalkDirCur) < 0.20f);
            bool samePlatBacktrackOrSlowFork = hop.FromPlat == hop.ToPlat &&
                                               (walkToRw >= 1.2f ||
                                                walkOutCur > euclidOutCur + 0.95f ||
                                                vForkBacktrackJump ||
                                                backwardStepToRw ||
                                                hop.Edge.Speed == SpeedMode.Walk ||
                                                OnlineJumpSynthesizerV3.LowClearancePenaltySec(hop.Edge) >= 1.0f);
            if (walkToRw < SamePlatSkipMinWalkXZ && !samePlatBacktrackOrSlowFork)
            {
                curEntry = hop.Edge.LandingPoint;
                continue;
            }

            float minSaving = samePlatBacktrackOrSlowFork ? 0.08f : SamePlatSkipMinSavingSec;
            float baseCost = samePlatBacktrackOrSlowFork
                ? ComputeThreeSegmentCost(ctx, hop.FromPlat, hop.ToPlat, curEntry, hop.Edge, nextTarget, vWalk)
                : (walkToRw / vWalk + GetEdgeCost(hop.Edge) + walkOutCur / vWalk);

            var launchAnchors = GetLaunchAnchors(ctx, hop.FromPlat, launchCache);
            var landAnchors = GetPlatformAnchors(ctx, hop.ToPlat, anchorCache);

            float launchRad = samePlatBacktrackOrSlowFork ? 4.2f : SamePlatLaunchSearchRadius;
            int maxStarts = samePlatBacktrackOrSlowFork ? 12 : 6;
            var allLocalStarts = new List<Vector3>(16);
            for (int ai = 0; ai < launchAnchors.Count; ai++)
            {
                var p = launchAnchors[ai];
                if (HorizontalDist(curEntry, p) <= launchRad &&
                    !(leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(p, extraRadius: 0.30f)))
                {
                    allLocalStarts.Add(p);
                }
            }
            if (allLocalStarts.Count == 0)
            {
                curEntry = hop.Edge.LandingPoint;
                continue;
            }
            allLocalStarts.Sort((a, b) => HorizontalDist(curEntry, a).CompareTo(HorizontalDist(curEntry, b)));
            List<Vector3> localStarts;
            if (samePlatBacktrackOrSlowFork)
            {
                localStarts = new List<Vector3>(maxStarts);
                if (ctx.Surface.FindNearestNode(curEntry, maxRadiusXZ: 0.45f, maxDeltaY: 0.45f, requiredPlatformId: hop.FromPlat) >= 0 &&
                    !(leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(curEntry, extraRadius: 0.30f)))
                {
                    localStarts.Add(curEntry);
                }
                for (int si0 = 0; si0 < allLocalStarts.Count && localStarts.Count < maxStarts; si0++)
                {
                    var candPt = allLocalStarts[si0];
                    bool tooClose = false;
                    for (int sj0 = 0; sj0 < localStarts.Count; sj0++)
                    {
                        if (HorizontalDist(candPt, localStarts[sj0]) < 0.48f)
                        {
                            tooClose = true;
                            break;
                        }
                    }
                    if (!tooClose)
                        localStarts.Add(candPt);
                }
                if (localStarts.Count < 4)
                {
                    for (int si0 = 0; si0 < allLocalStarts.Count && localStarts.Count < maxStarts; si0++)
                    {
                        var candPt = allLocalStarts[si0];
                        if (!localStarts.Contains(candPt))
                            localStarts.Add(candPt);
                    }
                }
            }
            else
            {
                if (allLocalStarts.Count > maxStarts)
                    allLocalStarts.RemoveRange(maxStarts, allLocalStarts.Count - maxStarts);
                localStarts = allLocalStarts;
            }

            var cands = new List<AnchorPairCandidate>(16);
            for (int si = 0; si < localStarts.Count; si++)
            {
                var aPos = localStarts[si];
                float wInDist = EstimateWalkDist(ctx, hop.FromPlat, curEntry, aPos);
                float wIn = wInDist / vWalk;
                Vector2 surrInDir = samePlatBacktrackOrSlowFork
                    ? ResolveWalkArrivalDir(ctx, hop.FromPlat, curEntry, aPos, wInDist)
                    : Vector2.Zero;
                Vector2 surrFirstStepDir = samePlatBacktrackOrSlowFork
                    ? ResolveWalkDepartureDir(ctx, hop.FromPlat, curEntry, aPos, wInDist)
                    : Vector2.Zero;
                for (int li = 0; li < landAnchors.Count; li++)
                {
                    var cPos = landAnchors[li];
                    if (HorizontalDist(curEntry, cPos) > SamePlatLandSearchRadius)
                        continue;
                    if (leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(cPos, extraRadius: 0.30f))
                        continue;
                    if (HorizontalDist(aPos, hop.Edge.TakeoffPoint) < 0.65f &&
                        HorizontalDist(cPos, hop.Edge.LandingPoint) < 0.65f)
                        continue;

                    Vector2 candJDir = HorizontalDir(aPos, cPos);
                    float effCandSpeed = leg.WalkSpeed;
                    if (samePlatBacktrackOrSlowFork &&
                        candJDir != Vector2.Zero &&
                        !HasWalkableRunwayExtentAlong(ctx.Scene.Collision, aPos, candJDir, 0.42f))
                    {
                        effCandSpeed = MathF.Min(effCandSpeed, 5.45f);
                    }
                    if (!TryPickFastBallisticMode(aPos, cPos, effCandSpeed, SamePlatLandSearchRadius, out bool isDrop, out float tFlight))
                        continue;

                    float wOutDist = EstimateWalkDist(ctx, hop.ToPlat, nextTarget, cPos);
                    float surr = wIn + tFlight + wOutDist / vWalk;
                    if (samePlatBacktrackOrSlowFork)
                    {
                        Vector2 surrOutDir = ResolveWalkDepartureDir(ctx, hop.ToPlat, cPos, nextTarget, wOutDist);
                        surr += EstimateTurnPenalty(surrInDir, candJDir, wInDist)
                                + ComputeBacktrackPenaltyFromDir(surrFirstStepDir, wInDist, candJDir)
                                + EstimateTurnPenalty(candJDir, surrOutDir, wOutDist)
                                + ComputeLandingReversalPenalty(candJDir, surrOutDir, wOutDist);
                    }
                    if (surr >= baseCost - minSaving)
                        continue;

                    cands.Add(new AnchorPairCandidate(aPos, cPos, tFlight, isDrop, surr));
                }
            }

            if (cands.Count == 0)
            {
                curEntry = hop.Edge.LandingPoint;
                continue;
            }

            cands.Sort((a, b) => a.SurrogateCost.CompareTo(b.SurrogateCost));
            int effMaxCands = samePlatBacktrackOrSlowFork ? 16 : MaxCandidatesPerHop;
            var filtered = new List<AnchorPairCandidate>(effMaxCands);
            for (int ci = 0; ci < cands.Count && filtered.Count < effMaxCands; ci++)
            {
                var c = cands[ci];
                if (IsDuplicateCandidate(filtered, c, 0.55f))
                    continue;
                if (!BallisticJumpPlanner.HasFastParabolicClearance(ctx.Scene.Collision, c.FromPos, c.ToPos, c.FlightTime, c.IsDropOff))
                    continue;
                filtered.Add(c);
            }

            if (filtered.Count > 0)
            {
                var bestEdge = EvaluateCandidatesParallel(
                    ctx, hop.FromPlat, hop.ToPlat, curEntry, nextTarget, leg, externalBlacklist,
                    filtered, baseCost - minSaving, includeTurns: samePlatBacktrackOrSlowFork,
                    allowRollingCheck: !leg.PrecededByTrophyDwellStop || i > 0 || walkToRw >= 0.95f,
                    out _);
                if (bestEdge != null)
                {
                    hop.OriginalEdge ??= hop.Edge;
                    hop.Edge = bestEdge;
                }
            }

            curEntry = hop.Edge.LandingPoint;
        }
    }

    private static void RunTwoHopPlatformSkips(
        ZeroBakeCourseContext ctx,
        WorkingLeg leg,
        FailedManeuverBlacklist? externalBlacklist,
        Dictionary<int, List<Vector3>> launchCache,
        Dictionary<int, List<Vector3>> anchorCache)
    {
        Vector3 curEntry = leg.StartPos;
        float vWalk = MathF.Max(1.0f, leg.WalkSpeed);

        for (int i = 0; i < leg.Hops.Count - 1; i++)
        {
            var h1 = leg.Hops[i];
            var h2 = leg.Hops[i + 1];
            if (h1.IsUpdraft || h2.IsUpdraft)
            {
                curEntry = h1.Edge.LandingPoint;
                continue;
            }

            Vector3 nextTarget = i + 2 < leg.Hops.Count ? leg.Hops[i + 2].Edge.RunwayStart : leg.EndPos;
            float w1In = EstimateWalkDist(ctx, h1.FromPlat, curEntry, h1.Edge.RunwayStart);
            float wMid = EstimateWalkDist(ctx, h1.ToPlat, h1.Edge.LandingPoint, h2.Edge.RunwayStart);
            float w2Out = EstimateWalkDist(ctx, h2.ToPlat, nextTarget, h2.Edge.LandingPoint);
            Vector2 inDir1 = HorizontalDir(curEntry, h1.Edge.RunwayStart);
            Vector2 jDir1 = HorizontalDir(h1.Edge.TakeoffPoint, h1.Edge.LandingPoint);
            Vector2 midDir = HorizontalDir(h1.Edge.LandingPoint, h2.Edge.RunwayStart);
            Vector2 jDir2 = HorizontalDir(h2.Edge.TakeoffPoint, h2.Edge.LandingPoint);
            Vector2 outDir2 = HorizontalDir(h2.Edge.LandingPoint, nextTarget);
            float baseCost =
                w1In / vWalk +
                EstimateTurnPenalty(inDir1, jDir1, w1In) +
                ComputeBacktrackPenalty(curEntry, h1.Edge.RunwayStart, jDir1) +
                GetEdgeCost(h1.Edge) +
                EstimateTurnPenalty(jDir1, midDir, wMid) +
                wMid / vWalk +
                EstimateTurnPenalty(midDir, jDir2, wMid) +
                ComputeBacktrackPenalty(h1.Edge.LandingPoint, h2.Edge.RunwayStart, jDir2) +
                GetEdgeCost(h2.Edge) +
                EstimateTurnPenalty(jDir2, outDir2, w2Out) +
                w2Out / vWalk;

            // Eliminate useless A -> B -> A ping-pongs by replacing both hops with a same-platform walk.
            if (h1.FromPlat == h2.ToPlat)
            {
                int wStart = ctx.Surface.FindNearestNode(curEntry, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: h1.FromPlat);
                int wGoal = ctx.Surface.FindNearestNode(h2.Edge.LandingPoint, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: h1.FromPlat);
                if (wStart >= 0 && wGoal >= 0 &&
                    ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                        ctx, wStart, wGoal, curEntry, h2.Edge.LandingPoint, leg.AvoidGoal, avoidUpdrafts: true, out var directWalk, leg.Profile))
                {
                    float walkCost =
                        ComputePolylineLengthXZ(directWalk) / vWalk +
                        EstimateWalkDist(ctx, h2.ToPlat, nextTarget, h2.Edge.LandingPoint) / vWalk;
                    if (walkCost <= baseCost + 0.05f)
                    {
                        leg.Hops.RemoveRange(i, 2);
                        i--;
                        continue;
                    }
                }
                curEntry = h1.Edge.LandingPoint;
                continue;
            }

            var platA = GetLaunchAnchors(ctx, h1.FromPlat, launchCache);
            var platC = GetPlatformAnchors(ctx, h2.ToPlat, anchorCache);

            var topA = SelectClosestToChord(platA, curEntry, nextTarget, h1.Edge.TakeoffPoint, maxCount: 8, leg.AvoidGoal, ctx.Scene.Goal);
            var topC = SelectClosestToChord(platC, curEntry, nextTarget, h2.Edge.LandingPoint, maxCount: 8, leg.AvoidGoal, ctx.Scene.Goal);

            var cands = new List<AnchorPairCandidate>(16);
            for (int ai = 0; ai < topA.Count; ai++)
            {
                var aPos = topA[ai];
                float wIn = EstimateWalkDist(ctx, h1.FromPlat, curEntry, aPos) / vWalk;
                for (int ci = 0; ci < topC.Count; ci++)
                {
                    var cPos = topC[ci];
                    float dy = cPos.Y - aPos.Y;
                    float horizCap = dy < -3.0f ? TwoHopDeepDropReachCap : TwoHopLevelReachCap;
                    if (!TryPickFastBallisticMode(aPos, cPos, leg.WalkSpeed, horizCap, out bool isDrop, out float tFlight))
                        continue;

                    float wOut = EstimateWalkDist(ctx, h2.ToPlat, nextTarget, cPos) / vWalk;
                    float surr = wIn + tFlight + wOut;
                    if (surr >= baseCost - TwoHopSkipMinSavingSec)
                        continue;

                    cands.Add(new AnchorPairCandidate(aPos, cPos, tFlight, isDrop, surr));
                }
            }

            if (cands.Count > 0)
            {
                cands.Sort((a, b) => a.SurrogateCost.CompareTo(b.SurrogateCost));
                var filtered = new List<AnchorPairCandidate>(MaxCandidatesPerHop);
                for (int ci = 0; ci < cands.Count && filtered.Count < MaxCandidatesPerHop; ci++)
                {
                    var c = cands[ci];
                    if (IsDuplicateCandidate(filtered, c, 0.55f))
                        continue;
                    if (!BallisticJumpPlanner.HasFastParabolicClearance(ctx.Scene.Collision, c.FromPos, c.ToPos, c.FlightTime, c.IsDropOff))
                        continue;
                    filtered.Add(c);
                }

                if (filtered.Count > 0)
                {
                    var bestEdge = EvaluateCandidatesParallel(
                        ctx, h1.FromPlat, h2.ToPlat, curEntry, nextTarget, leg, externalBlacklist,
                        filtered, baseCost - TwoHopSkipMinSavingSec, includeTurns: true,
                        allowRollingCheck: !leg.PrecededByTrophyDwellStop || i > 0 || HorizontalDist(curEntry, h1.Edge.RunwayStart) >= 0.95f,
                        out _);
                    if (bestEdge != null)
                    {
                        var merged = new WorkingHop
                        {
                            FromPlat = h1.FromPlat,
                            ToPlat = h2.ToPlat,
                            OriginalPortalId = h1.OriginalPortalId,
                            OriginalFromNodeId = h1.OriginalFromNodeId,
                            OriginalToNodeId = h2.OriginalToNodeId,
                            IsUpdraft = false,
                            Edge = bestEdge,
                            RevertedPair = [h1, h2]
                        };
                        leg.Hops[i] = merged;
                        leg.Hops.RemoveAt(i + 1);
                        curEntry = merged.Edge.LandingPoint;
                        continue;
                    }
                }
            }

            curEntry = h1.Edge.LandingPoint;
        }
    }

    private static void RunSamePlatformWalkDetourSkips(
        ZeroBakeCourseContext ctx,
        WorkingLeg leg,
        FailedManeuverBlacklist? externalBlacklist,
        Dictionary<int, List<Vector3>> launchCache,
        Dictionary<int, List<Vector3>> anchorCache)
    {
        float vWalk = MathF.Max(1.0f, leg.WalkSpeed);
        float maxUpDy = FfxivPhysicsConstants.JumpMaxHeight - 0.12f;
        Vector3 curEntry = leg.StartPos;
        int curNode = leg.StartNodeId;
        int curPlat = ctx.Surface.Nodes[curNode].PlatformId;
        bool precededByDwell = leg.PrecededByTrophyDwellStop;

        int subCount = leg.Hops.Count + 1;
        int insertIdx = 0;
        for (int si = 0; si < subCount; si++)
        {
            bool isTail = insertIdx >= leg.Hops.Count;
            WorkingHop? nextHop = isTail ? null : leg.Hops[insertIdx];
            Vector3 subEnd = isTail ? leg.EndPos : nextHop!.Edge.RunwayStart;
            int subPlat = isTail ? ctx.Surface.Nodes[leg.EndNodeId].PlatformId : nextHop!.FromPlat;

            if (subPlat == curPlat)
            {
                float straightXZ = HorizontalDist(curEntry, subEnd);
                float estWalk = EstimateWalkDist(ctx, subPlat, curEntry, subEnd);
                bool mayDetour = estWalk >= 9.0f && (estWalk > straightXZ * 1.22f + 2.2f || estWalk >= straightXZ + 5.0f);
                if (!mayDetour && !ctx.WalkDistPlatforms.Contains(subPlat) &&
                    (straightXZ >= 7.5f || MathF.Abs(subEnd.Y - curEntry.Y) >= 2.0f))
                {
                    mayDetour = true;
                }
                if (mayDetour)
                {
                    int sNode = ctx.Surface.FindNearestNode(curEntry, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: subPlat);
                    int eNode = isTail
                        ? leg.EndNodeId
                        : ctx.Surface.FindNearestNode(subEnd, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: subPlat);
                    if (sNode >= 0 && eNode >= 0 && sNode != eNode &&
                        ZeroBakeTourSolver.TryRunSurfaceAStar(
                            ctx, sNode, eNode, curEntry, subEnd, leg.AvoidGoal, avoidUpdrafts: true,
                            restrictPlats: true, subPlat, subPlat, out var parent))
                    {
                        var rawPts = new List<Vector3>(32);
                        int cur = eNode;
                        int safety = 0;
                        while (cur != sNode && parent.TryGetValue(cur, out int prev) && safety++ < 20000)
                        {
                            rawPts.Add(ctx.Surface.Nodes[cur].Position);
                            cur = prev;
                        }
                        if (cur == sNode)
                        {
                            rawPts.Add(ctx.Surface.Nodes[sNode].Position);
                            rawPts.Reverse();
                            rawPts[0] = curEntry;
                            rawPts[^1] = subEnd;

                            var cumLen = new List<float>(rawPts.Count) { 0f };
                            for (int ri = 1; ri < rawPts.Count; ri++)
                                cumLen.Add(cumLen[ri - 1] + HorizontalDist(rawPts[ri - 1], rawPts[ri]));

                            float totalArc = cumLen[^1];
                            if (totalArc >= 9.0f && (totalArc > straightXZ * 1.22f + 2.2f || totalArc >= straightXZ + 5.0f))
                            {
                                float sampleStride = MathF.Max(1.6f, totalArc / 26.0f);
                                var samp = new List<(Vector3 Pos, float Arc)>(28) { (rawPts[0], 0f) };
                                float nextTargetArc = sampleStride;
                                for (int ri = 1; ri < rawPts.Count - 1 && samp.Count < 27; ri++)
                                {
                                    if (cumLen[ri] >= nextTargetArc)
                                    {
                                        samp.Add((rawPts[ri], cumLen[ri]));
                                        nextTargetArc = cumLen[ri] + sampleStride;
                                    }
                                }
                                samp.Add((rawPts[^1], totalArc));

                                var cands = new List<(Vector3 FromPos, Vector3 ToPos, float FlightTime, bool IsDropOff, float ArcA, float ArcB, float Saving, bool FromChord)>(16);
                                for (int a = 0; a < samp.Count - 1; a++)
                                {
                                    Vector3 pA = samp[a].Pos;
                                    if (leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(pA, extraRadius: 0.30f))
                                        continue;
                                    for (int b = a + 1; b < samp.Count; b++)
                                    {
                                        float arcGap = samp[b].Arc - samp[a].Arc;
                                        if (arcGap < 6.5f)
                                            continue;
                                        Vector3 pB = samp[b].Pos;
                                        if (leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(pB, extraRadius: 0.30f))
                                            continue;
                                        float dXZ = HorizontalDist(pA, pB);
                                        if (dXZ < 1.6f || dXZ > 9.5f)
                                            continue;
                                        float dy = pB.Y - pA.Y;
                                        if (dy < -12.0f || dy > maxUpDy)
                                            continue;
                                        if (!TryPickFastBallisticMode(pA, pB, leg.WalkSpeed, 9.5f, out bool isDrop, out float tFlight))
                                            continue;
                                        float savingSec = arcGap / vWalk - tFlight;
                                        if (savingSec < 0.55f)
                                            continue;
                                        cands.Add((pA, pB, tFlight, isDrop, samp[a].Arc, samp[b].Arc, savingSec, false));
                                    }
                                }

                                if (totalArc >= 14.0f && totalArc > straightXZ * 1.45f + 4.0f && ctx.WalkDistPlatforms.Contains(subPlat))
                                {
                                    var chordLaunches = new List<(Vector3 Pos, float Dist)>(12);
                                    var allLaunches = GetLaunchAnchors(ctx, subPlat, launchCache);
                                    for (int ai = 0; ai < allLaunches.Count; ai++)
                                    {
                                        Vector3 p = allLaunches[ai];
                                        if (leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(p, extraRadius: 0.30f))
                                            continue;
                                        float dc = DistancePointToSegmentXZ(p, curEntry, subEnd);
                                        if (dc <= 4.5f)
                                            chordLaunches.Add((p, dc));
                                    }
                                    chordLaunches.Sort((x, y) => x.Dist.CompareTo(y.Dist));
                                    if (chordLaunches.Count > 12)
                                        chordLaunches.RemoveRange(12, chordLaunches.Count - 12);

                                    var chordLands = new List<(Vector3 Pos, float Dist)>(12);
                                    var allLands = GetPlatformAnchors(ctx, subPlat, anchorCache);
                                    for (int ai = 0; ai < allLands.Count; ai++)
                                    {
                                        Vector3 p = allLands[ai];
                                        if (leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(p, extraRadius: 0.30f))
                                            continue;
                                        float dc = DistancePointToSegmentXZ(p, curEntry, subEnd);
                                        if (dc <= 4.5f)
                                            chordLands.Add((p, dc));
                                    }
                                    chordLands.Sort((x, y) => x.Dist.CompareTo(y.Dist));
                                    if (chordLands.Count > 12)
                                        chordLands.RemoveRange(12, chordLands.Count - 12);

                                    for (int ai = 0; ai < chordLaunches.Count; ai++)
                                    {
                                        Vector3 pA = chordLaunches[ai].Pos;
                                        float wIn = EstimateWalkDist(ctx, subPlat, curEntry, pA);
                                        for (int bi = 0; bi < chordLands.Count; bi++)
                                        {
                                            Vector3 pB = chordLands[bi].Pos;
                                            float dXZ = HorizontalDist(pA, pB);
                                            if (dXZ < 1.6f || dXZ > 9.5f)
                                                continue;
                                            float dy = pB.Y - pA.Y;
                                            if (dy < -12.0f || dy > maxUpDy)
                                                continue;
                                            if (!TryPickFastBallisticMode(pA, pB, leg.WalkSpeed, 9.5f, out bool isDrop, out float tFlight))
                                                continue;
                                            float wOut = EstimateWalkDist(ctx, subPlat, pB, subEnd);
                                            float savingSec = (totalArc - wIn - wOut) / vWalk - tFlight;
                                            if (savingSec < 0.80f)
                                                continue;
                                            cands.Add((pA, pB, tFlight, isDrop, wIn, 0f, savingSec, true));
                                        }
                                    }
                                }

                                if (cands.Count > 0)
                                {
                                    cands.Sort((x, y) => y.Saving.CompareTo(x.Saving));
                                    var filtered = new List<(Vector3 FromPos, Vector3 ToPos, float FlightTime, bool IsDropOff, float ArcA, float ArcB, float Saving, bool FromChord)>(6);
                                    for (int ci = 0; ci < cands.Count && filtered.Count < 6; ci++)
                                    {
                                        var c = cands[ci];
                                        bool dup = false;
                                        for (int fi = 0; fi < filtered.Count; fi++)
                                        {
                                            if (HorizontalDist(filtered[fi].FromPos, c.FromPos) < 0.75f &&
                                                HorizontalDist(filtered[fi].ToPos, c.ToPos) < 0.75f)
                                            {
                                                dup = true;
                                                break;
                                            }
                                        }
                                        if (dup)
                                            continue;
                                        if (!BallisticJumpPlanner.HasFastParabolicClearance(ctx.Scene.Collision, c.FromPos, c.ToPos, c.FlightTime, c.IsDropOff))
                                            continue;
                                        filtered.Add(c);
                                    }

                                    JumpEdge? bestEdge = null;
                                    float bestSaving = 0.50f;
                                    for (int fi = 0; fi < filtered.Count; fi++)
                                    {
                                        var c = filtered[fi];
                                        Vector2 inDir = HorizontalDir(c.FromPos, c.ToPos);
                                        bool allowRoll = !precededByDwell || c.ArcA >= 0.95f;
                                        if (!OnlineJumpSynthesizerV3.TrySynthesizeDirectManeuver(
                                                ctx, subPlat, subPlat, c.FromPos, c.ToPos,
                                                leg.Profile, leg.UseSprint, leg.UseMoon, leg.AvoidGoal,
                                                inDir, allowRollingEntry: allowRoll, out var edge))
                                        {
                                            continue;
                                        }
                                        if (externalBlacklist != null && externalBlacklist.IsBlacklisted(edge))
                                            continue;
                                        if (leg.AvoidGoal && OnlineJumpSynthesizerV3.DoesEdgeTouchGoal(ctx.Scene.Goal, edge))
                                            continue;
                                        if (ctx.Scene.Updrafts.Count > 0 &&
                                            !ZeroBakeCourseContext.IsNearGoalOrTrophyXZ(ctx.Scene, edge.LandingPoint, 1.25f) &&
                                            ZeroBakeCourseContext.DoesPointTouchUpdraft(ctx.Scene, edge.LandingPoint, extraRadius: 0.25f, maxDy: 1.50f, exemptOrigin: edge.TakeoffPoint))
                                        {
                                            continue;
                                        }

                                        float actualSaving;
                                        if (c.FromChord)
                                        {
                                            float wInAct = EstimateWalkDist(ctx, subPlat, curEntry, edge.RunwayStart);
                                            float wOutAct = EstimateWalkDist(ctx, subPlat, edge.LandingPoint, subEnd);
                                            if (wInAct + wOutAct >= totalArc - 4.0f)
                                                continue;
                                            actualSaving = (totalArc - wInAct - wOutAct) / vWalk - GetEdgeCost(edge);
                                        }
                                        else
                                        {
                                            float rwArc = FindClosestArcOnPolyline(rawPts, cumLen, edge.RunwayStart);
                                            float landArc = FindClosestArcOnPolyline(rawPts, cumLen, edge.LandingPoint);
                                            actualSaving = (landArc - rwArc) / vWalk - GetEdgeCost(edge);
                                        }
                                        if (actualSaving >= bestSaving)
                                        {
                                            bestSaving = actualSaving;
                                            bestEdge = edge;
                                        }
                                    }

                                    if (bestEdge != null)
                                    {
                                        var detourHop = new WorkingHop
                                        {
                                            FromPlat = subPlat,
                                            ToPlat = subPlat,
                                            OriginalPortalId = -1,
                                            OriginalFromNodeId = sNode,
                                            OriginalToNodeId = eNode,
                                            IsUpdraft = false,
                                            Edge = bestEdge,
                                            RevertedPair = []
                                        };
                                        leg.Hops.Insert(insertIdx, detourHop);
                                        if (isTail)
                                        {
                                            leg.CachedTailPts = null;
                                        }
                                        else
                                        {
                                            nextHop!.CertifiedEdge = null;
                                            nextHop.CertifiedWalkPts = null;
                                        }
                                        insertIdx++;
                                        precededByDwell = false;
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if (isTail)
                break;

            curEntry = nextHop!.Edge.LandingPoint;
            curPlat = nextHop.ToPlat;
            int landNode = ctx.Surface.FindNearestNode(curEntry, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: curPlat);
            curNode = landNode >= 0 ? landNode : nextHop.OriginalToNodeId;
            precededByDwell = false;
            insertIdx++;
        }
    }

    private static bool TryFindFirstStoppedClimbOnPolyline(
        CollisionMesh mesh,
        IReadOnlyList<Vector3> pts,
        out Vector3 snagPos,
        out Vector2 approachDir)
    {
        snagPos = default;
        approachDir = Vector2.Zero;
        if (pts.Count < 2)
            return false;

        for (int wi = 1; wi < pts.Count; wi++)
        {
            Vector3 a = pts[wi - 1];
            Vector3 b = pts[wi];
            float segLen = HorizontalDist(a, b);
            int n = Math.Max(1, (int)MathF.Ceiling(segLen / 0.20f));
            Vector3 prev = a;
            for (int k = 1; k <= n; k++)
            {
                Vector3 sample = Vector3.Lerp(a, b, (float)k / n);
                Vector3 cur = sample;
                if (mesh.RaycastDown(sample.X, prev.Y + 0.55f, sample.Z, 1.50f, out RaycastHit floor, walkableOnly: true))
                    cur = floor.Point;

                if (cur.Y - prev.Y >= -0.05f &&
                    SurfaceGraphBuilder.IsBodySphereStopped(mesh, prev, cur, maxFacingDot: -0.2f))
                {
                    snagPos = prev;
                    Vector3 upRef = pts[0];
                    float backAccum = HorizontalDist(a, prev);
                    if (backAccum >= 1.5f)
                    {
                        upRef = a;
                    }
                    else
                    {
                        for (int bi = wi - 1; bi >= 1; bi--)
                        {
                            backAccum += HorizontalDist(pts[bi - 1], pts[bi]);
                            if (backAccum >= 1.5f)
                            {
                                upRef = pts[bi - 1];
                                break;
                            }
                        }
                    }
                    approachDir = HorizontalDir(upRef, snagPos);
                    if (approachDir == Vector2.Zero)
                        approachDir = HorizontalDir(a, b);
                    return true;
                }

                prev = cur;
            }
        }

        return false;
    }

    private static void RunSamePlatformStoppedClimbJumps(
        ZeroBakeCourseContext ctx,
        WorkingLeg leg,
        FailedManeuverBlacklist? externalBlacklist)
    {
        var mesh = ctx.Scene.Collision;
        float vWalk = MathF.Max(1.0f, leg.WalkSpeed);
        Vector3 curEntry = leg.StartPos;
        int curNode = leg.StartNodeId;
        int curPlat = ctx.Surface.Nodes[curNode].PlatformId;
        bool precededByDwell = leg.PrecededByTrophyDwellStop;

        int insertIdx = 0;
        var nearbyIds = new List<int>(128);
        var failedSnags = new List<Vector3>(4);

        while (true)
        {
            bool isTail = insertIdx >= leg.Hops.Count;
            WorkingHop? nextHop = isTail ? null : leg.Hops[insertIdx];
            Vector3 subEnd = isTail ? leg.EndPos : nextHop!.Edge.RunwayStart;
            int subPlat = isTail ? ctx.Surface.Nodes[leg.EndNodeId].PlatformId : nextHop!.FromPlat;

            if (subPlat == curPlat && HorizontalDist(curEntry, subEnd) >= 2.5f)
            {
                failedSnags.Clear();
                for (int ins = 0; ins < 2; ins++)
                {
                    if (HorizontalDist(curEntry, subEnd) < 2.5f)
                        break;

                    List<Vector3>? walkPts = null;
                    if (isTail && leg.CachedTailPts != null &&
                        HorizontalDist(curEntry, leg.CachedTailStartPos) <= 0.05f &&
                        MathF.Abs(curEntry.Y - leg.CachedTailStartPos.Y) <= 0.10f)
                    {
                        walkPts = leg.CachedTailPts;
                    }
                    else if (!isTail && nextHop!.CertifiedWalkPts != null &&
                             HorizontalDist(curEntry, nextHop.CertifiedStartPos) <= 0.05f &&
                             MathF.Abs(curEntry.Y - nextHop.CertifiedStartPos.Y) <= 0.10f)
                    {
                        walkPts = nextHop.CertifiedWalkPts;
                    }

                    int sNode = ctx.Surface.FindNearestNode(curEntry, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: subPlat);
                    if (sNode < 0) sNode = curNode;
                    int eNode = isTail
                        ? leg.EndNodeId
                        : ctx.Surface.FindNearestNode(subEnd, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: subPlat);
                    if (eNode < 0) eNode = isTail ? leg.EndNodeId : nextHop!.OriginalFromNodeId;

                    bool avoidUpdrafts = isTail || !nextHop!.IsUpdraft;
                    if (walkPts == null &&
                        (sNode < 0 || eNode < 0 ||
                         !ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                             ctx, sNode, eNode, curEntry, subEnd, leg.AvoidGoal, avoidUpdrafts, out walkPts, leg.Profile)))
                    {
                        break;
                    }

                    if (!TryFindFirstStoppedClimbOnPolyline(mesh, walkPts, out Vector3 snagPos, out Vector2 approachDir) ||
                        approachDir == Vector2.Zero)
                    {
                        break;
                    }

                    bool alreadyFailed = false;
                    for (int fi = 0; fi < failedSnags.Count; fi++)
                    {
                        if (HorizontalDist(failedSnags[fi], snagPos) <= 0.90f &&
                            MathF.Abs(failedSnags[fi].Y - snagPos.Y) <= 0.90f)
                        {
                            alreadyFailed = true;
                            break;
                        }
                    }
                    if (alreadyFailed)
                        break;

                    ctx.Surface.QueryNearbyNodes(snagPos, 4.8f, nearbyIds);
                    var launchScored = new List<(Vector3 Pos, float Score)>(24);
                    var landScored = new List<(Vector3 Pos, float Score)>(32);

                    for (int ni = 0; ni < nearbyIds.Count; ni++)
                    {
                        var node = ctx.Surface.Nodes[nearbyIds[ni]];
                        if (node.PlatformId != subPlat)
                            continue;
                        Vector3 p = node.Position;
                        if (leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(p, extraRadius: 0.30f))
                            continue;

                        float dSnag = HorizontalDist(p, snagPos);
                        float along = (p.X - snagPos.X) * approachDir.X + (p.Z - snagPos.Z) * approachDir.Y;
                        if (dSnag <= 3.2f &&
                            p.Y <= snagPos.Y + 0.15f &&
                            HorizontalDist(curEntry, p) >= 0.45f &&
                            along <= 0.10f)
                        {
                            float score = DistancePointToSegmentXZ(p, curEntry, snagPos) + 0.35f * dSnag;
                            launchScored.Add((p, score));
                        }
                        if (dSnag >= 0.65f &&
                            dSnag <= 4.8f &&
                            p.Y >= snagPos.Y + 0.42f &&
                            p.Y <= snagPos.Y + FfxivPhysicsConstants.JumpMaxHeight - 0.08f &&
                            along >= 0.25f)
                        {
                            landScored.Add((p, EstimateWalkDist(ctx, subPlat, p, subEnd)));
                        }
                    }

                    if (launchScored.Count == 0 || landScored.Count == 0)
                    {
                        failedSnags.Add(snagPos);
                        break;
                    }

                    launchScored.Sort((a, b) => a.Score.CompareTo(b.Score));
                    landScored.Sort((a, b) => a.Score.CompareTo(b.Score));
                    int nLa = Math.Min(12, launchScored.Count);
                    int nLd = Math.Min(20, landScored.Count);

                    var pairs = new List<AnchorPairCandidate>(32);
                    for (int ai = 0; ai < nLa; ai++)
                    {
                        Vector3 la = launchScored[ai].Pos;
                        float wIn = EstimateWalkDist(ctx, subPlat, curEntry, la) / vWalk;
                        for (int bi = 0; bi < nLd; bi++)
                        {
                            Vector3 ld = landScored[bi].Pos;
                            float dXZ = HorizontalDist(la, ld);
                            float dy = ld.Y - la.Y;
                            if (dXZ < 0.85f || dXZ > 6.5f || dy < 0.35f)
                                continue;
                            if (!TryPickFastBallisticMode(la, ld, leg.WalkSpeed, 6.5f, out bool isDrop, out float tFlight) || isDrop)
                                continue;
                            float wOut = landScored[bi].Score / vWalk;
                            pairs.Add(new AnchorPairCandidate(la, ld, tFlight, false, wIn + tFlight + wOut));
                        }
                    }

                    if (pairs.Count == 0)
                    {
                        failedSnags.Add(snagPos);
                        break;
                    }

                    pairs.Sort((a, b) => a.SurrogateCost.CompareTo(b.SurrogateCost));
                    var filtered = new List<AnchorPairCandidate>(8);
                    for (int pi = 0; pi < pairs.Count && filtered.Count < 8; pi++)
                    {
                        var c = pairs[pi];
                        if (IsDuplicateCandidate(filtered, c, 0.45f))
                            continue;
                        if (!BallisticJumpPlanner.HasFastParabolicClearance(mesh, c.FromPos, c.ToPos, c.FlightTime, isDropOff: false))
                            continue;
                        filtered.Add(c);
                    }

                    JumpEdge? bestCert = null;
                    float bestTotal = float.PositiveInfinity;
                    bool allowGoal = !leg.AvoidGoal &&
                                     (subPlat == ctx.GoalPlatformId || ctx.GoalOverlapPlatforms.Contains(subPlat));

                    for (int fi = 0; fi < filtered.Count; fi++)
                    {
                        var c = filtered[fi];
                        Vector2 jDir = HorizontalDir(c.FromPos, c.ToPos);
                        Vector2 preDir = HorizontalDir(curEntry, c.FromPos);
                        bool allowRoll = (!precededByDwell || HorizontalDist(curEntry, c.FromPos) >= 0.90f) &&
                                         preDir != Vector2.Zero &&
                                         Vector2.Dot(preDir, jDir) >= 0.70f;

                        if (!OnlineJumpSynthesizerV3.TrySynthesizeDirectManeuver(
                                ctx, subPlat, subPlat, c.FromPos, c.ToPos,
                                leg.Profile, leg.UseSprint, leg.UseMoon, leg.AvoidGoal,
                                preDir != Vector2.Zero ? preDir : jDir,
                                allowRoll,
                                out var edge,
                                entryPosOnFromPlat: curEntry))
                        {
                            continue;
                        }
                        if (externalBlacklist != null && externalBlacklist.IsBlacklisted(edge))
                            continue;
                        if (OnlineJumpSynthesizerV3.DoesEdgeTouchUnintendedUpdraft(ctx.Scene, edge))
                            continue;
                        if (leg.AvoidGoal && OnlineJumpSynthesizerV3.DoesEdgeTouchGoal(ctx.Scene.Goal, edge))
                            continue;
                        if (TryFindFirstStoppedClimbOnPolyline(mesh, [edge.RunwayStart, edge.TakeoffPoint], out _, out _))
                            continue;

                        int rwNode = ctx.Surface.FindNearestNode(edge.RunwayStart, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: subPlat);
                        if (rwNode < 0) rwNode = sNode;
                        if (!ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                                ctx, sNode, rwNode, curEntry, edge.RunwayStart, leg.AvoidGoal, avoidUpdrafts, out var preWalkPts, leg.Profile))
                        {
                            continue;
                        }
                        if (TryFindFirstStoppedClimbOnPolyline(mesh, preWalkPts, out _, out _))
                            continue;

                        int landNodeCand = ctx.Surface.FindNearestNode(edge.LandingPoint, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: subPlat);
                        if (landNodeCand < 0) landNodeCand = eNode;
                        if (!ZeroBakeTourSolver.TryBuildStringPulledWalkPath(
                                ctx, landNodeCand, eNode, edge.LandingPoint, subEnd, leg.AvoidGoal, avoidUpdrafts, out var postWalkPts, leg.Profile))
                        {
                            continue;
                        }
                        if (TryFindFirstStoppedClimbOnPolyline(mesh, postWalkPts, out Vector3 postSnag, out _) &&
                            HorizontalDist(postSnag, snagPos) <= 1.8f)
                        {
                            continue;
                        }

                        float totalWalkLen = ComputePolylineLengthXZ(preWalkPts);
                        Vector3 approachOrigin = edge.RunwayStart;
                        if (preWalkPts.Count >= 2)
                        {
                            float accumBack = 0f;
                            approachOrigin = preWalkPts[0];
                            for (int wi = preWalkPts.Count - 1; wi >= 1; wi--)
                            {
                                accumBack += HorizontalDist(preWalkPts[wi - 1], preWalkPts[wi]);
                                if (accumBack >= 0.45f)
                                {
                                    approachOrigin = preWalkPts[wi - 1];
                                    break;
                                }
                            }
                        }

                        Vector2 inDir = HorizontalDir(approachOrigin, edge.RunwayStart);
                        Vector2 jumpAxis = new(MathF.Sin(edge.HeadingRad), MathF.Cos(edge.HeadingRad));
                        float minRollWalk = precededByDwell ? 0.90f : 0.28f;
                        bool canRoll = totalWalkLen >= minRollWalk &&
                                       inDir != Vector2.Zero &&
                                       Vector2.Dot(inDir, jumpAxis) >= 0.75f;
                        Vector3 approachStartPos = totalWalkLen >= 0.16f ? approachOrigin : edge.RunwayStart;
                        Vector2 incomingVel = canRoll ? inDir * leg.WalkSpeed : Vector2.Zero;
                        bool edgeAllowGoal = allowGoal || (!leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(edge.LandingPoint, extraRadius: 0.35f));

                        var cert = OnlineJumpSynthesizerV3.VerifyEdgeWithClosedLoopDriver(
                            ctx,
                            edge,
                            subPlat,
                            edgeAllowGoal,
                            leg.Profile,
                            leg.UseSprint,
                            leg.UseMoon,
                            leg.AvoidGoal,
                            approachStartPos,
                            incomingVel,
                            allowRollingEntry: canRoll);
                        if (cert == null)
                            continue;
                        if (externalBlacklist != null && externalBlacklist.IsBlacklisted(cert))
                            continue;
                        if (!OnlineJumpSynthesizerV3.PassesEdgeEnsemble(
                                ctx, cert, subPlat, edgeAllowGoal, leg.Profile, leg.UseSprint, leg.UseMoon, leg.AvoidGoal,
                                extra60HzStreams: 16))
                        {
                            continue;
                        }

                        float totalCost = (totalWalkLen + ComputePolylineLengthXZ(postWalkPts)) / vWalk + GetEdgeCost(cert);
                        if (totalCost < bestTotal)
                        {
                            bestTotal = totalCost;
                            bestCert = cert;
                        }
                    }

                    if (bestCert == null)
                    {
                        failedSnags.Add(snagPos);
                        break;
                    }

                    var jumpHop = new WorkingHop
                    {
                        FromPlat = subPlat,
                        ToPlat = subPlat,
                        OriginalPortalId = -1,
                        OriginalFromNodeId = sNode,
                        OriginalToNodeId = eNode,
                        IsUpdraft = false,
                        Edge = bestCert,
                        RevertedPair = []
                    };
                    leg.Hops.Insert(insertIdx, jumpHop);
                    if (isTail)
                    {
                        leg.CachedTailPts = null;
                    }
                    else
                    {
                        nextHop!.CertifiedEdge = null;
                        nextHop.CertifiedWalkPts = null;
                    }
                    insertIdx++;
                    curEntry = bestCert.LandingPoint;
                    curPlat = subPlat;
                    int newLandNode = ctx.Surface.FindNearestNode(curEntry, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: subPlat);
                    curNode = newLandNode >= 0 ? newLandNode : eNode;
                    precededByDwell = false;
                }
            }

            if (isTail)
                break;

            curEntry = nextHop!.Edge.LandingPoint;
            curPlat = nextHop.ToPlat;
            int landNode = ctx.Surface.FindNearestNode(curEntry, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: curPlat);
            curNode = landNode >= 0 ? landNode : nextHop.OriginalToNodeId;
            precededByDwell = false;
            insertIdx++;
        }
    }

    private static float FindClosestArcOnPolyline(List<Vector3> pts, List<float> cumLen, Vector3 target)
    {
        float bestDistSq = float.MaxValue;
        float bestArc = 0f;
        for (int i = 0; i < pts.Count; i++)
        {
            float dx = pts[i].X - target.X;
            float dy = pts[i].Y - target.Y;
            float dz = pts[i].Z - target.Z;
            float dSq = dx * dx + dy * dy + dz * dz;
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestArc = cumLen[i];
            }
        }
        return bestArc;
    }

    private static void RunElasticRelocation(
        ZeroBakeCourseContext ctx,
        WorkingLeg leg,
        FailedManeuverBlacklist? externalBlacklist,
        Dictionary<int, List<Vector3>> anchorCache)
    {
        float vWalk = MathF.Max(1.0f, leg.WalkSpeed);

        int maxCands = leg.Hops.Count > 12 ? 4 : 5;

        for (int sweep = 0; sweep < 2; sweep++)
        {
            bool improvedAny = false;
            bool anyUncertified = false;
            float totalSweepSaving = 0f;

            for (int i = 0; i < leg.Hops.Count; i++)
            {
                var hop = leg.Hops[i];
                if (hop.IsUpdraft || hop.OriginalPortalId < 0)
                    continue;

                bool tailUncertified = (i == leg.Hops.Count - 1) &&
                                       leg.CachedTailPts == null &&
                                       (HorizontalDist(hop.Edge.LandingPoint, leg.EndPos) > 0.10f ||
                                        MathF.Abs(hop.Edge.LandingPoint.Y - leg.EndPos.Y) > 0.35f);
                bool repairMode = (hop.CertifiedEdge == null && !hop.WasModified) || tailUncertified;
                if (repairMode)
                    anyUncertified = true;

                Vector3 pPrev = i == 0 ? leg.StartPos : leg.Hops[i - 1].Edge.LandingPoint;
                Vector3 pNext = i + 1 < leg.Hops.Count ? leg.Hops[i + 1].Edge.RunwayStart : leg.EndPos;

                float j0 = ComputeThreeSegmentCost(ctx, hop.FromPlat, hop.ToPlat, pPrev, hop.Edge, pNext, vWalk);

                var fromAnchors = GetPlatformAnchors(ctx, hop.FromPlat, anchorCache);
                var toAnchors = GetPlatformAnchors(ctx, hop.ToPlat, anchorCache);

                float wPrev0 = EstimateWalkDist(ctx, hop.FromPlat, pPrev, hop.Edge.RunwayStart);
                float wNext0 = EstimateWalkDist(ctx, hop.ToPlat, pNext, hop.Edge.LandingPoint);
                float baseRadL = GetElasticSearchRadius(ctx, hop.FromPlat);
                float baseRadR = GetElasticSearchRadius(ctx, hop.ToPlat);
                bool widePair = baseRadL > ElasticSearchRadius || baseRadR > ElasticSearchRadius || wPrev0 >= 10.0f || wNext0 >= 10.0f;
                float radL = widePair ? WideElasticSearchRadius : baseRadL;
                float radR = widePair ? WideElasticSearchRadius : baseRadR;
                int capL = radL > ElasticSearchRadius ? 14 : 10;
                int capR = radR > ElasticSearchRadius ? 14 : 10;
                var candL = GatherNearbyElasticPoints(fromAnchors, pPrev, pNext, hop.Edge.TakeoffPoint, radL, maxCount: capL, leg.AvoidGoal, ctx.Scene.Goal);
                var candR = GatherNearbyElasticPoints(toAnchors, pPrev, pNext, hop.Edge.LandingPoint, radR, maxCount: capR, leg.AvoidGoal, ctx.Scene.Goal);
                bool hasPPrevCand = false;
                if (ctx.Surface.FindNearestNode(pPrev, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: hop.FromPlat) >= 0 &&
                    !(leg.AvoidGoal && ctx.Scene.Goal.ContainsPoint(pPrev, extraRadius: 0.30f)))
                {
                    bool alreadyNear = false;
                    for (int li0 = 0; li0 < candL.Count; li0++)
                    {
                        if (HorizontalDist(candL[li0], pPrev) <= 0.22f)
                        {
                            alreadyNear = true;
                            break;
                        }
                    }
                    if (!alreadyNear)
                    {
                        candL.Insert(0, pPrev);
                        hasPPrevCand = true;
                    }
                }

                float minAnchorDelta = repairMode ? 0.12f : 0.45f;
                float surrCap = repairMode ? j0 + 3.0f : j0 - ElasticSurrogateMinSavingSec;

                var cands = new List<AnchorPairCandidate>(24);
                for (int li = 0; li < candL.Count; li++)
                {
                    var aPos = candL[li];
                    float wPrev = EstimateWalkDist(ctx, hop.FromPlat, pPrev, aPos);
                    Vector2 inDir = HorizontalDir(pPrev, aPos);
                    bool allowSameAnchorForPPrev = hasPPrevCand && li == 0 && HorizontalDist(pPrev, hop.Edge.RunwayStart) >= 0.20f;

                    for (int ri = 0; ri < candR.Count; ri++)
                    {
                        var cPos = candR[ri];
                        if (!allowSameAnchorForPPrev &&
                            HorizontalDist(aPos, hop.Edge.TakeoffPoint) < minAnchorDelta &&
                            HorizontalDist(cPos, hop.Edge.LandingPoint) < minAnchorDelta)
                            continue;

                        float dy = cPos.Y - aPos.Y;
                        float horizCap = dy < -3.0f ? TwoHopDeepDropReachCap : TwoHopLevelReachCap;
                        bool isSamePlatWalkDist = hop.FromPlat == hop.ToPlat && ctx.WalkDistPlatforms.Contains(hop.FromPlat);
                        Vector2 jDir = HorizontalDir(aPos, cPos);
                        float effCandSpeed = leg.WalkSpeed;
                        if (isSamePlatWalkDist &&
                            jDir != Vector2.Zero &&
                            !HasWalkableRunwayExtentAlong(ctx.Scene.Collision, aPos, jDir, 0.42f))
                        {
                            effCandSpeed = MathF.Min(effCandSpeed, 5.45f);
                        }
                        if (!TryPickFastBallisticMode(aPos, cPos, effCandSpeed, horizCap, out bool isDrop, out float tFlight))
                            continue;

                        float wNext = EstimateWalkDist(ctx, hop.ToPlat, pNext, cPos);
                        Vector2 outDir = isSamePlatWalkDist
                            ? ResolveWalkDepartureDir(ctx, hop.ToPlat, cPos, pNext, wNext)
                            : HorizontalDir(cPos, pNext);

                        float jHat =
                            wPrev / vWalk +
                            EstimateTurnPenalty(inDir, jDir, wPrev) +
                            tFlight +
                            EstimateTurnPenalty(jDir, outDir, wNext) +
                            (isSamePlatWalkDist ? ComputeLandingReversalPenalty(jDir, outDir, wNext) : 0f) +
                            wNext / vWalk;

                        if (jHat >= surrCap)
                            continue;

                        cands.Add(new AnchorPairCandidate(aPos, cPos, tFlight, isDrop, jHat));
                    }
                }

                if (cands.Count == 0)
                    continue;

                cands.Sort((a, b) => a.SurrogateCost.CompareTo(b.SurrogateCost));
                int effMaxCands = repairMode ? 8 : maxCands;
                var filtered = new List<AnchorPairCandidate>(effMaxCands);
                for (int ci = 0; ci < cands.Count && filtered.Count < effMaxCands; ci++)
                {
                    var c = cands[ci];
                    if (IsDuplicateCandidate(filtered, c, 0.45f))
                        continue;
                    if (!BallisticJumpPlanner.HasFastParabolicClearance(ctx.Scene.Collision, c.FromPos, c.ToPos, c.FlightTime, c.IsDropOff))
                        continue;
                    filtered.Add(c);
                }

                if (filtered.Count == 0)
                    continue;

                var bestEdge = EvaluateCandidatesParallel(
                    ctx, hop.FromPlat, hop.ToPlat, pPrev, pNext, leg, externalBlacklist,
                    filtered, repairMode ? j0 + 3.0f : j0 - ElasticTrueMinSavingSec, includeTurns: true,
                    allowRollingCheck: !leg.PrecededByTrophyDwellStop || i > 0 || wPrev0 >= 0.95f,
                    out float bestCost);

                if (bestEdge != null)
                {
                    hop.OriginalEdge ??= hop.Edge;
                    hop.Edge = bestEdge;
                    improvedAny = true;
                    totalSweepSaving += (j0 - bestCost);
                }
            }

            if (!improvedAny || (!anyUncertified && sweep == 0 && leg.Hops.Count > 10 && totalSweepSaving < 0.35f))
                break;
        }
    }

    private static JumpEdge? EvaluateCandidatesParallel(
        ZeroBakeCourseContext ctx,
        int fromPlat,
        int toPlat,
        Vector3 pPrev,
        Vector3 pNext,
        WorkingLeg leg,
        FailedManeuverBlacklist? externalBlacklist,
        List<AnchorPairCandidate> candidates,
        float requiredMaxCost,
        bool includeTurns,
        bool allowRollingCheck,
        out float bestCost)
    {
        float vWalk = MathF.Max(1.0f, leg.WalkSpeed);
        var results = new JumpEdge?[candidates.Count];
        var costs = new float[candidates.Count];
        Array.Fill(costs, float.PositiveInfinity);

        Action<int> evalOne = idx =>
        {
            var c = candidates[idx];
            Vector2 inDir = HorizontalDir(pPrev, c.FromPos);
            Vector2 jDir = HorizontalDir(c.FromPos, c.ToPos);
            if (inDir == Vector2.Zero)
                inDir = jDir;
            bool allowRoll = allowRollingCheck &&
                             HorizontalDist(pPrev, c.FromPos) >= 0.30f &&
                             Vector2.Dot(inDir, jDir) >= 0.80f;

            if (!OnlineJumpSynthesizerV3.TrySynthesizeDirectManeuver(
                    ctx,
                    fromPlat,
                    toPlat,
                    c.FromPos,
                    c.ToPos,
                    leg.Profile,
                    leg.UseSprint,
                    leg.UseMoon,
                    leg.AvoidGoal,
                    inDir,
                    allowRoll,
                    out var edge,
                    entryPosOnFromPlat: pPrev))
            {
                return;
            }

            if (externalBlacklist != null && externalBlacklist.IsBlacklisted(edge))
                return;
            if (OnlineJumpSynthesizerV3.DoesEdgeTouchUnintendedUpdraft(ctx.Scene, edge))
                return;
            if (leg.AvoidGoal && OnlineJumpSynthesizerV3.DoesEdgeTouchGoal(ctx.Scene.Goal, edge))
                return;
            if (fromPlat == toPlat && ctx.WalkDistPlatforms.Contains(toPlat))
            {
                bool allowGoal = !leg.AvoidGoal && (toPlat == ctx.GoalPlatformId || ctx.GoalOverlapPlatforms.Contains(toPlat));
                if (!OnlineJumpSynthesizerV3.PassesEdgeEnsemble(
                        ctx, edge, toPlat, allowGoal, leg.Profile, leg.UseSprint, leg.UseMoon, leg.AvoidGoal) ||
                    !OnlineJumpSynthesizerV3.PassesEdgeEnsemble(
                        ctx, edge, toPlat, allowGoal, leg.Profile, leg.UseSprint, leg.UseMoon, leg.AvoidGoal, extra60HzStreams: 8))
                {
                    return;
                }
            }

            float trueCost = includeTurns
                ? ComputeThreeSegmentCost(ctx, fromPlat, toPlat, pPrev, edge, pNext, vWalk)
                : (EstimateWalkDist(ctx, fromPlat, pPrev, edge.RunwayStart) / vWalk +
                   GetEdgeCost(edge) +
                   EstimateWalkDist(ctx, toPlat, pNext, edge.LandingPoint) / vWalk);

            results[idx] = edge;
            costs[idx] = trueCost;
        };

        if (candidates.Count == 1)
            evalOne(0);
        else
            Parallel.For(0, candidates.Count, ZeroBakeTourSolver.GetSolverParallelOptions(double.PositiveInfinity), idx =>
            {
                using var _prio = ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground();
                evalOne(idx);
            });

        JumpEdge? best = null;
        bestCost = requiredMaxCost;
        for (int i = 0; i < candidates.Count; i++)
        {
            if (results[i] != null && costs[i] < bestCost)
            {
                bestCost = costs[i];
                best = results[i];
            }
        }
        return best;
    }

    private static float ComputeThreeSegmentCost(
        ZeroBakeCourseContext ctx,
        int fromPlat,
        int toPlat,
        Vector3 pPrev,
        JumpEdge edge,
        Vector3 pNext,
        float vWalk)
    {
        float wPrev = EstimateWalkDist(ctx, fromPlat, pPrev, edge.RunwayStart);
        float wNext = EstimateWalkDist(ctx, toPlat, pNext, edge.LandingPoint);
        Vector2 inDir = ResolveWalkArrivalDir(ctx, fromPlat, pPrev, edge.RunwayStart, wPrev);
        Vector2 firstDirToRw = ResolveWalkDepartureDir(ctx, fromPlat, pPrev, edge.RunwayStart, wPrev);
        Vector2 jDir = HorizontalDir(edge.TakeoffPoint, edge.LandingPoint);
        Vector2 outDir = ResolveWalkDepartureDir(ctx, toPlat, edge.LandingPoint, pNext, wNext);
        float walkModePen = (edge.Speed == SpeedMode.Walk && vWalk > FfxivPhysicsConstants.RunSpeed + 0.1f) ? 0.30f : 0f;

        return wPrev / vWalk +
               EstimateTurnPenalty(inDir, jDir, wPrev) +
               ComputeBacktrackPenaltyFromDir(firstDirToRw, wPrev, jDir) +
               GetEdgeCost(edge) +
               walkModePen +
               EstimateTurnPenalty(jDir, outDir, wNext) +
               ComputeLandingReversalPenalty(jDir, outDir, wNext) +
               wNext / vWalk;
    }

    private static float ComputeBacktrackPenalty(Vector3 pPrev, Vector3 rwStart, Vector2 jumpDir)
    {
        float d = HorizontalDist(pPrev, rwStart);
        if (d < 0.18f || jumpDir == Vector2.Zero)
            return 0f;
        return ComputeBacktrackPenaltyFromDir(HorizontalDir(pPrev, rwStart), d, jumpDir);
    }

    private static float ComputeBacktrackPenaltyFromDir(Vector2 firstDirToRw, float walkDist, Vector2 jumpDir)
    {
        if (walkDist < 0.18f || firstDirToRw == Vector2.Zero || jumpDir == Vector2.Zero)
            return 0f;
        float cos = Vector2.Dot(firstDirToRw, jumpDir);
        if (cos >= -0.15f)
            return 0f;
        return 0.26f * (-cos) + (walkDist >= 0.25f ? MathF.Min(0.35f, walkDist * 0.12f) : 0f);
    }

    private static float ComputeLandingReversalPenalty(Vector2 jumpDir, Vector2 outDir, float walkDist)
    {
        if (walkDist < 0.35f || jumpDir == Vector2.Zero || outDir == Vector2.Zero)
            return 0f;
        float cosOut = Vector2.Dot(jumpDir, outDir);
        if (cosOut < -0.15f)
            return 0.28f * (-cosOut);
        if (walkDist >= 2.0f && cosOut < 0.05f)
            return 0.22f * (0.05f - cosOut);
        return 0f;
    }

    private static Vector2 ResolveWalkDepartureDir(
        ZeroBakeCourseContext ctx,
        int platformId,
        Vector3 fromPos,
        Vector3 toPos,
        float walkDist)
    {
        if (!ctx.WalkDistPlatforms.Contains(platformId) || walkDist <= HorizontalDist(fromPos, toPos) + 0.55f)
            return HorizontalDir(fromPos, toPos);

        int nFrom = ctx.Surface.FindNearestNode(fromPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: platformId);
        int nTo = ctx.Surface.FindNearestNode(toPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: platformId);
        if (nFrom < 0 || nTo < 0 || nFrom == nTo)
            return HorizontalDir(fromPos, toPos);

        var posFrom = ctx.Surface.Nodes[nFrom].Position;
        var edges = ctx.Surface.WalkAdjacency[nFrom];
        int bestW = -1;
        float bestTotal = float.PositiveInfinity;
        for (int i = 0; i < edges.Count; i++)
        {
            int w = edges[i].ToNodeId;
            if (ctx.Surface.Nodes[w].PlatformId != platformId)
                continue;
            var posW = ctx.Surface.Nodes[w].Position;
            float total = HorizontalDist(posFrom, posW) + ctx.GetIntraPlatformWalkDist(w, nTo, posW, toPos);
            if (total < bestTotal)
            {
                bestTotal = total;
                bestW = w;
            }
        }
        return bestW >= 0 ? HorizontalDir(posFrom, ctx.Surface.Nodes[bestW].Position) : HorizontalDir(fromPos, toPos);
    }

    private static Vector2 ResolveWalkArrivalDir(
        ZeroBakeCourseContext ctx,
        int platformId,
        Vector3 fromPos,
        Vector3 toPos,
        float walkDist)
    {
        if (!ctx.WalkDistPlatforms.Contains(platformId) || walkDist <= HorizontalDist(fromPos, toPos) + 0.55f)
            return HorizontalDir(fromPos, toPos);

        int nFrom = ctx.Surface.FindNearestNode(fromPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: platformId);
        int nTo = ctx.Surface.FindNearestNode(toPos, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: platformId);
        if (nFrom < 0 || nTo < 0 || nFrom == nTo)
            return HorizontalDir(fromPos, toPos);

        var posTo = ctx.Surface.Nodes[nTo].Position;
        var edges = ctx.Surface.WalkAdjacency[nTo];
        int bestW = -1;
        float bestTotal = float.PositiveInfinity;
        for (int i = 0; i < edges.Count; i++)
        {
            int w = edges[i].ToNodeId;
            if (ctx.Surface.Nodes[w].PlatformId != platformId)
                continue;
            var posW = ctx.Surface.Nodes[w].Position;
            float total = ctx.GetIntraPlatformWalkDist(nFrom, w, fromPos, posW) + HorizontalDist(posW, posTo);
            if (total < bestTotal)
            {
                bestTotal = total;
                bestW = w;
            }
        }
        return bestW >= 0 ? HorizontalDir(ctx.Surface.Nodes[bestW].Position, posTo) : HorizontalDir(fromPos, toPos);
    }

    private static float GetElasticSearchRadius(ZeroBakeCourseContext ctx, int platformId)
    {
        if (ctx.WalkDistPlatforms.Contains(platformId))
            return WideElasticSearchRadius;
        if (ctx.PlatformBounds.TryGetValue(platformId, out var b))
        {
            float dx = b.Max.X - b.Min.X;
            float dz = b.Max.Z - b.Min.Z;
            if (dx * dx + dz * dz >= 8.0f * 8.0f)
                return WideElasticSearchRadius;
        }
        return ElasticSearchRadius;
    }

    private static float EstimateWalkDist(ZeroBakeCourseContext ctx, int platformId, Vector3 a, Vector3 b)
    {
        float euclid = HorizontalDist(a, b);
        if (!ctx.WalkDistPlatforms.Contains(platformId) || euclid < 0.35f)
            return euclid;

        int na = ctx.Surface.FindNearestNode(a, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: platformId);
        int nb = ctx.Surface.FindNearestNode(b, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f, requiredPlatformId: platformId);
        if (na < 0 || nb < 0)
            return euclid;
        return ctx.GetIntraPlatformWalkDist(na, nb, a, b);
    }

    private static float EstimateTurnPenalty(Vector2 inDir, Vector2 outDir, float walkDist)
    {
        if (inDir == Vector2.Zero || outDir == Vector2.Zero)
            return 0f;
        float cosTurn = Vector2.Dot(inDir, outDir);
        if (cosTurn >= 0.85f)
            return 0f;
        if (cosTurn < 0.25f)
            return (0.85f - cosTurn) * 0.30f;
        return (0.85f - cosTurn) * (walkDist < 2.5f ? 0.35f : 0.16f);
    }

    private static bool HasWalkableRunwayExtentAlong(CollisionMesh mesh, Vector3 origin, Vector2 axisDirXZ, float probeDist = 0.42f)
    {
        if (axisDirXZ == Vector2.Zero)
            return false;
        Vector3 back = new(origin.X - axisDirXZ.X * probeDist, origin.Y + 0.55f, origin.Z - axisDirXZ.Y * probeDist);
        if (mesh.RaycastDown(back.X, back.Y, back.Z, 1.15f, out RaycastHit bh, walkableOnly: true) &&
            MathF.Abs(bh.Point.Y - origin.Y) <= 0.55f)
        {
            return true;
        }
        Vector3 fwd = new(origin.X + axisDirXZ.X * probeDist, origin.Y + 0.55f, origin.Z + axisDirXZ.Y * probeDist);
        return mesh.RaycastDown(fwd.X, fwd.Y, fwd.Z, 1.15f, out RaycastHit fh, walkableOnly: true) &&
               MathF.Abs(fh.Point.Y - origin.Y) <= 0.55f;
    }

    private static bool TryPickFastBallisticMode(
        Vector3 from,
        Vector3 to,
        float vAvail,
        float maxHorizCap,
        out bool isDropOff,
        out float tFlight)
    {
        float dXZ = HorizontalDist(from, to);
        float dy = to.Y - from.Y;
        isDropOff = false;
        tFlight = 0f;

        if (dXZ < 0.30f || dy > 1.82f || dy < -36.0f || dXZ > maxHorizCap)
            return false;

        // Check DropOff first for deep drops if physically reachable (lower airtime than jumping up first).
        if (dy <= -0.65f)
        {
            float? tDrop = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy, initialVy: 0f);
            if (tDrop.HasValue && tDrop.Value >= 0.10f)
            {
                float maxDropReach = FfxivPhysicsConstants.GetAirborneHorizontalSpeed(vAvail, isDropOff: true) * tDrop.Value + 0.55f;
                if (dXZ <= maxDropReach)
                {
                    isDropOff = true;
                    tFlight = tDrop.Value;
                    return true;
                }
            }
        }

        float effDy = dy > 0f ? MathF.Max(0f, dy - 0.25f) : dy;
        float? tJump = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy, FfxivPhysicsConstants.JumpInitialVelocity);
        if (!tJump.HasValue || tJump.Value < 0.15f)
            return false;

        float lipAllow = dy < -3.0f ? 1.45f : 0.55f;
        float maxJumpReach = vAvail * (tJump.Value + FfxivPhysicsConstants.JumpStartupDelay) + lipAllow;
        if (dXZ <= maxJumpReach)
        {
            isDropOff = false;
            tFlight = tJump.Value;
            return true;
        }
        return false;
    }

    private static List<Vector3> GetPlatformAnchors(
        ZeroBakeCourseContext ctx,
        int platformId,
        Dictionary<int, List<Vector3>> cache)
    {
        if (cache.TryGetValue(platformId, out var existing))
            return existing;

        var list = new List<Vector3>();
        if (ctx.Surface.PlatformAnchors.TryGetValue(platformId, out var anchorIds) && anchorIds.Count > 0)
        {
            list.Capacity = anchorIds.Count;
            for (int i = 0; i < anchorIds.Count; i++)
                list.Add(ctx.Surface.Nodes[anchorIds[i]].Position);
        }
        else if (ctx.Surface.PlatformNodes.TryGetValue(platformId, out var nodeIds) && nodeIds.Count > 0)
        {
            int stride = Math.Max(1, nodeIds.Count / 48);
            for (int i = 0; i < nodeIds.Count; i += stride)
            {
                var n = ctx.Surface.Nodes[nodeIds[i]];
                if (n.IsBoundary || n.IsAnchor || n.IsNarrowBeam || stride == 1)
                    list.Add(n.Position);
            }
        }

        cache[platformId] = list;
        return list;
    }

    private static List<Vector3> GetLaunchAnchors(
        ZeroBakeCourseContext ctx,
        int platformId,
        Dictionary<int, List<Vector3>> cache)
    {
        if (cache.TryGetValue(platformId, out var existing))
            return existing;

        var list = new List<Vector3>();
        var nodes = ctx.Surface.Nodes;
        var adj = ctx.Surface.WalkAdjacency;

        IEnumerable<int> sourceIds =
            ctx.Surface.PlatformAnchors.TryGetValue(platformId, out var anchorIds) && anchorIds.Count > 0
                ? anchorIds
                : (ctx.Surface.PlatformNodes.TryGetValue(platformId, out var nodeIds) ? nodeIds : []);

        foreach (int nid in sourceIds)
        {
            var n = nodes[nid];
            bool canLaunch = n.IsBoundary || n.IsNarrowBeam;
            if (!canLaunch)
            {
                var edges = adj[nid];
                for (int ei = 0; ei < edges.Count; ei++)
                {
                    if (nodes[edges[ei].ToNodeId].IsBoundary)
                    {
                        canLaunch = true;
                        break;
                    }
                }
            }
            if (canLaunch)
                list.Add(n.Position);
        }

        if (list.Count == 0 && ctx.Surface.PlatformAnchors.TryGetValue(platformId, out var fallbackAnchors))
        {
            for (int i = 0; i < fallbackAnchors.Count; i++)
                list.Add(nodes[fallbackAnchors[i]].Position);
        }

        cache[platformId] = list;
        return list;
    }

    private static List<Vector3> SelectClosestToChord(
        List<Vector3> pool,
        Vector3 chordA,
        Vector3 chordB,
        Vector3 refPt,
        int maxCount,
        bool avoidGoal,
        CourseMarker goal)
    {
        var scored = new List<(Vector3 Pos, float Score)>(pool.Count + 1);
        for (int i = 0; i < pool.Count; i++)
        {
            var p = pool[i];
            if (avoidGoal && goal.ContainsPoint(p, extraRadius: 0.30f))
                continue;
            float dChord = DistancePointToSegmentXZ(p, chordA, chordB);
            float dRef = HorizontalDist(p, refPt);
            scored.Add((p, MathF.Min(dChord, dRef * 0.85f)));
        }

        scored.Sort((a, b) => a.Score.CompareTo(b.Score));
        int take = Math.Min(maxCount, scored.Count);
        var res = new List<Vector3>(take);
        for (int i = 0; i < take; i++)
            res.Add(scored[i].Pos);
        return res;
    }

    private static List<Vector3> GatherNearbyElasticPoints(
        List<Vector3> pool,
        Vector3 chordA,
        Vector3 chordB,
        Vector3 refPt,
        float radius,
        int maxCount,
        bool avoidGoal,
        CourseMarker goal)
    {
        float minSep = radius > ElasticSearchRadius ? 0.85f : 0.45f;
        var res = new List<Vector3>(maxCount);

        void TryAdd(Vector3 p)
        {
            if (res.Count >= maxCount)
                return;
            for (int j = 0; j < res.Count; j++)
            {
                if (HorizontalDist(p, res[j]) < minSep && MathF.Abs(p.Y - res[j].Y) < 0.35f)
                    return;
            }
            res.Add(p);
        }

        var scored = new List<(Vector3 Pos, float Score)>(Math.Min(32, pool.Count + 1));
        if (!(avoidGoal && goal.ContainsPoint(refPt, extraRadius: 0.30f)))
            scored.Add((refPt, 0f));

        List<(Vector3 Pos, float Score)>? progress =
            HorizontalDist(refPt, chordB) > 5.0f && radius > ElasticSearchRadius
                ? new List<(Vector3 Pos, float Score)>(Math.Min(32, pool.Count))
                : null;

        for (int i = 0; i < pool.Count; i++)
        {
            var p = pool[i];
            if (avoidGoal && goal.ContainsPoint(p, extraRadius: 0.30f))
                continue;
            float dChord = DistancePointToSegmentXZ(p, chordA, chordB);
            float dRef = HorizontalDist(p, refPt);
            if (dChord > radius && dRef > radius)
                continue;
            scored.Add((p, MathF.Min(dChord, dRef)));
            if (progress != null)
                progress.Add((p, HorizontalDist(p, chordB)));
        }

        if (progress != null && progress.Count > 0)
        {
            progress.Sort((a, b) => a.Score.CompareTo(b.Score));
            int halfCap = maxCount / 2;
            for (int i = 0; i < progress.Count && res.Count < halfCap; i++)
                TryAdd(progress[i].Pos);
        }

        scored.Sort((a, b) => a.Score.CompareTo(b.Score));
        for (int i = 0; i < scored.Count && res.Count < maxCount; i++)
            TryAdd(scored[i].Pos);
        return res;
    }

    private static bool IsDuplicateCandidate(List<AnchorPairCandidate> list, AnchorPairCandidate cand, float minSep)
    {
        for (int i = 0; i < list.Count; i++)
        {
            if (HorizontalDist(list[i].FromPos, cand.FromPos) < minSep &&
                HorizontalDist(list[i].ToPos, cand.ToPos) < minSep)
                return true;
        }
        return false;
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

    private static float GetEdgeSeconds(JumpEdge edge) =>
        edge.PhysicalSeconds > 0.05f ? edge.PhysicalSeconds : edge.Cost;

    // Shortcuts must not win on time alone: merging a stepping stone away recreates the low-clearance direct jump
    private static float GetEdgeCost(JumpEdge edge) =>
        GetEdgeSeconds(edge) + OnlineJumpSynthesizerV3.LowClearancePenaltySec(edge);

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));

    private static Vector2 HorizontalDir(Vector3 a, Vector3 b)
    {
        float dx = b.X - a.X;
        float dz = b.Z - a.Z;
        float len = MathF.Sqrt(dx * dx + dz * dz);
        return len > 1e-4f ? new Vector2(dx / len, dz / len) : Vector2.Zero;
    }

    private static float ComputePolylineLengthXZ(List<Vector3> pts)
    {
        float sum = 0f;
        for (int i = 1; i < pts.Count; i++)
            sum += HorizontalDist(pts[i - 1], pts[i]);
        return sum;
    }
}
