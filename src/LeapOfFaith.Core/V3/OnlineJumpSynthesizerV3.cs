using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.V3;

/// <summary>
/// Clamped, collision-aware Jump and calibrated 0.75x DropOff maneuver synthesizer.
/// Verifies maneuvers in a single canonical 60Hz closed-loop rollout against exact 4-sphere
/// CharacterPhysicsSimulator physics on the live CollisionMesh BVH.
/// </summary>
public static class OnlineJumpSynthesizerV3
{
    internal const float CanonicalSimDt = 1.0f / 60.0f;
    private const float JitterDtSec = 0.020f;
    private const float MaxUnderRimHangDy = 0.46f;
    private const float MaxStepOverLandingDy = 0.65f;
    private const float MinSafeLandingMarginXZ = 0.14f;

    public static bool TrySynthesizeVerifiedManeuver(
        ZeroBakeCourseContext ctx,
        ZeroBakePortal portal,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff,
        bool avoidGoal,
        out JumpEdge edge)
    {
        edge = null!;

        if (portal.Kind == ZeroBakePortalKind.Updraft)
        {
            var u = ctx.Scene.Updrafts[portal.UpdraftIndex];
            Vector2 uDir = HorizontalDir(u.TriggerPosition, u.DestinationPosition);
            float uHeading = MathF.Atan2(uDir.X, uDir.Y);
            float flightSec = portal.EstimatedFlightSeconds > 0.2f ? portal.EstimatedFlightSeconds : 2.5f;
            edge = new JumpEdge
            {
                FromNodeId = portal.FromNodeId,
                ToNodeId = portal.ToNodeId,
                Kind = JumpEdgeKind.Updraft,
                Speed = SpeedMode.Stand,
                RunwayStart = u.TriggerPosition,
                TakeoffPoint = u.TriggerPosition,
                LandingPoint = u.DestinationPosition,
                LipOrigin = u.TriggerPosition,
                HeadingRad = uHeading,
                FlightTimeNom = flightSec,
                PhysicalSeconds = flightSec,
                Cost = flightSec,
                GuideCost = flightSec,
                FailureProbability = 0f,
                SafeLateralHalfWidth = MathF.Max(0.50f, u.TriggerRadius),
                ArcPoints = SampleUpdraftArcPoints(u.TriggerPosition, u.DestinationPosition, 16)
            };
            return true;
        }

        if (portal.Kind == ZeroBakePortalKind.SpeedBoost)
            return false;

        bool allowGoalLanding = portal.ToNodeId == ctx.GoalNodeId ||
                                ctx.GoalOverlapPlatforms.Contains(portal.ToPlatformId);
        float dXZ = HorizontalDist(portal.FromPos, portal.ToPos);
        float dyPortal = portal.ToPos.Y - portal.FromPos.Y;

        // For standard Run/Jog/Sprint jumps and drops within BallisticJumpPlanner's envelope,
        // verify through BallisticJumpPlanner first (deduplicated via VerifiedNodePairCache).
        // For short/level gaps (!hasMoonsporeBuff && dXZ <= 6.8 && dy >= -3.0), return false immediately
        // if BallisticJumpPlanner returns null instead of duplicating 120-sim lip-advance search.
        JumpEdge? quick = null;
        bool quickTightEdge = false;
        bool lowRimQuick = false;
        JumpEdge? lastResort = null;
        bool allowRunLipAdvanceFallback = profile == MovementProfile.Run &&
                                          !hasSprintBuff &&
                                          !hasMoonsporeBuff &&
                                          portal.Kind is (ZeroBakePortalKind.Jump or ZeroBakePortalKind.DropOff) &&
                                          dyPortal >= -3.0f &&
                                          dXZ is >= 1.2f and <= 6.2f;
        if (!hasMoonsporeBuff && dXZ <= 14.0f)
        {
            var baseKey = (portal.FromNodeId, portal.ToNodeId, profile, hasSprintBuff);
            quick = ctx.VerifiedNodePairCache.GetOrAdd(baseKey, key =>
            {
                var e = BallisticJumpPlanner.TryVerifySinglePortalEdge(
                    ctx.Scene, ctx.Surface, key.FromNodeId, key.ToNodeId, key.Profile,
                    allowSprint: key.AllowSprint, avoidGoal: false);
                if (e == null)
                    return null;

                bool onGoalVerified = allowGoalLanding &&
                                      ctx.Scene.Goal.ContainsPoint(e.LandingPoint, extraRadius: 0.25f);
                bool onTargetVerified = ctx.Surface.FindNearestNode(
                    e.LandingPoint, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: portal.ToPlatformId) >= 0;
                return (onTargetVerified || onGoalVerified) ? e : null;
            });

            quickTightEdge = quick != null &&
                             (MathF.Min(quick.LandMarginFront, quick.LandMarginBack) < 0.12f ||
                              quick.SafeLateralHalfWidth < 0.10f);
            lowRimQuick = quick != null && LacksRimClearance(ctx.Scene.Collision, quick);
            if (quick != null && !quickTightEdge && !lowRimQuick && (!avoidGoal || !DoesEdgeTouchGoal(ctx.Scene.Goal, quick)))
            {
                var verifiedQuick = VerifyEdgeWithClosedLoopDriver(
                    ctx, quick, portal.ToPlatformId, allowGoalLanding,
                    profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                    quick.RunwayStart, Vector2.Zero, allowRollingEntry: true);
                if (verifiedQuick != null && LandsNearPortalTarget(ctx, portal, verifiedQuick.LandingPoint))
                {
                    edge = verifiedQuick;
                    return true;
                }
            }
            else if (quick == null &&
                     !allowRunLipAdvanceFallback &&
                     ((dyPortal >= -3.0f && dXZ <= 6.8f) ||
                      (dyPortal < -3.0f && dXZ <= 9.0f && ctx.Surface.Nodes[portal.FromNodeId].IsBoundary)))
            {
                return false;
            }
        }

        if (hasMoonsporeBuff || dXZ > 6.8f || dyPortal < -3.0f || quick != null || allowRunLipAdvanceFallback)
        {
            bool fastDeepDrop = !hasMoonsporeBuff && quick == null && (dyPortal < -3.0f || allowRunLipAdvanceFallback);
            if (TrySynthesizeWithLipAdvance(ctx, portal, profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal, out var synth, fastDirect: fastDeepDrop))
            {
                var verifiedSynth = VerifyEdgeWithClosedLoopDriver(
                    ctx, synth, portal.ToPlatformId, allowGoalLanding,
                    profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                    synth.RunwayStart, Vector2.Zero, allowRollingEntry: true);
                if (verifiedSynth != null && !LandsNearPortalTarget(ctx, portal, verifiedSynth.LandingPoint))
                    verifiedSynth = null;
                if (verifiedSynth != null && !IsLastResortEdge(verifiedSynth))
                {
                    edge = verifiedSynth;
                    return true;
                }
                lastResort = verifiedSynth;
            }
        }

        if ((quickTightEdge || lowRimQuick) && quick != null && (!avoidGoal || !DoesEdgeTouchGoal(ctx.Scene.Goal, quick)))
        {
            var verifiedQuickFallback = VerifyEdgeWithClosedLoopDriver(
                ctx, quick, portal.ToPlatformId, allowGoalLanding,
                profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                quick.RunwayStart, Vector2.Zero, allowRollingEntry: true);
            if (verifiedQuickFallback != null &&
                LandsNearPortalTarget(ctx, portal, verifiedQuickFallback.LandingPoint) &&
                (lastResort == null || !IsLastResortEdge(verifiedQuickFallback)))
            {
                edge = verifiedQuickFallback;
                return true;
            }
        }

        // Nothing better connects these platforms: keep the edge, priced so that any real alternative wins
        if (lastResort != null)
        {
            edge = lastResort;
            return true;
        }
        return false;
    }

    /// <summary>Longest walk from the real landing point to the node a same-platform portal promises.</summary>
    public const float MaxSamePlatformLandingWalkYards = 2.20f;

    /// <summary>
    /// A same-platform portal is priced as if it ended at its target node. On a forked platform an early landing keeps the
    /// platform id but can be a long walk away from that node, so the id alone does not prove that the jump is useful.
    /// </summary>
    internal static bool LandsNearPortalTarget(ZeroBakeCourseContext ctx, ZeroBakePortal portal, Vector3 landedPos)
    {
        if (portal.FromPlatformId != portal.ToPlatformId || !ctx.WalkDistPlatforms.Contains(portal.ToPlatformId))
            return true;
        int landNode = ctx.Surface.FindNearestNode(
            landedPos, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: portal.ToPlatformId);
        return landNode < 0 ||
               ctx.GetIntraPlatformWalkDist(portal.ToNodeId, landNode, portal.ToPos, landedPos) <= MaxSamePlatformLandingWalkYards;
    }

    public static JumpEdge? VerifyEdgeWithClosedLoopDriver(
        ZeroBakeCourseContext ctx,
        JumpEdge candidate,
        int requiredToPlatformId,
        bool allowGoalLanding,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff,
        bool avoidGoal,
        Vector3 approachStartPos,
        Vector2 incomingVelXZ,
        bool allowRollingEntry)
    {
        if (candidate == null)
            return null;
        if (candidate.Kind == JumpEdgeKind.Updraft)
            return candidate;

        var contract = candidate.ToContract(fromPlatformId: -1, toPlatformId: requiredToPlatformId) with
        {
            WalkableTakeoffPoint = candidate.TakeoffPoint != default ? candidate.TakeoffPoint : candidate.LipOrigin
        };
        if (!ClosedLoopManeuverDriver.HasValidContract(in contract))
            return null;

        Vector2 approachDir;
        if (incomingVelXZ.LengthSquared() > 1e-4f)
            approachDir = Vector2.Normalize(incomingVelXZ);
        else if (HorizontalDist(approachStartPos, candidate.RunwayStart) > 0.05f)
            approachDir = HorizontalDir(approachStartPos, candidate.RunwayStart);
        else
            approachDir = new Vector2(MathF.Sin(candidate.HeadingRad), MathF.Cos(candidate.HeadingRad));

        bool canRoll = allowRollingEntry &&
                       !candidate.StandDuringStartup &&
                       candidate.Speed is not (SpeedMode.Walk or SpeedMode.Stand);

        if (canRoll)
        {
            if (RunClosedLoopRollout(
                    ctx, in contract, candidate, requiredToPlatformId, allowGoalLanding,
                    profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                    approachDir, incomingVelXZ, rollingEntry: true,
                    CanonicalSimDt, CanonicalSimDt,
                    out _, out float elapsed, out var arc))
            {
                ResolveApproachModeAndSpeed(candidate, profile, hasSprintBuff, hasMoonsporeBuff, out float approachSpeed);
                float effMaxLiftoff = MathF.Max(candidate.MaxLiftoffSpeed, approachSpeed);
                return CloneEdgeWithUpdates(
                    candidate,
                    physicalSeconds: elapsed,
                    supportsRolling: true,
                    requiresPrecisionAlign: false,
                    arcPoints: arc,
                    maxLiftoffSpeed: effMaxLiftoff,
                    failureProbability: MathF.Max(candidate.FailureProbability, RimClearanceRisk(ctx.Scene.Collision, candidate)));
            }
        }

        Vector2 headingAxis = new(MathF.Sin(candidate.HeadingRad), MathF.Cos(candidate.HeadingRad));
        float rwSpan = HorizontalDist(
            candidate.RunwayStart,
            candidate.Kind == JumpEdgeKind.DropOff && candidate.LipOrigin != default
                ? candidate.LipOrigin
                : candidate.TakeoffPoint);
        Vector2 rawInDir = HorizontalDist(approachStartPos, candidate.RunwayStart) > 0.12f
            ? HorizontalDir(approachStartPos, candidate.RunwayStart)
            : headingAxis;
        bool sharpOffAxisTightRunway = rwSpan < 0.32f &&
                                       rawInDir != Vector2.Zero &&
                                       Vector2.Dot(rawInDir, headingAxis) < 0.50f;
        Vector2 stoppedApproachDir = sharpOffAxisTightRunway ? rawInDir : headingAxis;
        float preWalkTol = sharpOffAxisTightRunway ? 0.06f : 0.13f;

        if (RunClosedLoopRollout(
                ctx, in contract, candidate, requiredToPlatformId, allowGoalLanding,
                profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                stoppedApproachDir, Vector2.Zero, rollingEntry: false,
                CanonicalSimDt, CanonicalSimDt,
                out _, out float stopElapsed, out var stopArc,
                stoppedPreWalkArriveTol: preWalkTol))
        {
            bool needPrecise = candidate.RequiresPrecisionAlign || rwSpan < 0.25f || candidate.StandDuringStartup || sharpOffAxisTightRunway;
            return CloneEdgeWithUpdates(
                candidate,
                physicalSeconds: stopElapsed,
                supportsRolling: false,
                requiresPrecisionAlign: needPrecise,
                arcPoints: stopArc,
                failureProbability: MathF.Max(candidate.FailureProbability, RimClearanceRisk(ctx.Scene.Collision, candidate)));
        }

        return null;
    }

    public static bool TrySynthesizeDirectManeuver(
        ZeroBakeCourseContext ctx,
        int fromPlatformId,
        int toPlatformId,
        Vector3 fromPos,
        Vector3 toPos,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff,
        bool avoidGoal,
        Vector2 incomingDirXZ,
        bool allowRollingEntry,
        out JumpEdge verifiedEdge,
        Vector3? entryPosOnFromPlat = null)
    {
        verifiedEdge = null!;

        int fromNode = ctx.Surface.FindNearestNode(fromPos, maxRadiusXZ: 2.0f, maxDeltaY: 2.0f, requiredPlatformId: fromPlatformId);
        int toNode = ctx.Surface.FindNearestNode(toPos, maxRadiusXZ: 2.0f, maxDeltaY: 2.0f, requiredPlatformId: toPlatformId);
        if (fromNode < 0 || toNode < 0)
            return false;

        Vector3 fPos = ctx.Surface.Nodes[fromNode].Position;
        Vector3 tPos = ctx.Surface.Nodes[toNode].Position;
        float dXZ = HorizontalDist(fPos, tPos);
        float dy = tPos.Y - fPos.Y;
        if (dXZ < 0.45f || dy > FfxivPhysicsConstants.JumpMaxHeight + 0.12f || dy < -42.0f)
            return false;

        bool allowGoalLanding = ctx.GoalOverlapPlatforms.Contains(toPlatformId) ||
                                ctx.Scene.Goal.ContainsPoint(toPos, extraRadius: 0.35f);

        float maxCourseSpeed = hasMoonsporeBuff
            ? FfxivPhysicsConstants.MoonsporeSpeed
            : (hasSprintBuff
                ? FfxivPhysicsConstants.SprintSpeed
                : CharacterPhysicsSimulator.GetSpeedValue(
                    profile == MovementProfile.Run ? SpeedMode.Run : SpeedMode.Jog, profile, hasSprint: false));

        Vector2 approachDir = incomingDirXZ.LengthSquared() > 1e-4f
            ? Vector2.Normalize(incomingDirXZ)
            : HorizontalDir(fPos, tPos);
        Vector2 incomingVelXZ = allowRollingEntry ? approachDir * maxCourseSpeed : Vector2.Zero;

        bool IsValidDirectLanding(Vector3 landedPos)
        {
            if (fromPlatformId != toPlatformId || !ctx.WalkDistPlatforms.Contains(toPlatformId))
                return true;
            int landNode = ctx.Surface.FindNearestNode(
                landedPos, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: toPlatformId);
            return landNode < 0 ||
                   ctx.GetIntraPlatformWalkDist(toNode, landNode, tPos, landedPos) <= MaxSamePlatformLandingWalkYards;
        }

        float ScoreDirectVerified(JumpEdge v) =>
            v.PhysicalSeconds
            + (v.SupportsRolling ? 0f : 0.15f)
            + ((v.Speed == SpeedMode.Walk && profile != MovementProfile.Run) ? 0.35f : 0f)
            + LowClearancePenaltySec(v)
            + ComputeAnchorApproachCostSec(
                fastDirect: true,
                entryPosOnFromPlat ?? fPos,
                v.RunwayStart,
                new Vector2(MathF.Sin(v.HeadingRad), MathF.Cos(v.HeadingRad)),
                maxCourseSpeed);

        Span<ZeroBakePortalKind> kinds = dy <= -0.65f
            ? [ZeroBakePortalKind.DropOff, ZeroBakePortalKind.Jump]
            : [ZeroBakePortalKind.Jump];

        JumpEdge? best = null;
        float bestScore = float.PositiveInfinity;
        bool isSamePlatWalkDist = fromPlatformId == toPlatformId && ctx.WalkDistPlatforms.Contains(toPlatformId);

        void TryNodePairCacheFallback()
        {
            if (hasMoonsporeBuff || dXZ > 14.0f)
                return;

            var baseKey = (fromNode, toNode, profile, hasSprintBuff);
            var quick = ctx.VerifiedNodePairCache.GetOrAdd(baseKey, key =>
            {
                var e = BallisticJumpPlanner.TryVerifySinglePortalEdge(
                    ctx.Scene, ctx.Surface, key.FromNodeId, key.ToNodeId, key.Profile,
                    allowSprint: key.AllowSprint, avoidGoal: false);
                if (e == null)
                    return null;

                bool onGoalVerified = allowGoalLanding &&
                                      ctx.Scene.Goal.ContainsPoint(e.LandingPoint, extraRadius: 0.25f);
                bool onTargetVerified = ctx.Surface.FindNearestNode(
                    e.LandingPoint, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: toPlatformId) >= 0;
                return (onTargetVerified || onGoalVerified) ? e : null;
            });

            if (quick != null && (!avoidGoal || !DoesEdgeTouchGoal(ctx.Scene.Goal, quick)))
            {
                Vector3 qApproachStart = quick.RunwayStart - new Vector3(approachDir.X * 0.55f, 0f, approachDir.Y * 0.55f);
                var qVerified = VerifyEdgeWithClosedLoopDriver(
                    ctx, quick, toPlatformId, allowGoalLanding,
                    profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                    qApproachStart, incomingVelXZ, allowRollingEntry);
                if (qVerified != null && IsValidDirectLanding(qVerified.LandingPoint))
                {
                    float qScore = ScoreDirectVerified(qVerified);
                    if (qScore < bestScore)
                    {
                        bestScore = qScore;
                        best = qVerified;
                    }
                }
            }
        }

        if (isSamePlatWalkDist)
            TryNodePairCacheFallback();

        bool skipLipAdvance = isSamePlatWalkDist &&
                              best != null &&
                              !IsLastResortEdge(best) &&
                              LowClearancePenaltySec(best) <= 0.05f &&
                              best.LandMarginFront >= 0.20f &&
                              best.Speed != SpeedMode.Walk &&
                              dy > -1.5f;

        for (int ki = 0; !skipLipAdvance && ki < kinds.Length; ki++)
        {
            var kind = kinds[ki];
            bool isDropOff = kind == ZeroBakePortalKind.DropOff;
            float effDy = (!isDropOff && dy > 0f) ? MathF.Max(0f, dy - 0.24f) : dy;
            float initVy = isDropOff ? 0f : FfxivPhysicsConstants.JumpInitialVelocity;
            float? tOpt = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy, initVy);
            if (!tOpt.HasValue || tOpt.Value <= 0.08f)
                continue;

            float tFlight = tOpt.Value;
            float effXZ = isDropOff
                ? MathF.Max(0.15f, dXZ - 0.55f)
                : MathF.Max(0.15f, dXZ - (dy < -3.0f ? 0.90f : 0.35f));
            float reqV = isDropOff
                ? effXZ / (tFlight * FfxivPhysicsConstants.WalkOffHorizontalSpeedRatio)
                : effXZ / (tFlight + FfxivPhysicsConstants.JumpStartupDelay);
            if (reqV > maxCourseSpeed + 0.25f)
                continue;

            var tempPortal = new ZeroBakePortal(
                Id: -1,
                FromPlatformId: fromPlatformId,
                ToPlatformId: toPlatformId,
                FromNodeId: fromNode,
                ToNodeId: toNode,
                Kind: kind,
                SpeedTier: PortalSpeedTier.Run,
                FromPos: fPos,
                ToPos: tPos,
                RequiredGroundSpeed: reqV,
                EstimatedFlightSeconds: isDropOff ? tFlight : (tFlight + FfxivPhysicsConstants.JumpStartupDelay),
                PassesNearGoal: false);

            if (!TrySynthesizeWithLipAdvance(ctx, tempPortal, profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal, out var cand, fastDirect: true, preferredEntryPos: entryPosOnFromPlat ?? fPos))
                continue;

            Vector3 approachStartPos = cand.RunwayStart - new Vector3(approachDir.X * 0.55f, 0f, approachDir.Y * 0.55f);
            var verified = VerifyEdgeWithClosedLoopDriver(
                ctx, cand, toPlatformId, allowGoalLanding,
                profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                approachStartPos, incomingVelXZ, allowRollingEntry);
            if (verified == null || !IsValidDirectLanding(verified.LandingPoint))
                continue;

            float score = ScoreDirectVerified(verified);
            if (score < bestScore)
            {
                bestScore = score;
                best = verified;
            }
        }

        if (!isSamePlatWalkDist &&
            (best == null || IsLastResortEdge(best) || best.Speed == SpeedMode.Walk || LowClearancePenaltySec(best) > 0.05f))
        {
            TryNodePairCacheFallback();
        }

        if (best == null)
            return false;

        verifiedEdge = best;
        return true;
    }

    private static bool TrySynthesizeWithLipAdvance(
        ZeroBakeCourseContext ctx,
        ZeroBakePortal portal,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff,
        bool avoidGoal,
        out JumpEdge edge,
        bool fastDirect = false,
        Vector3? preferredEntryPos = null)
    {
        edge = null!;
        Vector3 entryRef = preferredEntryPos ?? portal.FromPos;

        var mesh = ctx.Scene.Collision;
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));

        SpeedMode cruiseMode = hasMoonsporeBuff
            ? SpeedMode.Moonspore
            : (hasSprintBuff
                ? SpeedMode.Sprint
                : (profile == MovementProfile.Run ? SpeedMode.Run : SpeedMode.Jog));

        float cruiseSpeed = ResolveEffectiveSpeed(cruiseMode, profile, hasSprintBuff, hasMoonsporeBuff);
        bool isDropOff = portal.Kind == ZeroBakePortalKind.DropOff;
        float portalDXZ = HorizontalDist(portal.FromPos, portal.ToPos);
        float dyHint = portal.ToPos.Y - portal.FromPos.Y;
        float maxLipAdvance = isDropOff ? 0.95f : (dyHint < -3.0f ? 1.25f : 0.72f);

        // Candidate heading directions: direct + small +-7 deg fan to escape bevel/corner snags
        Vector2 baseDir = HorizontalDir(portal.FromPos, portal.ToPos);
        if (baseDir == Vector2.Zero)
            return false;

        ReadOnlySpan<float> primaryAnglesRad = [0f, 0.122f, -0.122f]; // 0, +-7 deg
        ReadOnlySpan<float> fallbackAnglesRad = [0.244f, -0.244f];      // +-14 deg
        Span<SpeedMode> modeOrder = isDropOff
            ? [cruiseMode, SpeedMode.Walk]
            : [cruiseMode, SpeedMode.Walk];

        JumpEdge? best = null;
        float bestScore = float.PositiveInfinity;

        for (int mi = 0; mi < modeOrder.Length; mi++)
        {
            SpeedMode mode = modeOrder[mi];
            if (fastDirect && mode == SpeedMode.Walk && portalDXZ >= 2.6f)
                continue;
            bool standMode = mode == SpeedMode.Stand;
            float modeGroundSpeed = standMode
                ? 0f
                : ResolveEffectiveSpeed(mode, profile, hasSprintBuff, hasMoonsporeBuff);

            // Skip modes that cannot possibly reach the gap
            if (!standMode && modeGroundSpeed + 0.35f < portal.RequiredGroundSpeed)
                continue;
            if (standMode && portal.RequiredGroundSpeed > 1.25f)
                continue;

            for (int pass = 0; pass < 2; pass++)
            {
                if (pass == 1 && (fastDirect || HasUsableCandidate(best)))
                    break;
                var angles = pass == 0 ? primaryAnglesRad : fallbackAnglesRad;

                for (int ai = 0; ai < angles.Length; ai++)
                {
                    Vector2 dir = Rotate2D(baseDir, angles[ai]);
                    float heading = MathF.Atan2(dir.X, dir.Y);

                    Vector3 lip = FindClampedWalkableLip(mesh, portal.FromPos, dir, maxAdvance: maxLipAdvance);
                    List<Vector3> runwayPts = TraceClampedWalkableRunway(mesh, lip, -dir, maxBack: 2.20f, step: 0.22f);
                    if (runwayPts.Count == 0)
                        runwayPts.Add(lip);

                    // Trim lip if it strayed onto a different platform than portal.FromPlatformId
                    if (ctx.Surface.FindNearestNode(lip, maxRadiusXZ: 0.90f, maxDeltaY: 0.60f, requiredPlatformId: portal.FromPlatformId) < 0)
                        continue;

                    float availDepth = HorizontalDist(lip, runwayPts[^1]);
                    Vector3 targetPos = portal.ToPos;
                    float distLipToTarget = HorizontalDist(lip, targetPos);
                    float dy = targetPos.Y - lip.Y;

                    if (isDropOff)
                    {
                        Vector3 rwStart = PickClampedPointOnPlatform(ctx, portal.FromPlatformId, runwayPts, lip, MathF.Min(availDepth, 0.85f));
                        bool primaryRoll = availDepth >= 0.35f;

                        if (TryValidateDropOffCandidate(
                                ctx, portal, sim, mode, rwStart, lip, dir, heading, primaryRoll,
                                modeGroundSpeed, profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                                out var cand, initialRollFactor: 1.0f))
                        {
                            float score = cand.PhysicalSeconds
                                          + MathF.Abs(angles[ai]) * 0.25f
                                          + (mode == SpeedMode.Walk ? 0.40f : 0f)
                                          + ComputeAnchorApproachCostSec(fastDirect, entryRef, rwStart, dir, modeGroundSpeed);
                            if (score < bestScore)
                            {
                                bestScore = score;
                                best = cand;
                            }
                        }
                        else if (!primaryRoll && availDepth >= 0.15f &&
                                 TryValidateDropOffCandidate(
                                     ctx, portal, sim, mode, rwStart, lip, dir, heading, rolling: true,
                                     modeGroundSpeed, profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                                     out var candRoll, initialRollFactor: 0.80f))
                        {
                            float score = candRoll.PhysicalSeconds
                                          + MathF.Abs(angles[ai]) * 0.25f
                                          + (mode == SpeedMode.Walk ? 0.40f : 0f)
                                          + ComputeAnchorApproachCostSec(fastDirect, entryRef, rwStart, dir, modeGroundSpeed);
                            if (score < bestScore)
                            {
                                bestScore = score;
                                best = candRoll;
                            }
                        }
                    }
                    else
                    {
                        float effDy = dy > 0f ? MathF.Max(0f, dy - 0.28f) : dy;
                        float? tOpt = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy, FfxivPhysicsConstants.JumpInitialVelocity);
                        float tFlight = tOpt ?? 0.68f;
                        float idealAirDist = modeGroundSpeed * (tFlight + FfxivPhysicsConstants.JumpStartupDelay);
                        float maxSetback = MathF.Max(0.02f, availDepth);
                        float idealSetback = standMode
                            ? 0.0f
                            : Math.Clamp(idealAirDist - distLipToTarget, 0.02f, MathF.Max(0.02f, availDepth - 0.25f));

                        float anchorDistBack = Math.Clamp(HorizontalDist(entryRef, lip), 0.02f, maxSetback);
                        bool preferLipFirst = availDepth < 0.65f || distLipToTarget >= 3.5f;
                        Span<float> setbacks = standMode
                            ? [0.02f]
                            : (fastDirect
                                ? [anchorDistBack, idealSetback, 0.02f, Math.Clamp(idealSetback + 0.28f, 0.02f, maxSetback), Math.Clamp(idealSetback - 0.28f, 0.02f, maxSetback)]
                                : (preferLipFirst
                                    ? [0.02f, idealSetback, Math.Clamp(idealSetback + 0.28f, 0.02f, maxSetback), Math.Clamp(idealSetback - 0.28f, 0.02f, maxSetback), anchorDistBack]
                                    : [idealSetback, 0.02f, Math.Clamp(idealSetback + 0.28f, 0.02f, maxSetback), Math.Clamp(idealSetback - 0.28f, 0.02f, maxSetback), anchorDistBack]));

                        for (int si = 0; si < setbacks.Length; si++)
                        {
                            bool duplicate = false;
                            for (int sj = 0; sj < si; sj++)
                            {
                                if (MathF.Abs(setbacks[si] - setbacks[sj]) < 0.08f)
                                {
                                    duplicate = true;
                                    break;
                                }
                            }
                            if (duplicate)
                                continue;

                            float trigDistBack = setbacks[si];
                            Vector3 trigPt = PickClampedPointOnPlatform(ctx, portal.FromPlatformId, runwayPts, lip, trigDistBack);
                            float rwDistBack = standMode
                                ? trigDistBack
                                : MathF.Min(availDepth, trigDistBack + 0.85f);
                            Vector3 rwStart = PickClampedPointOnPlatform(ctx, portal.FromPlatformId, runwayPts, lip, rwDistBack);

                            // Narrow pillar acceleration safeguard: ensure runway span before triggering jump.
                            // Avoid sliding trigPt down a steep downward ramp to lip on high climbs (losing apex height).
                            if (!standMode && HorizontalDist(rwStart, trigPt) < 0.25f && availDepth >= 0.18f)
                            {
                                rwStart = PickClampedPointOnPlatform(ctx, portal.FromPlatformId, runwayPts, lip, availDepth);
                                if (dy > 1.25f && lip.Y < trigPt.Y - 0.05f)
                                {
                                    if (HorizontalDist(rwStart, trigPt) < 0.18f && availDepth >= 0.40f)
                                        trigPt = PickClampedPointOnPlatform(ctx, portal.FromPlatformId, runwayPts, lip, MathF.Max(0.02f, availDepth - 0.25f));
                                }
                                else
                                {
                                    trigPt = lip;
                                }
                            }

                            bool rolling = !standMode && HorizontalDist(rwStart, trigPt) >= 0.35f;
                            float jitterSec = availDepth < 0.45f ? 0.012f : JitterDtSec;

                            if (TryValidateJumpCandidate(
                                    ctx, portal, sim, mode, standMode, rolling, rwStart, trigPt, lip, dir, heading,
                                    modeGroundSpeed, profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                                    out var cand, jitterSec, initialRollFactor: 1.0f))
                            {
                                float modePen = mode == SpeedMode.Walk ? 0.35f : (standMode ? 0.75f : 0f);
                                float score = cand.PhysicalSeconds
                                              + MathF.Abs(angles[ai]) * 0.20f
                                              + modePen
                                              - MathF.Min(0.25f, cand.LandMarginFront * 0.20f)
                                              + LowClearancePenaltySec(cand)
                                              + ComputeAnchorApproachCostSec(fastDirect, entryRef, rwStart, dir, modeGroundSpeed);
                                if (score < bestScore)
                                {
                                    bestScore = score;
                                    best = cand;
                                }
                            }
                            else if (!standMode && availDepth < 0.75f && !rolling && availDepth >= 0.22f &&
                                     TryValidateJumpCandidate(
                                         ctx, portal, sim, mode, false, rolling: true, rwStart, trigPt, lip, dir, heading,
                                         modeGroundSpeed, profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                                         out var candRoll, jitterSec, initialRollFactor: 0.85f))
                            {
                                float modePen = mode == SpeedMode.Walk ? 0.35f : 0f;
                                float score = candRoll.PhysicalSeconds
                                              + MathF.Abs(angles[ai]) * 0.20f
                                              + modePen
                                              - MathF.Min(0.25f, candRoll.LandMarginFront * 0.20f)
                                              + LowClearancePenaltySec(candRoll)
                                              + ComputeAnchorApproachCostSec(fastDirect, entryRef, rwStart, dir, modeGroundSpeed);
                                if (score < bestScore)
                                {
                                    bestScore = score;
                                    best = candRoll;
                                }
                            }

                            if (fastDirect && !standMode)
                            {
                                Vector2 relRw = new(rwStart.X - entryRef.X, rwStart.Z - entryRef.Z);
                                if (Vector2.Dot(relRw, dir) < -0.12f)
                                {
                                    float compactRwBack = Math.Clamp(MathF.Max(trigDistBack + 0.38f, anchorDistBack), MathF.Min(trigDistBack, availDepth), availDepth);
                                    Vector3 compactRwStart = PickClampedPointOnPlatform(ctx, portal.FromPlatformId, runwayPts, lip, compactRwBack);
                                    if (HorizontalDist(compactRwStart, rwStart) >= 0.10f)
                                    {
                                        bool compactRolling = HorizontalDist(compactRwStart, trigPt) >= 0.35f;
                                        if (TryValidateJumpCandidate(
                                                ctx, portal, sim, mode, false, compactRolling, compactRwStart, trigPt, lip, dir, heading,
                                                modeGroundSpeed, profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                                                out var compactCand, jitterSec, initialRollFactor: 1.0f))
                                        {
                                            float modePen = mode == SpeedMode.Walk ? 0.35f : 0f;
                                            float score = compactCand.PhysicalSeconds
                                                          + MathF.Abs(angles[ai]) * 0.20f
                                                          + modePen
                                                          - MathF.Min(0.25f, compactCand.LandMarginFront * 0.20f)
                                                          + LowClearancePenaltySec(compactCand)
                                                          + ComputeAnchorApproachCostSec(fastDirect, entryRef, compactRwStart, dir, modeGroundSpeed);
                                            if (score < bestScore)
                                            {
                                                bestScore = score;
                                                best = compactCand;
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        if (!HasUsableCandidate(best) && !standMode && dy > 1.20f && availDepth >= 0.65f)
                        {
                            float fallbackTrigBack = Math.Clamp(0.64f, 0.02f, maxSetback);
                            Vector3 fbTrigPt = PickClampedPointOnPlatform(ctx, portal.FromPlatformId, runwayPts, lip, fallbackTrigBack);
                            float fbRwBack = MathF.Min(availDepth, fallbackTrigBack + 0.85f);
                            Vector3 fbRwStart = PickClampedPointOnPlatform(ctx, portal.FromPlatformId, runwayPts, lip, fbRwBack);
                            bool fbRolling = HorizontalDist(fbRwStart, fbTrigPt) >= 0.35f;
                            float fbJitter = availDepth < 0.45f ? 0.012f : JitterDtSec;
                            if (TryValidateJumpCandidate(
                                    ctx, portal, sim, mode, false, fbRolling, fbRwStart, fbTrigPt, lip, dir, heading,
                                    modeGroundSpeed, profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                                    out var fbCand, fbJitter, initialRollFactor: 1.0f))
                            {
                                float modePen = mode == SpeedMode.Walk ? 0.35f : 0f;
                                float score = fbCand.PhysicalSeconds
                                              + MathF.Abs(angles[ai]) * 0.20f
                                              + modePen
                                              - MathF.Min(0.25f, fbCand.LandMarginFront * 0.20f)
                                              + LowClearancePenaltySec(fbCand)
                                              + ComputeAnchorApproachCostSec(fastDirect, entryRef, fbRwStart, dir, modeGroundSpeed);
                                if (score < bestScore)
                                {
                                    bestScore = score;
                                    best = fbCand;
                                }
                            }
                        }
                    }
                }
            }

            // Cruise-Speed-First: accept clean cruise edge without testing Walk/Stand downshifts
            if (HasUsableCandidate(best) && mode == cruiseMode && best!.LandMarginFront >= 0.20f)
                break;
        }

        if (best == null)
            return false;

        edge = best;
        return true;
    }

    private static float ComputeAnchorApproachCostSec(
        bool fastDirect,
        Vector3 anchorFromPos,
        Vector3 rwStart,
        Vector2 jumpDir,
        float cruiseSpeed)
    {
        if (!fastDirect)
            return 0f;
        float effSpeed = MathF.Max(3.0f, cruiseSpeed);
        float dx = rwStart.X - anchorFromPos.X;
        float dz = rwStart.Z - anchorFromPos.Z;
        float along = dx * jumpDir.X + dz * jumpDir.Y;
        float lat = MathF.Abs(dx * jumpDir.Y - dz * jumpDir.X);
        if (along >= -0.08f)
            return (MathF.Max(0f, along) + lat) / effSpeed;
        return ((-along + lat) / effSpeed) + 0.34f;
    }

    public static bool PassesEdgeEnsemble(
        ZeroBakeCourseContext ctx,
        JumpEdge edge,
        int requiredToPlatformId,
        bool allowGoalLanding,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff,
        bool avoidGoal,
        int extra60HzStreams = 0)
    {
        if (edge.Kind == JumpEdgeKind.Updraft)
            return true;

        var contract = edge.ToContract(fromPlatformId: -1, toPlatformId: requiredToPlatformId) with
        {
            WalkableTakeoffPoint = edge.TakeoffPoint != default ? edge.TakeoffPoint : edge.LipOrigin
        };
        if (!ClosedLoopManeuverDriver.HasValidContract(in contract))
            return false;

        bool rollingEntry = edge.SupportsRolling &&
                            !edge.StandDuringStartup &&
                            edge.Speed is not (SpeedMode.Walk or SpeedMode.Stand);
        Vector2 approachDir = new(MathF.Sin(edge.HeadingRad), MathF.Cos(edge.HeadingRad));
        int ensN = extra60HzStreams > 0 ? extra60HzStreams : DtScenarioSet.GetEdgeScenarioCount(ctx.ActiveDtProfile);
        for (int i = 0; i < ensN; i++)
        {
            var seq = extra60HzStreams > 0
                ? DtScenarioSet.CreateExtra60HzStream(i)
                : DtScenarioSet.CreateEdgeScenario(ctx.ActiveDtProfile, i);
            if (!RunClosedLoopRolloutCore(
                    ctx, in contract, edge, requiredToPlatformId, allowGoalLanding,
                    profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
                    approachDir, Vector2.Zero, rollingEntry,
                    CanonicalSimDt, CanonicalSimDt, dtSeq: seq,
                    out _, out _, out _))
            {
                return false;
            }
        }
        return true;
    }

    // Each further anchor pair recovers fewer links; five leaves the solve time unchanged.
    private const int RetargetCandidates = 5;
    private const int RetargetExtra60HzStreams = 16;

    /// <summary>
    /// Second chance for an edge that synthesizes but fails the frame-time vote: tries other takeoff/landing anchors of the
    /// same two platforms close to the portal, and keeps the first one that passes the vote plus extra 60 Hz streams.
    /// The extra streams matter because trying several aims against a single 60 Hz sample would otherwise pick lucky ones.
    /// </summary>
    internal static bool TryRetargetUnstableEdge(
        ZeroBakeCourseContext ctx,
        ZeroBakePortal portal,
        MovementProfile profile,
        bool hasSprintBuff,
        bool avoidGoal,
        out JumpEdge edge)
    {
        const float maxShiftXZ = 2.2f;
        const float maxShiftY = 1.2f;
        const float sameAimXZ = 0.40f;
        edge = null!;
        bool isSamePlatFork = portal.FromPlatformId == portal.ToPlatformId;
        if (portal.Kind is not (ZeroBakePortalKind.Jump or ZeroBakePortalKind.DropOff) ||
            (isSamePlatFork && !ctx.WalkDistPlatforms.Contains(portal.FromPlatformId)) ||
            !ctx.Surface.PlatformAnchors.TryGetValue(portal.FromPlatformId, out var fromAnchors) ||
            !ctx.Surface.PlatformAnchors.TryGetValue(portal.ToPlatformId, out var toAnchors))
        {
            return false;
        }

        float speedCap = hasSprintBuff
            ? FfxivPhysicsConstants.SprintSpeed
            : CharacterPhysicsSimulator.GetBaseCruiseSpeed(profile);
        bool dropOff = portal.Kind == ZeroBakePortalKind.DropOff;
        bool allowGoalLanding = portal.ToNodeId == ctx.GoalNodeId || ctx.GoalOverlapPlatforms.Contains(portal.ToPlatformId);
        var candidates = new List<(float Shift, ZeroBakePortal Portal)>(32);
        for (int fi = 0; fi < fromAnchors.Count; fi++)
        {
            Vector3 a = ctx.Surface.Nodes[fromAnchors[fi]].Position;
            float shiftA = HorizontalDist(a, portal.FromPos);
            if (shiftA > maxShiftXZ || MathF.Abs(a.Y - portal.FromPos.Y) > maxShiftY)
                continue;
            for (int ti = 0; ti < toAnchors.Count; ti++)
            {
                Vector3 b = ctx.Surface.Nodes[toAnchors[ti]].Position;
                float shiftB = HorizontalDist(b, portal.ToPos);
                if (shiftB > maxShiftXZ || MathF.Abs(b.Y - portal.ToPos.Y) > maxShiftY || shiftA + shiftB < 0.05f)
                    continue;

                float dXZ = HorizontalDist(a, b);
                float dy = b.Y - a.Y;
                if (dXZ < 0.45f)
                    continue;
                if (isSamePlatFork &&
                    ctx.GetIntraPlatformWalkDist(fromAnchors[fi], toAnchors[ti], a, b) <= MathF.Max(dXZ + 7.5f, dXZ * 2.40f))
                {
                    continue;
                }
                float effDy = !dropOff && dy > 0f ? MathF.Max(0f, dy - 0.24f) : dy;
                float? t = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy, dropOff ? 0f : FfxivPhysicsConstants.JumpInitialVelocity);
                if (!t.HasValue || t.Value <= 0.08f)
                    continue;
                float reqV = dropOff
                    ? MathF.Max(0.15f, dXZ - 0.20f) / (t.Value * FfxivPhysicsConstants.WalkOffHorizontalSpeedRatio)
                    : MathF.Max(0.15f, dXZ - (dy < -3.0f ? 1.15f : 0.25f)) / (t.Value + FfxivPhysicsConstants.JumpStartupDelay);
                if (reqV > speedCap + 0.10f)
                    continue;
                candidates.Add((shiftA + shiftB, portal with
                {
                    FromNodeId = fromAnchors[fi],
                    ToNodeId = toAnchors[ti],
                    FromPos = a,
                    ToPos = b,
                    RequiredGroundSpeed = reqV,
                    EstimatedFlightSeconds = dropOff ? t.Value : t.Value + FfxivPhysicsConstants.JumpStartupDelay
                }));
            }
        }
        candidates.Sort(static (x, y) =>
        {
            int c = x.Shift.CompareTo(y.Shift);
            if (c != 0) return c;
            c = x.Portal.FromNodeId.CompareTo(y.Portal.FromNodeId);
            return c != 0 ? c : x.Portal.ToNodeId.CompareTo(y.Portal.ToNodeId);
        });

        int maxSynthTries = isSamePlatFork ? 12 : RetargetCandidates;
        int ensembleChecks = 0;
        var tried = new List<(Vector3 A, Vector3 B)>(maxSynthTries + 1) { (portal.FromPos, portal.ToPos) };
        for (int ci = 0; ci < candidates.Count && tried.Count <= maxSynthTries && ensembleChecks < RetargetCandidates; ci++)
        {
            var alt = candidates[ci].Portal;
            bool repeat = false;
            foreach (var (ta, tb) in tried)
                repeat |= HorizontalDist(ta, alt.FromPos) + HorizontalDist(tb, alt.ToPos) < sameAimXZ;
            if (repeat || !BallisticJumpPlanner.HasFastParabolicClearance(
                    ctx.Scene.Collision, alt.FromPos, alt.ToPos,
                    dropOff ? alt.EstimatedFlightSeconds : alt.EstimatedFlightSeconds - FfxivPhysicsConstants.JumpStartupDelay, dropOff))
                continue;

            tried.Add((alt.FromPos, alt.ToPos));
            if (!TrySynthesizeVerifiedManeuver(ctx, alt, profile, hasSprintBuff, hasMoonsporeBuff: false, avoidGoal, out var altEdge) ||
                IsLastResortEdge(altEdge))
                continue;
            if (isSamePlatFork && (altEdge.LandMarginFront < 0.20f || LowClearancePenaltySec(altEdge) > 0.05f))
                continue;

            ensembleChecks++;
            if (!PassesEdgeEnsemble(ctx, altEdge, alt.ToPlatformId, allowGoalLanding, profile, hasSprintBuff, false, avoidGoal) ||
                !PassesEdgeEnsemble(ctx, altEdge, alt.ToPlatformId, allowGoalLanding, profile, hasSprintBuff, false, avoidGoal, extra60HzStreams: RetargetExtra60HzStreams))
                continue;

            edge = altEdge;
            return true;
        }
        return false;
    }

    private static bool RunClosedLoopRollout(
        ZeroBakeCourseContext ctx,
        in JumpManeuverContract contract,
        JumpEdge candidate,
        int requiredToPlatformId,
        bool allowGoalLanding,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff,
        bool avoidGoal,
        Vector2 approachDir,
        Vector2 incomingVelXZ,
        bool rollingEntry,
        float dt,
        float dispatchLatencySec,
        out Vector3 landedPos,
        out float elapsedSec,
        out List<Vector3>? arcPoints,
        float stoppedPreWalkArriveTol = 0.13f)
    {
        return RunClosedLoopRolloutCore(
            ctx, in contract, candidate, requiredToPlatformId, allowGoalLanding,
            profile, hasSprintBuff, hasMoonsporeBuff, avoidGoal,
            approachDir, incomingVelXZ, rollingEntry,
            dt, dispatchLatencySec, dtSeq: null,
            out landedPos, out elapsedSec, out arcPoints, stoppedPreWalkArriveTol);
    }

    private static bool RunClosedLoopRolloutCore(
        ZeroBakeCourseContext ctx,
        in JumpManeuverContract contract,
        JumpEdge candidate,
        int requiredToPlatformId,
        bool allowGoalLanding,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff,
        bool avoidGoal,
        Vector2 approachDir,
        Vector2 incomingVelXZ,
        bool rollingEntry,
        float dt,
        float dispatchLatencySec,
        Func<float, float>? dtSeq,
        out Vector3 landedPos,
        out float elapsedSec,
        out List<Vector3>? arcPoints,
        float stoppedPreWalkArriveTol = 0.13f)
    {
        landedPos = default;
        elapsedSec = 0f;
        arcPoints = null;

        var mesh = ctx.Scene.Collision;
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        float yaw = MathF.Atan2(approachDir.X, approachDir.Y);

        CharacterState s;
        if (rollingEntry)
        {
            float upstreamDist = FindUpstreamWalkPoint(mesh, candidate.RunwayStart, -approachDir, maxBack: 0.55f, out Vector3 startPt);
            Vector3 rwRef = candidate.Kind == JumpEdgeKind.DropOff && candidate.LipOrigin != default
                ? candidate.LipOrigin
                : candidate.TakeoffPoint;
            float existingRunwayLen = HorizontalDist(candidate.RunwayStart, rwRef);

            SpeedMode approachMode = ResolveApproachModeAndSpeed(candidate, profile, hasSprintBuff, hasMoonsporeBuff, out float approachSpeed);
            Vector3 initVel = incomingVelXZ.LengthSquared() > 1e-4f
                ? new Vector3(incomingVelXZ.X, 0f, incomingVelXZ.Y)
                : new Vector3(approachDir.X * approachSpeed, 0f, approachDir.Y * approachSpeed);

            if (upstreamDist < 0.25f)
            {
                // Avoid double-backing off curved vines/spheres when candidate.RunwayStart already includes a full runway
                if (existingRunwayLen >= 0.35f)
                {
                    s = CharacterState.CreateGrounded(candidate.RunwayStart, yaw);
                    s.Velocity = initVel;
                }
                else if (upstreamDist >= 0.15f)
                {
                    s = CharacterState.CreateGrounded(startPt, yaw);
                    s.Velocity = initVel;
                }
                else
                {
                    return false;
                }
            }
            else
            {
                s = CharacterState.CreateGrounded(startPt, yaw);
                s.Velocity = initVel;

                int maxApproachSteps = (int)MathF.Ceiling(0.80f / dt) * 2;
                bool reachedRunway = false;
                for (int step = 0; step < maxApproachSteps; step++)
                {
                    float stepDt = dtSeq != null ? dtSeq(elapsedSec) : dt;
                    Vector2 toRw = new(candidate.RunwayStart.X - s.Position.X, candidate.RunwayStart.Z - s.Position.Z);
                    float distToRw = toRw.Length();
                    if (distToRw <= 0.28f || Vector2.Dot(toRw, approachDir) <= 0.05f)
                    {
                        reachedRunway = true;
                        break;
                    }

                    Vector2 moveDir = distToRw > 1e-4f ? toRw / distToRw : approachDir;
                    sim.Step(ref s, new MoveCommand(moveDir, approachMode, PressJump: false), stepDt, mesh);
                    if (s.State != JumpState.Grounded)
                        return false;
                    if (avoidGoal && ctx.Scene.Goal.ContainsPoint(s.Position, extraRadius: 0.25f))
                        return false;
                }
                if (!reachedRunway)
                    return false;
            }
        }
        else
        {
            float upDist = FindUpstreamWalkPoint(mesh, candidate.RunwayStart, -approachDir, maxBack: 0.26f, out Vector3 walkPrePt);
            if (upDist >= 0.16f)
            {
                s = CharacterState.CreateGrounded(walkPrePt, yaw);
                int maxPreSteps = (int)MathF.Ceiling(0.60f / dt) * 2;
                float effArriveTol = MathF.Max(stoppedPreWalkArriveTol, 0.07f);
                bool arrived = false;
                for (int step = 0; step < maxPreSteps; step++)
                {
                    float stepDt = dtSeq != null ? dtSeq(elapsedSec) : dt;
                    Vector2 toRw = new(candidate.RunwayStart.X - s.Position.X, candidate.RunwayStart.Z - s.Position.Z);
                    float distToRw = toRw.Length();
                    if (distToRw <= effArriveTol)
                    {
                        arrived = true;
                        break;
                    }
                    Vector2 moveDir = distToRw > 1e-4f ? toRw / distToRw : approachDir;
                    Vector3 prevWalkPos = s.Position;
                    sim.Step(ref s, new MoveCommand(moveDir, SpeedMode.Walk, PressJump: false), stepDt, mesh);
                    if (s.State != JumpState.Grounded)
                        return false;
                    if (avoidGoal && ctx.Scene.Goal.ContainsPoint(s.Position, extraRadius: 0.25f))
                        return false;
                    if (DistPointToSegmentXZ(candidate.RunwayStart, prevWalkPos, s.Position) <= effArriveTol)
                    {
                        arrived = true;
                        break;
                    }
                }
                if (!arrived)
                    return false;
            }
            else
            {
                s = CharacterState.CreateGrounded(candidate.RunwayStart, yaw);
            }
        }

        var driverState = new ManeuverDriverState();
        bool leftGround = false;
        int ascendingWallStallTicks = 0;
        Vector2 jumpAxis = new(MathF.Sin(candidate.HeadingRad), MathF.Cos(candidate.HeadingRad));
        float liftoffSpeedXZ = 0f;
        float liftoffY = candidate.RunwayStart.Y;
        float minAllowedY = MathF.Min(candidate.LandingPoint.Y, candidate.RunwayStart.Y) - 4.0f;
        int maxSteps = (int)MathF.Ceiling(4.5f / dt) * (dtSeq != null ? 2 : 1);
        bool recordArc = dtSeq == null;
        var arc = recordArc ? new List<Vector3>(24) : null;
        int arcStride = Math.Max(1, (int)MathF.Round(0.05f / dt));

        for (int step = 0; step < maxSteps; step++)
        {
            float stepDt = dtSeq != null ? dtSeq(elapsedSec) : dt;
            float stepDispatch = dtSeq != null ? stepDt : dispatchLatencySec;
            var obs = new KinematicObservation(
                s.Position,
                new Vector2(s.Velocity.X, s.Velocity.Z),
                s.YawRad,
                s.State,
                profile,
                stepDt,
                stepDispatch,
                IsLegacyMoveMode: true,
                hasSprintBuff,
                hasMoonsporeBuff);

            var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref driverState);
            if (res.Status == ManeuverDriverStatus.AbortedNeedReplan)
                return false;

            if (res.Status == ManeuverDriverStatus.Completed)
                return ValidateClosedLoopLanding(ctx, candidate, requiredToPlatformId, allowGoalLanding, s.Position, arc, out landedPos, out arcPoints);

            var prevSt = s.State;
            var prevPos = s.Position;
            sim.Step(ref s, res.Command, stepDt, mesh);
            elapsedSec += stepDt;

            if (avoidGoal && ctx.Scene.Goal.ContainsPoint(s.Position, extraRadius: 0.25f))
                return false;

            if (!leftGround && s.State is (JumpState.Ascending or JumpState.Falling) &&
                prevSt is (JumpState.Grounded or JumpState.Startup or JumpState.Landing))
            {
                leftGround = true;
                liftoffSpeedXZ = s.LockedAirVelocityXZ.Length();
                liftoffY = s.TakeoffY;
                arc?.Add(prevPos);
            }
            else if (leftGround && s.State == JumpState.Ascending &&
                     liftoffSpeedXZ > 1.5f &&
                     candidate.LandingPoint.Y > liftoffY + 0.35f &&
                     s.Position.Y < candidate.LandingPoint.Y + 0.15f)
            {
                float forwardAdv = (s.Position.X - prevPos.X) * jumpAxis.X + (s.Position.Z - prevPos.Z) * jumpAxis.Y;
                if (forwardAdv < liftoffSpeedXZ * stepDt * 0.50f)
                {
                    ascendingWallStallTicks++;
                    if (ascendingWallStallTicks >= 2)
                        return false;
                }
                else
                {
                    ascendingWallStallTicks = 0;
                }
            }

            if (leftGround && s.State is (JumpState.Ascending or JumpState.Falling) && arc != null && step % arcStride == 0)
                arc.Add(s.Position);

            if (s.Position.Y < minAllowedY)
                return false;
        }

        return false;
    }

    private static bool ValidateClosedLoopLanding(
        ZeroBakeCourseContext ctx,
        JumpEdge candidate,
        int requiredToPlatformId,
        bool allowGoalLanding,
        Vector3 landed,
        List<Vector3>? arc,
        out Vector3 landedPos,
        out List<Vector3>? arcPoints)
    {
        landedPos = default;
        arcPoints = null;

        float dLandXZ = HorizontalDist(landed, candidate.LandingPoint);
        float dLandY = MathF.Abs(landed.Y - candidate.LandingPoint.Y);
        if (dLandXZ > 1.8f || dLandY > 1.1f)
            return false;

        bool onGoal = allowGoalLanding && ctx.Scene.Goal.ContainsPoint(landed, extraRadius: 0.25f);
        bool onTarget = ctx.Surface.FindNearestNode(
            landed, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: requiredToPlatformId) >= 0;
        if (!onGoal && !onTarget)
            return false;

        // Do not hard-reject landings inside updraft triggers here: intended entries onto launch pads
        // (e.g. Sylphstep red mushrooms) require landing inside the trigger, and Dijkstra tracks dstInUpdraft.
        landedPos = landed;
        if (arc != null)
        {
            arc.Add(landed);
            arcPoints = arc;
        }
        return true;
    }

    private static float FindUpstreamWalkPoint(
        CollisionMesh mesh,
        Vector3 origin,
        Vector2 backDir,
        float maxBack,
        out Vector3 bestPt)
    {
        bestPt = origin;
        float lastY = origin.Y;
        float bestDist = 0f;
        const float step = 0.08f;

        for (float d = step; d <= maxBack + 1e-4f; d += step)
        {
            float clampedD = MathF.Min(d, maxBack);
            Vector2 p = new Vector2(origin.X, origin.Z) + backDir * clampedD;
            if (!mesh.RaycastDown(p.X, lastY + FfxivPhysicsConstants.MaxStepHeight + 0.25f, p.Y, FfxivPhysicsConstants.MaxStepHeight * 2.0f + 0.45f, out RaycastHit hit, walkableOnly: true))
                break;
            if (MathF.Abs(hit.Point.Y - lastY) > FfxivPhysicsConstants.MaxStepHeight)
                break;
            if (mesh.Raycast(new Vector3(bestPt.X, bestPt.Y + 0.90f, bestPt.Z), new Vector3(backDir.X, 0f, backDir.Y), step + 0.20f, out _, ignoreFlyThrough: true, walkableOnly: false))
                break;
            bestPt = hit.Point;
            lastY = hit.Point.Y;
            bestDist = clampedD;
            if (clampedD >= maxBack - 1e-4f)
                break;
        }
        return bestDist;
    }

    private static SpeedMode ResolveApproachModeAndSpeed(
        JumpEdge candidate,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff,
        out float approachSpeed)
    {
        SpeedMode approachMode = candidate.Speed is SpeedMode.Run or SpeedMode.Jog or SpeedMode.Sprint or SpeedMode.Moonspore
            ? candidate.Speed
            : (hasMoonsporeBuff
                ? SpeedMode.Moonspore
                : (hasSprintBuff
                    ? SpeedMode.Sprint
                    : (profile == MovementProfile.Run ? SpeedMode.Run : SpeedMode.Jog)));
        approachSpeed = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(approachMode, profile, hasSprintBuff, hasMoonsporeBuff);
        return approachMode;
    }

    private static JumpEdge CloneEdgeWithUpdates(
        JumpEdge src,
        float physicalSeconds,
        bool supportsRolling,
        bool requiresPrecisionAlign,
        List<Vector3>? arcPoints,
        float? maxLiftoffSpeed = null,
        float? failureProbability = null)
    {
        List<Vector3> finalArc;
        if (arcPoints != null && arcPoints.Count >= 2)
            finalArc = new List<Vector3>(arcPoints);
        else if (src.ArcPoints != null && src.ArcPoints.Count > 0)
            finalArc = new List<Vector3>(src.ArcPoints);
        else
            finalArc = [];

        return new JumpEdge
        {
            FromNodeId = src.FromNodeId,
            ToNodeId = src.ToNodeId,
            Kind = src.Kind,
            Speed = src.Speed,
            RunwayStart = src.RunwayStart,
            TakeoffPoint = src.TakeoffPoint,
            LandingPoint = src.LandingPoint,
            HeadingRad = src.HeadingRad,
            Cost = src.Cost,
            ArcPoints = finalArc,
            StandDuringStartup = src.StandDuringStartup,
            SupportsRolling = supportsRolling,
            RequiresPrecisionAlign = requiresPrecisionAlign,
            PhysicalSeconds = physicalSeconds > 0f ? physicalSeconds : src.PhysicalSeconds,
            GuideCost = src.GuideCost,
            FailureProbability = failureProbability ?? src.FailureProbability,
            TargetLiftoffSpeed = src.TargetLiftoffSpeed,
            MinLiftoffSpeed = src.MinLiftoffSpeed,
            MaxLiftoffSpeed = maxLiftoffSpeed ?? src.MaxLiftoffSpeed,
            FlightTimeNom = src.FlightTimeNom,
            LandMarginFront = src.LandMarginFront,
            LandMarginBack = src.LandMarginBack,
            SafeLateralHalfWidth = src.SafeLateralHalfWidth,
            LipOrigin = src.LipOrigin
        };
    }

    // The feet must rise above the front rim of the landing surface at the apex. Of 664 paired live jumps, the 4 whose
    // apex stayed below the rim (-0.02y .. -0.28y) all fell; all 27 that cleared it by less than 0.15y landed.
    private const float MinWorstCaseRimClearance = 0f;
    private const float ComfortableRimClearance = 0.15f;
    private const float RimRiskSpan = 0.50f;
    private const float MaxRimRisk = 0.40f;
    // Predicted to stay below the rim: usable only when nothing else connects the platforms, because on a few variants
    // it is the only connection (rejecting it lost 5 of 53 routes)
    private const float LastResortRisk = 1.0f;
    // p98 of the live jump press position past TakeoffPoint (660 paired jumps)
    private const float LatePressAllowanceXZ = 0.46f;
    private const float OrdinaryEdgeRiskCeiling = 0.02f;
    // Tour cost per unit of failure probability and its cap. Ordinary V3 edges carry at most 0.02 (0.4 s), so only a
    // low-clearance jump costs more; one live fall on T1098 1-2 cost about 80 s.
    internal const float RiskPenaltySecPerUnit = 20.0f;
    internal const float MaxRiskPenaltySec = 20.0f;

    internal static bool LacksRimClearance(CollisionMesh mesh, JumpEdge e) =>
        e.Kind == JumpEdgeKind.Jump &&
        WorstCaseRimClearance(mesh, e, LatePressAllowanceXZ) < MinWorstCaseRimClearance;

    /// <summary>
    /// Failure probability fed to the tour solver's existing risk penalty, so that a stepping stone wins over a jump
    /// that only just clears the rim. Uses a press at LipOrigin, where both fatal T1098 1-2 jumps were pressed.
    /// </summary>
    internal static float RimClearanceRisk(CollisionMesh mesh, JumpEdge e)
    {
        if (e.Kind != JumpEdgeKind.Jump)
            return 0f;
        if (LacksRimClearance(mesh, e))
            return LastResortRisk;
        float shortfall = ComfortableRimClearance - WorstCaseRimClearance(mesh, e, float.PositiveInfinity);
        return MaxRimRisk * Math.Clamp(shortfall / RimRiskSpan, 0f, 1f);
    }

    private static bool IsLastResortEdge(JumpEdge e) => e.FailureProbability >= LastResortRisk;

    private static bool HasUsableCandidate(JumpEdge? e) => e != null && !IsLastResortEdge(e);

    internal static float LowClearancePenaltySec(JumpEdge e) =>
        e.FailureProbability <= OrdinaryEdgeRiskCeiling
            ? 0f
            : MathF.Min(MaxRiskPenaltySec, e.FailureProbability * RiskPenaltySecPerUnit);

    /// <summary>
    /// Apex height minus front rim height when the jump is pressed on time or up to latePressXZ late (never past LipOrigin).
    /// The live client keeps descending along the last ground slope during the startup delay after the walkable
    /// floor ends, while the frozen simulator holds Y flat, so the height lost before liftoff is modelled here.
    /// </summary>
    internal static float WorstCaseRimClearance(CollisionMesh mesh, JumpEdge e, float latePressXZ)
    {
        const float dt = 1f / 72f;
        Vector2 dir = new(MathF.Sin(e.HeadingRad), MathF.Cos(e.HeadingRad));
        float stepLen = e.StandDuringStartup ? 0f : MathF.Max(0f, e.TargetLiftoffSpeed) * dt;
        float liftoffY = e.TakeoffPoint.Y;
        if (stepLen > 1e-4f)
        {
            int startupFrames = (int)MathF.Ceiling(FfxivPhysicsConstants.JumpStartupDelay / dt) + 1;
            Vector3 lip = e.LipOrigin != default ? e.LipOrigin : e.TakeoffPoint;
            float late = Math.Clamp(
                Vector2.Dot(new Vector2(lip.X - e.TakeoffPoint.X, lip.Z - e.TakeoffPoint.Z), dir), 0f, latePressXZ);
            for (int press = 0; press < 2; press++)
            {
                float y = e.TakeoffPoint.Y;
                float slopeDy = 0f;
                float end = press * late + startupFrames * stepLen;
                for (float d = -stepLen; d <= end + 1e-4f; d += stepLen)
                {
                    if (TryGetWalkableY(mesh, e.TakeoffPoint.X + dir.X * d, e.TakeoffPoint.Z + dir.Y * d, y, 0.35f, FfxivPhysicsConstants.MaxStepHeight, out float groundY))
                    {
                        slopeDy = Math.Clamp(groundY - y, -0.12f, 0.12f);
                        y = groundY;
                    }
                    else
                    {
                        y += MathF.Min(0f, slopeDy);
                    }
                }
                liftoffY = MathF.Min(liftoffY, y);
            }
        }
        return liftoffY + FfxivPhysicsConstants.JumpMaxHeight - FrontRimY(mesh, e.LandingPoint, dir);
    }

    // Height of the landing surface where the jump first reaches it: walk back from the landing point against the heading
    private static float FrontRimY(CollisionMesh mesh, Vector3 landing, Vector2 dir)
    {
        float rimY = landing.Y;
        for (float d = 0f; d < 2.5f; d += 0.04f)
        {
            if (!TryGetWalkableY(mesh, landing.X - dir.X * d, landing.Z - dir.Y * d, rimY, 0.25f, 0.30f, out float y))
                break;
            rimY = y;
        }
        return rimY;
    }

    private static bool TryGetWalkableY(CollisionMesh mesh, float x, float z, float y, float up, float down, out float groundY)
    {
        bool found = mesh.RaycastDown(x, y + up, z, up + down, out RaycastHit hit, walkableOnly: false) && hit.IsWalkable;
        groundY = found ? hit.Point.Y : y;
        return found;
    }

    internal static bool DoesEdgeTouchUnintendedUpdraft(CourseScene scene, JumpEdge edge)
    {
        if (edge.Kind == JumpEdgeKind.Updraft || scene.Updrafts.Count == 0)
            return false;
        if (ZeroBakeCourseContext.IsNearGoalOrTrophyXZ(scene, edge.LandingPoint, 1.25f))
            return false;
        return ZeroBakeCourseContext.DoesPointTouchUpdraft(
            scene, edge.LandingPoint, extraRadius: 0.25f, maxDy: 1.50f, exemptOrigin: edge.RunwayStart);
    }

    internal static bool DoesEdgeTouchGoal(CourseMarker goal, JumpEdge edge)
    {
        if (goal.ContainsPoint(edge.LandingPoint, extraRadius: 0.25f))
            return true;
        for (int i = 0; i < edge.ArcPoints.Count; i++)
        {
            if (goal.ContainsPoint(edge.ArcPoints[i], extraRadius: 0.25f))
                return true;
        }
        return false;
    }

    private static bool TryValidateDropOffCandidate(
        ZeroBakeCourseContext ctx,
        ZeroBakePortal portal,
        CharacterPhysicsSimulator sim,
        SpeedMode mode,
        Vector3 rwStart,
        Vector3 lip,
        Vector2 dir,
        float heading,
        bool rolling,
        float modeGroundSpeed,
        MovementProfile profile,
        bool hasSprint,
        bool hasMoonspore,
        bool avoidGoal,
        out JumpEdge edge,
        float initialRollFactor = 1.0f)
    {
        edge = null!;
        if (!RolloutManeuver(
                ctx, portal, sim, JumpEdgeKind.DropOff, mode, standDuringStartup: false,
                rolling, rwStart, lip, dir, heading, modeGroundSpeed, CanonicalSimDt, avoidGoal,
                out Vector3 land60, out Vector3 lift60, out float elapsed60, out float airT60, out float vLift60, out var arc60,
                initialRollFactor))
        {
            return false;
        }

        // LandMarginFront is undershoot clearance (-dir); LandMarginBack is overshoot clearance (+dir).
        float mFront = MeasureDirectionalMargin(ctx.Scene.Collision, land60, -dir, maxProbe: 1.60f);
        float mBack = MeasureDirectionalMargin(ctx.Scene.Collision, land60, dir, maxProbe: 1.60f);
        Vector2 perp = new(-dir.Y, dir.X);
        float mLeft = MeasureDirectionalMargin(ctx.Scene.Collision, land60, perp, maxProbe: 1.20f);
        float mRight = MeasureDirectionalMargin(ctx.Scene.Collision, land60, -perp, maxProbe: 1.20f);
        float minLat = MathF.Min(mLeft, mRight);

        if (MathF.Min(mFront, mBack) < MinSafeLandingMarginXZ * 0.85f && minLat < MinSafeLandingMarginXZ * 0.85f)
            return false;

        float effSpeed = ResolveEffectiveSpeed(mode, profile, hasSprint, hasMoonspore);
        float minV = MathF.Max(0f, effSpeed - 0.35f);
        float maxV = effSpeed + 0.35f;

        edge = new JumpEdge
        {
            FromNodeId = portal.FromNodeId,
            ToNodeId = portal.ToNodeId,
            Kind = JumpEdgeKind.DropOff,
            Speed = mode,
            RunwayStart = rwStart,
            TakeoffPoint = rwStart,
            LandingPoint = land60,
            LipOrigin = lip,
            HeadingRad = heading,
            StandDuringStartup = false,
            SupportsRolling = rolling,
            RequiresPrecisionAlign = MathF.Min(mFront, mBack) < 0.35f || minLat < 0.30f,
            PhysicalSeconds = elapsed60,
            Cost = elapsed60 + (rolling ? 0.02f : 0.14f),
            GuideCost = elapsed60 + (rolling ? 0.04f : 0.18f),
            FailureProbability = MathF.Min(mFront, mBack) >= 0.35f ? 0.001f : 0.02f,
            TargetLiftoffSpeed = vLift60,
            MinLiftoffSpeed = minV,
            MaxLiftoffSpeed = maxV,
            FlightTimeNom = airT60,
            LandMarginFront = mFront,
            LandMarginBack = mBack,
            SafeLateralHalfWidth = minLat,
            ArcPoints = arc60
        };
        return true;
    }

    private static bool TryValidateJumpCandidate(
        ZeroBakeCourseContext ctx,
        ZeroBakePortal portal,
        CharacterPhysicsSimulator sim,
        SpeedMode mode,
        bool standMode,
        bool rolling,
        Vector3 rwStart,
        Vector3 trigPt,
        Vector3 lip,
        Vector2 dir,
        float heading,
        float modeGroundSpeed,
        MovementProfile profile,
        bool hasSprint,
        bool hasMoonspore,
        bool avoidGoal,
        out JumpEdge edge,
        float jitterDtSec = JitterDtSec,
        float initialRollFactor = 1.0f)
    {
        edge = null!;
        if (!RolloutManeuver(
                ctx, portal, sim, JumpEdgeKind.Jump, mode, standMode,
                rolling, rwStart, trigPt, dir, heading, modeGroundSpeed, CanonicalSimDt, avoidGoal,
                out Vector3 land60, out Vector3 lift60, out float elapsed60, out float airT60, out float vLift60, out var arc60,
                initialRollFactor))
        {
            return false;
        }

        if (!standMode && (land60.Y - lift60.Y) > 1.25f && HasFatalStartupDropSliver(ctx.Scene.Collision, trigPt, lift60, land60.Y))
            return false;
        if (HasDescendingIntermediateLedgeClip(ctx.Scene.Collision, lift60, land60, dir, arc60))
            return false;

        // Verify adaptive trigger jitter (only when moving)
        float jitterDist = standMode ? 0f : MathF.Max(0.05f, modeGroundSpeed * jitterDtSec);
        if (!standMode)
        {
            Vector3 earlyTrig = trigPt - new Vector3(dir.X * jitterDist, 0f, dir.Y * jitterDist);
            Vector3 lateTrig = trigPt + new Vector3(dir.X * jitterDist, 0f, dir.Y * jitterDist);

            if (!RolloutManeuver(
                    ctx, portal, sim, JumpEdgeKind.Jump, mode, false,
                    rolling, rwStart, earlyTrig, dir, heading, modeGroundSpeed, CanonicalSimDt, avoidGoal,
                    out _, out _, out _, out _, out _, out _,
                    initialRollFactor))
            {
                return false;
            }

            // Late trigger check (clamped inside lip edge by skipping if past lip by > 0.15y)
            if (Vector2.Dot(new Vector2(lip.X - lateTrig.X, lip.Z - lateTrig.Z), dir) >= -0.05f)
            {
                if (!RolloutManeuver(
                        ctx, portal, sim, JumpEdgeKind.Jump, mode, false,
                        rolling, rwStart, lateTrig, dir, heading, modeGroundSpeed, CanonicalSimDt, avoidGoal,
                        out _, out _, out _, out _, out _, out _,
                        initialRollFactor))
                {
                    return false;
                }
            }
        }

        // LandMarginFront is undershoot clearance (-dir); LandMarginBack is overshoot clearance (+dir).
        float mFront = MeasureDirectionalMargin(ctx.Scene.Collision, land60, -dir, maxProbe: 1.60f);
        float mBack = MeasureDirectionalMargin(ctx.Scene.Collision, land60, dir, maxProbe: 1.60f);
        Vector2 perp = new(-dir.Y, dir.X);
        float mLeft = MeasureDirectionalMargin(ctx.Scene.Collision, land60, perp, maxProbe: 1.20f);
        float mRight = MeasureDirectionalMargin(ctx.Scene.Collision, land60, -perp, maxProbe: 1.20f);
        float minLat = MathF.Min(mLeft, mRight);

        float marginMin = MathF.Min(mFront, mBack);
        if (marginMin < MinSafeLandingMarginXZ * 0.75f || (minLat < 0.05f) || (minLat < 0.08f && marginMin < 0.14f))
            return false;

        float effSpeed = ResolveEffectiveSpeed(mode, profile, hasSprint, hasMoonspore);
        float minV = standMode ? 0f : MathF.Max(0f, vLift60 - MathF.Max(0.25f, mFront / MathF.Max(0.2f, airT60)));
        float maxV = standMode ? 0.5f : MathF.Max(vLift60 + 0.25f, MathF.Min(effSpeed + 0.40f, vLift60 + mBack / MathF.Max(0.2f, airT60)));

        // Match ClosedLoopManeuverDriver contract: use actual liftoff point unless margin is tight.
        Vector3 finalLip = (marginMin < 0.14f && HorizontalDist(lip, lift60) > 0.30f) ? lip : lift60;
        edge = new JumpEdge
        {
            FromNodeId = portal.FromNodeId,
            ToNodeId = portal.ToNodeId,
            Kind = JumpEdgeKind.Jump,
            Speed = mode,
            RunwayStart = rwStart,
            TakeoffPoint = trigPt,
            LandingPoint = land60,
            LipOrigin = finalLip,
            HeadingRad = heading,
            StandDuringStartup = standMode,
            SupportsRolling = rolling,
            RequiresPrecisionAlign = marginMin < 0.30f || minLat < 0.28f,
            PhysicalSeconds = elapsed60,
            Cost = elapsed60 + (rolling ? 0.04f : 0.22f) + (standMode ? 0.45f : 0f),
            GuideCost = elapsed60 + (rolling ? 0.06f : 0.28f) + (standMode ? 0.55f : 0f),
            FailureProbability = marginMin >= 0.32f ? 0.001f : 0.015f,
            TargetLiftoffSpeed = vLift60,
            MinLiftoffSpeed = minV,
            MaxLiftoffSpeed = maxV,
            FlightTimeNom = airT60,
            LandMarginFront = mFront,
            LandMarginBack = mBack,
            SafeLateralHalfWidth = minLat,
            ArcPoints = arc60
        };
        float rimRisk = RimClearanceRisk(ctx.Scene.Collision, edge);
        if (rimRisk > edge.FailureProbability)
        {
            edge = CloneEdgeWithUpdates(
                edge, edge.PhysicalSeconds, edge.SupportsRolling, edge.RequiresPrecisionAlign, edge.ArcPoints,
                failureProbability: rimRisk);
        }
        return true;
    }

    private static bool HasDescendingIntermediateLedgeClip(
        CollisionMesh mesh,
        Vector3 liftPos,
        Vector3 landPos,
        Vector2 dir,
        List<Vector3> arc)
    {
        if ((liftPos.Y - landPos.Y) <= 4.0f || arc.Count < 4)
            return false;

        int apexIdx = 0;
        float apexY = arc[0].Y;
        for (int i = 1; i < arc.Count; i++)
        {
            if (arc[i].Y > apexY)
            {
                apexY = arc[i].Y;
                apexIdx = i;
            }
        }

        Vector2 perp = new(-dir.Y, dir.X);
        ReadOnlySpan<Vector2> probes =
        [
            dir * 0.20f,
            -dir * 0.20f,
            perp * 0.20f,
            -perp * 0.20f
        ];

        for (int i = apexIdx; i < arc.Count; i++)
        {
            Vector3 p = arc[i];
            if (p.Y <= landPos.Y + 2.50f)
                continue;
            if (HorizontalDist(p, liftPos) <= 1.85f || HorizontalDist(p, landPos) <= 1.60f)
                continue;

            for (int pi = 0; pi < probes.Length; pi++)
            {
                float px = p.X + probes[pi].X;
                float pz = p.Z + probes[pi].Y;
                if (mesh.RaycastDown(px, p.Y + 0.30f, pz, 0.45f, out RaycastHit hit, walkableOnly: true) &&
                    hit.Point.Y >= p.Y - 0.14f &&
                    hit.Point.Y > landPos.Y + 2.50f)
                {
                    return true;
                }
            }
        }

        return false;
    }

    private static bool HasFatalStartupDropSliver(CollisionMesh mesh, Vector3 trigPt, Vector3 liftPos, float landY)
    {
        float dx = liftPos.X - trigPt.X;
        float dz = liftPos.Z - trigPt.Z;
        float dist = MathF.Sqrt(dx * dx + dz * dz);
        if (dist < 0.05f)
            return false;
        float inv = 1f / dist;
        float refY = MathF.Min(trigPt.Y, liftPos.Y);
        for (float d = 0.03f; d <= dist - 0.01f; d += 0.03f)
        {
            float px = trigPt.X + dx * inv * d;
            float pz = trigPt.Z + dz * inv * d;
            if (mesh.RaycastDown(px, refY + 0.55f, pz, 1.25f, out RaycastHit h, walkableOnly: false) &&
                h.IsWalkable &&
                h.Point.Y < refY - 0.20f &&
                (landY - h.Point.Y) > FfxivPhysicsConstants.JumpMaxHeight - 0.08f)
            {
                return true;
            }
        }
        return false;
    }

    private static bool RolloutManeuver(
        ZeroBakeCourseContext ctx,
        ZeroBakePortal portal,
        CharacterPhysicsSimulator sim,
        JumpEdgeKind kind,
        SpeedMode mode,
        bool standDuringStartup,
        bool rolling,
        Vector3 rwStart,
        Vector3 trigPt,
        Vector2 dir,
        float heading,
        float modeGroundSpeed,
        float dt,
        bool avoidGoal,
        out Vector3 landedPos,
        out Vector3 liftoffPos,
        out float elapsedSec,
        out float airTimeSec,
        out float liftoffSpeedXZ,
        out List<Vector3> arcPoints,
        float initialRollFactor = 1.0f)
    {
        landedPos = default;
        liftoffPos = rwStart;
        elapsedSec = 0f;
        airTimeSec = 0f;
        liftoffSpeedXZ = 0f;
        arcPoints = [];

        var s = CharacterState.CreateGrounded(rwStart, heading);
        if (rolling && !standDuringStartup)
        {
            float startV = modeGroundSpeed * initialRollFactor;
            s.Velocity = new Vector3(dir.X * startV, 0f, dir.Y * startV);
        }

        bool jumped = false;
        bool leftGround = false;
        int ascendingWallStallTicks = 0;
        int maxSteps = (int)MathF.Ceiling(4.0f / dt);
        float minAllowedY = MathF.Min(portal.ToPos.Y, rwStart.Y) - 4.0f;
        var arc = new List<Vector3>(24);
        int arcStride = Math.Max(1, (int)MathF.Round(0.05f / dt));

        for (int step = 0; step < maxSteps; step++)
        {
            bool pressJump = false;
            SpeedMode stepMode = mode;
            Vector2 stepDir = dir;

            if (kind == JumpEdgeKind.Jump && !jumped && s.State == JumpState.Grounded)
            {
                float remain = Vector2.Dot(new Vector2(trigPt.X - s.Position.X, trigPt.Z - s.Position.Z), dir);
                float curSpdXZ = MathF.Sqrt(s.Velocity.X * s.Velocity.X + s.Velocity.Z * s.Velocity.Z);
                float trigLead = standDuringStartup ? 0.04f : MathF.Max(0.04f, curSpdXZ * dt * 0.50f);
                if (standDuringStartup || remain <= trigLead)
                {
                    pressJump = true;
                    jumped = true;
                }
            }
            else if (standDuringStartup && s.State == JumpState.Startup)
            {
                stepMode = SpeedMode.Stand;
                stepDir = Vector2.Zero;
            }

            var prevSt = s.State;
            var prevPos = s.Position;
            sim.Step(ref s, new MoveCommand(stepDir, stepMode, pressJump), dt, ctx.Scene.Collision);
            elapsedSec += dt;

            if (avoidGoal && ctx.Scene.Goal.ContainsPoint(s.Position, extraRadius: 0.25f))
                return false;

            if (!leftGround && s.State is (JumpState.Ascending or JumpState.Falling) &&
                prevSt is (JumpState.Grounded or JumpState.Startup or JumpState.Landing))
            {
                leftGround = true;
                liftoffSpeedXZ = s.LockedAirVelocityXZ.Length();
                liftoffPos = new Vector3(
                    s.Position.X - s.LockedAirVelocityXZ.X * s.AirTime,
                    s.TakeoffY,
                    s.Position.Z - s.LockedAirVelocityXZ.Y * s.AirTime);
                airTimeSec = s.AirTime;
                arc?.Add(liftoffPos);
            }
            else if (leftGround && s.State is (JumpState.Ascending or JumpState.Falling))
            {
                if (s.State == JumpState.Ascending && s.HitObstacleInAir && liftoffSpeedXZ > 2.0f && s.LockedAirVelocityXZ.Length() < liftoffSpeedXZ * 0.60f)
                    return false;
                if (s.State == JumpState.Ascending &&
                    liftoffSpeedXZ > 1.5f &&
                    portal.ToPos.Y > liftoffPos.Y + 0.35f &&
                    s.Position.Y < portal.ToPos.Y + 0.15f)
                {
                    float stepAdvXZ = (s.Position.X - prevPos.X) * dir.X + (s.Position.Z - prevPos.Z) * dir.Y;
                    if (stepAdvXZ < liftoffSpeedXZ * dt * 0.50f)
                    {
                        ascendingWallStallTicks++;
                        if (ascendingWallStallTicks >= 2)
                            return false;
                    }
                    else
                    {
                        ascendingWallStallTicks = 0;
                    }
                }
                airTimeSec = s.AirTime;
                if (arc != null && step % arcStride == 0)
                    arc.Add(s.Position);
            }

            if (s.Position.Y < minAllowedY)
                return false;

            if (leftGround && s.State is (JumpState.Grounded or JumpState.Landing))
            {
                // Reject mid-air wall-bounce accidental landings unless essentially dead-center on target
                float dToTargetXZ = HorizontalDist(s.Position, portal.ToPos);
                if (s.HitObstacleInAir && dToTargetXZ > 0.75f)
                    return false;

                bool onGoal = !avoidGoal &&
                              (portal.ToNodeId == ctx.GoalNodeId || ctx.GoalOverlapPlatforms.Contains(portal.ToPlatformId)) &&
                              ctx.Scene.Goal.ContainsPoint(s.Position, extraRadius: 0.25f);
                bool onTargetPlat = ctx.Surface.FindNearestNode(
                    s.Position, maxRadiusXZ: 0.90f, maxDeltaY: 0.65f, requiredPlatformId: portal.ToPlatformId) >= 0;

                if (!onTargetPlat && !onGoal)
                    return false;
                // Rejecting here lets the synthesizer try the next takeoff candidate of the same portal
                if (!onGoal && !LandsNearPortalTarget(ctx, portal, s.Position))
                    return false;

                landedPos = s.Position;
                if (!s.HitObstacleInAir && liftoffSpeedXZ > 0.25f)
                {
                    float exactAirT = HorizontalDist(liftoffPos, landedPos) / liftoffSpeedXZ;
                    if (exactAirT > 0.05f && exactAirT < 3.0f)
                        airTimeSec = exactAirT;
                }
                else
                {
                    float? analyticT = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(
                        landedPos.Y - liftoffPos.Y,
                        kind == JumpEdgeKind.DropOff ? 0f : FfxivPhysicsConstants.JumpInitialVelocity);
                    if (analyticT.HasValue && analyticT.Value > 0.05f)
                        airTimeSec = analyticT.Value;
                }
                if (arc != null)
                {
                    arc.Add(s.Position);
                    arcPoints = arc;
                }
                return true;
            }
        }

        return false;
    }

    private static Vector3 FindClampedWalkableLip(CollisionMesh mesh, Vector3 fromPos, Vector2 dir, float maxAdvance)
    {
        Vector3 best = fromPos;
        float lastY = fromPos.Y;
        const float step = 0.12f;

        for (float d = step; d <= maxAdvance; d += step)
        {
            Vector2 p = new Vector2(fromPos.X, fromPos.Z) + dir * d;
            if (!mesh.RaycastDown(p.X, lastY + FfxivPhysicsConstants.MaxStepHeight + 0.25f, p.Y, FfxivPhysicsConstants.MaxStepHeight * 2.0f + 0.45f, out RaycastHit hit, walkableOnly: true))
                break;
            if (MathF.Abs(hit.Point.Y - lastY) > FfxivPhysicsConstants.MaxStepHeight)
                break;
            if (mesh.Raycast(new Vector3(best.X, best.Y + 0.90f, best.Z), new Vector3(dir.X, 0f, dir.Y), step + 0.25f, out _, ignoreFlyThrough: true, walkableOnly: false))
                break;
            best = hit.Point;
            lastY = hit.Point.Y;
        }
        return best;
    }

    private static List<Vector3> TraceClampedWalkableRunway(CollisionMesh mesh, Vector3 lip, Vector2 backDir, float maxBack, float step)
    {
        var pts = new List<Vector3>(12) { lip };
        float lastY = lip.Y;
        for (float d = step; d <= maxBack; d += step)
        {
            Vector2 p = new Vector2(lip.X, lip.Z) + backDir * d;
            if (!mesh.RaycastDown(p.X, lastY + FfxivPhysicsConstants.MaxStepHeight + 0.25f, p.Y, FfxivPhysicsConstants.MaxStepHeight * 2.0f + 0.45f, out RaycastHit hit, walkableOnly: true))
                break;
            if (MathF.Abs(hit.Point.Y - lastY) > FfxivPhysicsConstants.MaxStepHeight)
                break;
            if (!SurfaceGraphBuilder.HasBodyWallClearance(hit.Point, mesh, radius: 0.36f, checkUpperWallSphere: true))
                break;
            pts.Add(hit.Point);
            lastY = hit.Point.Y;
        }
        return pts;
    }

    private static Vector3 PickClampedPointOnPlatform(
        ZeroBakeCourseContext ctx,
        int requiredPlatformId,
        List<Vector3> runwayPts,
        Vector3 lip,
        float distBack)
    {
        if (runwayPts.Count == 1 || distBack <= 0.01f)
            return runwayPts[0];

        int bestIdx = 0;
        float bestErr = MathF.Abs(distBack);
        for (int i = 1; i < runwayPts.Count; i++)
        {
            float d = HorizontalDist(lip, runwayPts[i]);
            float err = MathF.Abs(d - distBack);
            if (err < bestErr)
            {
                bestErr = err;
                bestIdx = i;
            }
        }

        // Walk back toward lip until the chosen point belongs to requiredPlatformId
        for (int i = bestIdx; i >= 0; i--)
        {
            if (ctx.Surface.FindNearestNode(runwayPts[i], maxRadiusXZ: 0.90f, maxDeltaY: 0.60f, requiredPlatformId: requiredPlatformId) >= 0)
                return runwayPts[i];
        }
        return runwayPts[0];
    }

    private static Vector3 PickClampedPointAtDist(List<Vector3> runwayPts, Vector3 lip, float distBack)
    {
        if (runwayPts.Count == 1 || distBack <= 0.01f)
            return runwayPts[0];

        Vector3 best = runwayPts[0];
        float bestErr = MathF.Abs(distBack);
        for (int i = 1; i < runwayPts.Count; i++)
        {
            float d = HorizontalDist(lip, runwayPts[i]);
            float err = MathF.Abs(d - distBack);
            if (err < bestErr)
            {
                bestErr = err;
                best = runwayPts[i];
            }
        }
        return best;
    }

    private static float MeasureDirectionalMargin(CollisionMesh mesh, Vector3 pos, Vector2 dir, float maxProbe)
    {
        const float step = 0.08f;
        float lastY = pos.Y;
        float safe = 0f;
        for (float d = step; d <= maxProbe; d += step)
        {
            Vector2 p = new Vector2(pos.X, pos.Z) + dir * d;
            if (!mesh.RaycastDown(p.X, lastY + 0.55f, p.Y, 1.15f, out RaycastHit hit, walkableOnly: true))
                break;
            if (MathF.Abs(hit.Point.Y - lastY) > FfxivPhysicsConstants.MaxStepHeight)
                break;
            safe = d;
            lastY = hit.Point.Y;
        }
        return safe;
    }

    private static float ResolveEffectiveSpeed(SpeedMode mode, MovementProfile profile, bool hasSprint, bool hasMoonspore)
    {
        if (mode == SpeedMode.Stand)
            return 0f;
        if (hasMoonspore && mode != SpeedMode.Walk)
            return FfxivPhysicsConstants.MoonsporeSpeed;
        if (hasSprint)
            return mode == SpeedMode.Walk ? FfxivPhysicsConstants.SprintWalkSpeed : FfxivPhysicsConstants.SprintSpeed;
        return CharacterPhysicsSimulator.GetSpeedValue(mode, profile, hasSprint: false);
    }

    private static List<Vector3> SampleUpdraftArcPoints(Vector3 start, Vector3 dest, int segments)
    {
        var pts = new List<Vector3>(segments + 1);
        for (int i = 0; i <= segments; i++)
            pts.Add(BallisticJumpPlanner.SampleUpdraftArc(start, dest, (float)i / segments));
        return pts;
    }

    private static Vector2 Rotate2D(Vector2 v, float angleRad)
    {
        float c = MathF.Cos(angleRad);
        float s = MathF.Sin(angleRad);
        return new Vector2(v.X * c - v.Y * s, v.X * s + v.Y * c);
    }

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));

    private static float DistPointToSegmentXZ(Vector3 p, Vector3 a, Vector3 b)
    {
        float abx = b.X - a.X;
        float abz = b.Z - a.Z;
        float abLenSq = abx * abx + abz * abz;
        if (abLenSq <= 1e-8f)
            return HorizontalDist(p, b);
        float t = Math.Clamp(((p.X - a.X) * abx + (p.Z - a.Z) * abz) / abLenSq, 0f, 1f);
        float dx = p.X - (a.X + abx * t);
        float dz = p.Z - (a.Z + abz * t);
        return MathF.Sqrt(dx * dx + dz * dz);
    }

    private static Vector2 HorizontalDir(Vector3 a, Vector3 b)
    {
        float dx = b.X - a.X;
        float dz = b.Z - a.Z;
        float len = MathF.Sqrt(dx * dx + dz * dz);
        return len > 1e-5f ? new Vector2(dx / len, dz / len) : Vector2.Zero;
    }
}
