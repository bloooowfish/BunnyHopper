using System;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Planning;

/// <summary>
/// Analytical inverse-ballistic velocity window solver and continuous directional Gaussian risk model E[T].
/// Replaces discrete EvalPartialRamp ladders, binary Sprint filter bypasses, and static runwayLen penalty staircases.
/// </summary>
public static class ContinuousJumpRiskModel
{
    public const float AutoPilotMaxFailureProb = 0.008f;  // 0.8% target max per-jump failure probability for AutoPilot
    public const float HumanGuideMaxFailureProb = 0.100f; // 10.0% target max per-jump failure probability for 3D Human Guide

    private const float SigmaAlignLong = 0.022f;
    private const float SigmaAlignLat = 0.025f;
    private const float SigmaTimingSec = 0.006f;
    private const float SigmaHeadingRad = 0.018f;
    private const float SigmaHavokMesh = 0.030f;

    private const float EffectiveTurnRateRadPerSec = 8.5f;
    private const float RmiWalkDownshiftLatencySec = 1.0f / 60.0f;

    public readonly record struct LandingEnvelope(
        bool IsValid,
        Vector3 LipOrigin,
        Vector3 NominalLanding,
        SpeedMode SelectedMode,
        float MinLiftoffSpeed,
        float TargetLiftoffSpeed,
        float MaxLiftoffSpeed,
        float RequiredRunwayLen,
        float StartupAdvance,
        float FlightTimeNom,
        float TargetDistXZ,
        float MarginFront,
        float MarginBack,
        float MarginLateral);

    public readonly record struct TargetLandingChord(
        bool IsValid,
        Vector3 FirstPos,
        Vector3 LastPos,
        Vector3 CenterPos,
        float MarginFront,
        float MarginBack,
        float MarginLateral);

    /// <summary>
    /// Scans the contiguous walkable target chord on targetPlatformId along axisDirXZ ONCE so callers
    /// can evaluate multiple candidate liftoff origins via O(1) SolveInverseBallisticFromChord.
    /// </summary>
    public static TargetLandingChord ScanTargetLandingChord(
        CollisionMesh mesh,
        SurfaceGraph graph,
        Vector3 refOrigin,
        Vector2 axisDirXZ,
        Vector3 approxTarget,
        int targetPlatformId)
    {
        float approxDist = Vector2.Dot(
            new Vector2(approxTarget.X - refOrigin.X, approxTarget.Z - refOrigin.Z),
            axisDirXZ);
        if (approxDist < 0.35f)
            return default;

        // Scan target chord [approxDist - 1.10y, approxDist + 1.10y] at 0.08y resolution and pick the
        // contiguous walkable span containing or closest to approxDist.
        float scanMin = MathF.Max(0.30f, approxDist - 1.10f);
        float scanMax = approxDist + 1.10f;
        const float step = 0.08f;

        bool inSpan = false;
        float curFirstD = 0f, curLastD = 0f, curYFirst = 0f, curYLast = 0f;
        float bestFirstD = float.NaN, bestLastD = float.NaN, bestYFirst = 0f, bestYLast = 0f;
        float bestSpanDist = float.PositiveInfinity;

        void CommitSpan()
        {
            if (!inSpan)
                return;
            inSpan = false;
            if (curLastD - curFirstD < 0.12f)
                return;
            float distToApprox;
            if (approxDist >= curFirstD && approxDist <= curLastD)
                distToApprox = 0f;
            else
                distToApprox = MathF.Min(MathF.Abs(approxDist - curFirstD), MathF.Abs(approxDist - curLastD));

            if (distToApprox < bestSpanDist ||
                (distToApprox == bestSpanDist && (curLastD - curFirstD) > (bestLastD - bestFirstD)))
            {
                bestSpanDist = distToApprox;
                bestFirstD = curFirstD;
                bestLastD = curLastD;
                bestYFirst = curYFirst;
                bestYLast = curYLast;
            }
        }

        for (float d = scanMin; d <= scanMax + 1e-4f; d += step)
        {
            float px = refOrigin.X + axisDirXZ.X * d;
            float pz = refOrigin.Z + axisDirXZ.Y * d;
            bool ok =
                mesh.RaycastDown(px, approxTarget.Y + 1.10f, pz, 2.20f, out RaycastHit hit, walkableOnly: true) &&
                graph.FindNearestNode(hit.Point, maxRadiusXZ: 0.45f, maxDeltaY: 0.40f, requiredPlatformId: targetPlatformId) >= 0 &&
                SurfaceGraphBuilder.HasBodyWallClearance(hit.Point, mesh, 0.285f, checkUpperWallSphere: true);

            if (ok)
            {
                if (!inSpan)
                {
                    inSpan = true;
                    curFirstD = d;
                    curYFirst = hit.Point.Y;
                }
                curLastD = d;
                curYLast = hit.Point.Y;
            }
            else
            {
                CommitSpan();
            }
        }
        CommitSpan();

        if (float.IsNaN(bestFirstD) || bestLastD - bestFirstD < 0.12f)
            return default;

        float dCenter = 0.5f * (bestFirstD + bestLastD);
        float yCenter = 0.5f * (bestYFirst + bestYLast);
        if (mesh.RaycastDown(refOrigin.X + axisDirXZ.X * dCenter, yCenter + 0.90f, refOrigin.Z + axisDirXZ.Y * dCenter, 1.80f, out RaycastHit centerHit, walkableOnly: true))
            yCenter = centerHit.Point.Y;

        Vector3 firstPos = new(refOrigin.X + axisDirXZ.X * bestFirstD, bestYFirst, refOrigin.Z + axisDirXZ.Y * bestFirstD);
        Vector3 lastPos = new(refOrigin.X + axisDirXZ.X * bestLastD, bestYLast, refOrigin.Z + axisDirXZ.Y * bestLastD);
        Vector3 nominalLand = new(refOrigin.X + axisDirXZ.X * dCenter, yCenter, refOrigin.Z + axisDirXZ.Y * dCenter);

        Vector2 perp = new(-axisDirXZ.Y, axisDirXZ.X);
        float latLeft = MeasureDirectionalMargin(mesh, nominalLand, -perp, maxScan: 0.85f);
        float latRight = MeasureDirectionalMargin(mesh, nominalLand, perp, maxScan: 0.85f);
        float marginLat = MathF.Min(latLeft, latRight);

        return new TargetLandingChord(
            IsValid: true,
            FirstPos: firstPos,
            LastPos: lastPos,
            CenterPos: nominalLand,
            MarginFront: MathF.Max(0.02f, dCenter - bestFirstD),
            MarginBack: MathF.Max(0.02f, bestLastD - dCenter),
            MarginLateral: marginLat);
    }

    /// <summary>
    /// Pure O(1) arithmetic inverse-ballistic velocity window solver against a pre-scanned TargetLandingChord.
    /// Zero raycasts, zero BVH traversals.
    /// </summary>
    public static LandingEnvelope SolveInverseBallisticFromChord(
        in TargetLandingChord chord,
        Vector3 lipOrigin,
        Vector2 axisDirXZ,
        MovementProfile profile = MovementProfile.Jog)
    {
        if (!chord.IsValid)
            return default;

        float dFirst = Vector2.Dot(new Vector2(chord.FirstPos.X - lipOrigin.X, chord.FirstPos.Z - lipOrigin.Z), axisDirXZ);
        float dCenter = Vector2.Dot(new Vector2(chord.CenterPos.X - lipOrigin.X, chord.CenterPos.Z - lipOrigin.Z), axisDirXZ);
        float dLast = Vector2.Dot(new Vector2(chord.LastPos.X - lipOrigin.X, chord.LastPos.Z - lipOrigin.Z), axisDirXZ);
        if (dCenter < 0.35f || dFirst <= 0.05f || dLast <= dFirst)
            return default;

        float ComputeEffDy(float targetY)
        {
            float dy = targetY - lipOrigin.Y;
            return dy > 1.25f ? MathF.Max(0.80f, dy - 0.28f) : MathF.Min(dy, FfxivPhysicsConstants.JumpMaxHeight - 0.015f);
        }

        float? tMin = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(ComputeEffDy(chord.FirstPos.Y));
        float? tNom = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(ComputeEffDy(chord.CenterPos.Y));
        float? tMax = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(ComputeEffDy(chord.LastPos.Y));
        if (!tMin.HasValue || !tNom.HasValue || !tMax.HasValue || tNom.Value <= 0.05f)
            return default;

        float maxCruise = CharacterPhysicsSimulator.GetBaseCruiseSpeed(profile);
        float walkCruise = CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Walk, profile);

        // Liftoff occurs at lipOrigin (after JumpStartupDelay), so airborne distance is purely v * T_air.
        float vStarApprox = dCenter / MathF.Max(0.05f, tNom.Value);
        if (vStarApprox > maxCruise + 0.15f)
            return default;

        SpeedMode mode = vStarApprox <= walkCruise ? SpeedMode.Walk : CharacterPhysicsSimulator.GetBaseCruiseSpeedMode(profile);
        float accel = mode == SpeedMode.Walk
            ? FfxivPhysicsConstants.WalkGroundAcceleration
            : FfxivPhysicsConstants.GroundAcceleration;
        float modeMax = CharacterPhysicsSimulator.GetSpeedValue(mode, profile);

        float vMin = dFirst / MathF.Max(0.05f, tMin.Value);
        float vMax = MathF.Min(modeMax, dLast / MathF.Max(0.05f, tMax.Value));
        if (vMin > modeMax + 0.10f || vMax < 0.15f)
            return default;

        float vTarget = Math.Clamp(0.5f * (MathF.Min(vMin, vMax) + vMax), 0f, modeMax);
        float tau = FfxivPhysicsConstants.JumpStartupDelay;
        float vTrig = MathF.Max(0f, vTarget - accel * tau);
        float reqRunway = accel > 0f ? (vTrig * vTrig) / (2f * accel) : 0f;
        float startupAdv = IntegrateAccelDistance(vTrig, modeMax, accel, tau);

        return new LandingEnvelope(
            IsValid: true,
            LipOrigin: lipOrigin,
            NominalLanding: chord.CenterPos,
            SelectedMode: mode,
            MinLiftoffSpeed: vMin,
            TargetLiftoffSpeed: vTarget,
            MaxLiftoffSpeed: vMax,
            RequiredRunwayLen: reqRunway,
            StartupAdvance: startupAdv,
            FlightTimeNom: tNom.Value,
            TargetDistXZ: dCenter,
            MarginFront: chord.MarginFront,
            MarginBack: chord.MarginBack,
            MarginLateral: chord.MarginLateral);
    }

    /// <summary>
    /// Solves the continuous liftoff speed window [v_min, v_max] from LipOrigin along axisDirXZ onto targetPlatformId.
    /// Automatically selects Walk (a=12 y/s^2) when v* &lt;= walkCruise and Jog/Run otherwise.
    /// Zero SpeedMode.Sprint fallback is permitted.
    /// </summary>
    public static LandingEnvelope SolveInverseBallisticWindow(
        CollisionMesh mesh,
        SurfaceGraph graph,
        Vector3 lipOrigin,
        Vector2 axisDirXZ,
        Vector3 approxTarget,
        int targetPlatformId,
        MovementProfile profile = MovementProfile.Jog)
    {
        var chord = ScanTargetLandingChord(mesh, graph, lipOrigin, axisDirXZ, approxTarget, targetPlatformId);
        return SolveInverseBallisticFromChord(in chord, lipOrigin, axisDirXZ, profile);
    }

    /// <summary>
    /// Measures true 4-direction walkable + upper-body-cleared margins around an actual simulated landing point.
    /// </summary>
    public static void MeasureLandingMargins(
        CollisionMesh mesh,
        SurfaceGraph graph,
        Vector3 landedPos,
        Vector2 axisDirXZ,
        int targetPlatformId,
        out float marginFront,
        out float marginBack,
        out float marginLat)
    {
        Vector2 perp = new(-axisDirXZ.Y, axisDirXZ.X);
        marginFront = MeasurePlatformDirectionalMargin(mesh, graph, landedPos, -axisDirXZ, targetPlatformId, maxScan: 0.85f);
        marginBack = MeasurePlatformDirectionalMargin(mesh, graph, landedPos, axisDirXZ, targetPlatformId, maxScan: 0.85f);
        float latLeft = MeasurePlatformDirectionalMargin(mesh, graph, landedPos, -perp, targetPlatformId, maxScan: 0.85f);
        float latRight = MeasurePlatformDirectionalMargin(mesh, graph, landedPos, perp, targetPlatformId, maxScan: 0.85f);
        marginLat = MathF.Min(latLeft, latRight);
    }

    /// <summary>
    /// Estimates fall recovery time (seconds) for a jump gap by probing terrain below the trajectory.
    /// Same-platform shallow drops recover quickly; void/abyss drops scale with progress from StartPosition.
    /// </summary>
    public static float EstimateFallRecoverySeconds(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        Vector3 lipOrigin,
        Vector3 landedPos)
    {
        float refY = MathF.Min(lipOrigin.Y, landedPos.Y);
        float probeTopY = refY + 0.25f;

        int samePlatHits = 0;
        float maxSameDropBelow = 0f;
        int courseHits = 0;
        float sumCourseDropBelow = 0f;

        ReadOnlySpan<float> probeFracs = [0.30f, 0.55f, 0.80f];
        for (int i = 0; i < probeFracs.Length; i++)
        {
            float u = probeFracs[i];
            float px = lipOrigin.X + (landedPos.X - lipOrigin.X) * u;
            float pz = lipOrigin.Z + (landedPos.Z - lipOrigin.Z) * u;

            if (!scene.Collision.RaycastDown(px, probeTopY, pz, 16.0f, out RaycastHit hit, walkableOnly: true))
                continue;

            int nid = graph.FindNearestNode(hit.Point, maxRadiusXZ: 0.8f, maxDeltaY: 0.6f);
            if (nid < 0)
                continue;

            float dropBelow = MathF.Max(0f, refY - hit.Point.Y);
            if (dropBelow <= 11.0f)
            {
                courseHits++;
                sumCourseDropBelow += dropBelow;
            }

            int hitPid = graph.Nodes[nid].PlatformId;
            if (dropBelow <= 3.5f && (hitPid == a.PlatformId || hitPid == b.PlatformId))
            {
                samePlatHits++;
                if (dropBelow > maxSameDropBelow)
                    maxSameDropBelow = dropBelow;
            }
        }

        if (samePlatHits == 3)
            return Math.Clamp(2.5f + 0.6f * maxSameDropBelow, 2.5f, 5.5f);

        if (courseHits >= 2)
        {
            float avgCourseDropBelow = sumCourseDropBelow / courseHits;
            return Math.Clamp(6.5f + 0.85f * avgCourseDropBelow, 7.0f, 16.0f);
        }

        float horizFromStart = PolylineGeometry.HorizontalDist(scene.StartPosition, a.Position);
        float climbFromStart = MathF.Max(0f, a.Position.Y - scene.StartPosition.Y);
        return Math.Clamp(8.0f + horizFromStart / 6.5f + climbFromStart * 0.85f, 14.0f, 65.0f);
    }

    /// <summary>
    /// Evaluates continuous failure probability P_fail and expected execution costs (in seconds)
    /// for both AutoPilot and HumanGuide objectives. Enforces soft/hard cap penalties above
    /// AutoPilotMaxFailureProb (0.8%) and HumanGuideMaxFailureProb (10.0%).
    /// </summary>
    public static (float FailureProb, float AutoCostSec, float GuideCostSec) EvaluateExpectedCosts(
        in LandingEnvelope env,
        float physicalSeconds,
        float courseProgressFraction = 0.5f,
        float? estimatedRecoverySeconds = null) =>
        EvaluateExpectedCosts(
            env.SelectedMode,
            env.TargetLiftoffSpeed,
            env.RequiredRunwayLen,
            env.FlightTimeNom,
            env.MarginFront,
            env.MarginBack,
            env.MarginLateral,
            physicalSeconds,
            supportsRolling: false,
            isDropOff: false,
            profile: MovementProfile.Jog,
            courseProgressFraction: courseProgressFraction,
            estimatedRecoverySeconds: estimatedRecoverySeconds);

    public static (float FailureProb, float AutoCostSec, float GuideCostSec) EvaluateExpectedCosts(
        SpeedMode mode,
        float targetLiftoffSpeed,
        float requiredRunwayLen,
        float flightTimeNom,
        float marginFront,
        float marginBack,
        float marginLat,
        float physicalSeconds,
        bool supportsRolling,
        bool isDropOff,
        MovementProfile profile = MovementProfile.Jog,
        float courseProgressFraction = 0.5f,
        float? estimatedRecoverySeconds = null)
    {
        float vCruise = CharacterPhysicsSimulator.GetSpeedValue(mode == SpeedMode.Stand ? SpeedMode.Walk : mode, profile);
        float accel = mode == SpeedMode.Walk
            ? FfxivPhysicsConstants.WalkGroundAcceleration
            : FfxivPhysicsConstants.GroundAcceleration;

        // Smooth acceleration saturation near cruise speed (continuous replacement for binary isPartialRamp)
        float u = vCruise > 1e-3f
            ? Math.Clamp((targetLiftoffSpeed - 0.88f * vCruise) / (0.12f * vCruise), 0f, 1f)
            : 1f;
        float smoothSat = u * u * (3f - 2f * u);
        float aEff = accel * (1f - smoothSat);

        float vTrig = MathF.Max(0f, targetLiftoffSpeed - accel * FfxivPhysicsConstants.JumpStartupDelay);
        float timingSensitivity = isDropOff
            ? 0.25f * vTrig
            : (mode == SpeedMode.Stand ? 0f : 0.35f * vTrig + aEff * flightTimeNom);

        float sigmaLong = MathF.Sqrt(
            SigmaAlignLong * SigmaAlignLong +
            (timingSensitivity * SigmaTimingSec) * (timingSensitivity * SigmaTimingSec) +
            SigmaHavokMesh * SigmaHavokMesh);

        float latDispersion = targetLiftoffSpeed * flightTimeNom * SigmaHeadingRad;
        float sigmaLat = MathF.Sqrt(
            SigmaAlignLat * SigmaAlignLat +
            latDispersion * latDispersion +
            SigmaHavokMesh * SigmaHavokMesh);

        float mFront = MathF.Max(0.02f, marginFront);
        float mBack = MathF.Max(0.02f, marginBack);
        float mLat = MathF.Max(0.02f, marginLat);

        float pLong = Math.Clamp(NormalCdf(mBack / sigmaLong) - NormalCdf(-mFront / sigmaLong), 0f, 1f);
        float pLat = Math.Clamp(2f * NormalCdf(mLat / sigmaLat) - 1f, 0f, 1f);
        float pFail = Math.Clamp(1f - pLong * pLat, 0f, 0.999f);

        float odds = pFail / MathF.Max(1e-4f, 1f - pFail);
        float autoRecoverPenalty;
        float effectiveAutoMaxFailProb;
        float autoRiskCapSlope;
        if (estimatedRecoverySeconds.HasValue)
        {
            autoRecoverPenalty = Math.Clamp(estimatedRecoverySeconds.Value, 2.5f, 65.0f);
            effectiveAutoMaxFailProb = autoRecoverPenalty <= 5.5f
                ? 0.016f
                : (autoRecoverPenalty >= 45.0f ? 0.005f : AutoPilotMaxFailureProb);
            autoRiskCapSlope = MathF.Max(24.0f, 0.75f * autoRecoverPenalty);
        }
        else
        {
            autoRecoverPenalty = 18.0f + 24.0f * Math.Clamp(courseProgressFraction, 0f, 1f);
            effectiveAutoMaxFailProb = AutoPilotMaxFailureProb;
            autoRiskCapSlope = 24.0f;
        }
        float guideRecoverPenalty = 9.0f;

        float minMargin = MathF.Min(MathF.Min(mFront, mBack), mLat);
        float deepJumpSettle = (!isDropOff && flightTimeNom > 0.72f)
            ? Math.Clamp((flightTimeNom - 0.72f) * 0.45f, 0f, 0.18f)
            : 0f;
        float nonRollingAlignCost = isDropOff ? 0.10f : 0.22f;
        float baseSettle = supportsRolling
            ? 0.04f
            : nonRollingAlignCost + deepJumpSettle + 0.18f * Math.Clamp(1f - minMargin / 0.38f, 0f, 1f);

        // Enforce effective auto max fail probability & HumanGuideMaxFailureProb (0.100) so risky shortcuts
        // never outrank slightly longer low-risk multi-stone sequences.
        float excessAutoRisk = MathF.Max(0f, pFail - effectiveAutoMaxFailProb);
        float autoRiskCapPenalty = excessAutoRisk > 0f ? excessAutoRisk * autoRiskCapSlope : 0f;

        float excessGuideRisk = MathF.Max(0f, pFail - HumanGuideMaxFailureProb);
        float guideRiskCapPenalty = excessGuideRisk > 0f ? excessGuideRisk * 14.0f : 0f;

        float autoCost = physicalSeconds + baseSettle + odds * autoRecoverPenalty + autoRiskCapPenalty;
        float humanMicroRunwayDiscomfort = (mode == SpeedMode.Stand || isDropOff)
            ? 0f
            : 0.25f * MathF.Exp(-MathF.Max(0f, requiredRunwayLen) / 0.06f);
        float guideCost = physicalSeconds + baseSettle + humanMicroRunwayDiscomfort + odds * guideRecoverPenalty + guideRiskCapPenalty;

        return (pFail, autoCost, guideCost);
    }

    /// <summary>
    /// Continuous momentum and heading transition cost T_trans(v_in, edge) in seconds.
    /// Models instantaneous 1-tick RMIWalk longitudinal speed downshift alongside real acceleration
    /// along the new heading axis when turning through angle theta.
    /// </summary>
    public static float ComputeMomentumTransitionSeconds(
        Vector2 incomingDirXZ,
        float incomingSpeed,
        in JumpManeuverContract nextJump,
        RouteObjectiveMode objective)
    {
        if (incomingSpeed <= 0.05f || incomingDirXZ.LengthSquared() < 1e-6f)
            return 0.08f;

        float cosTheta = Math.Clamp(Vector2.Dot(Vector2.Normalize(incomingDirXZ), nextJump.AxisDirXZ), -1f, 1f);
        float thetaRad = MathF.Acos(cosTheta);

        float accel = nextJump.Mode == SpeedMode.Walk
            ? FfxivPhysicsConstants.WalkGroundAcceleration
            : FfxivPhysicsConstants.GroundAcceleration;

        float vParallel = incomingSpeed * MathF.Max(0f, cosTheta);
        float vTrig = MathF.Max(0f, nextJump.TargetLiftoffSpeed - accel * FfxivPhysicsConstants.JumpStartupDelay);

        // Longitudinal speed reduction in FFXIV occurs in 1 RMIWalk tick; re-accelerating forward along
        // the new axis after a sharp turn requires (vTrig - vParallel) / accel seconds.
        float downshiftSec = vParallel > vTrig + 0.15f ? RmiWalkDownshiftLatencySec : 0f;
        float reaccelSec = accel > 0f && vTrig > vParallel ? (vTrig - vParallel) / accel : 0f;

        float turnWeight = objective == RouteObjectiveMode.HumanGuide ? 1.60f : 1.15f;
        float turnSec = turnWeight * (thetaRad / EffectiveTurnRateRadPerSec + reaccelSec) + downshiftSec;

        // Sharp reversal (> 100 deg) alignment penalty to prevent zigzag slab hopping (e.g., Nym 2-2 Case 2)
        float reversalPenalty = cosTheta < -0.15f ? (-0.15f - cosTheta) * 0.65f * turnWeight : 0f;

        float minMargin = MathF.Min(MathF.Min(nextJump.LandMarginFront, nextJump.LandMarginBack), nextJump.SafeLateralHalfWidth);
        float settleScale = 0.06f + 0.18f * Math.Clamp(1f - minMargin / 0.35f, 0f, 1f);
        float vPerp = incomingSpeed * MathF.Sin(thetaRad);
        float settleSec = settleScale * (1f - MathF.Exp(-(vPerp * vPerp) / 1.44f));

        return turnSec + reversalPenalty + settleSec;
    }

    public static float IntegrateAccelDistance(float v0, float vMax, float accel, float duration)
    {
        if (duration <= 0f || vMax <= 0f)
            return 0f;
        if (v0 >= vMax || accel <= 0f)
            return MathF.Min(v0, vMax) * duration;

        float tToSat = (vMax - v0) / accel;
        if (tToSat >= duration)
            return v0 * duration + 0.5f * accel * duration * duration;

        float dAccel = v0 * tToSat + 0.5f * accel * tToSat * tToSat;
        return dAccel + vMax * (duration - tToSat);
    }

    private static float MeasureDirectionalMargin(CollisionMesh mesh, Vector3 origin, Vector2 dirXZ, float maxScan)
    {
        const float step = 0.08f;
        float valid = 0.04f;
        for (float d = step; d <= maxScan + 1e-4f; d += step)
        {
            float px = origin.X + dirXZ.X * d;
            float pz = origin.Z + dirXZ.Y * d;
            if (!mesh.RaycastDown(px, origin.Y + 0.55f, pz, 1.15f, out RaycastHit hit, walkableOnly: true) ||
                MathF.Abs(hit.Point.Y - origin.Y) > 0.38f ||
                !SurfaceGraphBuilder.HasBodyWallClearance(hit.Point, mesh, 0.26f, checkUpperWallSphere: true))
            {
                break;
            }
            valid = d;
        }
        return valid;
    }

    private static float MeasurePlatformDirectionalMargin(
        CollisionMesh mesh,
        SurfaceGraph graph,
        Vector3 origin,
        Vector2 dirXZ,
        int targetPlatformId,
        float maxScan)
    {
        const float step = 0.08f;
        float valid = 0.04f;
        for (float d = step; d <= maxScan + 1e-4f; d += step)
        {
            float px = origin.X + dirXZ.X * d;
            float pz = origin.Z + dirXZ.Y * d;
            if (!mesh.RaycastDown(px, origin.Y + 0.55f, pz, 1.15f, out RaycastHit hit, walkableOnly: true) ||
                MathF.Abs(hit.Point.Y - origin.Y) > 0.38f ||
                !SurfaceGraphBuilder.HasBodyWallClearance(hit.Point, mesh, 0.26f, checkUpperWallSphere: true) ||
                graph.FindNearestNode(hit.Point, maxRadiusXZ: 0.55f, maxDeltaY: 0.45f, requiredPlatformId: targetPlatformId) < 0)
            {
                break;
            }
            valid = d;
        }
        return valid;
    }

    /// <summary>
    /// Abramowitz &amp; Stegun 7.1.26 fast normal CDF approximation (max error &lt; 1.5e-7).
    /// </summary>
    public static float NormalCdf(float x)
    {
        float z = MathF.Abs(x) * 0.70710678f;
        float t = 1.0f / (1.0f + 0.3275911f * z);
        float poly = (((((1.061405429f * t - 1.453152027f) * t) + 1.421413741f) * t - 0.284496736f) * t + 0.254829592f) * t;
        float erf = 1.0f - poly * MathF.Exp(-z * z);
        return 0.5f * (1.0f + (x >= 0f ? erf : -erf));
    }
}
