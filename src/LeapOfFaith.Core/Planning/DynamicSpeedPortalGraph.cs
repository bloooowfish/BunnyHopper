using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Core.Planning;

/// <summary>
/// Deterministic projection of a player's horizontal movement speed cap over future course time t >= 0,
/// accurately modeling Patch 7.2+ FFXIV mechanics:
///   - Normal Run (6.0 y/s, Walk 2.40 y/s) when neither Jog (4209) nor Sprint (50) is active
///   - Sprint (7.8 y/s, Walk 3.12 y/s) for 20.0s (60.0s cooldown), which automatically grants
///     permanent out-of-combat Jog (7.2 y/s, Walk 2.88 y/s) the instant Sprint expires!
///   - Sylphstep Moonspore Spurred (11.9 y/s, Status 3512) overriding normal speeds while active.
/// </summary>
public readonly record struct PlayerSpeedTimeline(
    bool HasJog,
    bool HasSprint,
    float SprintRemainingSec,
    bool CanUseSprint,
    float SprintCooldownRemainingSec,
    bool HasMoonspore = false,
    float MoonsporeRemainingSec = 0f,
    bool AllowAutonomousSprint = true)
{
    public const float SprintExpirySafetyBufferSec = 1.20f;

    public static PlayerSpeedTimeline DefaultJog => new(
        HasJog: true,
        HasSprint: false,
        SprintRemainingSec: 0f,
        CanUseSprint: false,
        SprintCooldownRemainingSec: 60f);

    public static PlayerSpeedTimeline FromLivePlayer(in LivePlayerSnapshot player, float fallbackCooldownRemSec = 0f, bool allowAutonomousSprint = true)
    {
        float sprintRem = player.HasSprint
            ? (player.SprintRemainingSec > 0.01f ? player.SprintRemainingSec : 10.0f)
            : 0f;
        float cdRem = player.CanUseSprint
            ? 0f
            : MathF.Max(player.SprintCooldownRemainingSec, fallbackCooldownRemSec);
        return new PlayerSpeedTimeline(
            player.HasJog,
            player.HasSprint,
            sprintRem,
            player.CanUseSprint,
            cdRem,
            player.HasMoonspore,
            player.MoonsporeRemainingSec,
            allowAutonomousSprint);
    }

    public float CurrentBaseCruiseSpeed
    {
        get
        {
            if (HasMoonspore && MoonsporeRemainingSec > 0.1f)
                return FfxivPhysicsConstants.MoonsporeSpeed;
            if (HasSprint && SprintRemainingSec > 0.05f)
                return FfxivPhysicsConstants.SprintSpeed;
            if (HasJog)
                return FfxivPhysicsConstants.JogSpeed;
            return FfxivPhysicsConstants.RunSpeed;
        }
    }

    /// <summary>
    /// Predicts the guaranteed available horizontal cruise speed at future elapsed time <paramref name="elapsedSec"/>
    /// from the start of the replanned route.
    /// </summary>
    public float PredictCruiseSpeedAt(
        float elapsedSec,
        out MovementProfile effectiveProfile,
        out bool sprintActive,
        out bool moonsporeActive)
    {
        float t = MathF.Max(0f, elapsedSec);

        if (HasMoonspore && t < MoonsporeRemainingSec - 0.50f)
        {
            effectiveProfile = HasJog || HasSprint ? MovementProfile.Jog : MovementProfile.Run;
            sprintActive = HasSprint && t < SprintRemainingSec - SprintExpirySafetyBufferSec;
            moonsporeActive = true;
            return FfxivPhysicsConstants.MoonsporeSpeed;
        }

        moonsporeActive = false;

        // Case 1: Currently in Sprint (Status 50). After SprintRemainingSec expires, permanent Jog (4209) is guaranteed!
        if (HasSprint)
        {
            if (t < SprintRemainingSec - SprintExpirySafetyBufferSec)
            {
                effectiveProfile = MovementProfile.Jog;
                sprintActive = true;
                return FfxivPhysicsConstants.SprintSpeed;
            }

            effectiveProfile = MovementProfile.Jog;
            sprintActive = false;
            return FfxivPhysicsConstants.JogSpeed;
        }

        // Case 2: Permanent Jog (Status 4209) already active.
        if (HasJog)
        {
            effectiveProfile = MovementProfile.Jog;
            sprintActive = false;
            return FfxivPhysicsConstants.JogSpeed;
        }

        // Case 3: Neither Jog nor Sprint active (Run = 6.0 y/s).
        // If autonomous Sprint bootstrap is enabled, we can fire Sprint as soon as cooldown reaches 0!
        if (AllowAutonomousSprint)
        {
            float sprintFireTime = CanUseSprint ? 0f : MathF.Max(0f, SprintCooldownRemainingSec);
            if (t >= sprintFireTime + 0.15f)
            {
                float inSprintElapsed = t - sprintFireTime;
                if (inSprintElapsed < FfxivPhysicsConstants.SprintDurationSec - SprintExpirySafetyBufferSec)
                {
                    effectiveProfile = MovementProfile.Jog;
                    sprintActive = true;
                    return FfxivPhysicsConstants.SprintSpeed;
                }

                // 20s Sprint finished -> permanent Jog (7.2 y/s) unlocked!
                effectiveProfile = MovementProfile.Jog;
                sprintActive = false;
                return FfxivPhysicsConstants.JogSpeed;
            }
        }

        effectiveProfile = MovementProfile.Run;
        sprintActive = false;
        return FfxivPhysicsConstants.RunSpeed;
    }

    public string DescribeActiveState()
    {
        if (HasMoonspore && MoonsporeRemainingSec > 0.05f)
            return $"Moonspore ({MoonsporeRemainingSec:F1}s)";
        if (HasSprint)
            return SprintRemainingSec > 0.05f
                ? $"Sprint 7.8y/s ({SprintRemainingSec:F1}s -> Jog)"
                : "Sprint 7.8y/s (-> Jog)";
        if (HasJog)
            return CanUseSprint ? "Jog 7.2y/s (Sprint Ready)" : $"Jog 7.2y/s (Sprint CD {SprintCooldownRemainingSec:F0}s)";
        return CanUseSprint
            ? "Run 6.0y/s (Sprint Ready -> Auto-Jog)"
            : $"Run 6.0y/s (No Jog, Sprint CD {SprintCooldownRemainingSec:F0}s)";
    }
}

/// <summary>
/// Evaluates and dynamically adapts jump maneuvers across Run (6.0 y/s), Jog (7.2 y/s), and Sprint (7.8 y/s)
/// without mutating immutable FFXIV physics constants. Prevents both Run short-falls and Sprint overshoots.
/// </summary>
public static class DynamicJumpAdapter
{
    private const float MinEdgeSafetyMarginXZ = 0.07f;

    public static bool IsJumpFeasibleAtCruiseSpeed(JumpEdge edge, float availableCruiseSpeed, bool sprintActive)
    {
        if (edge.Kind == JumpEdgeKind.Updraft)
            return true;
        if (edge.Speed == SpeedMode.Moonspore)
            return availableCruiseSpeed >= FfxivPhysicsConstants.MoonsporeSpeed - 0.25f;
        if (edge.Speed == SpeedMode.Sprint)
            return sprintActive && availableCruiseSpeed >= FfxivPhysicsConstants.SprintSpeed - 0.15f;
        if (edge.Speed == SpeedMode.Stand)
            return true;

        float flightTime = ResolveNominalFlightTime(edge);
        Vector3 lip = ResolveLipOrigin(edge);
        float lipToLandingXZ = HorizontalDist(lip, edge.LandingPoint);

        // True minimum horizontal speed needed from LipOrigin to clear the near landing margin safely
        float frontClearance = edge.LandMarginFront > 0.02f ? MathF.Min(edge.LandMarginFront * 0.65f, 0.42f) : 0.15f;
        float minRequiredDistFromLip = MathF.Max(0.10f, lipToLandingXZ - frontClearance);
        float geometricMinSpeed = flightTime > 0.05f ? minRequiredDistFromLip / flightTime : edge.MinLiftoffSpeed;
        float effectiveMinSpeed = edge.MinLiftoffSpeed > 0.15f
            ? MathF.Min(edge.MinLiftoffSpeed, geometricMinSpeed + 0.08f)
            : geometricMinSpeed;

        if (effectiveMinSpeed > availableCruiseSpeed - 0.06f)
            return false;

        // Under Sprint (7.8 y/s), verify we will not unavoidably overshoot a ultra-narrow platform
        if (sprintActive && edge.Kind == JumpEdgeKind.Jump && edge.Speed != SpeedMode.Walk)
        {
            float availRunway = HorizontalDist(edge.RunwayStart, lip);
            float walkCap = FfxivPhysicsConstants.SprintWalkSpeed; // 3.12 y/s
            bool canUseSprintWalk = effectiveMinSpeed <= walkCap - 0.06f;
            float maxSafeAirDist = lipToLandingXZ + MathF.Max(0.12f, edge.LandMarginBack * 0.70f);
            float sprintFullAirDist = FfxivPhysicsConstants.SprintSpeed * flightTime;
            float extraSetbackNeeded = MathF.Max(0f, sprintFullAirDist - maxSafeAirDist);
            // Either we have runway setback room, OR we can downshift to Sprint-Walk, OR we can partial-ramp from RunwayStart
            bool canSetback = availRunway >= extraSetbackNeeded + 0.12f;
            bool canPartialRamp = availRunway >= 0.04f && (edge.LandMarginFront + edge.LandMarginBack) >= 0.22f;
            if (!canUseSprintWalk && !canSetback && !canPartialRamp)
                return false;
        }

        return true;
    }

    /// <summary>
    /// Adapts a baked JumpEdge's TakeoffPoint and SpeedMode to the player's actual active speed state
    /// (Run 6.0, Jog 7.2, or Sprint 7.8) so the trajectory still lands centered on LandingPoint.
    /// </summary>
    public static JumpEdge AdaptEdgeForSpeed(
        JumpEdge edge,
        MovementProfile effectiveProfile,
        bool sprintActive,
        bool moonsporeActive)
    {
        if (edge.Kind == JumpEdgeKind.DropOff)
        {
            if (edge.Speed is SpeedMode.Stand or SpeedMode.Moonspore || moonsporeActive)
                return edge;

            if (sprintActive && edge.Speed != SpeedMode.Walk)
            {
                if (edge.Speed == SpeedMode.Sprint)
                    return edge;

                float dropFlight = ResolveNominalFlightTime(edge);
                Vector3 dropLip = ResolveLipOrigin(edge);
                float dropDistXZ = HorizontalDist(dropLip, edge.LandingPoint);
                float reqDropSpeed = edge.TargetLiftoffSpeed > 0.15f
                    ? edge.TargetLiftoffSpeed
                    : (dropFlight > 0.08f ? dropDistXZ / dropFlight : FfxivPhysicsConstants.JogSpeed);
                SpeedMode adaptedDropMode = reqDropSpeed <= FfxivPhysicsConstants.SprintWalkSpeed + 0.15f
                    ? SpeedMode.Walk
                    : SpeedMode.Sprint;
                float adaptedMax = adaptedDropMode == SpeedMode.Walk
                    ? FfxivPhysicsConstants.SprintWalkSpeed
                    : FfxivPhysicsConstants.SprintSpeed;
                float adaptedTarget = Math.Clamp(reqDropSpeed, 0.25f, adaptedMax);
                return CloneWithAdaptedTakeoff(
                    edge,
                    adaptedDropMode,
                    edge.TakeoffPoint,
                    adaptedTarget,
                    MathF.Max(adaptedTarget, adaptedMax),
                    edge.PhysicalSeconds);
            }

            if (effectiveProfile == MovementProfile.Jog && !sprintActive && edge.Speed == SpeedMode.Sprint)
            {
                float jogTarget = Math.Clamp(
                    edge.TargetLiftoffSpeed > 0.15f ? edge.TargetLiftoffSpeed : FfxivPhysicsConstants.JogSpeed,
                    0.25f,
                    FfxivPhysicsConstants.JogSpeed);
                return CloneWithAdaptedTakeoff(
                    edge,
                    SpeedMode.Jog,
                    edge.TakeoffPoint,
                    jogTarget,
                    FfxivPhysicsConstants.JogSpeed,
                    edge.PhysicalSeconds);
            }

            if (effectiveProfile == MovementProfile.Run && !sprintActive && edge.Speed == SpeedMode.Jog)
            {
                float runTarget = Math.Clamp(
                    edge.TargetLiftoffSpeed > 0.15f ? edge.TargetLiftoffSpeed : FfxivPhysicsConstants.RunSpeed,
                    0.25f,
                    FfxivPhysicsConstants.RunSpeed);
                return CloneWithAdaptedTakeoff(
                    edge,
                    SpeedMode.Run,
                    edge.TakeoffPoint,
                    runTarget,
                    FfxivPhysicsConstants.RunSpeed,
                    edge.PhysicalSeconds);
            }

            return edge;
        }

        if (edge.Kind != JumpEdgeKind.Jump ||
            edge.Speed is SpeedMode.Stand or SpeedMode.Moonspore ||
            moonsporeActive)
        {
            return edge;
        }

        // Standard Jog state with no Sprint active: baked Jog edge needs zero modification
        if (effectiveProfile == MovementProfile.Jog && !sprintActive && edge.Speed != SpeedMode.Sprint)
        {
            if (edge.Speed == SpeedMode.Walk && edge.TargetLiftoffSpeed > FfxivPhysicsConstants.JogWalkSpeed + 0.05f)
            {
                if (edge.MinLiftoffSpeed <= FfxivPhysicsConstants.JogWalkSpeed + 0.05f)
                {
                    return CloneWithAdaptedTakeoff(
                        edge,
                        SpeedMode.Walk,
                        edge.TakeoffPoint,
                        FfxivPhysicsConstants.JogWalkSpeed,
                        FfxivPhysicsConstants.JogWalkSpeed,
                        edge.PhysicalSeconds);
                }
                // Otherwise let execution continue so it can be restored as a Jog jump
            }
            else
            {
                return edge;
            }
        }
        if (effectiveProfile == MovementProfile.Run && !sprintActive && edge.Speed == SpeedMode.Run)
            return edge;
        if (sprintActive && edge.Speed == SpeedMode.Sprint)
            return edge;
        if (sprintActive &&
            edge.Speed == SpeedMode.Walk &&
            edge.TargetLiftoffSpeed > FfxivPhysicsConstants.JogWalkSpeed + 0.05f)
        {
            return edge;
        }

        float flightTime = ResolveNominalFlightTime(edge);
        if (flightTime <= 0.08f)
            return edge;

        Vector2 axis = new(MathF.Sin(edge.HeadingRad), MathF.Cos(edge.HeadingRad));
        Vector3 lip = ResolveLipOrigin(edge);
        float maxBackAlongAxis = MathF.Max(0f, Vector2.Dot(
            new Vector2(lip.X - edge.RunwayStart.X, lip.Z - edge.RunwayStart.Z),
            axis));
        float lipToLandXZ = HorizontalDist(lip, edge.LandingPoint);

        // 0. Jog restoration when Sprint expires on a pre-adapted SpeedMode.Sprint edge
        if (effectiveProfile == MovementProfile.Jog && !sprintActive && edge.Speed == SpeedMode.Sprint)
        {
            float jogCruise = FfxivPhysicsConstants.JogSpeed;
            float tauJ = FfxivPhysicsConstants.JumpStartupDelay;
            float accelJ = FfxivPhysicsConstants.GroundAcceleration;
            if (edge.MinLiftoffSpeed > jogCruise - 0.05f)
                return edge;
            float minJogV = MathF.Min(MathF.Max(0.5f, edge.MinLiftoffSpeed), jogCruise);
            float vTargetJ = Math.Clamp(lipToLandXZ / flightTime, minJogV, jogCruise);
            float vTrigJ = MathF.Max(0f, vTargetJ - accelJ * tauJ);
            float startupAdvJ = ContinuousJumpRiskModel.IntegrateAccelDistance(vTrigJ, jogCruise, accelJ, tauJ);
            float desiredUpstreamJ = Math.Clamp(
                MathF.Max(0f, vTargetJ * flightTime - lipToLandXZ) + startupAdvJ,
                MinEdgeSafetyMarginXZ,
                MathF.Max(MinEdgeSafetyMarginXZ, maxBackAlongAxis));
            Vector3 jogTakeoff = ProjectUpstreamPoint(lip, edge.RunwayStart, axis, desiredUpstreamJ);
            float jogPhysSec = (HorizontalDist(edge.RunwayStart, jogTakeoff) / jogCruise) + tauJ + flightTime;
            float jogMax = Math.Clamp((lipToLandXZ + edge.LandMarginBack * 0.65f) / flightTime, vTargetJ, jogCruise);
            return CloneWithAdaptedTakeoff(edge, SpeedMode.Jog, jogTakeoff, vTargetJ, jogMax, jogPhysSec);
        }

        // 1. Run Mode (6.0 y/s, Walk 2.40 y/s): shift TakeoffPoint closer to LipOrigin to compensate lower cruise speed
        if (effectiveProfile == MovementProfile.Run && !sprintActive)
        {
            if (edge.Speed == SpeedMode.Walk)
            {
                float reqSpd = edge.TargetLiftoffSpeed > 0.1f ? edge.TargetLiftoffSpeed : (lipToLandXZ / flightTime);
                if (reqSpd <= FfxivPhysicsConstants.WalkSpeed - 0.05f)
                    return edge;
            }

            float runCruise = FfxivPhysicsConstants.RunSpeed;
            float tau = FfxivPhysicsConstants.JumpStartupDelay;
            float accel = FfxivPhysicsConstants.GroundAcceleration;
            float vTarget = Math.Clamp(lipToLandXZ / flightTime, 0.5f, runCruise);
            float vTrig = MathF.Max(0f, vTarget - accel * tau);
            float startupAdv = ContinuousJumpRiskModel.IntegrateAccelDistance(vTrig, runCruise, accel, tau);

            // Desired liftoff offset upstream of LipOrigin so landing hits LandingPoint at Run speed:
            float airTravelAtRun = vTarget * flightTime;
            float desiredLiftoffUpstream = MathF.Max(0f, airTravelAtRun - lipToLandXZ);
            float desiredTriggerUpstream = Math.Clamp(
                desiredLiftoffUpstream + startupAdv,
                MinEdgeSafetyMarginXZ,
                MathF.Max(MinEdgeSafetyMarginXZ, maxBackAlongAxis));

            Vector3 newTakeoff = ProjectUpstreamPoint(lip, edge.RunwayStart, axis, desiredTriggerUpstream);
            float newPhysSec = (HorizontalDist(edge.RunwayStart, newTakeoff) / runCruise) + tau + flightTime;

            return CloneWithAdaptedTakeoff(
                edge,
                SpeedMode.Run,
                newTakeoff,
                vTarget,
                MathF.Min(edge.MaxLiftoffSpeed > 0f ? edge.MaxLiftoffSpeed : runCruise, runCruise),
                newPhysSec);
        }

        // 2. Sprint Active (7.8 y/s, SprintWalk 3.12 y/s): prevent overshooting Jog-baked landing pads!
        if (sprintActive)
        {
            float reqCenterSpeed = edge.TargetLiftoffSpeed > 0.15f
                ? edge.TargetLiftoffSpeed
                : (lipToLandXZ / flightTime);

            // Short jump (< 3.00 y/s): downshift cleanly to Walk (3.12 y/s under Sprint)
            float origUpstream = MathF.Max(0f, Vector2.Dot(
                new Vector2(lip.X - edge.TakeoffPoint.X, lip.Z - edge.TakeoffPoint.Z),
                axis));
            float wCruise = FfxivPhysicsConstants.SprintWalkSpeed;
            float wAccel = FfxivPhysicsConstants.WalkGroundAcceleration;
            float wTau = FfxivPhysicsConstants.JumpStartupDelay;
            float walkAccelDistNeeded = (reqCenterSpeed * reqCenterSpeed) / (2f * wAccel);
            bool walkCanReachSpeed = edge.Speed == SpeedMode.Walk ||
                                     reqCenterSpeed <= wAccel * wTau + 0.10f ||
                                     walkAccelDistNeeded <= maxBackAlongAxis + 0.03f;
            if ((edge.Speed == SpeedMode.Walk || reqCenterSpeed <= wCruise - 0.12f) && walkCanReachSpeed)
            {
                float vTrig = MathF.Max(0f, reqCenterSpeed - wAccel * wTau);
                float startupAdv = ContinuousJumpRiskModel.IntegrateAccelDistance(vTrig, wCruise, wAccel, wTau);
                float minPreservedUpstream = edge.Speed == SpeedMode.Walk
                    ? origUpstream + MathF.Max(0f, (wCruise - MathF.Max(0.5f, reqCenterSpeed)) * flightTime)
                    : (edge.LandingPoint.Y > lip.Y + 0.35f ? origUpstream : 0f);
                float desiredUpstream = Math.Clamp(
                    MathF.Max(MathF.Max(0f, reqCenterSpeed * flightTime - lipToLandXZ) + startupAdv, minPreservedUpstream),
                    MinEdgeSafetyMarginXZ,
                    MathF.Max(MinEdgeSafetyMarginXZ, maxBackAlongAxis));
                Vector3 walkTakeoff = ProjectUpstreamPoint(lip, edge.RunwayStart, axis, desiredUpstream);
                float physSec = (HorizontalDist(edge.RunwayStart, walkTakeoff) / wCruise) + wTau + flightTime;
                float walkMax = MathF.Min(
                    wCruise,
                    edge.MaxLiftoffSpeed > 0.05f ? MathF.Max(reqCenterSpeed, edge.MaxLiftoffSpeed) : wCruise);
                return CloneWithAdaptedTakeoff(edge, SpeedMode.Walk, walkTakeoff, reqCenterSpeed, walkMax, physSec);
            }

            // Jog jump executed while Sprint (7.8 y/s) is active:
            // Cruise-Speed-First rolling fast paths:
            //   (a) If target landing envelope already accepts SprintSpeed (7.80 y/s), roll straight through at SAME takeoff!
            //   (b) Else shift TakeoffPoint back along the validated flat runway by (7.80 - 7.20) * flightTime (~0.35..0.55y)!
            float sprintCruise = FfxivPhysicsConstants.SprintSpeed;
            float accelS = FfxivPhysicsConstants.GroundAcceleration;
            float tauS = FfxivPhysicsConstants.JumpStartupDelay;

            if (edge.SupportsRolling && edge.Speed == SpeedMode.Jog)
            {
                if (edge.MaxLiftoffSpeed >= sprintCruise - 0.05f)
                {
                    float samePhysSec = (HorizontalDist(edge.RunwayStart, edge.TakeoffPoint) / sprintCruise) + tauS + flightTime;
                    return CloneWithAdaptedTakeoff(
                        edge,
                        SpeedMode.Sprint,
                        edge.TakeoffPoint,
                        sprintCruise,
                        sprintCruise,
                        samePhysSec);
                }

                float jogRef = edge.TargetLiftoffSpeed > 0.15f ? edge.TargetLiftoffSpeed : FfxivPhysicsConstants.JogSpeed;
                float deltaBack = MathF.Max(0f, (sprintCruise - jogRef) * flightTime);
                float availBehindTakeoff = MathF.Max(0f, Vector2.Dot(
                    new Vector2(edge.TakeoffPoint.X - edge.RunwayStart.X, edge.TakeoffPoint.Z - edge.RunwayStart.Z),
                    axis));
                bool tightHighUphillCap = (edge.LandingPoint.Y - lip.Y) > 1.0f &&
                                          edge.MaxLiftoffSpeed <= FfxivPhysicsConstants.JogSpeed + 0.05f;
                bool safeForSprintSetback = !tightHighUphillCap;
                if (safeForSprintSetback && deltaBack > 0.01f && availBehindTakeoff >= deltaBack + 0.05f && MathF.Abs(edge.RunwayStart.Y - edge.TakeoffPoint.Y) <= 0.30f)
                {
                    Vector3 sprintRollTrig = ProjectUpstreamPoint(edge.TakeoffPoint, edge.RunwayStart, axis, deltaBack);
                    float rollPhysSec = (HorizontalDist(edge.RunwayStart, sprintRollTrig) / sprintCruise) + tauS + flightTime;
                    return CloneWithAdaptedTakeoff(
                        edge,
                        SpeedMode.Sprint,
                        sprintRollTrig,
                        sprintCruise,
                        sprintCruise,
                        rollPhysSec);
                }
            }

            float fullSprintAirDist = sprintCruise * flightTime;
            float extraBackNeeded = MathF.Max(0f, fullSprintAirDist - lipToLandXZ);
            float fullStartupAdv = sprintCruise * tauS;
            float idealTriggerUpstream = extraBackNeeded + fullStartupAdv;

            float vTrigSprint = MathF.Max(0f, sprintCruise - accelS * tauS);
            float walkBaseS = FfxivPhysicsConstants.JogWalkSpeed;
            float walkToSprintRamp = (!edge.SupportsRolling && vTrigSprint > walkBaseS)
                ? (vTrigSprint * vTrigSprint - walkBaseS * walkBaseS) / (2f * accelS)
                : 0f;
            bool safeForSprintSetbackC = (edge.LandingPoint.Y - lip.Y) <= 1.0f &&
                                         MathF.Abs(edge.TakeoffPoint.Y - lip.Y) <= 0.06f;
            if (safeForSprintSetbackC &&
                idealTriggerUpstream + walkToSprintRamp <= maxBackAlongAxis + 0.04f &&
                MathF.Abs(edge.RunwayStart.Y - lip.Y) <= 0.25f)
            {
                float clampedUpstream = Math.Clamp(idealTriggerUpstream, MinEdgeSafetyMarginXZ, MathF.Max(MinEdgeSafetyMarginXZ, maxBackAlongAxis));
                Vector3 sprintTakeoff = ProjectUpstreamPoint(lip, edge.RunwayStart, axis, clampedUpstream);
                float physSec = (HorizontalDist(edge.RunwayStart, sprintTakeoff) / sprintCruise) + tauS + flightTime;
                return CloneWithAdaptedTakeoff(
                    edge,
                    SpeedMode.Sprint,
                    sprintTakeoff,
                    sprintCruise,
                    sprintCruise,
                    physSec);
            }

            // Runway is shorter than full-Sprint setback or sloped: disable rolling entry so player accelerates
            // from rest over exact partial-ramp distance while preserving the validated RunwayStart and MaxLiftoffSpeed!
            float vTrigPartial = MathF.Max(0f, reqCenterSpeed - accelS * tauS);
            float startupAdvPartial = ContinuousJumpRiskModel.IntegrateAccelDistance(vTrigPartial, sprintCruise, accelS, tauS);
            float minUphillUpstream = edge.LandingPoint.Y > lip.Y + 0.35f ? origUpstream : 0f;
            float trigUpstream = Math.Clamp(
                MathF.Max(startupAdvPartial, minUphillUpstream),
                MinEdgeSafetyMarginXZ,
                MathF.Max(MinEdgeSafetyMarginXZ, maxBackAlongAxis));
            Vector3 partialTakeoff = ProjectUpstreamPoint(lip, edge.RunwayStart, axis, trigUpstream);

            float cleanPartialMin = edge.MinLiftoffSpeed > 0.05f
                ? MathF.Min(edge.MinLiftoffSpeed, reqCenterSpeed)
                : reqCenterSpeed;
            float origMax = edge.MaxLiftoffSpeed > 0.05f
                ? MathF.Max(edge.MaxLiftoffSpeed, reqCenterSpeed)
                : Math.Clamp((lipToLandXZ + edge.LandMarginBack * 0.60f) / flightTime, reqCenterSpeed, sprintCruise);
            return new JumpEdge
            {
                FromNodeId = edge.FromNodeId,
                ToNodeId = edge.ToNodeId,
                Kind = edge.Kind,
                Speed = edge.Speed == SpeedMode.Walk ? SpeedMode.Walk : SpeedMode.Sprint,
                RunwayStart = edge.RunwayStart,
                TakeoffPoint = partialTakeoff,
                LandingPoint = edge.LandingPoint,
                HeadingRad = edge.HeadingRad,
                Cost = edge.Cost,
                ArcPoints = edge.ArcPoints,
                StandDuringStartup = edge.StandDuringStartup,
                SupportsRolling = false, // Force controlled partial ramp so 7.8 y/s rolling entry doesn't overshoot!
                RequiresPrecisionAlign = true,
                PhysicalSeconds = edge.PhysicalSeconds,
                GuideCost = edge.GuideCost,
                FailureProbability = edge.FailureProbability,
                TargetLiftoffSpeed = reqCenterSpeed,
                MinLiftoffSpeed = cleanPartialMin,
                MaxLiftoffSpeed = MathF.Max(cleanPartialMin, origMax),
                FlightTimeNom = flightTime,
                LandMarginFront = edge.LandMarginFront,
                LandMarginBack = edge.LandMarginBack,
                SafeLateralHalfWidth = edge.SafeLateralHalfWidth,
                LipOrigin = lip
            };
        }

        return edge;
    }

    internal static float ResolveNominalFlightTime(JumpEdge edge)
    {
        if (edge.FlightTimeNom > 0.05f)
        {
            if (edge.Kind == JumpEdgeKind.Jump &&
                edge.Speed != SpeedMode.Sprint &&
                edge.TargetLiftoffSpeed >= 6.80f)
            {
                float lipToLand = HorizontalDist(ResolveLipOrigin(edge), edge.LandingPoint);
                if (lipToLand >= 2.50f && edge.TargetLiftoffSpeed * edge.FlightTimeNom > lipToLand + 0.15f)
                    return lipToLand / edge.TargetLiftoffSpeed;
            }
            return edge.FlightTimeNom;
        }
        float dy = edge.LandingPoint.Y - edge.TakeoffPoint.Y;
        float effDy = MathF.Min(dy, FfxivPhysicsConstants.JumpMaxHeight - 0.02f);
        return FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(effDy) ?? 0.68f;
    }

    internal static Vector3 ResolveLipOrigin(JumpEdge edge) =>
        edge.LipOrigin != default ? edge.LipOrigin : edge.TakeoffPoint;

    private static Vector3 ProjectUpstreamPoint(Vector3 lip, Vector3 runwayStart, Vector2 axis, float upstreamDist)
    {
        float totalLen = HorizontalDist(runwayStart, lip);
        float t = totalLen > 1e-4f ? Math.Clamp(upstreamDist / totalLen, 0f, 1f) : 0f;
        float y = lip.Y + (runwayStart.Y - lip.Y) * t;
        return new Vector3(lip.X - axis.X * upstreamDist, y, lip.Z - axis.Y * upstreamDist);
    }

    private static JumpEdge CloneWithAdaptedTakeoff(
        JumpEdge src,
        SpeedMode mode,
        Vector3 newTakeoff,
        float targetSpd,
        float maxSpd,
        float physSec)
    {
        float cleanMin = src.MinLiftoffSpeed > 0.05f ? MathF.Min(src.MinLiftoffSpeed, targetSpd) : src.MinLiftoffSpeed;
        float cleanMax = MathF.Max(MathF.Max(cleanMin, targetSpd), maxSpd);
        return new JumpEdge
        {
            FromNodeId = src.FromNodeId,
            ToNodeId = src.ToNodeId,
            Kind = src.Kind,
            Speed = mode,
            RunwayStart = src.RunwayStart,
            TakeoffPoint = newTakeoff,
            LandingPoint = src.LandingPoint,
            HeadingRad = src.HeadingRad,
            Cost = src.Cost,
            ArcPoints = src.ArcPoints,
            StandDuringStartup = src.StandDuringStartup,
            SupportsRolling = src.SupportsRolling,
            RequiresPrecisionAlign = src.RequiresPrecisionAlign,
            PhysicalSeconds = physSec,
            GuideCost = src.GuideCost,
            FailureProbability = src.FailureProbability,
            TargetLiftoffSpeed = Math.Clamp(targetSpd, cleanMin, cleanMax),
            MinLiftoffSpeed = cleanMin,
            MaxLiftoffSpeed = cleanMax,
            FlightTimeNom = ResolveNominalFlightTime(src),
            LandMarginFront = src.LandMarginFront,
            LandMarginBack = src.LandMarginBack,
            SafeLateralHalfWidth = src.SafeLateralHalfWidth,
            LipOrigin = ResolveLipOrigin(src)
        };
    }

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        PolylineGeometry.HorizontalDist(a, b);
}

/// <summary>
/// Real-time autonomous Sprint decision advisor:
///   1) Bootstraps permanent Jog (4209) whenever the player lacks Jog and Sprint is off cooldown on a safe segment.
///   2) Opportunistically triggers Sprint on long straight/uphill walks (>= 9.0y) to save travel time safely.
///   3) Holds jump runway initiation for <= 1.20s when Sprint is about to expire so speed doesn't drop mid-stride.
/// </summary>
public static class AutonomousSprintAdvisor
{
    public const float MinStraightWalkForOpportunisticSprint = 9.0f;
    public const float MinSafeBootstrapWalkRemaining = 1.8f;

    public static bool ShouldTriggerAutonomousSprint(
        in LivePlayerSnapshot player,
        PlannedRoute? route,
        int activeSegIdx,
        int activeWpIdx,
        bool enableAutonomousSprint)
    {
        if (!enableAutonomousSprint ||
            player.HasSprint ||
            player.HasMoonspore ||
            !player.CanUseSprint ||
            player.State != JumpState.Grounded ||
            player.BetweenAreas ||
            player.OccupiedInEvent ||
            route == null ||
            activeSegIdx < 0 ||
            activeSegIdx >= route.Segments.Count)
        {
            return false;
        }

        var seg = route.Segments[activeSegIdx];

        // Priority 1: Player does NOT have permanent Jog (4209) -> bootstrap Sprint (20s -> permanent Jog)!
        if (!player.HasJog)
        {
            if (seg.Kind == RouteSegmentKind.Walk)
            {
                float remWalk = ComputeRemainingWalkDistance(seg, activeWpIdx, player.Position);
                // Safe to bootstrap immediately if we have >= 1.8y walk OR the next jump is feasible under Sprint
                if (remWalk >= MinSafeBootstrapWalkRemaining)
                    return true;

                if (activeSegIdx + 1 < route.Segments.Count &&
                    route.Segments[activeSegIdx + 1].Maneuver is { } nextM &&
                    DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(nextM, FfxivPhysicsConstants.SprintSpeed, sprintActive: true))
                {
                    return true;
                }

                // Also safe if no jump follows immediately (e.g. final Goal walk)
                if (activeSegIdx + 1 >= route.Segments.Count)
                    return true;
            }
            else if (seg.Maneuver is { } curM &&
                     DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(curM, FfxivPhysicsConstants.SprintSpeed, sprintActive: true))
            {
                return true;
            }

            return false;
        }

        // Priority 1.5: Planned SpeedMode.Sprint shortcut maneuver (current jump or imminent next jump)
        if (seg.Maneuver is { Speed: SpeedMode.Sprint } sprintManeuver &&
            PolylineGeometry.HorizontalDist(player.Position, sprintManeuver.RunwayStart) <= 2.5f)
        {
            return true;
        }
        if (seg.Kind == RouteSegmentKind.Walk &&
            activeSegIdx + 1 < route.Segments.Count &&
            route.Segments[activeSegIdx + 1].Maneuver is { Speed: SpeedMode.Sprint } &&
            ComputeRemainingWalkDistance(seg, activeWpIdx, player.Position) <= 3.5f)
        {
            return true;
        }

        // Priority 2: Player already has Jog -> use Sprint opportunistically on long verified Walk straightaways
        if (seg.Kind == RouteSegmentKind.Walk)
        {
            float remWalk = ComputeRemainingWalkDistance(seg, activeWpIdx, player.Position);
            if (remWalk >= MinStraightWalkForOpportunisticSprint)
            {
                if (activeSegIdx == route.Segments.Count - 1)
                    return true;

                // Scan forward across the entire 20.5s Sprint window so we never trigger an unplanned
                // Sprint right before narrow spiral tower planks, precision hops, or tiny pillar walks.
                float horizonSec = remWalk / FfxivPhysicsConstants.SprintSpeed;
                for (int s = activeSegIdx + 1; s < route.Segments.Count && horizonSec < 20.5f; s++)
                {
                    var futSeg = route.Segments[s];
                    if (futSeg.Kind == RouteSegmentKind.Updraft)
                        break;

                    if (futSeg.Maneuver is { } futM)
                    {
                        if (futM.RequiresPrecisionAlign ||
                            futM.StandDuringStartup ||
                            futM.Speed is SpeedMode.Walk or SpeedMode.Stand ||
                            futM.SafeLateralHalfWidth < 0.42f ||
                            futM.LandMarginBack < 0.40f ||
                            !DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(futM, FfxivPhysicsConstants.SprintSpeed, sprintActive: true))
                        {
                            return false;
                        }
                    }

                    if (futSeg.Kind == RouteSegmentKind.Walk)
                    {
                        float walkLen = 0f;
                        for (int wi = 0; wi + 1 < futSeg.Waypoints.Count; wi++)
                            walkLen += Vector3.Distance(futSeg.Waypoints[wi], futSeg.Waypoints[wi + 1]);
                        if (walkLen < 1.6f)
                            return false;
                    }

                    horizonSec += MathF.Max(0.25f, futSeg.EstimatedSeconds);
                }

                return true;
            }
        }

        return false;
    }

    public static bool ShouldHoldBeforeJumpForSprintExpiry(in LivePlayerSnapshot player, JumpEdge maneuver, float distToTakeoffXZ = 0f)
    {
        if (!player.HasSprint || player.SprintRemainingSec <= 0.01f)
            return false;
        if (maneuver.Kind != JumpEdgeKind.Jump || maneuver.Speed == SpeedMode.Stand)
            return false;

        // If Sprint survives cleanly through liftoff, airborne speed is locked in - never freeze!
        float estTimeToLiftoff = MathF.Max(0f, distToTakeoffXZ) / FfxivPhysicsConstants.SprintSpeed +
                                 FfxivPhysicsConstants.JumpStartupDelay + 0.08f;
        if (player.SprintRemainingSec >= estTimeToLiftoff + 0.12f)
            return false;

        // If standard Jog (7.20 y/s) already lands safely with healthy rear margin, dropping from
        // Sprint -> Jog mid-runway is harmless - keep running instead of freezing at v=0!
        if (maneuver.Speed != SpeedMode.Sprint &&
            maneuver.MinLiftoffSpeed <= FfxivPhysicsConstants.JogSpeed - 0.10f &&
            maneuver.LandMarginBack >= 0.30f)
        {
            return false;
        }

        // Only hold briefly (<= 0.55s) when Sprint would genuinely expire mid-runway on a tight/Sprint jump.
        return player.SprintRemainingSec <= 0.55f;
    }

    private static float ComputeRemainingWalkDistance(RouteSegment walkSeg, int wpIdx, Vector3 playerPos)
    {
        if (walkSeg.Waypoints.Count == 0)
            return 0f;
        int idx = Math.Clamp(wpIdx, 0, walkSeg.Waypoints.Count - 1);
        float dist = Vector3.Distance(playerPos, walkSeg.Waypoints[idx]);
        for (int i = idx; i + 1 < walkSeg.Waypoints.Count; i++)
            dist += Vector3.Distance(walkSeg.Waypoints[i], walkSeg.Waypoints[i + 1]);
        return dist;
    }
}

/// <summary>
/// Session-scoped failed maneuver blacklist so live Havok pre-takeoff mismatches (> 0.16y)
/// or repeated liftoff/landing failures force the dynamic route solver onto alternative paths
/// instead of infinitely re-selecting the same static edge every 1.5s.
/// </summary>
public sealed class FailedManeuverBlacklist
{
    public const string FallReason = "RespawnAfterFall";

    private readonly List<(Vector3 Takeoff, Vector3 Landing, int Count, string Reason)> _entries = [];

    public int Count => _entries.Count;

    public void Clear() => _entries.Clear();

    public FailedManeuverBlacklist Clone()
    {
        var copy = new FailedManeuverBlacklist();
        copy._entries.AddRange(_entries);
        return copy;
    }

    public int RemoveByReason(string reason)
    {
        int removed = 0;
        for (int i = _entries.Count - 1; i >= 0; i--)
        {
            if (string.Equals(_entries[i].Reason, reason, StringComparison.OrdinalIgnoreCase))
            {
                _entries.RemoveAt(i);
                removed++;
            }
        }
        return removed;
    }

    public void RegisterFailure(Vector3 takeoff, Vector3 landing, string reason = "Failed")
    {
        for (int i = 0; i < _entries.Count; i++)
        {
            var e = _entries[i];
            if (Vector3.DistanceSquared(e.Takeoff, takeoff) <= 0.65f * 0.65f &&
                Vector3.DistanceSquared(e.Landing, landing) <= 0.85f * 0.85f)
            {
                _entries[i] = (e.Takeoff, e.Landing, e.Count + 1, reason);
                return;
            }
        }

        _entries.Add((takeoff, landing, 1, reason));
    }

    public int RemoveSoftExecutionFailures()
    {
        int removed = 0;
        for (int i = _entries.Count - 1; i >= 0; i--)
        {
            if (string.Equals(_entries[i].Reason, "ClosedLoopAbort2x", StringComparison.OrdinalIgnoreCase) ||
                string.Equals(_entries[i].Reason, "RepeatedLandingDrift2x", StringComparison.OrdinalIgnoreCase))
            {
                _entries.RemoveAt(i);
                removed++;
            }
        }
        return removed;
    }

    public bool IsHardSpeedMismatch(JumpEdge edge)
    {
        for (int i = 0; i < _entries.Count; i++)
        {
            var e = _entries[i];
            if (string.Equals(e.Reason, "RequiresJogWhileInRun", StringComparison.OrdinalIgnoreCase) &&
                Vector3.DistanceSquared(e.Takeoff, edge.TakeoffPoint) <= 0.65f * 0.65f &&
                Vector3.DistanceSquared(e.Landing, edge.LandingPoint) <= 0.85f * 0.85f)
            {
                return true;
            }
        }
        return false;
    }

    public bool IsBlacklisted(JumpEdge edge) =>
        GetFailureCount(edge.TakeoffPoint, edge.LandingPoint) > 0;

    public int GetFailureCount(Vector3 takeoff, Vector3 landing)
    {
        for (int i = 0; i < _entries.Count; i++)
        {
            var e = _entries[i];
            // A real fall rules out every sibling portal of the same small cap pair, not just the exact takeoff point
            bool fell = string.Equals(e.Reason, FallReason, StringComparison.OrdinalIgnoreCase);
            float takeoffR = fell ? 1.25f : 0.65f;
            float landingR = fell ? 1.25f : 0.85f;
            if (Vector3.DistanceSquared(e.Takeoff, takeoff) <= takeoffR * takeoffR &&
                Vector3.DistanceSquared(e.Landing, landing) <= landingR * landingR)
            {
                return e.Count;
            }
        }
        return 0;
    }
}

/// <summary>
/// Unified compact Portal-Waypoint Graph supporting sub-millisecond (< 0.8ms) real-time route
/// recalculation from ANY player position and ANY movement speed state (Run 6.0 / Jog 7.2 / Sprint 7.8 -> Jog).
///
/// Unifies primary trophy routing and off-route fall recovery onto a single surface-verified graph:
///   - Eliminates POI-seam 180-deg U-turns via 4-quadrant heading state continuity.
///   - Eliminates void-crossing Euclidean recovery chords by allowing only verified walk polylines.
///   - Dynamically filters/adapts jump edges to the player's time-varying speed cap and active blacklist.
/// </summary>
public sealed class CoarsenedPortalGraph
{
    public const int HeadingQuadrants = 4;

    public sealed record PortalNode(
        int Id,
        Vector3 Position,
        int ZoneId,
        int PoiIndex); // -1 = intermediate portal, 0 = Start, 1..N = Trophy slot+1, N+1 = Goal

    public sealed record PortalEdge(
        int FromId,
        int ToId,
        bool IsJump,
        float WalkDistance,
        IReadOnlyList<Vector3> WalkWaypoints,
        JumpEdge? Jump,
        int EntryQuadrant,
        int ExitQuadrant);

    private readonly List<PortalNode> _nodes;
    private readonly List<List<PortalEdge>> _adj;
    private readonly Dictionary<int, List<int>> _poiNodes;
    private readonly IReadOnlyList<MacroPoiSlot> _slots;
    private readonly Vector3 _startPos;
    private readonly Vector3 _goalFloorPos;
    private readonly int _goalPoiIndex;

    public IReadOnlyList<PortalNode> Nodes => _nodes;
    public int TotalEdgeCount { get; }

    private CoarsenedPortalGraph(
        List<PortalNode> nodes,
        List<List<PortalEdge>> adj,
        Dictionary<int, List<int>> poiNodes,
        IReadOnlyList<MacroPoiSlot> slots,
        Vector3 startPos,
        Vector3 goalFloorPos,
        int goalPoiIndex)
    {
        _nodes = nodes;
        _adj = adj;
        _poiNodes = poiNodes;
        _slots = slots;
        _startPos = startPos;
        _goalFloorPos = goalFloorPos;
        _goalPoiIndex = goalPoiIndex;
        int ec = 0;
        for (int i = 0; i < adj.Count; i++)
            ec += adj[i].Count;
        TotalEdgeCount = ec;
    }

    /// <summary>
    /// Zero-rebake constructor: synthesizes a surface-safe, heading-aware CoarsenedPortalGraph directly
    /// from an existing MacroPoiTable (v5 archive compatible), merging all verified leg polylines and
    /// sub-cluster recovery polylines while rejecting unvalidated void-crossing chords.
    /// </summary>
    public static CoarsenedPortalGraph BuildFromMacroTable(MacroPoiTable table)
    {
        var nodes = new List<PortalNode>(1024);
        var adj = new List<List<PortalEdge>>(1024);
        var poiNodes = new Dictionary<int, List<int>>();
        var spatialBuckets = new Dictionary<(int gx, int gy, int gz), List<int>>(1024);

        int AssignZone(Vector3 pos)
        {
            int bestZ = -1;
            float bestScore = float.MaxValue;
            for (int i = 0; i < table.RecoveryNodes.Count; i++)
            {
                var rn = table.RecoveryNodes[i];
                if (pos.Y < rn.MinY - 0.90f || pos.Y > rn.MaxY + 1.15f)
                    continue;
                float dx = pos.X - rn.Center[0];
                float dz = pos.Z - rn.Center[2];
                float dXZ = MathF.Sqrt(dx * dx + dz * dz);
                if (dXZ > rn.RadiusXZ + 1.35f)
                    continue;
                if (dXZ < bestScore)
                {
                    bestScore = dXZ;
                    bestZ = rn.PlatformId;
                }
            }
            return bestZ;
        }

        int DetectPoi(Vector3 pos)
        {
            if (HorizontalDist(pos, table.StartVec) <= 0.95f && MathF.Abs(pos.Y - table.StartVec.Y) <= 0.95f)
                return 0;
            if (HorizontalDist(pos, table.GoalFloorVec) <= 1.65f && MathF.Abs(pos.Y - table.GoalFloorVec.Y) <= 1.20f)
                return table.GoalPoiIndex;
            for (int s = 0; s < table.Slots.Count; s++)
            {
                Vector3 sp = table.Slots[s].PositionVec;
                if (HorizontalDist(pos, sp) <= 1.35f && MathF.Abs(pos.Y - sp.Y) <= 1.45f)
                    return s + 1;
            }
            return -1;
        }

        void RegisterPoiNode(int poi, int nodeId)
        {
            if (poi < 0)
                return;
            if (!poiNodes.TryGetValue(poi, out var list))
            {
                list = [];
                poiNodes[poi] = list;
            }
            if (!list.Contains(nodeId))
                list.Add(nodeId);
        }

        int GetOrAddNode(Vector3 pos, int explicitPoi = -1, int explicitZone = -2)
        {
            var cell = ((int)MathF.Floor(pos.X / 0.45f), (int)MathF.Floor(pos.Y / 0.60f), (int)MathF.Floor(pos.Z / 0.45f));
            for (int dx = -1; dx <= 1; dx++)
            {
                for (int dy = -1; dy <= 1; dy++)
                {
                    for (int dz = -1; dz <= 1; dz++)
                    {
                        if (!spatialBuckets.TryGetValue((cell.Item1 + dx, cell.Item2 + dy, cell.Item3 + dz), out var bucket))
                            continue;
                        for (int i = 0; i < bucket.Count; i++)
                        {
                            int candId = bucket[i];
                            var cand = nodes[candId];
                            if (HorizontalDist(cand.Position, pos) <= 0.34f && MathF.Abs(cand.Position.Y - pos.Y) <= 0.38f)
                            {
                                if (explicitPoi >= 0 && cand.PoiIndex < 0)
                                {
                                    nodes[candId] = cand with { PoiIndex = explicitPoi };
                                    RegisterPoiNode(explicitPoi, candId);
                                }
                                else if (explicitPoi >= 0)
                                {
                                    RegisterPoiNode(explicitPoi, candId);
                                }
                                return candId;
                            }
                        }
                    }
                }
            }

            int poi = explicitPoi >= 0 ? explicitPoi : DetectPoi(pos);
            int zone = explicitZone != -2 ? explicitZone : AssignZone(pos);
            int newId = nodes.Count;
            nodes.Add(new PortalNode(newId, pos, zone, poi));
            adj.Add([]);
            if (!spatialBuckets.TryGetValue(cell, out var list))
            {
                list = [];
                spatialBuckets[cell] = list;
            }
            list.Add(newId);
            RegisterPoiNode(poi, newId);
            return newId;
        }

        void AddWalkPolylineEdge(IReadOnlyList<Vector3> pts, int fromPoi = -1, int toPoi = -1, bool bidirectional = true)
        {
            if (pts.Count < 2)
                return;
            int u = GetOrAddNode(pts[0], fromPoi);
            int v = GetOrAddNode(pts[^1], toPoi);
            if (u == v)
                return;

            float dist = 0f;
            for (int i = 0; i + 1 < pts.Count; i++)
                dist += Vector3.Distance(pts[i], pts[i + 1]);

            int qEntry = ComputeHeadingQuadrant(pts[0], pts[Math.Min(1, pts.Count - 1)]);
            int qExit = ComputeHeadingQuadrant(pts[Math.Max(0, pts.Count - 2)], pts[^1]);

            var forwardWps = pts is List<Vector3> l ? l : pts.ToList();
            if (!HasEquivalentWalkEdge(adj[u], v, dist))
                adj[u].Add(new PortalEdge(u, v, IsJump: false, dist, forwardWps, null, qEntry, qExit));

            if (bidirectional)
            {
                // Reverse walk is physically valid only when every consecutive waypoint step is climbable (<= MaxStepHeight)
                bool canReverse = true;
                for (int i = pts.Count - 1; i > 0; i--)
                {
                    if (pts[i - 1].Y - pts[i].Y > FfxivPhysicsConstants.MaxStepHeight + 0.05f)
                    {
                        canReverse = false;
                        break;
                    }
                }
                if (canReverse && !HasEquivalentWalkEdge(adj[v], u, dist))
                {
                    var rev = new List<Vector3>(pts.Count);
                    for (int i = pts.Count - 1; i >= 0; i--)
                        rev.Add(pts[i]);
                    int rqEntry = ComputeHeadingQuadrant(rev[0], rev[Math.Min(1, rev.Count - 1)]);
                    int rqExit = ComputeHeadingQuadrant(rev[Math.Max(0, rev.Count - 2)], rev[^1]);
                    adj[v].Add(new PortalEdge(v, u, IsJump: false, dist, rev, null, rqEntry, rqExit));
                }
            }
        }

        void AddJumpPortalEdge(JumpEdge je, int toPoiHint = -1)
        {
            int u = GetOrAddNode(je.RunwayStart);
            int v = GetOrAddNode(je.LandingPoint, toPoiHint);
            if (u == v)
                return;
            int q = HeadingRadToQuadrant(je.HeadingRad);
            for (int i = 0; i < adj[u].Count; i++)
            {
                var ex = adj[u][i];
                if (ex.IsJump && ex.ToId == v &&
                    MathF.Abs(ex.Jump!.Cost - je.Cost) <= 0.05f &&
                    MathF.Abs(ex.Jump.MinLiftoffSpeed - je.MinLiftoffSpeed) <= 0.10f &&
                    ex.Jump.Speed == je.Speed)
                    return;
            }
            adj[u].Add(new PortalEdge(u, v, IsJump: true, 0f, [], je, q, q));
        }

        // Seed Start, Trophy slots, and Goal floor anchors
        var poiHubNodes = new Dictionary<int, int>(table.Slots.Count + 2)
        {
            [0] = GetOrAddNode(table.StartVec, explicitPoi: 0),
            [table.GoalPoiIndex] = GetOrAddNode(table.GoalFloorVec, explicitPoi: table.GoalPoiIndex)
        };
        for (int s = 0; s < table.Slots.Count; s++)
        {
            if (table.Slots[s].HasFloorAnchor)
                poiHubNodes[s + 1] = GetOrAddNode(table.Slots[s].PositionVec, explicitPoi: s + 1);
        }

        // 1. Ingest all surface-verified walk polylines and jump maneuvers from baked MacroPoiLegs.
        //    Bridge consecutive intra-leg handoffs (<= 1.80y) and Trophy pickup cylinder rims (<= 2.10y around POI anchor),
        //    which were trimmed to the Trophy cylinder perimeter by TrimTrophyCylinderWalkEndpoint during baking.
        foreach (var leg in table.Legs)
        {
            int firstStartNode = -1;
            int prevEndNode = -1;
            for (int s = 0; s < leg.Segments.Count; s++)
            {
                var seg = leg.Segments[s];
                int startPoi = s == 0 ? leg.FromPoi : -1;
                int endPoi = s == leg.Segments.Count - 1 ? leg.ToPoi : -1;

                if (seg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost)
                {
                    if (seg.Waypoints.Count >= 2)
                    {
                        var wps = seg.Waypoints.ConvertAll(p => new Vector3(p[0], p[1], p[2]));
                        AddWalkPolylineEdge(wps, startPoi, endPoi, bidirectional: seg.Kind == RouteSegmentKind.Walk);
                        int curStart = GetOrAddNode(wps[0], startPoi);
                        if (firstStartNode < 0)
                            firstStartNode = curStart;
                        if (prevEndNode >= 0 && prevEndNode != curStart)
                            TryConnectMicroSeam(nodes, adj, prevEndNode, curStart, maxMicroDistXZ: 1.80f, maxDeltaY: 0.75f);
                        prevEndNode = GetOrAddNode(wps[^1], endPoi);
                    }
                }
                else if (seg.Maneuver != null)
                {
                    var je = seg.Maneuver.ToJumpEdge();
                    int rwNode = GetOrAddNode(je.RunwayStart, startPoi);
                    if (firstStartNode < 0)
                        firstStartNode = rwNode;
                    if (prevEndNode >= 0 && prevEndNode != rwNode)
                        TryConnectMicroSeam(nodes, adj, prevEndNode, rwNode, maxMicroDistXZ: 1.80f, maxDeltaY: 0.75f);
                    AddJumpPortalEdge(je, endPoi);
                    prevEndNode = GetOrAddNode(je.LandingPoint, endPoi);
                }
            }

            if (firstStartNode >= 0 && poiHubNodes.TryGetValue(leg.FromPoi, out int fromHub))
                TryConnectMicroSeam(nodes, adj, fromHub, firstStartNode, maxMicroDistXZ: 2.10f, maxDeltaY: 1.20f);
            if (prevEndNode >= 0 && poiHubNodes.TryGetValue(leg.ToPoi, out int toHub))
                TryConnectMicroSeam(nodes, adj, prevEndNode, toHub, maxMicroDistXZ: 2.10f, maxDeltaY: 1.20f);
        }

        // Bridge portals sharing the same POI pickup cylinder footprint
        foreach (var pList in poiNodes.Values)
        {
            for (int i = 0; i < pList.Count; i++)
            {
                for (int j = i + 1; j < pList.Count; j++)
                    TryConnectMicroSeam(nodes, adj, pList[i], pList[j], maxMicroDistXZ: 2.10f, maxDeltaY: 0.85f);
            }
        }

        // 2. Ingest verified sub-cluster recovery polylines & jumps (strictly forbidding unvalidated >0.42y chords across zones!)
        var zoneHubPos = new Dictionary<int, Vector3>(table.RecoveryNodes.Count);
        var zoneRadius = new Dictionary<int, float>(table.RecoveryNodes.Count);
        var zoneSurfaceNodes = new Dictionary<int, List<int>>(table.RecoveryNodes.Count);

        void RegisterZoneSurfaceNode(int zoneId, int nodeId)
        {
            if (zoneId < 0)
                return;
            if (!zoneSurfaceNodes.TryGetValue(zoneId, out var list))
            {
                list = [];
                zoneSurfaceNodes[zoneId] = list;
            }
            if (!list.Contains(nodeId))
                list.Add(nodeId);
        }

        void StitchNodeIntoZoneSurface(int zoneId, int nodeId)
        {
            if (zoneId < 0 || !zoneSurfaceNodes.TryGetValue(zoneId, out var surfNodes))
                return;
            float maxStitchXZ = MathF.Min(3.65f, zoneRadius.GetValueOrDefault(zoneId, 1.5f) + 0.65f);
            Vector3 nodePos = nodes[nodeId].Position;
            var candidates = new List<(int NodeId, float DistXZ)>(8);
            int bestSurfId = -1;
            float bestSurfDist = float.MaxValue;
            for (int i = 0; i < surfNodes.Count; i++)
            {
                int candId = surfNodes[i];
                if (candId == nodeId)
                    continue;
                Vector3 candPos = nodes[candId].Position;
                float dY = MathF.Abs(candPos.Y - nodePos.Y);
                if (dY > 0.90f)
                    continue;
                float dXZ = HorizontalDist(nodePos, candPos);
                if (dXZ > maxStitchXZ)
                    continue;
                if (dXZ < bestSurfDist)
                {
                    bestSurfDist = dXZ;
                    bestSurfId = candId;
                }
                if (dY <= 0.45f)
                    candidates.Add((candId, dXZ));
            }

            if (candidates.Count > 0)
            {
                candidates.Sort((x, y) => x.DistXZ.CompareTo(y.DistXZ));
                int stitchLimit = Math.Min(3, candidates.Count);
                for (int ci = 0; ci < stitchLimit; ci++)
                    TryConnectMicroSeam(nodes, adj, nodeId, candidates[ci].NodeId, maxMicroDistXZ: 3.65f, maxDeltaY: 0.45f);
            }
            else if (bestSurfId >= 0)
            {
                TryConnectMicroSeam(nodes, adj, nodeId, bestSurfId, maxMicroDistXZ: 3.65f, maxDeltaY: 0.90f);
            }
        }

        // Register already-created MacroPoiLegs nodes into their assigned zone surface lists.
        for (int nid = 0; nid < nodes.Count; nid++)
        {
            if (nodes[nid].ZoneId >= 0)
                RegisterZoneSurfaceNode(nodes[nid].ZoneId, nid);
        }

        foreach (var rn in table.RecoveryNodes)
        {
            Vector3 c = rn.CenterVec;
            zoneHubPos[rn.PlatformId] = c;
            zoneRadius[rn.PlatformId] = rn.RadiusXZ;
            int hubId = GetOrAddNode(c, rn.NearestPoi >= 0 && HorizontalDist(c, GetPoiPosition(table, rn.NearestPoi)) <= 1.25f ? rn.NearestPoi : -1, rn.PlatformId);
            RegisterZoneSurfaceNode(rn.PlatformId, hubId);
        }

        // First pass: register all intra-platform Walk polylines and connect their endpoints to zone hubs.
        foreach (var re in table.RecoveryEdges)
        {
            if (re.Jump != null || re.WalkWaypoints == null || re.WalkWaypoints.Count < 2)
                continue;

            var pts = re.WalkWaypoints.ConvertAll(p => new Vector3(p[0], p[1], p[2]));
            int nStart = GetOrAddNode(pts[0], explicitZone: re.FromPlatformId);
            int nEnd = GetOrAddNode(pts[^1], explicitZone: re.ToPlatformId);
            RegisterZoneSurfaceNode(re.FromPlatformId, nStart);
            RegisterZoneSurfaceNode(re.ToPlatformId, nEnd);
            AddWalkPolylineEdge(pts, bidirectional: true);

            if (zoneHubPos.TryGetValue(re.FromPlatformId, out Vector3 fromHub))
                TryConnectMicroSeam(nodes, adj, GetOrAddNode(fromHub, explicitZone: re.FromPlatformId), nStart, maxMicroDistXZ: 0.85f, maxDeltaY: 0.65f);
            if (zoneHubPos.TryGetValue(re.ToPlatformId, out Vector3 toHub))
                TryConnectMicroSeam(nodes, adj, nEnd, GetOrAddNode(toHub, explicitZone: re.ToPlatformId), maxMicroDistXZ: 0.85f, maxDeltaY: 0.65f);
        }

        // Second pass: register recovery jumps and stitch each LandingPoint into its ToPlatformId walk network.
        foreach (var re in table.RecoveryEdges)
        {
            if (re.Jump == null)
                continue;

            var je = re.Jump.ToJumpEdge();
            int rwId = GetOrAddNode(je.RunwayStart, explicitZone: re.FromPlatformId);
            RegisterZoneSurfaceNode(re.FromPlatformId, rwId);

            if (re.WalkWaypoints != null && re.WalkWaypoints.Count >= 2)
            {
                var pts = re.WalkWaypoints.ConvertAll(p => new Vector3(p[0], p[1], p[2]));
                int w0 = GetOrAddNode(pts[0], explicitZone: re.FromPlatformId);
                int w1 = GetOrAddNode(pts[^1], explicitZone: re.FromPlatformId);
                RegisterZoneSurfaceNode(re.FromPlatformId, w0);
                RegisterZoneSurfaceNode(re.FromPlatformId, w1);
                if (Vector3.Distance(pts[^1], je.RunwayStart) <= 0.42f &&
                    MathF.Abs(pts[^1].Y - je.RunwayStart.Y) <= FfxivPhysicsConstants.MaxStepHeight)
                {
                    pts.Add(je.RunwayStart);
                }
                AddWalkPolylineEdge(pts, bidirectional: true);
                TryConnectMicroSeam(nodes, adj, w1, rwId, maxMicroDistXZ: 1.25f, maxDeltaY: 0.75f);
                if (zoneHubPos.TryGetValue(re.FromPlatformId, out Vector3 hubFromW))
                    TryConnectMicroSeam(nodes, adj, GetOrAddNode(hubFromW, explicitZone: re.FromPlatformId), w0, maxMicroDistXZ: 0.85f, maxDeltaY: 0.65f);
            }
            else
            {
                if (zoneHubPos.TryGetValue(re.FromPlatformId, out Vector3 hubP))
                {
                    int hubId = GetOrAddNode(hubP, explicitZone: re.FromPlatformId);
                    TryConnectMicroSeam(nodes, adj, hubId, rwId, maxMicroDistXZ: 0.65f);
                }
                StitchNodeIntoZoneSurface(re.FromPlatformId, rwId);
            }

            int toPoiHint = DetectPoi(je.LandingPoint);
            int landId = GetOrAddNode(je.LandingPoint, toPoiHint, explicitZone: re.ToPlatformId);
            AddJumpPortalEdge(je, toPoiHint);

            StitchNodeIntoZoneSurface(re.ToPlatformId, landId);
            RegisterZoneSurfaceNode(re.ToPlatformId, landId);
        }

        // 3. Connect verified co-planar micro-portals within <= 0.55y on the exact same recovery zone
        ConnectCoplanarSameZoneMicroPortals(nodes, adj);

        return new CoarsenedPortalGraph(nodes, adj, poiNodes, table.Slots, table.StartVec, table.GoalFloorVec, table.GoalPoiIndex);
    }

    /// <summary>
    /// Solves the speed-adaptive, heading-continuous optimal tour from the player's exact live 3D position
    /// and heading through all reachable uncollected trophies to Goal.
    /// </summary>
    public bool TrySolveDynamicRoute(
        Vector3 playerPos,
        float playerHeadingRad,
        IReadOnlyList<int> uncollectedSlots,
        in PlayerSpeedTimeline speedTimeline,
        FailedManeuverBlacklist? blacklist,
        out PlannedRoute route,
        out List<MacroLegSpan> legSpans,
        out double solveMicroseconds,
        int preferredFirstSlot = -1)
    {
        long stamp = Stopwatch.GetTimestamp();
        route = new PlannedRoute { GoalReachable = false };
        legSpans = [];

        int startPortal = FindNearestEntryPortal(playerPos, out Vector3 entryPoint, out float entryDist);
        if (startPortal < 0)
        {
            solveMicroseconds = ElapsedUs(stamp);
            return false;
        }

        var requestedSlots = uncollectedSlots.Distinct().Where(s => s >= 0 && s < _slots.Count).OrderBy(s => s).ToList();
        var reachableSlots = new List<int>(requestedSlots.Count);
        foreach (int s in requestedSlots)
        {
            if (_poiNodes.TryGetValue(s + 1, out var pList) && pList.Count > 0)
                reachableSlots.Add(s);
        }

        if (!_poiNodes.TryGetValue(_goalPoiIndex, out var goalPortals) || goalPortals.Count == 0)
        {
            solveMicroseconds = ElapsedUs(stamp);
            return false;
        }

        int initQuadrant = HeadingRadToQuadrant(playerHeadingRad);
        PlayerSpeedTimeline effectiveTimeline = speedTimeline;
        bool useSoftBlacklist = false;
        float baseEntryTime = entryDist > 0.15f ? entryDist / MathF.Max(3.0f, effectiveTimeline.CurrentBaseCruiseSpeed) : 0f;

        List<int> CollectReachable(PortalDijkstraState dState)
        {
            var found = new List<int>(reachableSlots.Count);
            foreach (int s in reachableSlots)
            {
                var (_, c) = FindBestPoiArrival(dState, _poiNodes[s + 1]);
                if (float.IsFinite(c))
                    found.Add(s);
            }
            return found;
        }

        bool canWaitOutSprintCooldown = effectiveTimeline.AllowAutonomousSprint &&
                                        !effectiveTimeline.HasJog &&
                                        !effectiveTimeline.HasSprint &&
                                        !effectiveTimeline.CanUseSprint &&
                                        effectiveTimeline.SprintCooldownRemainingSec > 0.05f;

        // Pass 1: Run time-dependent heading Dijkstra from player's current portal
        var startDijk = RunTimeHeadingDijkstra(
            startPortal, initQuadrant, baseEntryTime, in effectiveTimeline, blacklist,
            avoidGoalPortals: reachableSlots.Count > 0, softPenalizeBlacklist: false);
        var liveReachableSlots = CollectReachable(startDijk);

        // Pass 1B: If nothing is immediately reachable while waiting on Sprint cooldown, advance to cooldown end
        if (reachableSlots.Count > 0 && liveReachableSlots.Count == 0 && canWaitOutSprintCooldown)
        {
            baseEntryTime = MathF.Max(baseEntryTime, effectiveTimeline.SprintCooldownRemainingSec + 0.20f);
            startDijk = RunTimeHeadingDijkstra(
                startPortal, initQuadrant, baseEntryTime, in effectiveTimeline, blacklist,
                avoidGoalPortals: true, softPenalizeBlacklist: false);
            liveReachableSlots = CollectReachable(startDijk);
        }

        // Pass 2A: Active-Sprint overshoot rescue — evaluate post-Sprint Jog timeline if Sprint blocks trophies
        if (reachableSlots.Count > 0 && liveReachableSlots.Count < reachableSlots.Count && effectiveTimeline.HasSprint)
        {
            var jogTimeline = effectiveTimeline with { HasSprint = false, SprintRemainingSec = 0f, HasJog = true };
            float jogEntryTime = entryDist > 0.15f ? entryDist / MathF.Max(3.0f, jogTimeline.CurrentBaseCruiseSpeed) : 0f;
            var jogDijk = RunTimeHeadingDijkstra(
                startPortal, initQuadrant, jogEntryTime, in jogTimeline, blacklist,
                avoidGoalPortals: true, softPenalizeBlacklist: false);
            var jogReachable = CollectReachable(jogDijk);
            if (jogReachable.Count > liveReachableSlots.Count)
            {
                effectiveTimeline = jogTimeline;
                baseEntryTime = jogEntryTime;
                startDijk = jogDijk;
                liveReachableSlots = jogReachable;
            }
        }

        // Pass 2B: Blacklist cut-edge rescue — NEVER drop uncollected trophies due to blacklist
        if (reachableSlots.Count > 0 &&
            liveReachableSlots.Count < reachableSlots.Count &&
            blacklist != null &&
            blacklist.Count > 0)
        {
            var softDijk = RunTimeHeadingDijkstra(
                startPortal, initQuadrant, baseEntryTime, in effectiveTimeline, blacklist,
                avoidGoalPortals: true, softPenalizeBlacklist: true);
            var softReachable = CollectReachable(softDijk);
            if (softReachable.Count > liveReachableSlots.Count)
            {
                useSoftBlacklist = true;
                startDijk = softDijk;
                liveReachableSlots = softReachable;
            }
        }

        // Pass 2C: Never generate a premature 0-trophy direct-to-Goal route when reachable uncollected trophies exist
        if (reachableSlots.Count > 0 && liveReachableSlots.Count == 0)
        {
            solveMicroseconds = ElapsedUs(stamp);
            return false;
        }

        var segs = new List<RouteSegment>();
        var spans = new List<MacroLegSpan>();
        var plannedOrder = new List<int>();

        float cumulativeSec = baseEntryTime;
        int curPortal = startPortal;
        int curQuad = initQuadrant;

        if (liveReachableSlots.Count == 0)
        {
            var (bestGoalState, bestGoalCost) = FindBestPoiArrival(startDijk, goalPortals);
            if (bestGoalState < 0 || !float.IsFinite(bestGoalCost))
            {
                solveMicroseconds = ElapsedUs(stamp);
                return false;
            }

            int spanStart = segs.Count;
            float legSec = AppendReconstructedPath(startDijk, bestGoalState, cumulativeSec, in effectiveTimeline, segs);
            RouteSolver.AppendGoalWalkIn(segs, _goalFloorPos);
            spans.Add(new MacroLegSpan(0, _goalPoiIndex, spanStart, segs.Count - spanStart, legSec));
            TrimLeadingWalkToPlayerPosition(segs, spans, playerPos, entryPoint, entryDist, effectiveTimeline.CurrentBaseCruiseSpeed);

            route = new PlannedRoute
            {
                GoalReachable = true,
                Segments = segs,
                TotalEstimatedSeconds = cumulativeSec + legSec
            };
            legSpans = spans;
            solveMicroseconds = ElapsedUs(stamp);
            return true;
        }

        // Greedy + 2-step lookahead heading-continuous sequential tour across liveReachableSlots:
        // Re-evaluates from the exact arrival portal & arrival quadrant & cumulative elapsed time at each trophy,
        // naturally capturing Sprint -> Jog transition at t = SprintRemainingSec and eliminating POI-seam U-turns!
        var remaining = new List<int>(liveReachableSlots);
        var deferredForSprint = canWaitOutSprintCooldown
            ? reachableSlots.Where(s => !liveReachableSlots.Contains(s)).ToList()
            : new List<int>();
        var curDijk = startDijk;
        int curFromPoi = 0;
        bool waitedOutSprintInLoop = false;

        while (remaining.Count > 0)
        {
            int bestSlot = -1;
            int bestArrState = -1;
            float bestScore = float.PositiveInfinity;

            for (int i = 0; i < remaining.Count; i++)
            {
                int slot = remaining[i];
                var (arrState, arrCost) = FindBestPoiArrival(curDijk, _poiNodes[slot + 1]);
                if (arrState < 0 || !float.IsFinite(arrCost))
                    continue;

                // Euclidean lower-bound lookahead to nearest remaining neighbor or Goal so tour order stays globally coherent
                Vector3 slotPos = _slots[slot].PositionVec;
                float nextHint = Vector3.Distance(slotPos, _goalFloorPos) / FfxivPhysicsConstants.JogSpeed * 0.30f;
                for (int j = 0; j < remaining.Count; j++)
                {
                    if (i == j)
                        continue;
                    float dNeighbor = Vector3.Distance(slotPos, _slots[remaining[j]].PositionVec) / FfxivPhysicsConstants.JogSpeed * 0.35f;
                    if (dNeighbor < nextHint)
                        nextHint = dNeighbor;
                }

                float hysteresisBonus = plannedOrder.Count == 0 && preferredFirstSlot >= 0 && slot == preferredFirstSlot
                    ? 3.5f
                    : 0f;
                float score = arrCost + nextHint - hysteresisBonus;
                if (score < bestScore)
                {
                    bestScore = score;
                    bestSlot = slot;
                    bestArrState = arrState;
                }
            }

            if (bestSlot < 0 || bestArrState < 0)
            {
                if (!waitedOutSprintInLoop &&
                    canWaitOutSprintCooldown &&
                    cumulativeSec < effectiveTimeline.SprintCooldownRemainingSec + 0.20f)
                {
                    waitedOutSprintInLoop = true;
                    cumulativeSec = effectiveTimeline.SprintCooldownRemainingSec + 0.20f;
                    curDijk = RunTimeHeadingDijkstra(
                        curPortal,
                        curQuad,
                        cumulativeSec,
                        in effectiveTimeline,
                        blacklist,
                        avoidGoalPortals: true,
                        softPenalizeBlacklist: useSoftBlacklist);
                    continue;
                }
                break;
            }

            int spanStart = segs.Count;
            float legDur = AppendReconstructedPath(curDijk, bestArrState, cumulativeSec, in effectiveTimeline, segs);
            cumulativeSec += legDur;
            spans.Add(new MacroLegSpan(curFromPoi, bestSlot + 1, spanStart, segs.Count - spanStart, legDur));

            plannedOrder.Add(bestSlot);
            remaining.Remove(bestSlot);
            curFromPoi = bestSlot + 1;
            curPortal = (bestArrState / HeadingQuadrants) % _nodes.Count;
            curQuad = bestArrState % HeadingQuadrants;

            curDijk = RunTimeHeadingDijkstra(
                curPortal,
                curQuad,
                cumulativeSec,
                in effectiveTimeline,
                blacklist,
                avoidGoalPortals: remaining.Count > 0 || deferredForSprint.Count > 0,
                softPenalizeBlacklist: useSoftBlacklist);

            if (deferredForSprint.Count > 0)
            {
                for (int dIdx = deferredForSprint.Count - 1; dIdx >= 0; dIdx--)
                {
                    int defSlot = deferredForSprint[dIdx];
                    var (_, defCost) = FindBestPoiArrival(curDijk, _poiNodes[defSlot + 1]);
                    if (float.IsFinite(defCost))
                    {
                        remaining.Add(defSlot);
                        if (!liveReachableSlots.Contains(defSlot))
                            liveReachableSlots.Add(defSlot);
                        deferredForSprint.RemoveAt(dIdx);
                    }
                }

                if (remaining.Count == 0 && deferredForSprint.Count > 0)
                {
                    cumulativeSec = MathF.Max(cumulativeSec, effectiveTimeline.SprintCooldownRemainingSec + 0.20f);
                    curDijk = RunTimeHeadingDijkstra(
                        curPortal,
                        curQuad,
                        cumulativeSec,
                        in effectiveTimeline,
                        blacklist,
                        avoidGoalPortals: true,
                        softPenalizeBlacklist: useSoftBlacklist);
                    for (int dIdx = 0; dIdx < deferredForSprint.Count; dIdx++)
                    {
                        int defSlot = deferredForSprint[dIdx];
                        var (_, defCost) = FindBestPoiArrival(curDijk, _poiNodes[defSlot + 1]);
                        if (float.IsFinite(defCost))
                        {
                            remaining.Add(defSlot);
                            if (!liveReachableSlots.Contains(defSlot))
                                liveReachableSlots.Add(defSlot);
                        }
                    }
                    deferredForSprint.Clear();
                }
            }
        }

        // Final leg to Goal
        var finalDijk = remaining.Count > 0
            ? RunTimeHeadingDijkstra(curPortal, curQuad, cumulativeSec, in effectiveTimeline, blacklist, avoidGoalPortals: false, softPenalizeBlacklist: useSoftBlacklist)
            : curDijk;
        var (goalState, goalCost) = FindBestPoiArrival(finalDijk, goalPortals);
        if ((goalState < 0 || !float.IsFinite(goalCost)) &&
            canWaitOutSprintCooldown &&
            cumulativeSec < effectiveTimeline.SprintCooldownRemainingSec + 0.20f)
        {
            cumulativeSec = effectiveTimeline.SprintCooldownRemainingSec + 0.20f;
            finalDijk = RunTimeHeadingDijkstra(curPortal, curQuad, cumulativeSec, in effectiveTimeline, blacklist, avoidGoalPortals: false, softPenalizeBlacklist: useSoftBlacklist);
            (goalState, goalCost) = FindBestPoiArrival(finalDijk, goalPortals);
        }
        if (goalState < 0 || !float.IsFinite(goalCost))
        {
            solveMicroseconds = ElapsedUs(stamp);
            return false;
        }

        int gSpanStart = segs.Count;
        float gDur = AppendReconstructedPath(finalDijk, goalState, cumulativeSec, in effectiveTimeline, segs);
        cumulativeSec += gDur;
        RouteSolver.CleanAssembledRouteWaypoints(segs);
        RouteSolver.AppendGoalWalkIn(segs, _goalFloorPos);
        spans.Add(new MacroLegSpan(curFromPoi, _goalPoiIndex, gSpanStart, segs.Count - gSpanStart, gDur));
        TrimLeadingWalkToPlayerPosition(segs, spans, playerPos, entryPoint, entryDist, effectiveTimeline.CurrentBaseCruiseSpeed);

        route = new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = plannedOrder,
            ReachableTrophyIndices = liveReachableSlots,
            Segments = segs,
            TotalEstimatedSeconds = cumulativeSec
        };
        legSpans = spans;
        solveMicroseconds = ElapsedUs(stamp);
        return true;
    }

    private static void TrimLeadingWalkToPlayerPosition(
        List<RouteSegment> segs,
        List<MacroLegSpan> spans,
        Vector3 playerPos,
        Vector3 entryPoint,
        float entryDist,
        float baseCruiseSpeed)
    {
        if (segs.Count > 0 && segs[0].Kind == RouteSegmentKind.Walk && segs[0].Waypoints.Count >= 2)
        {
            var trimmed = new List<Vector3>(segs[0].Waypoints);
            PolylineGeometry.TrimLeadingPolylineToPoint(trimmed, playerPos, maxDeltaY: 0.95f);
            float distToFirst = HorizontalDist(playerPos, trimmed[0]);
            if (distToFirst > 0.12f && distToFirst <= 2.25f && MathF.Abs(trimmed[0].Y - playerPos.Y) <= 0.85f)
                trimmed.Insert(0, playerPos);

            float len = 0f;
            for (int i = 0; i + 1 < trimmed.Count; i++)
                len += Vector3.Distance(trimmed[i], trimmed[i + 1]);
            segs[0] = new RouteSegment
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = trimmed,
                EstimatedSeconds = len / MathF.Max(3.0f, baseCruiseSpeed)
            };
            return;
        }

        if (entryDist > 0.22f && entryDist <= 2.25f && MathF.Abs(entryPoint.Y - playerPos.Y) <= 0.85f)
        {
            float wSec = Vector3.Distance(playerPos, entryPoint) / MathF.Max(3.0f, baseCruiseSpeed);
            segs.Insert(0, new RouteSegment
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = [playerPos, entryPoint],
                EstimatedSeconds = wSec
            });

            if (spans.Count > 0)
            {
                spans[0] = spans[0] with { StartSegmentIndex = 0, SegmentCount = spans[0].SegmentCount + 1 };
                for (int i = 1; i < spans.Count; i++)
                    spans[i] = spans[i] with { StartSegmentIndex = spans[i].StartSegmentIndex + 1 };
            }
        }
    }

    private sealed class PortalDijkstraState
    {
        public required int SprintLayers { get; init; }
        public required int NodeCount { get; init; }
        public required float[] Cost { get; init; }
        public required float[] ArrivalTime { get; init; }
        public required int[] PrevState { get; init; }
        public required PortalEdge?[] PrevEdge { get; init; }
    }

    private PortalDijkstraState RunTimeHeadingDijkstra(
        int startNode,
        int initialQuadrant,
        float startElapsedSec,
        in PlayerSpeedTimeline speedTimeline,
        FailedManeuverBlacklist? blacklist,
        bool avoidGoalPortals,
        bool softPenalizeBlacklist = false)
    {
        const int ActiveSprintBuckets = 4;
        const float SprintPopCooldownThresholdSec = 0.85f;
        float maxSprintActiveSec = FfxivPhysicsConstants.SprintDurationSec - PlayerSpeedTimeline.SprintExpirySafetyBufferSec;
        float bucketSpan = maxSprintActiveSec / ActiveSprintBuckets;

        bool canDecideSprintPop = speedTimeline.AllowAutonomousSprint &&
                                  !speedTimeline.HasSprint &&
                                  !speedTimeline.HasMoonspore &&
                                  speedTimeline.HasJog &&
                                  (speedTimeline.CanUseSprint || speedTimeline.SprintCooldownRemainingSec <= 25.0f);
        float sprintReadyTime = speedTimeline.CanUseSprint ? 0f : speedTimeline.SprintCooldownRemainingSec;
        int sprintLayers = canDecideSprintPop ? 6 : 1;
        int nodeCount = _nodes.Count;
        int stateCount = sprintLayers * nodeCount * HeadingQuadrants;

        var cost = new float[stateCount];
        var arrTime = new float[stateCount];
        var prevState = new int[stateCount];
        var prevEdge = new PortalEdge?[stateCount];
        float[]? sprintElapsed = canDecideSprintPop ? new float[stateCount] : null;
        Array.Fill(cost, float.PositiveInfinity);
        Array.Fill(arrTime, float.PositiveInfinity);
        Array.Fill(prevState, -1);
        if (sprintElapsed != null)
            Array.Fill(sprintElapsed, float.PositiveInfinity);

        var pq = new PriorityQueue<int, float>();
        int s0 = startNode * HeadingQuadrants + Math.Clamp(initialQuadrant, 0, HeadingQuadrants - 1);
        cost[s0] = 0f;
        arrTime[s0] = startElapsedSec;
        if (sprintElapsed != null)
            sprintElapsed[s0] = 0f;
        pq.Enqueue(s0, 0f);

        while (pq.TryDequeue(out int uState, out float uCost))
        {
            if (uCost > cost[uState])
                continue;

            int uQuad = uState % HeadingQuadrants;
            int uTmp = uState / HeadingQuadrants;
            int uNode = uTmp % nodeCount;
            int uLayer = uTmp / nodeCount;
            float tNow = arrTime[uState];

            float activeCruise;
            bool sprintNow;
            if (!canDecideSprintPop || uLayer == 0)
            {
                activeCruise = speedTimeline.PredictCruiseSpeedAt(
                    tNow,
                    out _,
                    out sprintNow,
                    out _);
            }
            else if (uLayer <= ActiveSprintBuckets)
            {
                activeCruise = FfxivPhysicsConstants.SprintSpeed;
                sprintNow = true;
            }
            else
            {
                activeCruise = FfxivPhysicsConstants.JogSpeed;
                sprintNow = false;
            }

            if (avoidGoalPortals && uNode != startNode && _nodes[uNode].PoiIndex == _goalPoiIndex)
                continue;

            var edges = _adj[uNode];
            for (int i = 0; i < edges.Count; i++)
            {
                var e = edges[i];
                var targetNode = _nodes[e.ToId];
                if (avoidGoalPortals && targetNode.PoiIndex == _goalPoiIndex)
                    continue;

                float turnPenalty = ComputeQuadrantTurnPenalty(uQuad, e.EntryQuadrant);
                float edgePhysSec;
                float edgeScoreCost;
                int vLayer = uLayer;
                float nextSprintElapsed = 0f;
                float popOverhead = 0f;

                if (!e.IsJump)
                {
                    edgePhysSec = e.WalkDistance / MathF.Max(2.4f, activeCruise);
                    edgeScoreCost = edgePhysSec + turnPenalty;
                    if (canDecideSprintPop && uLayer is >= 1 and <= ActiveSprintBuckets)
                    {
                        nextSprintElapsed = sprintElapsed![uState] + edgePhysSec + turnPenalty * 0.5f;
                        vLayer = nextSprintElapsed < maxSprintActiveSec
                            ? 1 + Math.Clamp((int)MathF.Floor(nextSprintElapsed / bucketSpan), 0, ActiveSprintBuckets - 1)
                            : 5;
                    }
                }
                else
                {
                    var je = e.Jump!;
                    bool isConditionalSprintPop = canDecideSprintPop &&
                                                  uLayer == 0 &&
                                                  je.Speed == SpeedMode.Sprint &&
                                                  tNow >= sprintReadyTime;
                    float evalCruise = isConditionalSprintPop ? FfxivPhysicsConstants.SprintSpeed : activeCruise;
                    bool evalSprint = isConditionalSprintPop || sprintNow;

                    float blacklistPenalty = 0f;
                    if (blacklist != null && blacklist.IsBlacklisted(je))
                    {
                        if (!softPenalizeBlacklist ||
                            (blacklist.IsHardSpeedMismatch(je) && evalCruise < FfxivPhysicsConstants.JogSpeed - 0.20f))
                        {
                            continue;
                        }
                        blacklistPenalty = blacklist.GetFailureCount(je.TakeoffPoint, je.LandingPoint) * 60.0f;
                    }
                    if (!DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(je, evalCruise, evalSprint))
                        continue;

                    edgePhysSec = je.PhysicalSeconds > 0.05f ? je.PhysicalSeconds : je.Cost;
                    float riskPenalty = je.FailureProbability > ContinuousJumpRiskModel.AutoPilotMaxFailureProb
                        ? (je.FailureProbability - ContinuousJumpRiskModel.AutoPilotMaxFailureProb) * 30.0f
                        : 0f;
                    edgeScoreCost = MathF.Max(edgePhysSec, je.Cost) + turnPenalty + riskPenalty + blacklistPenalty;

                    if (isConditionalSprintPop)
                    {
                        popOverhead = SprintPopCooldownThresholdSec;
                        nextSprintElapsed = edgePhysSec;
                        vLayer = nextSprintElapsed < maxSprintActiveSec
                            ? 1 + Math.Clamp((int)MathF.Floor(nextSprintElapsed / bucketSpan), 0, ActiveSprintBuckets - 1)
                            : 5;
                    }
                    else if (canDecideSprintPop && uLayer is >= 1 and <= ActiveSprintBuckets)
                    {
                        nextSprintElapsed = sprintElapsed![uState] + edgePhysSec + turnPenalty * 0.5f;
                        vLayer = nextSprintElapsed < maxSprintActiveSec
                            ? 1 + Math.Clamp((int)MathF.Floor(nextSprintElapsed / bucketSpan), 0, ActiveSprintBuckets - 1)
                            : 5;
                    }
                }

                int vState = ((vLayer * nodeCount) + e.ToId) * HeadingQuadrants + e.ExitQuadrant;
                float nextCost = uCost + edgeScoreCost + popOverhead;
                if (nextCost < cost[vState])
                {
                    cost[vState] = nextCost;
                    arrTime[vState] = tNow + edgePhysSec + turnPenalty * 0.5f;
                    if (sprintElapsed != null)
                        sprintElapsed[vState] = nextSprintElapsed;
                    prevState[vState] = uState;
                    prevEdge[vState] = e;
                    pq.Enqueue(vState, nextCost);
                }
            }
        }

        return new PortalDijkstraState
        {
            SprintLayers = sprintLayers,
            NodeCount = nodeCount,
            Cost = cost,
            ArrivalTime = arrTime,
            PrevState = prevState,
            PrevEdge = prevEdge
        };
    }

    private float AppendReconstructedPath(
        PortalDijkstraState dijk,
        int targetState,
        float baseTimeSec,
        in PlayerSpeedTimeline speedTimeline,
        List<RouteSegment> outSegments)
    {
        var chain = new List<(PortalEdge Edge, float EdgeStartSec, int SrcState, int DstState)>();
        int cur = targetState;
        while (cur >= 0 && dijk.PrevEdge[cur] != null)
        {
            int prev = dijk.PrevState[cur];
            float tStart = prev >= 0 ? dijk.ArrivalTime[prev] : baseTimeSec;
            chain.Add((dijk.PrevEdge[cur]!, tStart, prev, cur));
            cur = prev;
        }
        chain.Reverse();

        int nodeCount = dijk.NodeCount;
        bool hasSprintLayers = dijk.SprintLayers > 1;
        float totalSec = 0f;
        for (int i = 0; i < chain.Count; i++)
        {
            var (e, tEdge, srcState, dstState) = chain[i];
            float cruiseAtEdge = speedTimeline.PredictCruiseSpeedAt(
                tEdge,
                out MovementProfile timelineProfile,
                out bool timelineSprint,
                out bool moonsporeAtEdge);

            int srcLayer = hasSprintLayers && srcState >= 0 ? (srcState / HeadingQuadrants) / nodeCount : 0;
            int dstLayer = hasSprintLayers && dstState >= 0 ? (dstState / HeadingQuadrants) / nodeCount : 0;

            bool sprintAtEdge = timelineSprint ||
                                (hasSprintLayers && (srcLayer is >= 1 and <= 4 ||
                                                     (srcLayer == 0 && dstLayer >= 1 && e.IsJump && e.Jump?.Speed == SpeedMode.Sprint)));
            MovementProfile effProfile = sprintAtEdge
                ? MovementProfile.Jog
                : (hasSprintLayers && srcLayer == 5 ? MovementProfile.Jog : timelineProfile);
            if (!moonsporeAtEdge)
            {
                if (sprintAtEdge)
                    cruiseAtEdge = FfxivPhysicsConstants.SprintSpeed;
                else if (hasSprintLayers && srcLayer == 5)
                    cruiseAtEdge = FfxivPhysicsConstants.JogSpeed;
            }

            if (!e.IsJump)
            {
                float wSec = e.WalkDistance / MathF.Max(2.4f, cruiseAtEdge);
                AppendMergedWalk(outSegments, e.WalkWaypoints, wSec);
                totalSec += wSec;
            }
            else
            {
                var adapted = DynamicJumpAdapter.AdaptEdgeForSpeed(e.Jump!, effProfile, sprintAtEdge, moonsporeAtEdge);
                var segKind = adapted.Kind switch
                {
                    JumpEdgeKind.DropOff => RouteSegmentKind.DropOff,
                    JumpEdgeKind.Updraft => RouteSegmentKind.Updraft,
                    _ => RouteSegmentKind.Jump
                };
                float jSec = adapted.PhysicalSeconds > 0.05f ? adapted.PhysicalSeconds : adapted.Cost;
                outSegments.Add(new RouteSegment
                {
                    Kind = segKind,
                    Maneuver = adapted,
                    EstimatedSeconds = jSec
                });
                totalSec += jSec;
            }
        }

        return totalSec;
    }

    private static void AppendMergedWalk(List<RouteSegment> segs, IReadOnlyList<Vector3> pts, float wSec)
    {
        if (pts.Count < 2)
            return;

        if (segs.Count > 0 && segs[^1].Kind == RouteSegmentKind.Walk && segs[^1].Waypoints.Count >= 2)
        {
            var prev = segs[^1];
            if (Vector3.Distance(prev.Waypoints[^1], pts[0]) <= 0.45f &&
                MathF.Abs(prev.Waypoints[^1].Y - pts[0].Y) <= FfxivPhysicsConstants.MaxStepHeight + 0.05f)
            {
                int startIdx = Vector3.Distance(prev.Waypoints[^1], pts[0]) <= 0.10f ? 1 : 0;
                var merged = new List<Vector3>(prev.Waypoints.Count + pts.Count - startIdx);
                merged.AddRange(prev.Waypoints);
                for (int i = startIdx; i < pts.Count; i++)
                    merged.Add(pts[i]);
                segs[^1] = new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = merged,
                    EstimatedSeconds = prev.EstimatedSeconds + wSec
                };
                return;
            }
        }

        segs.Add(new RouteSegment
        {
            Kind = RouteSegmentKind.Walk,
            Waypoints = pts.ToList(),
            EstimatedSeconds = wSec
        });
    }

    private static (int BestState, float BestCost) FindBestPoiArrival(PortalDijkstraState dijk, List<int> poiPortals)
    {
        int bestS = -1;
        float bestC = float.PositiveInfinity;
        int nodeCount = dijk.NodeCount;
        int layers = dijk.SprintLayers;
        for (int layer = 0; layer < layers; layer++)
        {
            int layerOffset = layer * nodeCount;
            for (int i = 0; i < poiPortals.Count; i++)
            {
                int pId = poiPortals[i];
                int baseState = (layerOffset + pId) * HeadingQuadrants;
                for (int q = 0; q < HeadingQuadrants; q++)
                {
                    int s = baseState + q;
                    if (dijk.Cost[s] < bestC)
                    {
                        bestC = dijk.Cost[s];
                        bestS = s;
                    }
                }
            }
        }
        return (bestS, bestC);
    }

    private int FindNearestEntryPortal(Vector3 playerPos, out Vector3 entryPos, out float bestDist)
    {
        int bestId = -1;
        bestDist = float.MaxValue;
        entryPos = playerPos;

        for (int i = 0; i < _nodes.Count; i++)
        {
            var n = _nodes[i];
            float dy = MathF.Abs(n.Position.Y - playerPos.Y);
            if (dy > 1.35f)
                continue;
            if (_adj[i].Count == 0 && n.PoiIndex != _goalPoiIndex)
                continue;
            float d = HorizontalDist(n.Position, playerPos) + dy * 0.65f;
            if (d < bestDist)
            {
                bestDist = d;
                bestId = i;
                entryPos = n.Position;
            }
        }

        if (bestId >= 0 && bestDist <= 3.8f)
            return bestId;

        // Also check intermediate points along verified walk polylines and snap forward onto the next portal
        for (int u = 0; u < _adj.Count; u++)
        {
            var list = _adj[u];
            for (int k = 0; k < list.Count; k++)
            {
                var e = list[k];
                if (e.IsJump || e.WalkWaypoints.Count < 2)
                    continue;
                for (int w = 0; w < e.WalkWaypoints.Count; w++)
                {
                    Vector3 wp = e.WalkWaypoints[w];
                    float dy = MathF.Abs(wp.Y - playerPos.Y);
                    if (dy > 1.35f)
                        continue;
                    float d = HorizontalDist(wp, playerPos) + dy * 0.65f;
                    if (d < bestDist)
                    {
                        bestDist = d;
                        bestId = e.ToId;
                        entryPos = _nodes[e.ToId].Position;
                    }
                }
            }
        }

        return bestDist <= 5.5f ? bestId : -1;
    }

    private static float ComputeQuadrantTurnPenalty(int qFrom, int qTo)
    {
        int diff = Math.Abs(qFrom - qTo) % HeadingQuadrants;
        if (diff == 3)
            diff = 1;
        return diff switch
        {
            0 => 0.00f,
            1 => 0.16f, // ~90 deg turn
            _ => 0.62f  // ~180 deg U-turn reversal penalty!
        };
    }

    private static void TryConnectMicroSeam(
        List<PortalNode> nodes,
        List<List<PortalEdge>> adj,
        int u,
        int v,
        float maxMicroDistXZ = 0.55f,
        float maxDeltaY = FfxivPhysicsConstants.MaxStepHeight)
    {
        if (u == v)
            return;
        Vector3 pu = nodes[u].Position;
        Vector3 pv = nodes[v].Position;
        float dXZ = HorizontalDist(pu, pv);
        float dY = MathF.Abs(pu.Y - pv.Y);
        if (dXZ <= maxMicroDistXZ && dY <= maxDeltaY)
        {
            float d3 = Vector3.Distance(pu, pv);
            int q = ComputeHeadingQuadrant(pu, pv);
            if (!HasEquivalentWalkEdge(adj[u], v, d3))
                adj[u].Add(new PortalEdge(u, v, IsJump: false, d3, [pu, pv], null, q, q));
            if (dY <= FfxivPhysicsConstants.MaxStepHeight + 0.05f)
            {
                int qr = ComputeHeadingQuadrant(pv, pu);
                if (!HasEquivalentWalkEdge(adj[v], u, d3))
                    adj[v].Add(new PortalEdge(v, u, IsJump: false, d3, [pv, pu], null, qr, qr));
            }
        }
    }

    private static void ConnectCoplanarSameZoneMicroPortals(List<PortalNode> nodes, List<List<PortalEdge>> adj)
    {
        var byZone = new Dictionary<int, List<int>>();
        for (int i = 0; i < nodes.Count; i++)
        {
            int z = nodes[i].ZoneId;
            if (z < 0)
                continue;
            if (!byZone.TryGetValue(z, out var list))
            {
                list = [];
                byZone[z] = list;
            }
            list.Add(i);
        }

        foreach (var bucket in byZone.Values)
        {
            for (int i = 0; i < bucket.Count; i++)
            {
                int u = bucket[i];
                for (int j = i + 1; j < bucket.Count; j++)
                {
                    int v = bucket[j];
                    TryConnectMicroSeam(nodes, adj, u, v, maxMicroDistXZ: 0.52f);
                }
            }
        }
    }

    private static bool HasEquivalentWalkEdge(List<PortalEdge> edges, int toId, float dist)
    {
        for (int i = 0; i < edges.Count; i++)
        {
            var e = edges[i];
            if (!e.IsJump && e.ToId == toId && MathF.Abs(e.WalkDistance - dist) <= 0.25f)
                return true;
        }
        return false;
    }

    private static Vector3 GetPoiPosition(MacroPoiTable table, int poiIdx)
    {
        if (poiIdx == 0)
            return table.StartVec;
        if (poiIdx == table.GoalPoiIndex)
            return table.GoalFloorVec;
        if (poiIdx >= 1 && poiIdx <= table.Slots.Count)
            return table.Slots[poiIdx - 1].PositionVec;
        return table.StartVec;
    }

    private static int ComputeHeadingQuadrant(Vector3 from, Vector3 to) =>
        PolylineGeometry.ComputeHeadingQuadrant(from, to, HeadingQuadrants);

    private static int HeadingRadToQuadrant(float rad) =>
        PolylineGeometry.HeadingRadToQuadrant(rad, HeadingQuadrants);

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        PolylineGeometry.HorizontalDist(a, b);

    private static double ElapsedUs(long startStamp) =>
        (Stopwatch.GetTimestamp() - startStamp) * 1_000_000.0 / Stopwatch.Frequency;
}
