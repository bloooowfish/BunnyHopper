using System;
using System.Numerics;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Control;

/// <summary>
/// Unified closed-loop phase-space + cross-track maneuver controller and shared open-loop trigger evaluator
/// shared across:
///   1) BallisticJumpPlanner (offline 60Hz and 144Hz verification)
///   2) CourseSimulationRunner (headless multi-FPS regression harness)
///   3) LiveAutoPilotController (live Dalamud AutoPilot and Semi-Auto jump assist)
///
/// v0.2.7 control invariants:
///   - Velocity contract sanitization (MinLiftoffSpeed &lt;= TargetLiftoffSpeed &lt;= MaxLiftoffSpeed).
///   - Real FFXIV client speed resolution under active Sprint / Moonspore buffs (ctrl-&gt;IsWalking is binary).
///   - Brake-acceleration hysteresis: glides in Walk whenever launching from Walk fits inside MaxLiftoffSpeed
///     (eliminating mid-runway Stand 0.0 y/s chattering), uses 1-tick Stand reset only when MaxLiftoffSpeed is
///     strictly below Walk+startup liftoff speed, and escalates on repeated oscillation.
///   - Imminent-Lip &amp; Bevel-Slip hard guard: never outputs (Speed != Stand, PressJump == false) across LipOrigin.
///   - Asymmetric climbable landing gate (rejects &lt; -0.46y under-rim capsule hangs &gt; MaxStepHeight).
/// </summary>
public static class ClosedLoopManeuverDriver
{
    private const float CrossTrackGain = 3.2f;
    private const float MaxManeuverTimeoutSec = 4.0f;
    private const float MinWalkBrakeHoldSec = 0.080f;
    private const float BrakeEntrySpeedMargin = 0.20f;
    private const float BrakeExitSpeedMargin = 0.06f;
    private const float MaxClimbableUnderLandingDy = 0.46f;
    private const float MaxSteppedOverLandingDy = 0.65f;

    public static bool HasValidContract(in JumpManeuverContract c) =>
        c.FlightTimeNom > 0.05f && (c.Mode == SpeedMode.Stand || c.TargetLiftoffSpeed > 0.05f || c.MaxLiftoffSpeed > 0.05f);

    /// <summary>
    /// Resolves the actual horizontal target speed that the real FFXIV client will execute for a requested
    /// SpeedMode given active player buffs (NativeMovementExecutor only toggles ctrl-&gt;IsWalking).
    /// </summary>
    public static float ResolveEffectiveClientSpeed(
        SpeedMode requestedMode,
        MovementProfile profile,
        bool hasSprintBuff,
        bool hasMoonsporeBuff)
    {
        if (requestedMode == SpeedMode.Stand)
            return 0f;
        if (hasMoonsporeBuff && requestedMode != SpeedMode.Walk)
            return FfxivPhysicsConstants.MoonsporeSpeed;
        if (hasSprintBuff)
        {
            return requestedMode == SpeedMode.Walk
                ? FfxivPhysicsConstants.SprintWalkSpeed
                : FfxivPhysicsConstants.SprintSpeed;
        }
        return CharacterPhysicsSimulator.GetSpeedValue(requestedMode, profile, hasSprint: false);
    }

    /// <summary>
    /// Shared open-loop jump trigger evaluation used identically by CourseSimulationRunner and
    /// LiveAutoPilotController so offline validation and in-game execution never diverge on short
    /// or startup-overhang ramps. Anchors the final emergency edge fire to LipOrigin so waiting
    /// for velocity readiness never steps off the walkable ledge into JumpState.Falling first.
    /// </summary>
    public static bool EvaluateSharedOpenLoopJumpTrigger(
        RouteSegmentKind segKind,
        JumpEdge m,
        Vector3 playerPos,
        float playerSpeedXZ,
        Vector2 jumpDir,
        bool rollingTakeoffActive,
        bool hasAccelStartPos,
        Vector3 accelStartPos,
        float frameDt,
        MovementProfile profile,
        bool hasSprint,
        bool compensateDispatchFrame)
    {
        if (segKind != RouteSegmentKind.Jump)
            return false;
        if (m.Speed == SpeedMode.Stand)
            return true;

        float safeFrameDt = Math.Clamp(frameDt > 0f ? frameDt : (1f / 60f), 0.006f, 0.045f);
        Vector2 toTakeoff = new(m.TakeoffPoint.X - playerPos.X, m.TakeoffPoint.Z - playerPos.Z);
        float remainAlong = Vector2.Dot(toTakeoff, jumpDir);

        Vector3 lip = m.LipOrigin != default ? m.LipOrigin : m.TakeoffPoint;
        float remainToLip = Vector2.Dot(new Vector2(lip.X - playerPos.X, lip.Z - playerPos.Z), jumpDir);

        float spdVal = ResolveEffectiveClientSpeed(m.Speed, profile, hasSprint, hasMoonsporeBuff: false);
        float effectiveSpd = MathF.Max(playerSpeedXZ, MathF.Min(spdVal, 2.5f));
        float runwayLen = Vector2.Distance(
            new Vector2(m.RunwayStart.X, m.RunwayStart.Z),
            new Vector2(m.TakeoffPoint.X, m.TakeoffPoint.Z));

        float modeAccel = m.Speed == SpeedMode.Walk
            ? FfxivPhysicsConstants.WalkGroundAcceleration
            : FfxivPhysicsConstants.GroundAcceleration;
        float vTrig = MathF.Max(0f, spdVal - modeAccel * FfxivPhysicsConstants.JumpStartupDelay);
        float fullRunway = modeAccel > 0f ? (vTrig * vTrig) / (2f * modeAccel) + 0.14f : 0f;

        bool isPartialRampTrig = !rollingTakeoffActive &&
                                 hasAccelStartPos &&
                                 modeAccel > 0f &&
                                 !m.StandDuringStartup &&
                                 runwayLen >= 0.02f &&
                                 runwayLen + 0.08f < fullRunway &&
                                 m.Speed is SpeedMode.Walk or SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore;
        bool isZeroRunwayTrig = !rollingTakeoffActive &&
                                hasAccelStartPos &&
                                modeAccel > 0f &&
                                !m.StandDuringStartup &&
                                runwayLen < 0.02f &&
                                m.Speed is SpeedMode.Walk or SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore;

        if (isZeroRunwayTrig)
            return true;

        float triggerLead;
        if (runwayLen < 0.35f)
        {
            triggerLead = 0.02f;
        }
        else if (rollingTakeoffActive && runwayLen < 0.85f && safeFrameDt <= 0.020f)
        {
            triggerLead = 0.035f;
        }
        else
        {
            triggerLead = safeFrameDt <= 0.020f
                ? 0.02f
                : MathF.Min(0.05f, 0.02f + effectiveSpd * (safeFrameDt - 0.020f) * 0.50f);
        }

        if (compensateDispatchFrame && !isPartialRampTrig)
        {
            float dispatchLead = MathF.Min(0.12f, playerSpeedXZ * safeFrameDt);
            if (runwayLen < 0.35f)
                dispatchLead = MathF.Min(dispatchLead, runwayLen * 0.45f);
            triggerLead += dispatchLead;
        }

        float movedSinceAccel = hasAccelStartPos
            ? Vector2.Dot(new Vector2(playerPos.X - accelStartPos.X, playerPos.Z - accelStartPos.Z), jumpDir)
            : 0f;

        if (isPartialRampTrig)
        {
            float oneFrameTravel = MathF.Max(0.045f, playerSpeedXZ * safeFrameDt + 0.5f * modeAccel * safeFrameDt * safeFrameDt);
            bool nearWalkableLip = remainToLip <= oneFrameTravel + 0.035f || remainAlong <= -0.045f;

            float effMin = m.MinLiftoffSpeed > 0.2f && m.TargetLiftoffSpeed > 0.2f
                ? MathF.Min(m.MinLiftoffSpeed, m.TargetLiftoffSpeed)
                : m.MinLiftoffSpeed;
            if (m.TargetLiftoffSpeed > 0.5f && m.TargetLiftoffSpeed < spdVal - 0.10f)
            {
                float actualLiftoffNow = MathF.Min(spdVal, playerSpeedXZ + modeAccel * (FfxivPhysicsConstants.JumpStartupDelay + safeFrameDt));
                float predLiftoffSpd = actualLiftoffNow;
                float minNeededSpd = effMin > 0.2f
                    ? MathF.Min(m.TargetLiftoffSpeed - 0.15f, effMin + 0.08f)
                    : (m.TargetLiftoffSpeed - 0.15f);
                float actualLiftoffNext = MathF.Min(spdVal, playerSpeedXZ + modeAccel * (FfxivPhysicsConstants.JumpStartupDelay + 2f * safeFrameDt));
                bool wouldOvershootNext = m.MaxLiftoffSpeed > 0.2f &&
                                          m.MaxLiftoffSpeed < spdVal - 0.10f &&
                                          actualLiftoffNow >= MathF.Max(0.2f, effMin) &&
                                          actualLiftoffNext > m.MaxLiftoffSpeed;
                bool velReady = predLiftoffSpd >= minNeededSpd || wouldOvershootNext;
                bool distReached = movedSinceAccel >= runwayLen - triggerLead || remainAlong <= 0.01f;
                return (distReached && velReady) || nearWalkableLip;
            }

            return movedSinceAccel >= runwayLen - triggerLead || remainAlong <= -0.015f || nearWalkableLip;
        }

        float effectiveTriggerLead = MathF.Max(triggerLead, MathF.Min(0.055f, playerSpeedXZ * safeFrameDt * 0.90f));
        return remainAlong <= effectiveTriggerLead;
    }

    public static ManeuverControlResult Step(
        in JumpManeuverContract rawContract,
        in KinematicObservation obs,
        ref ManeuverDriverState state)
    {
        JumpManeuverContract contract = rawContract.Sanitize();
        float dt = Math.Clamp(obs.FrameDt > 0f ? obs.FrameDt : (1f / 60f), 0.004f, FfxivPhysicsConstants.MaxFrameDeltaClamp);
        state.ElapsedInManeuver += dt;
        if (state.PrevFrameDt > 0f && MathF.Abs(dt - state.PrevFrameDt) > 0.0015f)
            state.VariableDtDetected = true;
        state.PrevFrameDt = dt;
        bool useSmoothVarDt = obs.IsVariableFrameRate || state.VariableDtDetected;

        Vector2 axis = contract.AxisDirXZ;
        Vector2 perp = new(-axis.Y, axis.X);
        float lipY = state.HasRuntimeSnappedLipY ? state.RuntimeSnappedLipY : contract.LipOrigin.Y;
        Vector2 relToLip = new(contract.LipOrigin.X - obs.Position.X, contract.LipOrigin.Z - obs.Position.Z);
        float dLip = Vector2.Dot(relToLip, axis);
        float ePerp = -Vector2.Dot(relToLip, perp);
        float absPerp = MathF.Abs(ePerp);
        bool hasExplicitTakeoff = contract.WalkableTakeoffPoint != default;
        Vector3 walkableLip = hasExplicitTakeoff ? contract.WalkableTakeoffPoint : contract.LipOrigin;
        Vector2 relToTakeoff = new(walkableLip.X - obs.Position.X, walkableLip.Z - obs.Position.Z);
        float dTakeoff = Vector2.Dot(relToTakeoff, axis);
        float minRunwayFloorY = MathF.Min(contract.ApproachAnchor.Y, lipY);
        float maxRunwayFloorY = MathF.Max(contract.ApproachAnchor.Y, lipY);

        // 1. Airborne / post-liftoff tracking
        if (obs.JumpState is JumpState.Ascending or JumpState.Falling)
            state.LeftGround = true;

        if (state.LeftGround)
        {
            if (obs.JumpState == JumpState.Grounded)
            {
                float errXZ = Vector2.Distance(
                    new Vector2(obs.Position.X, obs.Position.Z),
                    new Vector2(contract.NominalLandingPoint.X, contract.NominalLandingPoint.Z));
                float signedDy = obs.Position.Y - contract.NominalLandingPoint.Y;
                float allowXZ = MathF.Max(0.75f, MathF.Max(contract.LandMarginFront, contract.LandMarginBack) + 0.25f);
                float effectiveMaxOverDy = (contract.Kind != JumpEdgeKind.DropOff && dLip <= -0.45f && contract.LandMarginFront >= 0.45f)
                    ? MathF.Max(MaxSteppedOverLandingDy, 1.05f)
                    : MaxSteppedOverLandingDy;
                float effectiveAllowXZ = (contract.Kind != JumpEdgeKind.DropOff && dLip <= -0.45f && signedDy > MaxSteppedOverLandingDy && signedDy <= effectiveMaxOverDy)
                    ? MathF.Max(allowXZ, 1.35f)
                    : allowXZ;
                // Reject < -0.46y under-rim capsule hemisphere hangs (> MaxStepHeight = 0.51y) so they never masquerade as valid pillar landings.
                bool ok = errXZ <= effectiveAllowXZ &&
                          signedDy >= -MaxClimbableUnderLandingDy &&
                          signedDy <= effectiveMaxOverDy;
                if (!ok &&
                    contract.Kind == JumpEdgeKind.DropOff &&
                    signedDy > MaxSteppedOverLandingDy &&
                    obs.Position.Y <= maxRunwayFloorY + 0.35f &&
                    dLip > -(contract.TargetLandDistXZ - 0.20f) &&
                    absPerp <= MathF.Max(0.45f, contract.SafeLateralHalfWidth + 0.25f))
                {
                    // Stepped/bevelled DropOff grazed ground mid-descent above NominalLandingPoint; continue descending.
                    state.LeftGround = false;
                }
                else
                {
                    return new ManeuverControlResult(
                        new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                        ok ? ManeuverDriverStatus.Completed : ManeuverDriverStatus.AbortedNeedReplan,
                        0f,
                        0f,
                        0f);
                }
            }
            else
            {
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                    ManeuverDriverStatus.Airborne,
                    0f,
                    0f,
                    0f);
            }
        }

        // Grounded slide completion for stepped/bevelled DropOffs that reach NominalLandingPoint without entering Falling.
        if (contract.Kind == JumpEdgeKind.DropOff && obs.JumpState == JumpState.Grounded && dLip <= -0.25f)
        {
            float errXZ = Vector2.Distance(
                new Vector2(obs.Position.X, obs.Position.Z),
                new Vector2(contract.NominalLandingPoint.X, contract.NominalLandingPoint.Z));
            float signedDy = obs.Position.Y - contract.NominalLandingPoint.Y;
            float allowXZ = MathF.Max(0.75f, MathF.Max(contract.LandMarginFront, contract.LandMarginBack) + 0.25f);
            if ((obs.Position.Y <= minRunwayFloorY - 0.15f || dLip <= -(contract.TargetLandDistXZ - 0.35f)) &&
                errXZ <= allowXZ &&
                signedDy >= -MaxClimbableUnderLandingDy &&
                signedDy <= MaxSteppedOverLandingDy)
            {
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                    ManeuverDriverStatus.Completed,
                    0f,
                    0f,
                    ePerp);
            }
        }

        // Strict pre-liftoff platform floor guard: if player is perched on a lower rim (> 0.48y below runway/lip floor,
        // unclimbable by FFXIV MaxStepHeight = 0.51y), abort immediately instead of charging forward off the cliff!
        // For DropOff past/at the lip (dLip <= 0.45y), allow grounded descent down a bevel toward NominalLandingPoint.Y.
        float minAllowedGroundedY = (contract.Kind == JumpEdgeKind.DropOff && dLip <= 0.45f)
            ? MathF.Min(minRunwayFloorY, contract.NominalLandingPoint.Y) - 0.48f
            : minRunwayFloorY - 0.48f;
        if (state.ElapsedInManeuver > MaxManeuverTimeoutSec ||
            (obs.JumpState == JumpState.Grounded &&
             (obs.Position.Y < minAllowedGroundedY || obs.Position.Y > maxRunwayFloorY + 1.35f)))
        {
            return new ManeuverControlResult(
                new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                ManeuverDriverStatus.AbortedNeedReplan,
                0f,
                0f,
                0f);
        }

        if (obs.JumpState == JumpState.Grounded)
        {
            if (!state.HasPeakGroundedY || obs.Position.Y > state.PeakGroundedY)
            {
                state.PeakGroundedY = obs.Position.Y;
                state.HasPeakGroundedY = true;
            }
        }

        // If Jump was already dispatched, hold target speed and heading through JumpStartupDelay (66.4ms)
        if (state.JumpCommanded)
        {
            state.AirWaitTimer += dt;
            if (obs.JumpState == JumpState.Grounded && state.AirWaitTimer > 0.22f)
            {
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                    ManeuverDriverStatus.AbortedNeedReplan,
                    0f,
                    0f,
                    0f);
            }

            SpeedMode startupMode = contract.Mode;
            if (obs.JumpState == JumpState.Startup && state.StartupWalkTrimRemaining > 0)
            {
                state.StartupWalkTrimRemaining--;
                startupMode = SpeedMode.Walk;
            }
            else if (obs.JumpState == JumpState.Startup &&
                     contract.Mode != SpeedMode.Stand &&
                     contract.Mode != SpeedMode.Walk)
            {
                float vCruiseSt = ResolveEffectiveClientSpeed(contract.Mode, obs.Profile, obs.HasSprintBuff, obs.HasMoonsporeBuff);
                float walkCruiseSt = ResolveEffectiveClientSpeed(SpeedMode.Walk, obs.Profile, obs.HasSprintBuff, obs.HasMoonsporeBuff);
                float walkFineCapSt = MathF.Min(
                    walkCruiseSt,
                    CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Walk, obs.Profile, hasSprint: false));
                float curSpdSt = obs.VelocityXZ.Length();
                float elapsedStartupBeforeTick = MathF.Max(0f, state.AirWaitTimer - dt);
                int remTicksSt = Math.Max(1, (int)MathF.Ceiling((FfxivPhysicsConstants.JumpStartupDelay - elapsedStartupBeforeTick - 1e-5f) / dt));
                remTicksSt = Math.Max(1, remTicksSt - 1); // no acceleration on the liftoff tick
                float vIfFull = MathF.Min(vCruiseSt, curSpdSt + FfxivPhysicsConstants.GroundAcceleration * remTicksSt * dt);
                if (curSpdSt < walkFineCapSt - 0.05f && vIfFull > contract.TargetLiftoffSpeed + 0.25f)
                {
                    float vWalkSt = MathF.Min(walkFineCapSt, curSpdSt + FfxivPhysicsConstants.WalkGroundAcceleration * dt);
                    float vAfterWalk = MathF.Min(vCruiseSt, vWalkSt + FfxivPhysicsConstants.GroundAcceleration * (remTicksSt - 1) * dt);
                    if (vAfterWalk >= contract.MinLiftoffSpeed - 0.15f)
                        startupMode = SpeedMode.Walk;
                }
            }
            Vector2 startupDir = startupMode == SpeedMode.Stand ? Vector2.Zero : axis;
            return new ManeuverControlResult(
                new MoveCommand(startupDir, startupMode, false),
                ManeuverDriverStatus.Accelerating,
                contract.TargetLiftoffSpeed,
                contract.TargetLandDistXZ,
                0f);
        }

        // 2. Longitudinal distance to lip (dLip > 0 means upstream of LipOrigin) and cross-track error ePerp were computed above.

        if (contract.Kind == JumpEdgeKind.Jump && dLip < -0.18f)
        {
            return new ManeuverControlResult(
                new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                ManeuverDriverStatus.AbortedNeedReplan,
                0f,
                0f,
                ePerp);
        }

        float vCruise = ResolveEffectiveClientSpeed(contract.Mode, obs.Profile, obs.HasSprintBuff, obs.HasMoonsporeBuff);
        float walkCruise = ResolveEffectiveClientSpeed(SpeedMode.Walk, obs.Profile, obs.HasSprintBuff, obs.HasMoonsporeBuff);
        float walkFineCap = MathF.Min(
            walkCruise,
            CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Walk, obs.Profile, hasSprint: false));
        float walkStep = walkCruise * dt;
        float accel = contract.Mode == SpeedMode.Walk
            ? FfxivPhysicsConstants.WalkGroundAcceleration
            : FfxivPhysicsConstants.GroundAcceleration;

        float vAlong = MathF.Max(0f, Vector2.Dot(obs.VelocityXZ, axis));
        float vParallel = obs.JumpState == JumpState.Landing ? 0f : obs.VelocityXZ.Length();
        float vLateral = Vector2.Dot(obs.VelocityXZ, perp);

        float baseLatGate = MathF.Max(0.035f, contract.SafeLateralHalfWidth * 0.75f);
        float maxSafeLatGate = MathF.Max(baseLatGate, contract.SafeLateralHalfWidth * 0.90f);
        float lateralGate = MathF.Min(maxSafeLatGate, MathF.Max(baseLatGate, walkStep * 0.55f));

        // Stand-jump alignment guard: walk/stop cleanly at walkableLip before triggering
        if (contract.Kind == JumpEdgeKind.Jump && contract.Mode == SpeedMode.Stand)
        {
            float standD = hasExplicitTakeoff ? dTakeoff : dLip;
            Vector2 toStandLip = hasExplicitTakeoff ? relToTakeoff : relToLip;
            float spdXZ = obs.VelocityXZ.Length();
            float standTol = MathF.Max(0.14f, walkStep * 1.15f);
            if (MathF.Abs(standD) <= standTol && absPerp <= lateralGate && spdXZ <= 0.25f)
            {
                state.JumpCommanded = true;
                state.AirWaitTimer = 0f;
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, PressJump: true),
                    ManeuverDriverStatus.JumpTriggered,
                    0f,
                    0f,
                    ePerp);
            }

            if (MathF.Abs(standD) <= standTol && absPerp <= lateralGate && spdXZ > 0.25f)
            {
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                    ManeuverDriverStatus.BrakingEnvelope,
                    0f,
                    0f,
                    ePerp);
            }

            float distLip = toStandLip.Length();
            Vector2 dirLip = distLip > 1e-4f ? toStandLip / distLip : axis;
            return new ManeuverControlResult(
                new MoveCommand(dirLip, SpeedMode.Walk, false),
                ManeuverDriverStatus.Approaching,
                0f,
                0f,
                ePerp);
        }

        // Drop-off speed envelope: downshift smoothly to Walk (never slamming Stand 0.0 y/s mid-approach unless target < 0.8 y/s)
        // with hysteresis hold to prevent Sprint/Jog -> Stand -> Jog oscillation right before the ledge.
        float brakeLatencySec = dt + MathF.Max(0f, obs.DispatchLatencySec);
        float effBrakeLat = obs.DispatchLatencySec > 0f ? 1.5f * dt : dt;
        if (contract.Kind == JumpEdgeKind.DropOff)
        {
            float curSpdDrop = obs.VelocityXZ.Length();
            if (contract.TargetLandDistXZ <= 2.50f &&
                dLip >= -0.05f &&
                curSpdDrop > 0.65f &&
                Vector2.Dot(obs.VelocityXZ, axis) < curSpdDrop * 0.75f)
            {
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                    ManeuverDriverStatus.BrakingEnvelope,
                    vParallel,
                    vParallel * contract.FlightTimeNom,
                    ePerp);
            }

            // Brake only when cruise speed exceeds the baked safe upper bound (MaxLiftoffSpeed), not TargetLiftoffSpeed,
            // so wide Jog DropOffs with MaxLiftoffSpeed=7.20 do not falsely downshift to Walk on bevelled stone lips.
            float dropSpeedCap = contract.MaxLiftoffSpeed > 0.1f ? contract.MaxLiftoffSpeed : contract.TargetLiftoffSpeed;
            float dropBrakeWindow = MathF.Max(0.20f, vParallel * effBrakeLat + 0.10f);
            bool walkDropIsSafe = walkCruise >= contract.MinLiftoffSpeed - 0.15f;
            float predDropSpeed = PredictSpeedAfterDuration(vParallel, vCruise, accel, dt + brakeLatencySec);
            bool needDropSlowdown = dropSpeedCap > 0.1f &&
                                    dropSpeedCap < vCruise - 0.15f &&
                                    dLip <= dropBrakeWindow &&
                                    (walkDropIsSafe || dLip > 0.35f);
            if (state.InBrakingLatch)
            {
                state.BrakeHoldTimer += dt;
                if (!needDropSlowdown ||
                    (!walkDropIsSafe && dLip <= 0.35f) ||
                    (state.BrakeHoldTimer >= MinWalkBrakeHoldSec && vParallel <= MathF.Max(walkCruise + 0.10f, dropSpeedCap + 0.10f)))
                {
                    state.InBrakingLatch = false;
                    state.BrakeHoldTimer = 0f;
                }
            }
            else if (needDropSlowdown &&
                     (vParallel > MathF.Max(walkCruise + 0.15f, dropSpeedCap + 0.20f) ||
                      predDropSpeed > MathF.Max(walkCruise + 0.15f, dropSpeedCap + 0.15f)))
            {
                state.InBrakingLatch = true;
                state.BrakeHoldTimer = 0f;
            }

            if (state.InBrakingLatch)
            {
                bool hardStopOnly = dropSpeedCap < 0.80f;
                Vector2 brakeSteer = hardStopOnly ? Vector2.Zero : ComputeCrossTrackSteer(axis, perp, ePerp, 0.35f);
                return new ManeuverControlResult(
                    new MoveCommand(brakeSteer, hardStopOnly ? SpeedMode.Stand : SpeedMode.Walk, false),
                    ManeuverDriverStatus.BrakingEnvelope,
                    vParallel,
                    vParallel * contract.FlightTimeNom,
                    ePerp);
            }

            if (absPerp > lateralGate && dLip >= -0.05f)
            {
                Vector2 alignDropSteer = ComputeCrossTrackSteer(axis, perp, ePerp, maxCorrectionSin: 0.75f);
                return new ManeuverControlResult(
                    new MoveCommand(alignDropSteer, SpeedMode.Walk, false),
                    ManeuverDriverStatus.Approaching,
                    vParallel,
                    vParallel * contract.FlightTimeNom,
                    ePerp);
            }

            Vector2 steerDrop = ComputeCrossTrackSteer(axis, perp, ePerp, maxCorrectionSin: 0.45f);
            return new ManeuverControlResult(
                new MoveCommand(steerDrop, contract.Mode, false),
                ManeuverDriverStatus.Accelerating,
                vParallel,
                vParallel * contract.FlightTimeNom,
                ePerp);
        }

        // 3. Post-dwell / off-axis ApproachAnchor pre-alignment: if entering a jump laterally outside lateralGate
        // while already near/inside the runway span, align cleanly to ApproachAnchor in Walk before full Jog/Sprint!
        float runwaySpan = Vector2.Distance(
            new Vector2(contract.ApproachAnchor.X, contract.ApproachAnchor.Z),
            new Vector2(contract.LipOrigin.X, contract.LipOrigin.Z));
        float innerLateralExit = MathF.Max(0.025f, lateralGate * 0.70f);
        bool isShortPrecisionJump = contract.Kind == JumpEdgeKind.Jump && runwaySpan < 0.25f;
        float walkableSpan = hasExplicitTakeoff
            ? Vector2.Distance(
                new Vector2(contract.ApproachAnchor.X, contract.ApproachAnchor.Z),
                new Vector2(walkableLip.X, walkableLip.Z))
            : runwaySpan;
        bool needFullRunwayFromAnchor = contract.Kind == JumpEdgeKind.Jump &&
                                        hasExplicitTakeoff &&
                                        walkableSpan >= 0.12f &&
                                        walkableSpan < 0.35f &&
                                        contract.TargetLiftoffSpeed >= 4.5f &&
                                        vAlong <= 0.25f &&
                                        dTakeoff < walkableSpan - MathF.Max(0.025f, walkStep * 0.75f);
        if (!state.ApproachAlignedLatch)
        {
            Vector2 toAnchor = new(contract.ApproachAnchor.X - obs.Position.X, contract.ApproachAnchor.Z - obs.Position.Z);
            float distAnchor = toAnchor.Length();
            float anchorTol = MathF.Max(0.06f, walkStep * 0.70f);
            float anchorBrakeDist = MathF.Max(0.08f, walkStep * 1.05f);
            bool slowEnoughForTightAlign = isShortPrecisionJump && contract.TargetLiftoffSpeed < vCruise - 0.35f
                ? vParallel <= walkCruise + 0.35f
                : vParallel < 1.50f;
            bool wantTightAnchorAlign = needFullRunwayFromAnchor ||
                                        (isShortPrecisionJump &&
                                         slowEnoughForTightAlign &&
                                         distAnchor > anchorTol &&
                                         (absPerp > MathF.Min(0.045f, innerLateralExit) || dLip < runwaySpan - 0.05f));
            if (!wantTightAnchorAlign && (absPerp <= lateralGate || dLip > runwaySpan + 0.55f))
            {
                state.ApproachAlignedLatch = true;
            }
            else if ((!needFullRunwayFromAnchor && distAnchor <= anchorTol) ||
                     (!wantTightAnchorAlign && (distAnchor <= 0.08f || absPerp <= innerLateralExit)))
            {
                state.ApproachAlignedLatch = true;
            }
            else if (wantTightAnchorAlign && state.ElapsedInManeuver >= 0.85f)
            {
                state.AbortedDueToRunwayInstability = true;
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                    ManeuverDriverStatus.AbortedNeedReplan,
                    0f,
                    0f,
                    ePerp);
            }
            else
            {
                bool precisionPreStop = isShortPrecisionJump &&
                                        contract.TargetLiftoffSpeed < vCruise - 0.35f &&
                                        obs.VelocityXZ.Length() > 0.35f &&
                                        distAnchor <= MathF.Max(0.14f, anchorBrakeDist);
                bool hardStopAtAnchor = !needFullRunwayFromAnchor &&
                                        (precisionPreStop ||
                                         (wantTightAnchorAlign && distAnchor <= anchorBrakeDist && obs.VelocityXZ.Length() > 0.35f));
                Vector2 dirAnchor = hardStopAtAnchor ? Vector2.Zero : (distAnchor > 1e-4f ? toAnchor / distAnchor : axis);
                return new ManeuverControlResult(
                    new MoveCommand(dirAnchor, hardStopAtAnchor ? SpeedMode.Stand : SpeedMode.Walk, false),
                    ManeuverDriverStatus.Approaching,
                    0f,
                    0f,
                    ePerp);
            }
        }

        // 180-deg reverse-momentum brake strictly on slow precision jumps (e.g. PureRun 4.90 y/s), never Sprint/Jog
        if (contract.Kind == JumpEdgeKind.Jump &&
            !obs.HasSprintBuff &&
            !obs.HasMoonsporeBuff &&
            contract.TargetLiftoffSpeed < 6.0f &&
            Vector2.Dot(obs.VelocityXZ, axis) < -0.50f &&
            dLip <= runwaySpan + 0.30f &&
            contract.TargetLiftoffSpeed < vCruise - 0.35f)
        {
            return new ManeuverControlResult(
                new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                ManeuverDriverStatus.BrakingEnvelope,
                0f,
                0f,
                ePerp);
        }

        // 4. Forward prediction across dispatch latency + JumpStartupDelay (66.4ms)
        bool hasDispatchTick = obs.DispatchLatencySec > 0f;
        int startupTicks = GetStartupTickCount(dt, hasDispatchTick);
        float tauEff = useSmoothVarDt
            ? ComputeSmoothVarTau(dt, startupTicks, hasDispatchTick)
            : (startupTicks * dt);
        PredictStartup(vParallel, vCruise, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt, out float predLiftoffSpeed, out float startupTravel);
        float predLandDistXZ = (startupTravel - dLip) + predLiftoffSpeed * contract.FlightTimeNom;

        tauEff = MathF.Max(0f, tauEff - dt); // no acceleration on the liftoff tick
        float vTrigTarget = MathF.Max(0f, contract.TargetLiftoffSpeed - accel * tauEff);
        PredictStartup(vTrigTarget, vCruise, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt, out _, out float dTrigTarget);
        float rampAccelDistFromWalk = vTrigTarget > walkFineCap
            ? (vTrigTarget * vTrigTarget - walkFineCap * walkFineCap) / (2f * accel)
            : 0f;
        float desiredRampStartDist = dTrigTarget + rampAccelDistFromWalk;
        float trigPointFromLip = hasExplicitTakeoff
            ? MathF.Max(dTrigTarget, dLip - dTakeoff)
            : dTrigTarget;
        float effectiveRampStartDist = trigPointFromLip + rampAccelDistFromWalk;
        float nextEulerSpeed = accel > 0f ? MathF.Min(vCruise, vParallel + accel * dt) : MathF.Min(vParallel, vCruise);
        float singleFrameStep = nextEulerSpeed * dt;
        float oneTickCoastDist = vParallel * dt + 0.04f;
        float oneFrameStep = MathF.Max(0.045f, singleFrameStep);
        float nextFrameWalkableTravel = MathF.Max(0.045f, singleFrameStep);

        bool lateralReady = absPerp <= lateralGate && (MathF.Abs(vLateral) <= 1.15f || absPerp <= 0.05f);

        if (contract.Kind == JumpEdgeKind.Jump && state.InBrakingLatch && vParallel <= 0.25f)
        {
            state.InBrakingLatch = false;
            state.BrakeHoldTimer = 0f;
        }

        // 5. Capsule bevel-slip & imminent-lip hard invariant (Q4.2):
        // Never allow (Speed != Stand, PressJump == false) when the next frame would cross LipOrigin or when the
        // character capsule has begun drooping down the actual lip or side-rim bevel (> 0.10y drop from PeakGroundedY).
        // Restrict bevelDrooping to the lip/side-rim zone so interior dome polygon ring dips on Sylphstep mushrooms
        // (e.g. dLip = +1.00..+1.21y) never fire premature short jumps into the void.
        bool inLipOrSideRimZone =
            (dLip <= MathF.Max(0.24f, oneFrameStep + 0.16f) && dLip >= -0.16f) ||
            (absPerp > MathF.Max(0.16f, contract.SafeLateralHalfWidth * 0.85f) && obs.Position.Y < minRunwayFloorY - 0.10f);
        bool bevelDrooping = inLipOrSideRimZone &&
                             obs.JumpState == JumpState.Grounded &&
                             state.HasPeakGroundedY &&
                             obs.Position.Y < state.PeakGroundedY - 0.10f &&
                             obs.Position.Y < lipY - 0.10f;
        bool imminentLip = dLip <= oneFrameStep + 0.040f && dLip >= -0.14f;
        bool brakingWalkPastTakeoff = hasExplicitTakeoff &&
                                      state.InBrakingLatch &&
                                      vParallel > 0.35f &&
                                      dTakeoff <= singleFrameStep + 0.025f &&
                                      dTakeoff >= -0.22f;

        // Universal WalkableTakeoffPoint overshoot guard: if player lands/starts past or too close to
        // WalkableTakeoffPoint without enough predicted speed to clear the gap (e.g. curved mushroom rim
        // where LipOrigin sits in mid-air ahead of the edge), step back to ApproachAnchor or abort instead
        // of accelerating straight off the rim unlaunched!
        float walkableSpanForGuard = hasExplicitTakeoff
            ? Vector2.Distance(
                new Vector2(contract.ApproachAnchor.X, contract.ApproachAnchor.Z),
                new Vector2(walkableLip.X, walkableLip.Z))
            : 0f;
        if (contract.Kind == JumpEdgeKind.Jump &&
            hasExplicitTakeoff &&
            walkableSpanForGuard >= 0.25f &&
            dTakeoff <= singleFrameStep + 0.025f)
        {
            float predSpeedNow = predLiftoffSpeed;
            if (predSpeedNow < contract.MinLiftoffSpeed - 0.15f)
            {
                bool canAccelOneMoreTickBeforeLip = false;
                if (dTakeoff > 0.01f && dLip >= singleFrameStep + startupTravel - 0.10f)
                {
                    PredictStartup(nextEulerSpeed, vCruise, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt, out float nextPredV, out float nextStartupTravel);
                    canAccelOneMoreTickBeforeLip = nextPredV >= contract.MinLiftoffSpeed - 0.10f &&
                                                   (dLip - singleFrameStep) >= nextStartupTravel - 0.12f;
                }
                if (!canAccelOneMoreTickBeforeLip)
                {
                    if (dTakeoff >= -0.40f && state.ElapsedInManeuver < 0.65f)
                    {
                        if (!(obs.VelocityXZ.Length() < 0.25f && dTakeoff > 0.08f))
                            state.InLateralAlignLatch = true;
                        Vector2 toApproach = new(contract.ApproachAnchor.X - obs.Position.X, contract.ApproachAnchor.Z - obs.Position.Z);
                        float distApp = toApproach.Length();
                        Vector2 backDir = distApp > 1e-4f ? toApproach / distApp : -axis;
                        return new ManeuverControlResult(
                            new MoveCommand(backDir, SpeedMode.Walk, false),
                            ManeuverDriverStatus.Approaching,
                            predSpeedNow,
                            predSpeedNow * contract.FlightTimeNom,
                            ePerp);
                    }

                    // Step-back timed out (e.g. blocked by wall/step behind takeoff) or overshot too far:
                    // mark runway unstable so LiveAutoPilot blacklists this edge and reroutes immediately.
                    state.AbortedDueToRunwayInstability = true;
                    return new ManeuverControlResult(
                        new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                        ManeuverDriverStatus.AbortedNeedReplan,
                        predSpeedNow,
                        predSpeedNow * contract.FlightTimeNom,
                        ePerp);
                }
            }
        }

        // 6. Universal Phase-Space Jump Trigger Condition (evaluated BEFORE lateral walk-back or braking!)
        float marginSpeedAllowance = (contract.Mode != SpeedMode.Walk &&
                                      contract.FlightTimeNom > 0.12f &&
                                      contract.LandMarginBack >= 0.45f &&
                                      (contract.NominalLandingPoint.Y - lipY) <= 1.0f)
            ? MathF.Min(0.85f, ((contract.LandMarginBack - 0.20f) * 0.65f) / contract.FlightTimeNom)
            : 0f;
        float effectiveMaxLiftoffSpeed = MathF.Min(
            vCruise,
            MathF.Max(contract.MaxLiftoffSpeed, contract.TargetLiftoffSpeed + marginSpeedAllowance));
        bool cruiseSafeWithoutBrake = contract.Mode != SpeedMode.Walk &&
                                      (vCruise - contract.TargetLiftoffSpeed) <= 0.85f &&
                                      effectiveMaxLiftoffSpeed >= vCruise - 0.06f &&
                                      contract.LandMarginBack >= 0.45f;
        bool cruiseRollingStraightIn = contract.Mode != SpeedMode.Walk &&
                                       contract.TargetLiftoffSpeed >= vCruise - 0.25f &&
                                       absPerp <= 0.18f &&
                                       vAlong >= vCruise * 0.80f;
        bool skipBrakeForCruise = cruiseSafeWithoutBrake ||
                                  cruiseRollingStraightIn ||
                                  (contract.Mode != SpeedMode.Walk &&
                                   contract.MaxLiftoffSpeed >= vCruise - 0.05f &&
                                   (vCruise - contract.TargetLiftoffSpeed) <= 0.85f);

        float vNext = nextEulerSpeed;
        float stepNext = singleFrameStep;
        float dLipNext = dLip - stepNext;
        float dTakeoffNext = dTakeoff - stepNext;
        PredictStartup(vNext, vCruise, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt, out float predLiftoffNext, out float startupTravelNext);
        float predLandNext = (startupTravelNext - dLipNext) + predLiftoffNext * contract.FlightTimeNom;

        float oneTickLandStep = MathF.Max(0.02f, predLandNext - predLandDistXZ);
        bool downwardSlopeHighUphill = contract.Kind == JumpEdgeKind.Jump &&
                                       contract.ApproachAnchor.Y > lipY + 0.12f &&
                                       (contract.NominalLandingPoint.Y - lipY) > 1.35f;
        float cliffMargin = vParallel >= 4.0f ? 0.004f : 0f;
        bool explicitTakeoffCliffCross = hasExplicitTakeoff && walkableSpan >= 0.04f && dTakeoffNext < cliffMargin;
        float frontMarginFrac = downwardSlopeHighUphill ? 0.85f : 0.65f;
        float minLeadAllowance = MathF.Max(0.035f, oneTickLandStep * frontMarginFrac);
        float minAcceptLand = contract.TargetLandDistXZ - MathF.Min(contract.LandMarginFront * frontMarginFrac, minLeadAllowance);
        float maxAcceptLand = contract.TargetLandDistXZ + MathF.Max(0.08f, contract.LandMarginBack * 0.82f);
        float safeFrontFloor = contract.TargetLandDistXZ - MathF.Max(0.10f, contract.LandMarginFront * 0.90f);
        bool speedOvershootAtLipNext = predLiftoffNext > effectiveMaxLiftoffSpeed + 0.08f &&
                                       (startupTravelNext >= dLipNext - 0.06f || predLandNext > contract.TargetLandDistXZ) &&
                                       (predLandNext > maxAcceptLand ||
                                        MathF.Abs(predLandNext - contract.TargetLandDistXZ) >= MathF.Abs(predLandDistXZ - contract.TargetLandDistXZ)); // never trade a better landing for a speed cap
        float effectiveFrontFloor = (hasExplicitTakeoff && walkableSpan >= 0.04f && dTakeoff <= 0f && predLiftoffSpeed >= contract.MinLiftoffSpeed)
            ? (safeFrontFloor - 0.12f)
            : safeFrontFloor;
        bool wouldOvershootNext = predLandDistXZ >= effectiveFrontFloor &&
                                  (predLandNext > maxAcceptLand ||
                                   speedOvershootAtLipNext ||
                                   dLipNext < -0.04f ||
                                   explicitTakeoffCliffCross);

        float setbackForCruise = MathF.Max(0f, predLiftoffSpeed * contract.FlightTimeNom - contract.TargetLandDistXZ);
        float corridorEntryDist = dTrigTarget + setbackForCruise + MathF.Max(0.35f, contract.LandMarginFront * 0.60f);
        bool dLipInCorridor = dLip <= corridorEntryDist && dLip >= -0.06f;
        bool speedInWindow = predLiftoffSpeed >= contract.MinLiftoffSpeed - 0.08f &&
                             predLiftoffSpeed <= effectiveMaxLiftoffSpeed + 0.08f;
        bool landInWindow = (predLandDistXZ >= minAcceptLand && predLandDistXZ <= maxAcceptLand) ||
                            (wouldOvershootNext && predLandDistXZ <= maxAcceptLand);

        int chosenWalkTrimTicks = 0;
        float launchPredSpeed = predLiftoffSpeed;
        float launchPredLand = predLandDistXZ;
        if (contract.Mode != SpeedMode.Walk &&
            contract.Mode != SpeedMode.Stand &&
            vParallel < walkFineCap - 0.05f &&
            (!speedInWindow || !landInWindow || predLiftoffSpeed > contract.TargetLiftoffSpeed + 0.25f) &&
            (predLiftoffSpeed > contract.TargetLiftoffSpeed + 0.20f || predLandDistXZ > maxAcceptLand))
        {
            if (TryPredictWalkTrimmedStartup(
                    vParallel, vCruise, walkFineCap, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt,
                    dLip, contract.FlightTimeNom, contract.TargetLandDistXZ,
                    minAcceptLand, maxAcceptLand, contract.MinLiftoffSpeed, effectiveMaxLiftoffSpeed,
                    out int trimK, out float trimV, out _, out float trimLand))
            {
                chosenWalkTrimTicks = trimK;
                launchPredSpeed = trimV;
                launchPredLand = trimLand;
                speedInWindow = true;
                landInWindow = true;
            }
        }

        bool nonUphillSprintRunway = obs.HasSprintBuff &&
                                     !obs.HasMoonsporeBuff &&
                                     (contract.LipOrigin.Y - contract.ApproachAnchor.Y) <= 0.15f;
        float sprintSetbackAllow = nonUphillSprintRunway
            ? MathF.Max(0f, setbackForCruise) + 0.08f
            : 0f;
        float extraStartupUpstream = MathF.Max(0f, startupTravel - (dLip - dTakeoff));
        bool withinTakeoffWindow = !hasExplicitTakeoff ||
                                   !(obs.HasSprintBuff || obs.HasMoonsporeBuff) ||
                                   dTakeoff <= MathF.Max(0.22f, extraStartupUpstream + singleFrameStep + 0.04f) + sprintSetbackAllow;
        bool uphillUpwardJump = contract.Kind == JumpEdgeKind.Jump &&
                                (lipY - contract.ApproachAnchor.Y) > 0.12f &&
                                (contract.NominalLandingPoint.Y - lipY) > 0.25f;
        float uphillLeadTol = MathF.Max(0.04f, singleFrameStep * 0.55f);
        bool uphillLiftoffReady = !uphillUpwardJump ||
                                  (dLip - startupTravel <= uphillLeadTol) ||
                                  (hasExplicitTakeoff && dTakeoffNext < cliffMargin) ||
                                  (speedOvershootAtLipNext && (dLip - startupTravel) <= 0.22f && predLandDistXZ >= safeFrontFloor);
        bool tooFarBehindLipForPrecision = isShortPrecisionJump &&
                                           (dLip - startupTravel) > 0.14f &&
                                           predLiftoffNext <= effectiveMaxLiftoffSpeed + 0.08f &&
                                           predLandNext <= maxAcceptLand &&
                                           (!hasExplicitTakeoff || dTakeoffNext >= cliffMargin);
        if (lateralReady && dLipInCorridor && withinTakeoffWindow && uphillLiftoffReady && !tooFarBehindLipForPrecision && speedInWindow && landInWindow)
        {
            state.JumpCommanded = true;
            state.AirWaitTimer = 0f;
            state.InBrakingLatch = false;
            Vector2 launchDir = ComputeCrossTrackSteer(axis, perp, ePerp, 0.15f);
            SpeedMode triggerMode = contract.Mode;
            state.StartupWalkTrimRemaining = 0;
            if (chosenWalkTrimTicks > 0)
            {
                triggerMode = SpeedMode.Walk;
                state.StartupWalkTrimRemaining = (byte)(chosenWalkTrimTicks - 1);
            }
            else if (contract.Mode != SpeedMode.Walk &&
                     contract.Mode != SpeedMode.Stand &&
                     vParallel < walkFineCap - 0.05f &&
                     predLiftoffSpeed > contract.TargetLiftoffSpeed + 0.25f)
            {
                float vWalkTick0 = MathF.Min(walkFineCap, vParallel + FfxivPhysicsConstants.WalkGroundAcceleration * dt);
                int remAfterTick0 = Math.Max(0, startupTicks - 2);
                float vAfterWalkTick0 = MathF.Min(vCruise, vWalkTick0 + accel * remAfterTick0 * dt);
                if (vAfterWalkTick0 >= contract.MinLiftoffSpeed - 0.15f)
                    triggerMode = SpeedMode.Walk;
            }
            return new ManeuverControlResult(
                new MoveCommand(launchDir, triggerMode, PressJump: true),
                ManeuverDriverStatus.JumpTriggered,
                launchPredSpeed,
                launchPredLand,
                ePerp);
        }

        // Imminent-lip / bevel-droop emergency resolution: either launch now (if speed & alignment can plausibly reach)
        // or slam Stand (while moving safely upstream of walkable lip) / AbortedNeedReplan on the ledge so we NEVER walk off into JumpState.Falling unlaunched!
        bool imminentTakeoffCliff = hasExplicitTakeoff &&
                                    walkableSpan >= 0.04f &&
                                    dTakeoff <= 0.02f &&
                                    dTakeoff >= -0.16f &&
                                    vParallel >= 1.5f &&
                                    predLiftoffSpeed >= contract.MinLiftoffSpeed - 0.15f;
        if (imminentLip || brakingWalkPastTakeoff || bevelDrooping || imminentTakeoffCliff)
        {
            float emergencyLatAllow = MathF.Max(0.16f, MathF.Max(lateralGate * 1.25f, contract.SafeLateralHalfWidth * 0.90f));
            float emergencyMinSpeed = MathF.Max(1.50f, contract.MinLiftoffSpeed - MathF.Max(0.35f, contract.LandMarginFront / MathF.Max(0.20f, contract.FlightTimeNom)));
            float emergencyMaxSpeed = effectiveMaxLiftoffSpeed + MathF.Max(0.35f, contract.LandMarginBack / MathF.Max(0.20f, contract.FlightTimeNom));
            float emergencyMinLand = contract.TargetLandDistXZ - MathF.Max(0.32f, contract.LandMarginFront * 0.90f);
            float emergencyMaxLand = contract.TargetLandDistXZ + MathF.Max(0.24f, contract.LandMarginBack * 0.95f);
            if (absPerp <= emergencyLatAllow &&
                predLiftoffSpeed >= emergencyMinSpeed &&
                predLiftoffSpeed <= emergencyMaxSpeed &&
                predLandDistXZ >= emergencyMinLand &&
                predLandDistXZ <= emergencyMaxLand)
            {
                state.JumpCommanded = true;
                state.AirWaitTimer = 0f;
                state.InBrakingLatch = false;
                Vector2 launchDir = ComputeCrossTrackSteer(axis, perp, ePerp, 0.15f);
                return new ManeuverControlResult(
                    new MoveCommand(launchDir, contract.Mode, PressJump: true),
                    ManeuverDriverStatus.JumpTriggered,
                    predLiftoffSpeed,
                    predLandDistXZ,
                    ePerp);
            }

            if (imminentLip || brakingWalkPastTakeoff || bevelDrooping)
            {
                if (hasExplicitTakeoff && !bevelDrooping && vParallel > 0.30f && dTakeoff >= -0.08f)
                {
                    return new ManeuverControlResult(
                        new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                        ManeuverDriverStatus.BrakingEnvelope,
                        predLiftoffSpeed,
                        predLandDistXZ,
                        ePerp);
                }

                if (bevelDrooping || dTakeoff <= 0.02f || dTakeoff < -0.08f || !hasExplicitTakeoff)
                {
                    return new ManeuverControlResult(
                        new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                        ManeuverDriverStatus.AbortedNeedReplan,
                        predLiftoffSpeed,
                        predLandDistXZ,
                        ePerp);
                }
            }
        }

        // Hysteresis lateral realignment latch: prevents Nym 2-3 t=69.48->69.51 1-frame boundary chatter where walking
        // back across dLip=0.32y immediately dropped out of alignment while absPerp was still > lateralGate!
        float dAlignRef = hasExplicitTakeoff ? dTakeoff : dLip;
        float walkableRunwaySpan = Vector2.Distance(
            new Vector2(contract.ApproachAnchor.X, contract.ApproachAnchor.Z),
            new Vector2(walkableLip.X, walkableLip.Z));
        bool shortHighSpeedAlign = hasExplicitTakeoff &&
                                   contract.TargetLiftoffSpeed >= 5.5f &&
                                   walkableRunwaySpan < 0.70f;
        float alignBackDist = hasExplicitTakeoff
            ? (shortHighSpeedAlign ? walkableRunwaySpan : MathF.Min(walkableRunwaySpan, MathF.Max(0.06f, walkableRunwaySpan * 0.85f)))
            : MathF.Max(0.14f, MathF.Min(MathF.Max(0.22f, runwaySpan), dTrigTarget + 0.08f));
        float lateralAlignTriggerDist = hasExplicitTakeoff
            ? MathF.Max(0.24f, alignBackDist + 0.12f)
            : MathF.Max(0.36f, alignBackDist + 0.12f);
        float alignLongTol = shortHighSpeedAlign
            ? MathF.Max(0.015f, walkStep * 0.55f)
            : MathF.Max(0.04f, walkStep * 0.60f);
        bool alignPosReached = absPerp <= innerLateralExit && dAlignRef >= alignBackDist - alignLongTol;
        if (state.InLateralAlignLatch)
        {
            if ((alignPosReached && MathF.Abs(vLateral) <= 0.85f) ||
                (cruiseRollingStraightIn && dAlignRef >= -0.05f))
            {
                state.InLateralAlignLatch = false;
            }
        }
        else if (!lateralReady && !cruiseRollingStraightIn && dAlignRef < lateralAlignTriggerDist)
        {
            state.InLateralAlignLatch = true;
        }

        if (state.InLateralAlignLatch)
        {
            if (state.ElapsedInManeuver > 1.65f)
            {
                state.AbortedDueToRunwayInstability = true;
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                    ManeuverDriverStatus.AbortedNeedReplan,
                    predLiftoffSpeed,
                    predLandDistXZ,
                    ePerp);
            }

            Vector3 alignAnchorLip = hasExplicitTakeoff ? walkableLip : contract.LipOrigin;
            float alignLipY = hasExplicitTakeoff
                ? (state.HasRuntimeSnappedLipY ? state.RuntimeSnappedLipY : walkableLip.Y)
                : lipY;
            Vector3 alignPt = new(
                alignAnchorLip.X - axis.X * alignBackDist,
                alignLipY,
                alignAnchorLip.Z - axis.Y * alignBackDist);
            Vector2 toAlign = new(alignPt.X - obs.Position.X, alignPt.Z - obs.Position.Z);
            float len = toAlign.Length();
            float alignStopRadius = MathF.Max(0.025f, walkStep * 0.70f);
            if (alignPosReached || len <= alignStopRadius)
            {
                // Walk-speed entries accelerate straight into the ramp; only faster entries still stop here.
                if (obs.VelocityXZ.Length() > walkCruise + 0.35f)
                {
                    return new ManeuverControlResult(
                        new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                        ManeuverDriverStatus.Approaching,
                        predLiftoffSpeed,
                        predLandDistXZ,
                        ePerp);
                }
                state.InLateralAlignLatch = false;
            }
            else
            {
                Vector2 dir = len > 1e-4f ? toAlign / len : axis;
                return new ManeuverControlResult(
                    new MoveCommand(dir, SpeedMode.Walk, false),
                    ManeuverDriverStatus.Approaching,
                    predLiftoffSpeed,
                    predLandDistXZ,
                    ePerp);
            }
        }

        // 7. Hysteresis Braking Envelope (Q4.1):
        //   - Never brake unless predLiftoffSpeed strictly exceeds max(TargetLiftoffSpeed, MinLiftoffSpeed) + margin.
        //   - Whenever launching from Walk (2.88 / 3.12 y/s) stays <= MaxLiftoffSpeed + 0.05f, glide smoothly in Walk
        //     into the launch corridor instead of slamming Stand (0.0 y/s)!
        //   - Only use a 1-tick Stand reset when even Walk + startup acceleration would overshoot MaxLiftoffSpeed.
        //   - Escalate immediately if brake oscillations repeat (>= 2 Walk/Stand cycles without reaching launch).
        float speedFloorForBrake = MathF.Max(contract.TargetLiftoffSpeed, contract.MinLiftoffSpeed);
        PredictStartup(walkFineCap, vCruise, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt, out float predLiftoffFromWalk, out _);
        bool canGlideInWalk = contract.Mode != SpeedMode.Walk &&
                              predLiftoffFromWalk <= contract.MaxLiftoffSpeed + 0.05f &&
                              predLiftoffFromWalk * contract.FlightTimeNom <= maxAcceptLand;
        bool needStandReset = !canGlideInWalk && vTrigTarget < walkCruise - 0.10f;
        float minRunwayToReaccelFromWalk = vTrigTarget > walkCruise
            ? ((vTrigTarget * vTrigTarget - walkCruise * walkCruise) / (2f * accel))
            : 0f;

        float effCoastDist = vParallel > walkCruise + 0.35f
            ? MathF.Max(oneTickCoastDist, vParallel * 0.036f + 0.04f)
            : oneTickCoastDist;
        float brakeZoneDist = (needStandReset && contract.Mode == SpeedMode.Walk)
            ? (dTrigTarget + vParallel * effBrakeLat + 0.035f)
            : ((canGlideInWalk ? effectiveRampStartDist : desiredRampStartDist) + effCoastDist);
        bool withinBrakeZone = !skipBrakeForCruise &&
                               contract.TargetLiftoffSpeed < vCruise - 0.10f &&
                               dLip <= brakeZoneDist &&
                               !(needStandReset && contract.Mode == SpeedMode.Walk && hasExplicitTakeoff && dTakeoff > vParallel * effBrakeLat + 0.055f);

        if (state.InBrakingLatch)
        {
            state.BrakeHoldTimer += dt;
            bool shortRunwayEarlyRelease = hasExplicitTakeoff &&
                                           !needStandReset &&
                                           dTakeoff <= minRunwayToReaccelFromWalk + nextFrameWalkableTravel + 0.05f;
            bool settled = needStandReset
                ? vParallel <= MathF.Max(0.25f, vTrigTarget)
                : (vParallel <= 0.25f ||
                   shortRunwayEarlyRelease ||
                   (state.BrakeHoldTimer >= MinWalkBrakeHoldSec &&
                    (vParallel <= MathF.Max(walkCruise + 0.08f, vTrigTarget + BrakeExitSpeedMargin) ||
                     predLiftoffSpeed <= speedFloorForBrake + 0.06f)));
            if (!withinBrakeZone || settled)
            {
                state.InBrakingLatch = false;
                state.BrakeHoldTimer = 0f;
            }
        }
        else if (withinBrakeZone &&
                 vParallel > vTrigTarget + BrakeEntrySpeedMargin &&
                 predLiftoffSpeed > speedFloorForBrake + 0.16f &&
                 !(needStandReset &&
                   state.BrakeOscillationCount >= 1 &&
                   predLiftoffSpeed <= contract.MaxLiftoffSpeed + 0.06f &&
                   predLandDistXZ <= maxAcceptLand))
        {
            if (state.BrakeOscillationCount == 0 || (state.ElapsedInManeuver - state.LastBrakeEntryTime) >= 0.08f)
            {
                state.BrakeOscillationCount++;
                state.LastBrakeEntryTime = state.ElapsedInManeuver;
            }
            int maxAllowedCycles = 3;
            if (state.BrakeOscillationCount >= maxAllowedCycles)
            {
                if (lateralReady &&
                    withinTakeoffWindow &&
                    uphillLiftoffReady &&
                    dLip >= -0.06f &&
                    predLiftoffSpeed >= contract.MinLiftoffSpeed - 0.12f &&
                    predLandDistXZ >= safeFrontFloor &&
                    predLandDistXZ <= contract.TargetLandDistXZ + MathF.Max(0.10f, contract.LandMarginBack * 0.90f))
                {
                    state.JumpCommanded = true;
                    state.AirWaitTimer = 0f;
                    Vector2 oscLaunchDir = ComputeCrossTrackSteer(axis, perp, ePerp, 0.15f);
                    return new ManeuverControlResult(
                        new MoveCommand(oscLaunchDir, contract.Mode, PressJump: true),
                        ManeuverDriverStatus.JumpTriggered,
                        predLiftoffSpeed,
                        predLandDistXZ,
                        ePerp);
                }

                state.AbortedDueToRunwayInstability = true;
                return new ManeuverControlResult(
                    new MoveCommand(Vector2.Zero, SpeedMode.Stand, false),
                    ManeuverDriverStatus.AbortedNeedReplan,
                    predLiftoffSpeed,
                    predLandDistXZ,
                    ePerp);
            }

            state.InBrakingLatch = true;
            state.BrakeHoldTimer = 0f;
        }

        if (state.InBrakingLatch)
        {
            bool tooCloseToWalkOff = hasExplicitTakeoff && dTakeoff <= singleFrameStep + 0.035f;
            if (tooCloseToWalkOff &&
                !(needStandReset && dTakeoff >= 0f) &&
                lateralReady &&
                dTakeoff <= singleFrameStep + 0.035f &&
                predLiftoffSpeed >= contract.MinLiftoffSpeed - 0.12f &&
                predLiftoffSpeed <= effectiveMaxLiftoffSpeed + 0.08f &&
                predLandDistXZ >= safeFrontFloor &&
                predLandDistXZ <= contract.TargetLandDistXZ + MathF.Max(0.20f, contract.LandMarginBack * 0.95f))
            {
                state.JumpCommanded = true;
                state.AirWaitTimer = 0f;
                state.InBrakingLatch = false;
                Vector2 launchDir = ComputeCrossTrackSteer(axis, perp, ePerp, 0.15f);
                return new ManeuverControlResult(
                    new MoveCommand(launchDir, contract.Mode, PressJump: true),
                    ManeuverDriverStatus.JumpTriggered,
                    predLiftoffSpeed,
                    predLandDistXZ,
                    ePerp);
            }
            bool useStandBrake = needStandReset || tooCloseToWalkOff;
            Vector2 steer = useStandBrake ? Vector2.Zero : ComputeCrossTrackSteer(axis, perp, ePerp, 0.35f);
            return new ManeuverControlResult(
                new MoveCommand(steer, useStandBrake ? SpeedMode.Stand : SpeedMode.Walk, false),
                ManeuverDriverStatus.BrakingEnvelope,
                predLiftoffSpeed,
                predLandDistXZ,
                ePerp);
        }

        // Bang-Coast-Ramp pre-ramp Walk glide: hold Walk between braking exit and effectiveRampStartDist
        // so braking exit never immediately surges back into Sprint and collapses hysteresis.
        float discreteRampDist = rampAccelDistFromWalk;
        float discreteRampStart = effectiveRampStartDist;
        float underSpeedShift = 0f;
        if (accel > 0f && dt > 1e-4f && vTrigTarget > walkFineCap)
        {
            float vSim = walkFineCap;
            float dSim = 0f;
            int maxSteps = Math.Min(32, (int)MathF.Ceiling((vCruise - walkFineCap) / MathF.Max(0.05f, accel * dt)) + 1);
            for (int k = 0; k < maxSteps; k++)
            {
                float vCand = MathF.Min(vCruise, vSim + accel * dt);
                PredictStartup(vCand, vCruise, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt, out float vLiftCand, out _);
                if (k > 0 && vLiftCand > effectiveMaxLiftoffSpeed + 0.08f)
                    break;
                vSim = vCand;
                dSim += vSim * dt;
                if (vSim >= vTrigTarget - 0.02f)
                    break;
            }
            PredictStartup(vSim, vCruise, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt, out float vLiftFinal, out float dStartupFinal);
            if (vLiftFinal >= contract.MinLiftoffSpeed - 0.08f)
            {
                discreteRampDist = dSim;
                float trigAnchor = hasExplicitTakeoff ? MathF.Max(dStartupFinal, dLip - dTakeoff) : dStartupFinal;
                if (accel * dt >= 0.75f)
                {
                    float predLandAtAnchor = (dStartupFinal - trigAnchor) + vLiftFinal * contract.FlightTimeNom;
                    float safeFrontDeficit = MathF.Max(0f, (safeFrontFloor + 0.04f) - predLandAtAnchor);
                    underSpeedShift = MathF.Min(
                        MathF.Max(0f, (contract.TargetLiftoffSpeed - vLiftFinal) * contract.FlightTimeNom),
                        safeFrontDeficit);
                }
                discreteRampStart = MathF.Max(dStartupFinal + dSim, trigAnchor + dSim - underSpeedShift);
            }
        }
        float preRampOuterDist = MathF.Max(effectiveRampStartDist, discreteRampStart) + MathF.Max(0.45f, vCruise * 0.045f + 0.30f);
        float rampReleaseMargin = MathF.Max(0.03f, walkStep * 0.35f);
        bool holdWalkBeforeTakeoff = !hasExplicitTakeoff ||
                                     dTakeoff > MathF.Max(0.035f, discreteRampDist + rampReleaseMargin - underSpeedShift);
        if (!skipBrakeForCruise &&
            canGlideInWalk &&
            contract.Mode != SpeedMode.Walk &&
            contract.TargetLiftoffSpeed < vCruise - 0.10f &&
            vParallel >= walkFineCap - 0.35f &&
            vParallel <= walkCruise + 0.35f &&
            dLip > discreteRampStart + rampReleaseMargin &&
            dLip <= preRampOuterDist &&
            holdWalkBeforeTakeoff)
        {
            Vector2 glideWalkDir = ComputeCrossTrackSteer(axis, perp, ePerp, maxCorrectionSin: dLip > 0.35f ? 0.45f : 0.20f);
            return new ManeuverControlResult(
                new MoveCommand(glideWalkDir, SpeedMode.Walk, PressJump: false),
                ManeuverDriverStatus.Approaching,
                predLiftoffSpeed,
                predLandDistXZ,
                ePerp);
        }

        // Avoid 1-2 frame Walk -> Jog surge -> Stand whiplash right before entering a low-speed brake zone
        if (!withinBrakeZone &&
            !skipBrakeForCruise &&
            contract.Mode != SpeedMode.Walk &&
            contract.TargetLiftoffSpeed < vCruise - 0.10f &&
            vTrigTarget <= walkCruise + 0.15f &&
            vParallel >= MathF.Max(vTrigTarget, walkCruise - 0.35f) &&
            vParallel <= walkCruise + 0.35f &&
            dLip <= desiredRampStartDist + oneTickCoastDist + 0.40f)
        {
            if (hasExplicitTakeoff && dTakeoff <= singleFrameStep + 0.035f)
            {
                if (vParallel > vTrigTarget)
                {
                    return new ManeuverControlResult(
                        new MoveCommand(Vector2.Zero, SpeedMode.Stand, PressJump: false),
                        ManeuverDriverStatus.BrakingEnvelope,
                        predLiftoffSpeed,
                        predLandDistXZ,
                        ePerp);
                }
            }
            else
            {
                Vector2 holdWalkDir = ComputeCrossTrackSteer(axis, perp, ePerp, maxCorrectionSin: dLip > 0.35f ? 0.45f : 0.20f);
                return new ManeuverControlResult(
                    new MoveCommand(holdWalkDir, SpeedMode.Walk, PressJump: false),
                    ManeuverDriverStatus.Approaching,
                    predLiftoffSpeed,
                    predLandDistXZ,
                    ePerp);
            }
        }

        // 8. Accelerate along runway axis while smoothly damping cross-track offset
        bool latticeStraddlesWindow = false;
        float dvFull = accel * dt;
        if (dvFull > 0.60f &&
            contract.Mode != SpeedMode.Walk &&
            vParallel < walkFineCap - 0.05f &&
            contract.FlightTimeNom > 0.12f)
        {
            float fullRampAndSetback = (vCruise * vCruise - vParallel * vParallel) / (2f * accel)
                                       + MathF.Max(0f, vCruise * contract.FlightTimeNom - contract.TargetLandDistXZ);
            bool tightForFullCruise = contract.TargetLiftoffSpeed < vCruise - 0.10f || dLip < fullRampAndSetback;
            if (tightForFullCruise)
            {
                float effTargetSpd = MathF.Min(contract.TargetLiftoffSpeed, contract.TargetLandDistXZ / contract.FlightTimeNom);
                float effMaxSpd = MathF.Min(effectiveMaxLiftoffSpeed, maxAcceptLand / contract.FlightTimeNom);
                float effVTrig = MathF.Max(0f, effTargetSpd - accel * tauEff);
                if (effVTrig > vParallel + 0.05f)
                {
                    int fullSteps = (int)MathF.Floor((effVTrig - vParallel) / dvFull);
                    float vEndFull = MathF.Min(vCruise, vParallel + fullSteps * dvFull + accel * tauEff);
                    float vEndOneMore = MathF.Min(vCruise, vParallel + (fullSteps + 1) * dvFull + accel * tauEff);
                    if (vEndFull < contract.MinLiftoffSpeed + 0.05f && vEndOneMore > effMaxSpd + 0.05f)
                    {
                        float vWalkStep = MathF.Min(walkFineCap, vParallel + FfxivPhysicsConstants.WalkGroundAcceleration * dt);
                        PredictStartup(effVTrig, vCruise, accel, dt, startupTicks, hasDispatchTick, useSmoothVarDt, out _, out float effDTrig);
                        latticeStraddlesWindow = (dLip - vWalkStep * dt) > effDTrig + 0.05f;
                    }
                }
            }
        }
        bool useWalkFineAccel = latticeStraddlesWindow ||
                                (!skipBrakeForCruise &&
                                 contract.Mode != SpeedMode.Walk &&
                                 contract.TargetLiftoffSpeed < vCruise - 0.10f &&
                                 vParallel < walkFineCap - 0.05f &&
                                 (predLiftoffNext > contract.TargetLiftoffSpeed + 0.30f || predLandNext > maxAcceptLand));
        SpeedMode accelMode = useWalkFineAccel ? SpeedMode.Walk : contract.Mode;
        Vector2 accelDir = ComputeCrossTrackSteer(axis, perp, ePerp, maxCorrectionSin: dLip > 0.35f ? 0.45f : 0.20f);
        return new ManeuverControlResult(
            new MoveCommand(accelDir, accelMode, PressJump: false),
            ManeuverDriverStatus.Accelerating,
            predLiftoffSpeed,
            predLandDistXZ,
            ePerp);
    }

    private static int GetStartupTickCount(float dt, bool hasDispatchTick) =>
        (hasDispatchTick ? 1 : 0) + (int)MathF.Ceiling((FfxivPhysicsConstants.JumpStartupDelay - 1e-5f) / dt);

    private static float ComputeSmoothVarTau(float dt, int startupTicks, bool hasDispatchTick)
    {
        float tauVar = FfxivPhysicsConstants.JumpStartupDelay + (hasDispatchTick ? 1.5f : 0.5f) * dt;
        if (dt <= 0.022f)
            return tauVar;
        float tauDiscrete = startupTicks * dt;
        return MathF.Max(tauVar, 0.5f * (tauVar + tauDiscrete));
    }

    private static void PredictStartup(
        float v0,
        float vMax,
        float accel,
        float dt,
        int startupTicks,
        bool hasDispatchTick,
        bool useSmoothVarDt,
        out float vLiftoff,
        out float travelDist)
    {
        if (!useSmoothVarDt)
        {
            PredictDiscreteStartup(v0, vMax, accel, dt, startupTicks, out vLiftoff, out travelDist);
            return;
        }
        float tauVar = ComputeSmoothVarTau(dt, startupTicks, hasDispatchTick);
        // The liftoff tick travels at constant speed.
        float tauAccel = MathF.Max(0f, tauVar - dt);
        vLiftoff = PredictSpeedAfterDuration(v0, vMax, accel, tauAccel);
        travelDist = IntegrateAccelDistance(v0, vMax, accel, tauAccel) + 0.5f * MathF.Max(0f, vLiftoff - v0) * dt + vLiftoff * dt;
    }

    private static bool TryPredictWalkTrimmedStartup(
        float v0,
        float vCruise,
        float walkFineCap,
        float accel,
        float dt,
        int startupTicks,
        bool hasDispatchTick,
        bool useSmoothVarDt,
        float dLip,
        float flightTimeNom,
        float targetLandDist,
        float minAcceptLand,
        float maxAcceptLand,
        float minSpeed,
        float maxSpeed,
        out int walkTrimTicks,
        out float bestV,
        out float bestTravel,
        out float bestLand)
    {
        walkTrimTicks = 0;
        bestV = 0f;
        bestTravel = 0f;
        bestLand = 0f;

        if (startupTicks <= 0 || v0 >= walkFineCap - 0.05f)
            return false;

        float bestErr = float.MaxValue;
        float wAccel = FfxivPhysicsConstants.WalkGroundAcceleration;
        float tauVar = ComputeSmoothVarTau(dt, startupTicks, hasDispatchTick);

        for (int k = 1; k <= startupTicks; k++)
        {
            float v;
            float dist;
            if (!useSmoothVarDt)
            {
                v = MathF.Min(v0, vCruise);
                dist = 0f;
                for (int i = 0; i < startupTicks; i++)
                {
                    if (i == startupTicks - 1)
                    {
                        // liftoff tick: constant speed
                    }
                    else if (i < k)
                    {
                        if (v < walkFineCap)
                            v = MathF.Min(walkFineCap, v + wAccel * dt);
                    }
                    else if (accel > 0f && v < vCruise)
                    {
                        v = MathF.Min(vCruise, v + accel * dt);
                    }
                    dist += v * dt;
                }
            }
            else
            {
                float tauAccel = MathF.Max(0f, tauVar - dt);
                float tWalk = MathF.Min(tauAccel, k * dt);
                float tFull = MathF.Max(0f, tauAccel - tWalk);
                float vMid = PredictSpeedAfterDuration(v0, walkFineCap, wAccel, tWalk);
                float dWalk = IntegrateAccelDistance(v0, walkFineCap, wAccel, tWalk);
                v = PredictSpeedAfterDuration(vMid, vCruise, accel, tFull);
                float dFull = IntegrateAccelDistance(vMid, vCruise, accel, tFull);
                dist = dWalk + dFull + 0.5f * MathF.Max(0f, v - v0) * dt + v * dt;
            }

            float land = (dist - dLip) + v * flightTimeNom;
            if (dist <= dLip + 0.08f &&
                v >= minSpeed - 0.08f && v <= maxSpeed + 0.08f &&
                land >= minAcceptLand && land <= maxAcceptLand)
            {
                float err = MathF.Abs(land - targetLandDist);
                if (err < bestErr)
                {
                    bestErr = err;
                    walkTrimTicks = k;
                    bestV = v;
                    bestTravel = dist;
                    bestLand = land;
                }
            }
        }

        return walkTrimTicks > 0;
    }

    private static void PredictDiscreteStartup(
        float v0,
        float vMax,
        float accel,
        float dt,
        int startupTicks,
        out float vLiftoff,
        out float travelDist)
    {
        if (vMax <= 0f)
        {
            vLiftoff = 0f;
            travelDist = 0f;
            return;
        }
        float v = MathF.Min(v0, vMax);
        float dist = 0f;
        for (int i = 0; i < startupTicks; i++)
        {
            if (accel > 0f && v < vMax && i < startupTicks - 1)
                v = MathF.Min(vMax, v + accel * dt);
            dist += v * dt;
        }
        vLiftoff = v;
        travelDist = dist;
    }

    private static float PredictSpeedAfterDuration(float v0, float vMax, float accel, float duration)
    {
        if (vMax <= 0f)
            return 0f;
        if (v0 >= vMax || accel <= 0f)
            return MathF.Min(v0, vMax);
        return MathF.Min(vMax, v0 + accel * duration);
    }

    private static float IntegrateAccelDistance(float v0, float vMax, float accel, float duration) =>
        ContinuousJumpRiskModel.IntegrateAccelDistance(v0, vMax, accel, duration);

    private static Vector2 ComputeCrossTrackSteer(Vector2 axis, Vector2 perp, float ePerp, float maxCorrectionSin)
    {
        float corr = Math.Clamp(-ePerp * CrossTrackGain, -maxCorrectionSin, maxCorrectionSin);
        Vector2 raw = axis + perp * corr;
        float len = raw.Length();
        return len > 1e-5f ? raw / len : axis;
    }
}
