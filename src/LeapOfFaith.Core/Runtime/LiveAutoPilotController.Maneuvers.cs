using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.V3;

namespace LeapOfFaith.Core.Runtime;

public sealed partial class LiveAutoPilotController
{
    private bool TryEvaluateManeuverSegment(
        LiveCourseStateSnapshot course,
        PlannedRoute route,
        RouteSegment seg,
        LivePlayerSnapshot player,
        SpeedMode cruise,
        float dt,
        out AutoPilotOutput output)
    {
        output = default;
        var rawManeuver = seg.Maneuver!;
        MovementProfile liveEffProfile = Options.EnableDynamicSpeedAdaptation
            ? ((player.HasJog || player.HasSprint || player.HasMoonspore) ? MovementProfile.Jog : MovementProfile.Run)
            : course.ActiveProfile;
        var m = Options.EnableDynamicSpeedAdaptation
            ? DynamicJumpAdapter.AdaptEdgeForSpeed(rawManeuver, liveEffProfile, player.HasSprint, player.HasMoonspore)
            : rawManeuver;
        Vector2 jumpDir = new(MathF.Sin(m.HeadingRad), MathF.Cos(m.HeadingRad));
        float refTakeoffY = _havokSnappedSegIdx == _autoSegIdx ? _havokSnappedLipY : m.RunwayStart.Y;

        // Shared pre-launch tactical guards (active identically for both Closed-Loop and Open-Loop drivers)
        bool preLaunchPhase = !_driverState.JumpCommanded &&
                              !_driverState.LeftGround &&
                              _maneuverPhase == ManeuverPhase.AlignRunway;

        if (preLaunchPhase &&
            TryRunSharedPreLaunchTacticalGuards(course, player, seg.Kind, rawManeuver, m, refTakeoffY, dt, out var guardOutput))
        {
            output = guardOutput;
            return true;
        }

        // Runtime FrameGate: hold safely grounded before starting a jump during transient frame hitches
        float hitchLimit = Options.AllowLowFps30Mode ? 0.042f : 0.035f;
        float maxRecentDt = MaxRecentFrameDt;
        if (maxRecentDt <= hitchLimit)
        {
            _frameHitchHoldTimer = 0f;
        }
        else if (Options.EnableFrameHitchGate &&
                 _recentFrameDtCount >= 2 &&
                 player.State == JumpState.Grounded &&
                 preLaunchPhase &&
                 !_jumpSent &&
                 !_leftGround &&
                 player.SpeedXZ <= 2.5f &&
                 _frameHitchHoldTimer < 1.50f)
        {
            _frameHitchHoldTimer += dt;
            _stuckTimer = 0f;
            _subState = AutoPilotSubState.AlignRunway;
            _lastStatusText = $"Holding for frame hitch ({maxRecentDt * 1000f:F0}ms)";
            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
            return true;
        }

        if (preLaunchPhase && player.State == JumpState.Grounded)
        {
            float minAnchorDistXZ = MathF.Min(
                HorizontalDist(player.Position, m.RunwayStart),
                HorizontalDist(player.Position, m.TakeoffPoint));
            float anchorDy = MathF.Abs(player.Position.Y - refTakeoffY);
            float maxAllowedDy = MathF.Max(2.50f, MathF.Abs(m.TakeoffPoint.Y - m.RunwayStart.Y) + 1.50f);
            if (minAnchorDistXZ > 8.0f || anchorDy > maxAllowedDy)
            {
                _driverState.Reset();
                _subState = AutoPilotSubState.AlignRunway;
                _lastStatusText = $"Off maneuver runway ({minAnchorDistXZ:F1}y, dY={anchorDy:F2}y); replanning";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, requestReplan: true);
                return true;
            }
        }

        // Route all Jump/DropOff execution through the proven ClosedLoopManeuverDriver.
        if (Options.UseClosedLoopDriver)
        {
            var contract = m.ToContract() with
            {
                WalkableTakeoffPoint = rawManeuver.TakeoffPoint != default ? rawManeuver.TakeoffPoint : m.TakeoffPoint
            };
            if (ClosedLoopManeuverDriver.HasValidContract(in contract))
            {
                if (_havokSnappedSegIdx == _autoSegIdx)
                    _driverState.ApplyLiveHavokLipSnap(_havokSnappedLipY);

                bool wasAirborne = _driverState.LeftGround;
                var obs = new KinematicObservation(
                    player.Position,
                    new Vector2(player.Velocity.X, player.Velocity.Z),
                    player.YawRad,
                    player.State,
                    liveEffProfile,
                    dt,
                    Options.CompensateJumpDispatchFrame ? MathF.Min(dt, FfxivPhysicsConstants.MaxFrameDeltaClamp) : 0f,
                    IsLegacyMoveMode: true,
                    player.HasSprint,
                    player.HasMoonspore,
                    IsVariableFrameRate: _varDtHoldTimer > 0f);
                var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref _driverState);
                if (res.Status == ManeuverDriverStatus.Airborne &&
                    _driverState.LeftGround &&
                    player.State == JumpState.Landing &&
                    _mode == AutoPilotMode.Continuous &&
                    CanRollThroughLandingToNextWalkSegment(course, route, _autoSegIdx + 1, in contract, m, player, liveEffProfile, dt, out int rollWpIdx))
                {
                    LastLandingErrorXZ = HorizontalDist(player.Position, m.LandingPoint);
                    LastLandingErrorY = MathF.Abs(player.Position.Y - m.LandingPoint.Y);
                    _sameManeuverFailCount = 0;
                    _autoSegIdx++;
                    _autoWpIdx = rollWpIdx;
                    ResetManeuverState();
                    return false;
                }
                if (Options.EnableLandingMomentumCarry &&
                    _mode == AutoPilotMode.Continuous &&
                    res.Status == ManeuverDriverStatus.Airborne &&
                    _driverState.LeftGround &&
                    player.State == JumpState.Landing &&
                    TryGetLandingMomentumCarryCommand(course, route, _autoSegIdx + 1, in contract, player, cruise, out Vector2 carryDir, out SpeedMode carryMode))
                {
                    _subState = AutoPilotSubState.WaitAirborne;
                    _lastStatusText = $"CL {m.Kind} ({m.Speed}) landing-carry ({carryMode})";
                    output = MakeControlOutput(carryDir, carryMode, false, false, false);
                    return true;
                }
                _subState = res.Status switch
                {
                    ManeuverDriverStatus.Approaching or ManeuverDriverStatus.BrakingEnvelope => AutoPilotSubState.AlignRunway,
                    ManeuverDriverStatus.Accelerating or ManeuverDriverStatus.JumpTriggered => AutoPilotSubState.AccelerateAndJump,
                    ManeuverDriverStatus.Airborne => AutoPilotSubState.WaitAirborne,
                    _ => AutoPilotSubState.AlignRunway
                };
                if (res.Status == ManeuverDriverStatus.Completed)
                {
                    LastLandingErrorXZ = HorizontalDist(player.Position, m.LandingPoint);
                    LastLandingErrorY = MathF.Abs(player.Position.Y - m.LandingPoint.Y);
                    _sameManeuverFailCount = 0;
                    _autoSegIdx++;
                    _autoWpIdx = _autoSegIdx < route.Segments.Count
                        ? FindBestWaypointIndex(route.Segments[_autoSegIdx], player.Position, maxDeltaY: 0.85f, LiveCollisionMesh)
                        : 0;
                    ResetManeuverState();
                    if (_mode == AutoPilotMode.StepSingleManeuver)
                    {
                        Stop(AutoPilotSubState.PausedOnStepComplete, $"Step landed (errXZ={LastLandingErrorXZ:F2}y, dY={LastLandingErrorY:F2}y)");
                        output = MakeIdleOutput();
                        return true;
                    }
                    return false;
                }
                if (res.Status == ManeuverDriverStatus.AbortedNeedReplan)
                {
                    bool landedFromAir = (wasAirborne || _driverState.LeftGround) && player.State == JumpState.Grounded;
                    bool unstableRunway = _driverState.AbortedDueToRunwayInstability;
                    LastLandingErrorXZ = HorizontalDist(player.Position, m.LandingPoint);
                    LastLandingErrorY = MathF.Abs(player.Position.Y - m.LandingPoint.Y);

                    // Q4.3 Safe-touchdown continuation: if player landed safely on the target platform within
                    // climbable reach of the next route segment (e.g. Nym 2-3 t=15.59, 19.22, 153.16 where
                    // MeasureLandingMargins capped NominalLandingPoint scan at 0.85y on a wide slab),
                    // snap cleanly onto the next segment instead of firing a false-positive driver abort!
                    string snapDiag = string.Empty;
                    if (landedFromAir)
                    {
                        if (TrySnapTouchdownToNextSegment(route, _autoSegIdx + 1, m, player.Position, out int snappedNextWp, out string snapRejectReason, LiveCollisionMesh, course))
                        {
                            _sameManeuverFailCount = 0;
                            _autoSegIdx++;
                            _autoWpIdx = snappedNextWp;
                            ResetManeuverState();
                            if (_mode == AutoPilotMode.StepSingleManeuver)
                            {
                                Stop(AutoPilotSubState.PausedOnStepComplete, $"Step landed on platform (errXZ={LastLandingErrorXZ:F2}y, dY={LastLandingErrorY:F2}y)");
                                output = MakeIdleOutput();
                                return true;
                            }
                            return false;
                        }
                        snapDiag = $" [snapReject: {snapRejectReason}, errXZ={LastLandingErrorXZ:F2}, errY={LastLandingErrorY:F2}]";
                    }
                    else if (wasAirborne || _driverState.LeftGround)
                    {
                        snapDiag = $" [snapSkip: state={player.State}, errXZ={LastLandingErrorXZ:F2}, errY={LastLandingErrorY:F2}]";
                    }

                    _driverState.Reset();
                    if (unstableRunway && player.HasSprint && player.SprintRemainingSec <= 0.55f && rawManeuver.Speed != SpeedMode.Sprint)
                    {
                        _holdSprintExpirySegIdx = _autoSegIdx;
                        _stuckTimer = 0f;
                        _consecutiveOffRouteReplans = 0;
                        _subState = AutoPilotSubState.WaitSprint;
                        _lastStatusText = $"Holding {player.SprintRemainingSec:F1}s for Sprint -> Jog (tight runway)";
                        output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                        return true;
                    }
                    bool catastrophicAirFall = landedFromAir && (LastLandingErrorY > 2.50f || LastLandingErrorXZ > 3.50f);
                    bool failedStepUpFromAir = landedFromAir && (m.LandingPoint.Y - player.Position.Y) > FfxivPhysicsConstants.MaxStepHeight + 0.15f;
                    bool immediatePostLandOvershootAbort =
                        _autoSegIdx > 0 &&
                        route.Segments[_autoSegIdx - 1].Kind != RouteSegmentKind.Walk &&
                        !wasAirborne &&
                        !_driverState.LeftGround &&
                        _driverState.ElapsedInManeuver <= 0.05f;
                    output = EscalateManeuverFailureOrReplan(
                        rawManeuver,
                        m,
                        forceImmediateBlacklist: unstableRunway || catastrophicAirFall || failedStepUpFromAir || immediatePostLandOvershootAbort,
                        statusPrefix: unstableRunway ? "Runway oscillation" : "Closed-loop driver abort",
                        statusSuffix: snapDiag);
                    return true;
                }
                _lastStatusText = $"CL {m.Kind} ({m.Speed}) v={res.PredictedLiftoffSpeed:F2}";
                output = MakeControlOutput(res.Command.DesiredDirXZ, res.Command.Speed, res.Command.PressJump, false, false);
                return true;
            }
        }

        if (_maneuverPhase == ManeuverPhase.AlignRunway)
        {
            if (player.State == JumpState.Falling)
            {
                if (!_fellDuringWalk)
                    _fellStartPos = player.Position;
                _fellDuringWalk = true;
                _subState = AutoPilotSubState.AlignRunway;
                _lastStatusText = "Falling during runway align";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                return true;
            }
            if (_fellDuringWalk && player.State == JumpState.Landing)
            {
                _subState = AutoPilotSubState.AlignRunway;
                _lastStatusText = "Settling landing at runway";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                return true;
            }
            if (_fellDuringWalk && player.State == JumpState.Grounded)
            {
                if (_microDropRecoveriesInSeg < 2 &&
                    (_fellStartPos.Y - player.Position.Y) <= 0.55f &&
                    HorizontalDist(_fellStartPos, player.Position) <= 0.90f &&
                    MathF.Abs(player.Position.Y - m.RunwayStart.Y) <= 0.55f)
                {
                    _fellDuringWalk = false;
                    _microDropRecoveriesInSeg++;
                }
                else
                {
                    _fellDuringWalk = false;
                    output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                    return true;
                }
            }
            if (player.State == JumpState.Grounded &&
                MathF.Abs(player.Position.Y - refTakeoffY) > MathF.Max(1.50f, MathF.Abs(m.TakeoffPoint.Y - m.RunwayStart.Y) + 0.90f))
            {
                _lastStatusText = $"Runway height mismatch (dY={MathF.Abs(player.Position.Y - refTakeoffY):F2}y); replanning";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                return true;
            }

            if (player.State == JumpState.Grounded &&
                BallisticJumpPlanner.IsRollingTakeoffEligible(
                    seg.Kind,
                    m,
                    cruise,
                    player.Position,
                    new Vector2(player.Velocity.X, player.Velocity.Z),
                    course.ActiveProfile,
                    player.HasSprint))
            {
                _rollingTakeoffActive = true;
                _hasAccelStartPos = false;
                _alignBrakeTimer = 0f;
                _maneuverPhase = ManeuverPhase.AccelerateAndJump;
                _jumpSent = false;
                _leftGround = false;
                _startupTimer = 0f;
                _airWaitTimer = 0f;
            }
            else
            {
                float runwayLen = HorizontalDist(m.RunwayStart, m.TakeoffPoint);
                bool isAccelJumpRamp = seg.Kind == RouteSegmentKind.Jump &&
                    !m.StandDuringStartup &&
                    m.Speed is SpeedMode.Walk or SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore;
                float modeSpdAlign = CharacterPhysicsSimulator.GetSpeedValue(m.Speed, course.ActiveProfile, player.HasSprint);
                float modeAccelAlign = m.Speed == SpeedMode.Walk
                    ? FfxivPhysicsConstants.WalkGroundAcceleration
                    : FfxivPhysicsConstants.GroundAcceleration;
                float vTrigAlign = MathF.Max(0f, modeSpdAlign - modeAccelAlign * FfxivPhysicsConstants.JumpStartupDelay);
                float fullRunwayAlign = modeAccelAlign > 0f ? (vTrigAlign * vTrigAlign) / (2f * modeAccelAlign) + 0.14f : 0f;
                bool isZeroRunwayJump = isAccelJumpRamp && runwayLen < 0.02f;
                bool isUltraShortRamp = isAccelJumpRamp && runwayLen >= 0.02f && runwayLen < 0.25f;
                bool isMidTightRamp = isAccelJumpRamp && runwayLen >= 0.25f && runwayLen + 0.08f < fullRunwayAlign;
                bool isTightRamp = isZeroRunwayJump || isUltraShortRamp || isMidTightRamp;
                Vector3 alignTarget = isUltraShortRamp
                    ? new Vector3(m.RunwayStart.X + jumpDir.X * 0.003f, m.RunwayStart.Y, m.RunwayStart.Z + jumpDir.Y * 0.003f)
                    : m.RunwayStart;
                Vector2 toRunway = new(alignTarget.X - player.Position.X, alignTarget.Z - player.Position.Z);
                float dRunway = toRunway.Length();
                if (Vector3.Distance(player.Position, _runwayLastPos) < 0.055f)
                    _runwayStallTimer += dt;
                else
                {
                    _runwayLastPos = player.Position;
                    _runwayStallTimer = 0f;
                }

                Vector2 toTakeoffXZ = new(m.TakeoffPoint.X - player.Position.X, m.TakeoffPoint.Z - player.Position.Z);
                float lateralErr = MathF.Abs(toTakeoffXZ.X * jumpDir.Y - toTakeoffXZ.Y * jumpDir.X);
                bool nearTakeoffAxis = Vector2.Dot(toTakeoffXZ, jumpDir) >= -0.25f || lateralErr <= 0.35f;
                bool alignSpeedOk = seg.Kind != RouteSegmentKind.DropOff ||
                                    m.Speed != SpeedMode.Walk ||
                                    player.SpeedXZ <= 3.0f;
                Vector2 relFromRunway = new(player.Position.X - m.RunwayStart.X, player.Position.Z - m.RunwayStart.Z);
                float forwardBias = Vector2.Dot(relFromRunway, jumpDir);
                float lateralErrRunway = MathF.Abs(relFromRunway.X * jumpDir.Y - relFromRunway.Y * jumpDir.X);
                bool tightRampAligned = isZeroRunwayJump
                    ? (MathF.Abs(forwardBias) <= 0.025f && lateralErrRunway <= 0.028f)
                    : isUltraShortRamp
                        ? (forwardBias <= 0.008f && forwardBias >= -0.002f && lateralErrRunway <= 0.028f)
                        : (isMidTightRamp && forwardBias <= 0.002f && forwardBias >= -0.025f && lateralErrRunway <= 0.035f);
                float alignTol = runwayLen < 0.35f
                    ? MathF.Min(Options.RunwayAlignToleranceXZ, 0.032f)
                    : Options.RunwayAlignToleranceXZ;
                bool runwayAligned = player.State == JumpState.Grounded &&
                    alignSpeedOk &&
                    ((isTightRamp ? tightRampAligned : dRunway <= alignTol) ||
                     (dRunway <= 0.075f && _microDropRecoveriesInSeg >= 1) ||
                     (dRunway <= 0.14f && _runwayStallTimer >= 0.25f) ||
                     (_runwayStallTimer >= 0.45f && dRunway <= 0.45f && nearTakeoffAxis));

                if (runwayAligned)
                {
                    bool needsHighSpeed = seg.Kind == RouteSegmentKind.Jump &&
                        !m.StandDuringStartup &&
                        m.Speed is SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore;
                    float targetSpd = CharacterPhysicsSimulator.GetSpeedValue(m.Speed, course.ActiveProfile, player.HasSprint);

                    if (needsHighSpeed &&
                        !m.RequiresPrecisionAlign &&
                        runwayLen < 0.05f &&
                        !_backedOffForRunway &&
                        player.SpeedXZ < targetSpd * 0.80f &&
                        TryComputeSafeBackOffTarget(route, _autoSegIdx, m, jumpDir, out Vector3 safeBackTarget))
                    {
                        _alignBrakeTimer = 0f;
                        _maneuverPhase = ManeuverPhase.BackOffRunway;
                        _backOffTimer = 0f;
                        _backOffTarget = safeBackTarget;
                    }
                    else if (seg.Kind is RouteSegmentKind.Jump or RouteSegmentKind.DropOff &&
                             !m.StandDuringStartup &&
                             m.Speed != SpeedMode.Stand &&
                             player.SpeedXZ > 0.05f &&
                             _alignBrakeTimer < 0.10f)
                    {
                        _alignBrakeTimer += dt;
                        _subState = AutoPilotSubState.AlignRunway;
                        _lastStatusText = "Stopping at runway start";
                        output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                        return true;
                    }
                    else
                    {
                        _alignBrakeTimer = 0f;
                        _accelStartPos = player.Position;
                        _hasAccelStartPos = true;
                        _maneuverPhase = ManeuverPhase.AccelerateAndJump;
                        _jumpSent = false;
                        _leftGround = false;
                        _startupTimer = 0f;
                        _airWaitTimer = 0f;
                    }
                }
                else
                {
                    if (_runwayStallTimer >= 0.90f && _autoWpIdx == 0)
                    {
                        _runwayStallTimer = 0f;
                        _lastStatusText = $"Runway stalled ({dRunway:F2}y); replanning";
                        output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                        return true;
                    }

                    bool needMicroBrake =
                        ((isUltraShortRamp || isZeroRunwayJump) &&
                         ((dRunway < 0.032f && player.SpeedXZ > 0.45f) ||
                          (dRunway < 0.080f && player.SpeedXZ > 1.00f)) &&
                         _runwayStallTimer < 0.22f) ||
                        (isMidTightRamp && dRunway < 0.075f && player.SpeedXZ > 1.20f && _runwayStallTimer < 0.20f);
                    if (needMicroBrake)
                    {
                        _subState = AutoPilotSubState.AlignRunway;
                        _lastStatusText = $"Micro-braking for {m.Kind} runway ({dRunway:F2}y)";
                        output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                        return true;
                    }

                    Vector2 dir = dRunway > 1e-5f ? toRunway / dRunway : jumpDir;
                    bool slowForAlign = dRunway < 0.28f || (m.RequiresPrecisionAlign && dRunway < 0.45f);
                    bool slowForDropWalk = seg.Kind == RouteSegmentKind.DropOff && m.Speed == SpeedMode.Walk && dRunway < 1.25f;
                    SpeedMode alignSpd = (slowForAlign || slowForDropWalk) ? SpeedMode.Walk : cruise;
                    _subState = AutoPilotSubState.AlignRunway;
                    _lastStatusText = $"Aligning {m.Kind} runway ({dRunway:F2}y)";
                    output = MakeControlOutput(dir, alignSpd, false, false, false);
                    return true;
                }
            }
        }

        if (_maneuverPhase == ManeuverPhase.BackOffRunway)
        {
            if (player.State is JumpState.Ascending or JumpState.Falling)
            {
                _backedOffForRunway = true;
                _hasAccelStartPos = false;
                _maneuverPhase = ManeuverPhase.AccelerateAndJump;
                _jumpSent = false;
                _leftGround = false;
                _startupTimer = 0f;
                _airWaitTimer = 0f;
            }
            else
            {
                _backOffTimer += dt;
                Vector2 toBack = new(_backOffTarget.X - player.Position.X, _backOffTarget.Z - player.Position.Z);
                float dBack = toBack.Length();
                if (dBack <= 0.18f || _backOffTimer >= 0.45f)
                {
                    _backedOffForRunway = true;
                    _hasAccelStartPos = false;
                    _maneuverPhase = ManeuverPhase.AccelerateAndJump;
                    _jumpSent = false;
                    _leftGround = false;
                    _startupTimer = 0f;
                    _airWaitTimer = 0f;
                }
                else
                {
                    Vector2 backDir = toBack / dBack;
                    SpeedMode backSpd = cruise == SpeedMode.Walk ? SpeedMode.Walk : SpeedMode.Jog;
                    _subState = AutoPilotSubState.AlignRunway;
                    _lastStatusText = $"BackOff runway for {m.Speed} ({dBack:F2}y)";
                    output = MakeControlOutput(backDir, backSpd, false, false, false);
                    return true;
                }
            }
        }

        if (_maneuverPhase == ManeuverPhase.AccelerateAndJump)
        {
            if (seg.Kind == RouteSegmentKind.Jump && m.Speed == SpeedMode.Sprint && !player.HasSprint)
            {
                bool triggerSprint = player.TimeSec - _lastSprintTriggerTime >= 0.50f;
                if (triggerSprint)
                    _lastSprintTriggerTime = player.TimeSec;

                _subState = AutoPilotSubState.WaitSprint;
                _lastStatusText = "Waiting for Sprint activation";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, triggerSprint, false);
                return true;
            }

            Vector2 toTakeoff = new(m.TakeoffPoint.X - player.Position.X, m.TakeoffPoint.Z - player.Position.Z);
            float remainAlong = Vector2.Dot(toTakeoff, jumpDir);
            bool triggerReached = ClosedLoopManeuverDriver.EvaluateSharedOpenLoopJumpTrigger(
                seg.Kind,
                m,
                player.Position,
                player.SpeedXZ,
                jumpDir,
                _rollingTakeoffActive,
                _hasAccelStartPos,
                _accelStartPos,
                dt,
                liveEffProfile,
                player.HasSprint,
                Options.CompensateJumpDispatchFrame);

            if (seg.Kind == RouteSegmentKind.Jump &&
                !_jumpSent &&
                triggerReached &&
                player.State == JumpState.Grounded)
            {
                _jumpSent = true;
                _leftGround = false;
                _startupTimer = 0f;
                _airWaitTimer = 0f;

                if (m.StandDuringStartup)
                {
                    _maneuverPhase = ManeuverPhase.StandStartup;
                    _subState = AutoPilotSubState.StandStartup;
                    _lastStatusText = $"Jump ({m.Speed}, StandStart)";
                    output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, true, false, false);
                    return true;
                }

                _maneuverPhase = ManeuverPhase.WaitAirborne;
                _subState = AutoPilotSubState.AccelerateAndJump;
                _lastStatusText = $"Jump ({m.Speed}) triggered";
                output = MakeControlOutput(m.Speed == SpeedMode.Stand ? Vector2.Zero : jumpDir, m.Speed, true, false, false);
                return true;
            }

            if (seg.Kind == RouteSegmentKind.DropOff)
            {
                if (player.State is JumpState.Ascending or JumpState.Falling)
                {
                    _leftGround = true;
                    _maneuverPhase = ManeuverPhase.WaitAirborne;
                }
                else
                {
                    _subState = AutoPilotSubState.AccelerateAndJump;
                    _lastStatusText = $"DropOff ({m.Speed})";
                    output = MakeControlOutput(jumpDir, m.Speed, false, false, false);
                    return true;
                }
            }
            else if (remainAlong < -0.55f && player.State == JumpState.Grounded)
            {
                _maneuverRetryCount++;
                if (_maneuverRetryCount >= 2)
                {
                    _maneuverRetryCount = 0;
                    _lastStatusText = "Overshot takeoff; replanning";
                    output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                    return true;
                }

                _maneuverPhase = ManeuverPhase.AlignRunway;
                _runwayStallTimer = 0f;
                return false;
            }
            else
            {
                _subState = AutoPilotSubState.AccelerateAndJump;
                _lastStatusText = $"Accelerating {m.Speed} ({remainAlong:F2}y)";
                output = MakeControlOutput(m.Speed == SpeedMode.Stand ? Vector2.Zero : jumpDir, m.Speed, false, false, false);
                return true;
            }
        }

        if (_maneuverPhase == ManeuverPhase.StandStartup)
        {
            _startupTimer += dt;
            if (player.State is JumpState.Ascending or JumpState.Falling)
            {
                _leftGround = true;
                _maneuverPhase = ManeuverPhase.WaitAirborne;
                _subState = AutoPilotSubState.WaitAirborne;
                _lastStatusText = "Airborne (StandStart)";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                return true;
            }

            float preLiftoffThreshold = FfxivPhysicsConstants.JumpStartupDelay - MathF.Max(dt, 1f / 60f) * 0.9f;
            if (_startupTimer < preLiftoffThreshold)
            {
                _subState = AutoPilotSubState.StandStartup;
                _lastStatusText = $"StandStartup ({_startupTimer * 1000f:F0}ms)";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                return true;
            }

            _maneuverPhase = ManeuverPhase.WaitAirborne;
            _subState = AutoPilotSubState.WaitAirborne;
            _lastStatusText = $"Liftoff accel ({m.Speed})";
            output = MakeControlOutput(jumpDir, m.Speed, false, false, false);
            return true;
        }

        if (_maneuverPhase == ManeuverPhase.WaitAirborne)
        {
            _airWaitTimer += dt;
            if (player.State is JumpState.Ascending or JumpState.Falling)
                _leftGround = true;

            if (!_leftGround)
            {
                if (player.State == JumpState.Grounded && _airWaitTimer >= 0.20f)
                {
                    _maneuverRetryCount++;
                    if (_maneuverRetryCount >= 2)
                    {
                        _maneuverRetryCount = 0;
                        _lastStatusText = "Jump trigger missed; replanning";
                        output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                        return true;
                    }

                    _maneuverPhase = ManeuverPhase.AlignRunway;
                    _jumpSent = false;
                    _airWaitTimer = 0f;
                    return false;
                }

                _subState = AutoPilotSubState.WaitAirborne;
                _lastStatusText = $"Jump startup ({m.Speed})";
                output = MakeControlOutput(m.Speed == SpeedMode.Stand ? Vector2.Zero : jumpDir, m.Speed, false, false, false);
                return true;
            }

            if (player.State == JumpState.Grounded && MathF.Abs(player.Velocity.Y) < 2.0f)
            {
                LastLandingErrorXZ = HorizontalDist(player.Position, m.LandingPoint);
                LastLandingErrorY = MathF.Abs(player.Position.Y - m.LandingPoint.Y);
                _autoSegIdx++;
                _autoWpIdx = 0;
                ResetManeuverState();

                if (_mode == AutoPilotMode.StepSingleManeuver)
                {
                    Stop(AutoPilotSubState.PausedOnStepComplete, $"Step landed (errXZ={LastLandingErrorXZ:F2}y, dY={LastLandingErrorY:F2}y)");
                    output = MakeIdleOutput();
                    return true;
                }

                if (LastLandingErrorXZ > 1.50f || LastLandingErrorY > 1.00f)
                {
                    bool nearNextSegEntry = false;
                    if (_autoSegIdx < route.Segments.Count)
                    {
                        var nextSeg = route.Segments[_autoSegIdx];
                        float nextEntryDist = DistanceToSegmentEntry(nextSeg, player.Position);
                        float nextEntryY = nextSeg.Kind == RouteSegmentKind.Walk && nextSeg.Waypoints.Count > 0
                            ? nextSeg.Waypoints[0].Y
                            : (nextSeg.Maneuver?.RunwayStart.Y ?? player.Position.Y);
                        if (nextEntryDist <= 2.50f && MathF.Abs(player.Position.Y - nextEntryY) <= 1.00f)
                            nearNextSegEntry = true;
                    }

                    if (!nearNextSegEntry)
                    {
                        if (Vector3.Distance(m.TakeoffPoint, _lastFailedTakeoff) <= 0.50f &&
                            Vector3.Distance(m.LandingPoint, _lastFailedLanding) <= 0.50f)
                        {
                            _sameManeuverFailCount++;
                        }
                        else
                        {
                            _lastFailedTakeoff = m.TakeoffPoint;
                            _lastFailedLanding = m.LandingPoint;
                            _sameManeuverFailCount = 1;
                        }

                        if (_sameManeuverFailCount == 2)
                        {
                            QueueBlacklistFailure(rawManeuver.TakeoffPoint, rawManeuver.LandingPoint, "RepeatedLandingDrift2x");
                            _lastStatusText = "Blacklisting failed jump (2x) and rerouting";
                            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                            return true;
                        }
                        if (_sameManeuverFailCount >= 3)
                        {
                            Stop(AutoPilotSubState.PausedOnStuck, "Repeated jump failure (3x); paused for manual pass");
                            output = MakeIdleOutput();
                            return true;
                        }

                        _lastStatusText = $"Landing drift (errXZ={LastLandingErrorXZ:F2}y); replanning";
                        output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                        return true;
                    }
                }

                _sameManeuverFailCount = 0;
                return false;
            }

            _subState = AutoPilotSubState.WaitAirborne;
            _lastStatusText = $"Airborne -> ({m.LandingPoint.X:F1}, {m.LandingPoint.Y:F1}, {m.LandingPoint.Z:F1})";
            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
            return true;
        }
        output = default;
        return false;
    }

    /// <summary>
    /// Shared pre-launch tactical guards (active identically for both Closed-Loop and Open-Loop drivers):
    ///   1) Run-without-Jog (>6.0 y/s) Sprint bootstrap / 1x Run-detour / WaitSprint cooldown hold (DS06)
    ///   2) <= 1.2s Sprint-expiry hold so speed never drops 7.8 -> 7.2 mid-runway
    ///   3) Sylphstep timed mushroom gimmick hold
    /// </summary>
    private bool TryRunSharedPreLaunchTacticalGuards(
        LiveCourseStateSnapshot course,
        LivePlayerSnapshot player,
        RouteSegmentKind segKind,
        JumpEdge rawManeuver,
        JumpEdge adaptedManeuver,
        float refTakeoffY,
        float dt,
        out AutoPilotOutput output)
    {
        output = default;
        if (player.State == JumpState.Grounded &&
            MathF.Abs(player.Position.Y - refTakeoffY) > MathF.Max(1.50f, MathF.Abs(adaptedManeuver.TakeoffPoint.Y - adaptedManeuver.RunwayStart.Y) + 0.90f))
        {
            return false;
        }

        bool needsSprintFromRun = !player.HasJog &&
            !DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(rawManeuver, FfxivPhysicsConstants.RunSpeed, sprintActive: false);
        bool needsSprintFromJog = player.HasJog &&
            rawManeuver.Speed == SpeedMode.Sprint &&
            !DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(rawManeuver, FfxivPhysicsConstants.JogSpeed, sprintActive: false);

        if (player.HasSprint || player.HasMoonspore || (player.HasJog && !needsSprintFromJog))
        {
            _hasRunRerouteAttempt = false;
            _waitingForSprintCooldown = false;
            _waitSprintReadyGraceTimer = 0f;
        }

        if (Options.EnableDynamicSpeedAdaptation &&
            player.State == JumpState.Grounded &&
            !player.HasSprint &&
            !player.HasMoonspore &&
            (needsSprintFromRun || needsSprintFromJog))
        {
            float sprintCd = MathF.Max(player.SprintCooldownRemainingSec, course.SprintCooldownRemainingSec);
            bool sprintAckPending = Options.EnableAutonomousSprint &&
                                    player.TimeSec >= _lastSprintTriggerTime &&
                                    (player.TimeSec - _lastSprintTriggerTime) < 1.25f;

            if (Options.EnableAutonomousSprint && (player.CanUseSprint || sprintAckPending))
            {
                bool fireSprint = player.CanUseSprint && (player.TimeSec - _lastSprintTriggerTime >= 0.25f);
                if (fireSprint)
                    _lastSprintTriggerTime = player.TimeSec;
                _waitingForSprintCooldown = true;
                _waitSprintReadyGraceTimer = 0f;
                _stuckTimer = 0f;
                _consecutiveOffRouteReplans = 0;
                _subState = AutoPilotSubState.WaitSprint;
                _lastStatusText = "Activating Sprint for >6.0y/s jump (-> Jog)";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, fireSprint, false);
                return true;
            }

            if (!_waitingForSprintCooldown &&
                (!Options.EnableAutonomousSprint || sprintCd > 0.60f) &&
                (!_hasRunRerouteAttempt ||
                 Vector3.DistanceSquared(_lastRunRerouteAttemptTakeoff, rawManeuver.TakeoffPoint) > 0.50f * 0.50f))
            {
                _hasRunRerouteAttempt = true;
                _lastRunRerouteAttemptTakeoff = rawManeuver.TakeoffPoint;
                QueueBlacklistFailure(
                    rawManeuver.TakeoffPoint,
                    rawManeuver.LandingPoint,
                    needsSprintFromJog ? "RequiresSprintWhileInJog" : "RequiresJogWhileInRun");
                _lastStatusText = needsSprintFromJog
                    ? "Jump requires Sprint (7.8y/s); rerouting for Jog (7.2y/s)"
                    : "Jump requires Jog (7.2y/s); rerouting for Run (6.0y/s)";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                return true;
            }

            if (Options.EnableAutonomousSprint && sprintCd > 0f)
            {
                _waitingForSprintCooldown = true;
                _waitSprintReadyGraceTimer = 0f;
                _stuckTimer = 0f;
                _consecutiveOffRouteReplans = 0;
                _subState = AutoPilotSubState.WaitSprint;
                _lastStatusText = $"Waiting for Sprint cooldown ({MathF.Max(0.1f, sprintCd):F1}s) for >6.0y/s jump";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                return true;
            }

            if (Options.EnableAutonomousSprint && _waitingForSprintCooldown && _waitSprintReadyGraceTimer < 1.50f)
            {
                _waitSprintReadyGraceTimer += dt;
                _stuckTimer = 0f;
                _consecutiveOffRouteReplans = 0;
                _subState = AutoPilotSubState.WaitSprint;
                _lastStatusText = "Waiting for Sprint ready (-> Jog)";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                return true;
            }

            Stop(AutoPilotSubState.PausedOnStuck, "Paused: jump requires Jog/Sprint (>6.0y/s); no Run-only detour");
            output = MakeIdleOutput();
            return true;
        }

        if (Options.EnableDynamicSpeedAdaptation &&
            player.State == JumpState.Grounded &&
            ((player.HasSprint && player.SprintRemainingSec <= 0.55f && _holdSprintExpirySegIdx == _autoSegIdx && rawManeuver.Speed != SpeedMode.Sprint) ||
             AutonomousSprintAdvisor.ShouldHoldBeforeJumpForSprintExpiry(in player, adaptedManeuver, HorizontalDist(player.Position, adaptedManeuver.TakeoffPoint))))
        {
            _stuckTimer = 0f;
            _consecutiveOffRouteReplans = 0;
            _subState = AutoPilotSubState.WaitSprint;
            _lastStatusText = _holdSprintExpirySegIdx == _autoSegIdx
                ? $"Holding {player.SprintRemainingSec:F1}s for Sprint -> Jog (tight runway)"
                : $"Holding {player.SprintRemainingSec:F1}s for Sprint -> Jog";
            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
            return true;
        }

        if (Options.WaitForTrophyAck && player.State == JumpState.Grounded)
        {
            TrackedTrophySlot? nearbyTrophy = null;
            float bestTrophyDist = float.MaxValue;
            for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
            {
                var t = course.TrackedTrophies[ti];
                if (t.Collected || IsTrophyPendingOrTimedOut(course, t.EntityId))
                    continue;
                float dT = HorizontalDist(player.Position, t.Position);
                if (dT > 2.35f || MathF.Abs(player.Position.Y - t.Position.Y) > 1.15f)
                    continue;
                if ((t.Position.Y - player.Position.Y) > FfxivPhysicsConstants.MaxStepHeight)
                    continue;
                if (HorizontalDist(adaptedManeuver.RunwayStart, t.Position) > 1.85f &&
                    HorizontalDist(adaptedManeuver.TakeoffPoint, t.Position) > 1.85f)
                {
                    continue;
                }
                if (!HasContinuousWalkableFloor(LiveCollisionMesh, player.Position, t.Position))
                    continue;
                if (dT < bestTrophyDist)
                {
                    bestTrophyDist = dT;
                    nearbyTrophy = t;
                }
            }
            if (nearbyTrophy != null)
            {
                _driverState.Reset();
                Vector2 dirToTrophy = bestTrophyDist > 1e-4f
                    ? new Vector2((nearbyTrophy.Position.X - player.Position.X) / bestTrophyDist, (nearbyTrophy.Position.Z - player.Position.Z) / bestTrophyDist)
                    : Vector2.Zero;
                _subState = AutoPilotSubState.TrophyDwell;
                _lastStatusText = $"Collecting nearby trophy ({bestTrophyDist:F2}y) before jump";
                output = MakeControlOutput(dirToTrophy, bestTrophyDist <= 0.80f ? SpeedMode.Walk : SpeedMode.Run, false, false, false);
                return true;
            }
        }

        return false;
    }

    private AutoPilotOutput EscalateManeuverFailureOrReplan(
        JumpEdge rawManeuver,
        JumpEdge adaptedManeuver,
        bool forceImmediateBlacklist,
        string statusPrefix,
        string statusSuffix = "")
    {
        if (Vector3.Distance(adaptedManeuver.TakeoffPoint, _lastFailedTakeoff) <= 0.60f &&
            Vector3.Distance(adaptedManeuver.LandingPoint, _lastFailedLanding) <= 0.75f)
        {
            _sameManeuverFailCount++;
        }
        else
        {
            _lastFailedTakeoff = adaptedManeuver.TakeoffPoint;
            _lastFailedLanding = adaptedManeuver.LandingPoint;
            _sameManeuverFailCount = 1;
        }

        if (forceImmediateBlacklist && _sameManeuverFailCount < 2)
            _sameManeuverFailCount = 2;

        if (_sameManeuverFailCount == 2)
        {
            QueueBlacklistFailure(rawManeuver.TakeoffPoint, rawManeuver.LandingPoint, "ClosedLoopAbort2x");
            _lastStatusText = $"{statusPrefix} (2x); blacklisting jump and rerouting{statusSuffix}";
            return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
        }

        if (_sameManeuverFailCount >= 3)
        {
            Stop(AutoPilotSubState.PausedOnStuck, $"{statusPrefix} (3x); paused for manual pass{statusSuffix}");
            return MakeIdleOutput();
        }

        _lastStatusText = $"{statusPrefix}; replanning{statusSuffix}";
        return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
    }

    internal static bool TrySnapTouchdownToNextSegment(
        PlannedRoute route,
        int nextSegIdx,
        JumpEdge landedManeuver,
        Vector3 playerPos,
        out int snappedWpIdx,
        CollisionMesh? collisionMesh = null,
        LiveCourseStateSnapshot? course = null) =>
        TrySnapTouchdownToNextSegment(route, nextSegIdx, landedManeuver, playerPos, out snappedWpIdx, out _, collisionMesh, course);

    internal static bool TrySnapTouchdownToNextSegment(
        PlannedRoute route,
        int nextSegIdx,
        JumpEdge landedManeuver,
        Vector3 playerPos,
        out int snappedWpIdx,
        out string rejectReason,
        CollisionMesh? collisionMesh = null,
        LiveCourseStateSnapshot? course = null)
    {
        snappedWpIdx = 0;
        // Never accept a drop below climbable step height relative to NominalLandingPoint unless nextSeg explicitly descends there
        float signedFromLandingY = playerPos.Y - landedManeuver.LandingPoint.Y;
        if (nextSegIdx >= route.Segments.Count)
        {
            rejectReason = $"noNextSeg({nextSegIdx}/{route.Segments.Count})";
            return false;
        }

        var nextSeg = route.Segments[nextSegIdx];
        if (nextSeg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost && nextSeg.Waypoints.Count > 0)
        {
            float snapMaxDeltaY = (signedFromLandingY >= 0f && signedFromLandingY <= 1.15f) ? 1.20f : 0.90f;
            float entryDist = DistanceToSegmentEntry(nextSeg, playerPos, maxDeltaY: snapMaxDeltaY);
            if (entryDist > 2.65f)
            {
                string entryDistStr = entryDist > 1e6f ? "noEntryInDy" : $"{entryDist:F2}";
                rejectReason = $"walkDist={entryDistStr}>2.65(dY={signedFromLandingY:F2})";
                return false;
            }

            int bestWp = FindBestWaypointIndex(nextSeg, playerPos, maxDeltaY: snapMaxDeltaY, collisionMesh, course);
            Vector3 targetWp = nextSeg.Waypoints[Math.Clamp(bestWp, 0, nextSeg.Waypoints.Count - 1)];
            Vector3 firstWp = nextSeg.Waypoints[0];
            float stepUpNeeded = targetWp.Y - playerPos.Y;
            float entryStepUp = HorizontalDist(playerPos, firstWp) <= 1.35f ? (firstWp.Y - playerPos.Y) : stepUpNeeded;
            float effectiveStepUp = MathF.Min(stepUpNeeded, entryStepUp);
            float minRefFloorY = MathF.Min(landedManeuver.LandingPoint.Y, MathF.Min(firstWp.Y, targetWp.Y));
            // Reject capsule-hemisphere rim hangs (> 0.46y below platform top, unclimbable by MaxStepHeight = 0.51y)
            if (playerPos.Y < minRefFloorY - 0.46f)
            {
                rejectReason = $"rimHang(pY={playerPos.Y:F2}<refY={minRefFloorY:F2}-0.46)";
                return false;
            }
            if (effectiveStepUp > FfxivPhysicsConstants.MaxStepHeight + 0.05f)
            {
                rejectReason = $"walkStep={effectiveStepUp:F2}>{FfxivPhysicsConstants.MaxStepHeight + 0.05f:F2}";
                return false;
            }

            // Never skip past wp0 if landing already overshot/crowds the following Jump's TakeoffPoint
            if (nextSegIdx + 1 < route.Segments.Count &&
                route.Segments[nextSegIdx + 1] is { Kind: RouteSegmentKind.Jump, Maneuver: { } followingJump } &&
                !IsAlreadyDownstreamPastFlatWalkStart(nextSeg, playerPos, course))
            {
                Vector2 fjAxis = new(MathF.Sin(followingJump.HeadingRad), MathF.Cos(followingJump.HeadingRad));
                float dToFollowingTakeoff = Vector2.Dot(
                    new Vector2(followingJump.TakeoffPoint.X - playerPos.X, followingJump.TakeoffPoint.Z - playerPos.Z),
                    fjAxis);
                if (dToFollowingTakeoff < 0.30f)
                {
                    snappedWpIdx = 0;
                    rejectReason = string.Empty;
                    return true;
                }
            }

            snappedWpIdx = bestWp;
            rejectReason = string.Empty;
            return true;
        }

        if (nextSeg.Maneuver != null)
        {
            float entryDist = DistanceToSegmentEntry(nextSeg, playerPos, maxDeltaY: 0.55f);
            float stepUpNeeded = nextSeg.Maneuver.RunwayStart.Y - playerPos.Y;
            if (entryDist <= 2.40f &&
                signedFromLandingY >= -0.46f &&
                stepUpNeeded <= FfxivPhysicsConstants.MaxStepHeight - 0.03f)
            {
                snappedWpIdx = 0;
                rejectReason = string.Empty;
                return true;
            }
            string entryDistStr = entryDist > 1e6f ? "noEntryInDy" : $"{entryDist:F2}";
            rejectReason = $"manSnap(dist={entryDistStr}/2.40,dY={signedFromLandingY:F2}/-0.46,step={stepUpNeeded:F2}/{FfxivPhysicsConstants.MaxStepHeight - 0.03f:F2})";
            return false;
        }

        rejectReason = $"noWaypointsOrManeuver({nextSeg.Kind})";
        return false;
    }

    internal bool TryGetLandingMomentumCarryCommand(
        LiveCourseStateSnapshot course,
        PlannedRoute route,
        int nextIdx,
        in JumpManeuverContract contract,
        LivePlayerSnapshot player,
        SpeedMode cruise,
        out Vector2 carryDir,
        out SpeedMode carryMode)
    {
        carryDir = Vector2.Zero;
        carryMode = SpeedMode.Stand;
        if (nextIdx < 0 || nextIdx >= route.Segments.Count || LiveCollisionMesh == null)
            return false;

        Vector3 p = player.Position;
        float dy = p.Y - contract.NominalLandingPoint.Y;
        float allowXZ = MathF.Max(0.75f, MathF.Max(contract.LandMarginFront, contract.LandMarginBack) + 0.25f);
        if (HorizontalDist(p, contract.NominalLandingPoint) > allowXZ || dy < -0.46f || dy > 1.05f)
            return false;

        bool nearTrophyApproach = false;
        for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
        {
            var tr = course.TrackedTrophies[ti];
            if (tr.Collected)
                continue;
            if (MathF.Abs(p.Y - tr.Position.Y) > 1.65f)
                continue;
            float dTrophyXZ = HorizontalDist(p, tr.Position);
            if (dTrophyXZ <= 1.15f)
                return false;
            if (dTrophyXZ <= 1.65f)
                nearTrophyApproach = true;
        }

        var nextSeg = route.Segments[nextIdx];
        if (nextSeg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost && nextSeg.Waypoints.Count > 0)
        {
            Vector3 firstWp = nextSeg.Waypoints[0];
            for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
            {
                var tr = course.TrackedTrophies[ti];
                if (tr.Collected)
                    continue;
                if (HorizontalDist(firstWp, tr.Position) <= 1.15f &&
                    MathF.Abs(firstWp.Y - tr.Position.Y) <= 1.35f)
                {
                    return false;
                }
            }
        }
        Vector3 target = default;
        float rem = 0f;

        if (nextSeg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost && nextSeg.Waypoints.Count > 0)
        {
            int bestWp = FindBestWaypointIndex(nextSeg, p, maxDeltaY: 0.85f, LiveCollisionMesh);
            int targetIdx = -1;
            for (int i = Math.Clamp(bestWp, 0, nextSeg.Waypoints.Count - 1); i < nextSeg.Waypoints.Count; i++)
            {
                if (HorizontalDist(p, nextSeg.Waypoints[i]) > 0.22f)
                {
                    targetIdx = i;
                    break;
                }
            }
            if (targetIdx < 0)
                return false;

            target = nextSeg.Waypoints[targetIdx];
            rem = HorizontalDist(p, target);
            for (int k = targetIdx; k + 1 < nextSeg.Waypoints.Count; k++)
                rem += HorizontalDist(nextSeg.Waypoints[k], nextSeg.Waypoints[k + 1]);
        }
        else if (nextSeg.Maneuver != null && nextSeg.Kind is RouteSegmentKind.Jump or RouteSegmentKind.DropOff)
        {
            target = nextSeg.Maneuver.RunwayStart;
            rem = HorizontalDist(p, target);
            if (rem <= 0.22f)
                return false;
        }
        else
        {
            return false;
        }

        carryMode = (nextSeg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost &&
                     rem > 0.95f &&
                     !nearTrophyApproach)
            ? cruise
            : SpeedMode.Walk;

        carryDir = Vector2.Normalize(new Vector2(target.X - p.X, target.Z - p.Z));
        float refSpd = carryMode == SpeedMode.Walk
            ? 2.9f
            : (carryMode == SpeedMode.Moonspore ? FfxivPhysicsConstants.MoonsporeSpeed : 7.8f);
        float look = MathF.Min(HorizontalDist(p, target), refSpd * 0.085f + 0.20f);
        return HasContinuousWalkableFloor(LiveCollisionMesh, p, new Vector3(p.X + carryDir.X * look, p.Y, p.Z + carryDir.Y * look));
    }

    private bool CanRollThroughLandingToNextWalkSegment(
        LiveCourseStateSnapshot course,
        PlannedRoute route,
        int nextSegIdx,
        in JumpManeuverContract contract,
        JumpEdge landedManeuver,
        LivePlayerSnapshot player,
        MovementProfile effProfile,
        float dt,
        out int rollWpIdx)
    {
        rollWpIdx = 0;
        Vector3 playerPos = player.Position;
        if (nextSegIdx >= route.Segments.Count)
            return false;
        var nextSeg = route.Segments[nextSegIdx];
        if (nextSeg.Kind != RouteSegmentKind.Walk || nextSeg.Waypoints.Count < 2)
            return false;

        bool wideLanding = landedManeuver.SafeLateralHalfWidth >= 0.35f && landedManeuver.LandMarginBack >= 0.32f;
        bool medLanding = landedManeuver.SafeLateralHalfWidth >= 0.28f && landedManeuver.LandMarginBack >= 0.28f;
        if (!wideLanding && !medLanding)
            return false;

        float errXZ = HorizontalDist(playerPos, contract.NominalLandingPoint);
        float signedDy = playerPos.Y - contract.NominalLandingPoint.Y;
        float allowXZ = MathF.Max(0.75f, MathF.Max(contract.LandMarginFront, contract.LandMarginBack) + 0.25f);
        if (errXZ > allowXZ || signedDy < -0.46f || signedDy > 1.05f)
            return false;

        if (!TrySnapTouchdownToNextSegment(route, nextSegIdx, landedManeuver, playerPos, out rollWpIdx, LiveCollisionMesh, course))
            return false;

        // Block any roll-through (including wideLanding) when an uncollected trophy is near touchdown,
        // near any waypoint of nextSeg, or near any chord of nextSeg so JumpState.Landing settles cleanly.
        for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
        {
            var tr = course.TrackedTrophies[ti];
            if (tr.Collected)
                continue;
            if (HorizontalDist(playerPos, tr.Position) <= 1.65f &&
                MathF.Abs(playerPos.Y - tr.Position.Y) <= 1.45f)
            {
                return false;
            }
            for (int wi = 0; wi < nextSeg.Waypoints.Count; wi++)
            {
                Vector3 wp = nextSeg.Waypoints[wi];
                if (HorizontalDist(wp, tr.Position) <= 1.25f &&
                    MathF.Abs(wp.Y - tr.Position.Y) <= 1.35f)
                {
                    return false;
                }
                if (wi + 1 < nextSeg.Waypoints.Count)
                {
                    Vector3 wpNext = nextSeg.Waypoints[wi + 1];
                    Vector2 abXZ = new(wpNext.X - wp.X, wpNext.Z - wp.Z);
                    float abLenSq = abXZ.LengthSquared();
                    float frac = abLenSq > 1e-8f
                        ? Math.Clamp(((tr.Position.X - wp.X) * abXZ.X + (tr.Position.Z - wp.Z) * abXZ.Y) / abLenSq, 0f, 1f)
                        : 0f;
                    float chordY = wp.Y + (wpNext.Y - wp.Y) * frac;
                    if (DistPointToSegmentXZ(tr.Position, wp, wpNext) <= 0.95f &&
                        MathF.Abs(chordY - tr.Position.Y) <= 1.35f)
                    {
                        return false;
                    }
                }
            }
        }

        if (nextSegIdx + 1 < route.Segments.Count &&
            route.Segments[nextSegIdx + 1] is { Kind: RouteSegmentKind.Jump, Maneuver: { } followingJump })
        {
            Vector2 fjAxis = new(MathF.Sin(followingJump.HeadingRad), MathF.Cos(followingJump.HeadingRad));
            float dToFollowingTakeoff = Vector2.Dot(
                new Vector2(followingJump.TakeoffPoint.X - playerPos.X, followingJump.TakeoffPoint.Z - playerPos.Z),
                fjAxis);
            if (dToFollowingTakeoff < 0.30f)
                return false;
        }

        float remWalkDist = HorizontalDist(playerPos, nextSeg.Waypoints[Math.Clamp(rollWpIdx, 0, nextSeg.Waypoints.Count - 1)]);
        for (int i = rollWpIdx; i + 1 < nextSeg.Waypoints.Count; i++)
            remWalkDist += HorizontalDist(nextSeg.Waypoints[i], nextSeg.Waypoints[i + 1]);

        if (wideLanding && remWalkDist >= 1.10f)
            return true;

        // Medium-platform roll-through path (0.68y .. 1.09y) for smooth-dt straight full-cruise continuations
        // with ample runway remaining after the 4-frame JumpState.Landing lockout window.
        if (dt > 0.020f || MaxRecentFrameDt > 0.024f)
            return false;
        if (!medLanding || remWalkDist < 0.68f)
            return false;

        if (nextSegIdx == route.Segments.Count - 1)
            return true;

        if (nextSegIdx + 1 < route.Segments.Count &&
            route.Segments[nextSegIdx + 1] is { Kind: RouteSegmentKind.Jump or RouteSegmentKind.DropOff, Maneuver: { } rawFj })
        {
            var fj = Options.EnableDynamicSpeedAdaptation
                ? DynamicJumpAdapter.AdaptEdgeForSpeed(rawFj, effProfile, player.HasSprint, player.HasMoonspore)
                : rawFj;
            float fjCruise = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(fj.Speed, effProfile, player.HasSprint, player.HasMoonspore);
            if (fj.StandDuringStartup ||
                fj.RequiresPrecisionAlign ||
                fj.Speed is not (SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore) ||
                fj.TargetLiftoffSpeed < fjCruise - 0.55f ||
                (fj.MaxLiftoffSpeed > 0.1f && fj.MaxLiftoffSpeed < fjCruise - 0.10f))
            {
                return false;
            }

            Vector2 fjAxis = new(MathF.Sin(fj.HeadingRad), MathF.Cos(fj.HeadingRad));
            float landingLockoutTravel = MathF.Max(player.SpeedXZ, fjCruise) * MathF.Max(0.068f, 4.2f * dt);
            Vector2 toTakeoff = new(fj.TakeoffPoint.X - playerPos.X, fj.TakeoffPoint.Z - playerPos.Z);
            float dToFollowingTakeoff = Vector2.Dot(toTakeoff, fjAxis);
            if (dToFollowingTakeoff < landingLockoutTravel + 0.24f)
                return false;

            float toTakeoffLen = toTakeoff.Length();
            if (toTakeoffLen > 1e-4f && Vector2.Dot(toTakeoff / toTakeoffLen, fjAxis) < 0.80f)
                return false;

            if (player.SpeedXZ > 0.5f)
            {
                Vector2 velUnit = new(player.Velocity.X / player.SpeedXZ, player.Velocity.Z / player.SpeedXZ);
                if (Vector2.Dot(velUnit, fjAxis) < 0.80f)
                    return false;
            }

            if (HorizontalDist(playerPos, fj.RunwayStart) > remWalkDist + 0.20f)
                return false;

            return true;
        }

        return false;
    }

    private static bool TryComputeSafeBackOffTarget(
        PlannedRoute route,
        int segIdx,
        JumpEdge m,
        Vector2 jumpDir,
        out Vector3 backOffTarget)
    {
        if (segIdx > 0 && route.Segments[segIdx - 1] is { Kind: RouteSegmentKind.Walk, Waypoints.Count: >= 2 } prevWalk)
        {
            Vector3 pPrev = prevWalk.Waypoints[^2];
            Vector3 pEnd = prevWalk.Waypoints[^1];
            Vector2 prevDir = new(pEnd.X - pPrev.X, pEnd.Z - pPrev.Z);
            float prevLen = prevDir.Length();
            if (prevLen > 0.15f)
            {
                Vector2 prevUnit = prevDir / prevLen;
                if (Vector2.Dot(prevUnit, jumpDir) >= 0.90f)
                {
                    float backDist = MathF.Min(0.85f, prevLen * 0.85f);
                    backOffTarget = new Vector3(
                        m.TakeoffPoint.X - prevUnit.X * backDist,
                        m.TakeoffPoint.Y,
                        m.TakeoffPoint.Z - prevUnit.Y * backDist);
                    return true;
                }
            }

            backOffTarget = default;
            return false;
        }

        backOffTarget = new Vector3(
            m.TakeoffPoint.X - jumpDir.X * 0.85f,
            m.TakeoffPoint.Y,
            m.TakeoffPoint.Z - jumpDir.Y * 0.85f);
        return true;
    }
}
