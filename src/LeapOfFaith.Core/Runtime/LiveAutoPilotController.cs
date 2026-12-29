using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Runtime;

/// <summary>
/// Pure C# closed-loop auto-pilot controller translating LiveCourseStateSnapshot + LivePlayerSnapshot
/// into per-frame steering, speed mode, jump, and sprint commands.
/// </summary>
public sealed partial class LiveAutoPilotController
{
    private enum ManeuverPhase
    {
        AlignRunway = 0,
        AccelerateAndJump = 1,
        StandStartup = 2,
        WaitAirborne = 3,
        BackOffRunway = 4
    }

    private readonly HashSet<uint> _dwellTimedOutEntities = new();

    private AutoPilotMode _mode = AutoPilotMode.Off;
    private AutoPilotSubState _subState = AutoPilotSubState.Idle;
    private string _lastStatusText = "Idle";

    private PlannedRoute? _trackedRoute;
    private int _trackedReplanCount = -1;
    private int _autoSegIdx;
    private int _autoWpIdx;

    private ManeuverPhase _maneuverPhase = ManeuverPhase.AlignRunway;
    private bool _jumpSent;
    private bool _leftGround;
    private float _startupTimer;
    private float _airWaitTimer;
    private float _runwayStallTimer;
    private Vector3 _runwayLastPos;
    private int _maneuverRetryCount;
    private bool _fellDuringWalk;
    private Vector3 _fellStartPos;
    private int _microDropRecoveriesInSeg;
    private int _havokSnappedSegIdx = -1;
    private float _havokSnappedLipY;
    private ManeuverDriverState _driverState;
    private bool _wasInLaunchFlight;
    private bool _standingOnUpdraft;
    private float _updraftStandTimer;
    private bool _directLeftGround;
    private Vector3 _lastTickPlayerPos;
    private Vector3 _prevTickPlayerPos;
    private bool _hasLastTickPos;
    private bool _hasPrevTickPos;
    private float _prevTickDt;
    private float _varDtHoldTimer;
    private readonly float[] _recentFrameDts = new float[8];
    private int _recentFrameDtCount;
    private int _recentFrameDtCursor;
    private float _frameHitchHoldTimer;
    private readonly Dictionary<uint, float> _dwellAsyncFlushedAtSec = new();
    private float _dwellFlushHoldTimer;

    private float MaxRecentFrameDt
    {
        get
        {
            float max = 0f;
            for (int i = 0; i < _recentFrameDtCount; i++)
            {
                if (_recentFrameDts[i] > max)
                    max = _recentFrameDts[i];
            }
            return max;
        }
    }

    public CollisionMesh? LiveCollisionMesh { get; set; }
    public CourseMarker? LiveGoalMarker { get; set; }

    public void ClearLiveCollisionGeometry()
    {
        LiveCollisionMesh = null;
        LiveGoalMarker = null;
    }

    public bool IsManeuverCommitted
    {
        get
        {
            if (_mode == AutoPilotMode.Off)
                return false;
            if (_subState is AutoPilotSubState.AlignRunway or AutoPilotSubState.AccelerateAndJump or AutoPilotSubState.StandStartup or AutoPilotSubState.WaitAirborne or AutoPilotSubState.InLaunchFlight)
                return true;
            if (_driverState.JumpCommanded || _driverState.LeftGround || _directLeftGround)
                return true;

            var active = _trackedRoute;
            if (active != null && _autoSegIdx >= 0 && _autoSegIdx < active.Segments.Count)
            {
                var seg = active.Segments[_autoSegIdx];
                if (seg.Kind is (RouteSegmentKind.Jump or RouteSegmentKind.DropOff) && seg.Maneuver != null)
                {
                    Vector3 lip = seg.Maneuver.LipOrigin != default ? seg.Maneuver.LipOrigin : seg.Maneuver.TakeoffPoint;
                    if (HorizontalDist(_lastTickPlayerPos, lip) <= 2.0f)
                        return true;
                }
            }
            return false;
        }
    }

    public void ApplyLiveHavokLipSnap(int segIdx, float exactHavokLipY)
    {
        _havokSnappedSegIdx = segIdx;
        _havokSnappedLipY = exactHavokLipY;
    }
    private float _lastSprintTriggerTime = -999f;

    private float _walkBlockTimer;
    private float _walkFlatBlockTimer;
    private float _walkSnagBypassTimer;
    private Vector2 _walkSnagBypassDir;
    private int _walkSnagBypassAttempts;
    private Vector3 _walkSnagBypassOrigin;
    private const float LayerMismatchReplanSec = 0.25f;
    private float _layerMismatchTimer;
    private float _lastWalkHopTime = -999f;
    private int _walkHopCountForWp;
    private int _lastWalkSegForHop = -1;
    private int _lastWalkWpForHop = -1;
    private bool _walkHopActive;
    private bool _walkHopLeftGround;
    private bool _walkHopAfterBackstep;
    private Vector2 _walkHopDir;
    private SpeedMode _walkHopSpeed = SpeedMode.Walk;
    private SpeedMode _walkSnagBypassSpeed = SpeedMode.Walk;

    private bool _backedOffForRunway;
    private float _backOffTimer;
    private Vector3 _backOffTarget;
    private float _alignBrakeTimer;
    private bool _rollingTakeoffActive;
    private Vector3 _accelStartPos;
    private bool _hasAccelStartPos;

    private uint _dwellEntityId;
    private uint _committedWalkTrophyEntityId;
    private float _dwellTimer;
    private float _dwellEntryY;
    private float _dwellStallTimer;

    private Vector3 _stuckAnchorPos;
    private float _stuckTimer;
    private int _consecutiveStuckReplans;
    private int _consecutiveOffRouteReplans;
    private float _cleanMoveTimer;
    private int _prevAutoSegIdx = -1;
    private bool _postHopWideSearch;
    private Vector3 _lastFailedTakeoff;
    private Vector3 _lastFailedLanding;
    private int _sameManeuverFailCount;
    private bool _hasPendingBlacklistFailure;
    private Vector3 _pendingBlacklistTakeoff;
    private Vector3 _pendingBlacklistLanding;
    private string _pendingBlacklistReason = string.Empty;
    private bool _hasRunRerouteAttempt;
    private Vector3 _lastRunRerouteAttemptTakeoff;
    private bool _waitingForSprintCooldown;
    private float _waitSprintReadyGraceTimer;
    private int _holdSprintExpirySegIdx = -1;
    private int _prematureGoalReplanAtCount = -1;

    public bool TryConsumeFailedManeuverForBlacklist(out Vector3 takeoff, out Vector3 landing, out string reason)
    {
        if (_hasPendingBlacklistFailure)
        {
            _hasPendingBlacklistFailure = false;
            takeoff = _pendingBlacklistTakeoff;
            landing = _pendingBlacklistLanding;
            reason = _pendingBlacklistReason;
            return true;
        }

        takeoff = default;
        landing = default;
        reason = string.Empty;
        return false;
    }

    public AutoPilotMode Mode => _mode;
    public AutoPilotSubState SubState => _subState;
    public AutoPilotOptions Options { get; set; } = new();
    public float LastLandingErrorXZ { get; private set; }
    public float LastLandingErrorY { get; private set; }
    public string LastStatusText => _lastStatusText;

    public void StartContinuous()
    {
        _mode = AutoPilotMode.Continuous;
        _subState = AutoPilotSubState.Walking;
        _lastStatusText = "Continuous auto-run active";
        ResetExecutionState(clearRouteBinding: true);
    }

    public void StartStepSingleManeuver()
    {
        _mode = AutoPilotMode.StepSingleManeuver;
        _subState = AutoPilotSubState.Walking;
        _lastStatusText = "Stepping next maneuver";
        ResetExecutionState(clearRouteBinding: true);
    }

    public void Stop(AutoPilotSubState reason = AutoPilotSubState.Idle, string? note = null)
    {
        _mode = AutoPilotMode.Off;
        _subState = reason;
        _lastStatusText = note ?? reason.ToString();
        ResetTransientTimers();
    }

    public void NotifyManualInput() =>
        Stop(AutoPilotSubState.PausedOnManualInput, "Paused: manual input detected");

    public void Reset()
    {
        Stop(AutoPilotSubState.Idle, "Reset");
        _trackedRoute = null;
        _trackedReplanCount = -1;
        _autoSegIdx = 0;
        _autoWpIdx = 0;
        LastLandingErrorXZ = 0f;
        LastLandingErrorY = 0f;
        _walkSnagBypassTimer = 0f;
        _walkSnagBypassDir = Vector2.Zero;
        _walkSnagBypassAttempts = 0;
        _walkSnagBypassOrigin = Vector3.Zero;
        _layerMismatchTimer = 0f;
        _hasLastTickPos = false;
        _hasPrevTickPos = false;
        _prevTickDt = 0f;
        _varDtHoldTimer = 0f;
        _recentFrameDtCount = 0;
        _recentFrameDtCursor = 0;
        _frameHitchHoldTimer = 0f;
        Array.Clear(_recentFrameDts, 0, _recentFrameDts.Length);
        _dwellAsyncFlushedAtSec.Clear();
        _dwellFlushHoldTimer = 0f;
        _dwellTimedOutEntities.Clear();
        _committedWalkTrophyEntityId = 0;
        _lastSprintTriggerTime = -999f;
        _lastWalkHopTime = -999f;
        _lastFailedTakeoff = Vector3.Zero;
        _lastFailedLanding = Vector3.Zero;
        _sameManeuverFailCount = 0;
        _hasPendingBlacklistFailure = false;
        _updraftStandTimer = 0f;
    }

    public AutoPilotOutput Tick(LiveCourseStateSnapshot course, LivePlayerSnapshot player, float dt)
    {
        float safeDt = Math.Clamp(dt, 0f, 0.25f);
        _recentFrameDts[_recentFrameDtCursor] = safeDt;
        _recentFrameDtCursor = (_recentFrameDtCursor + 1) % _recentFrameDts.Length;
        if (_recentFrameDtCount < _recentFrameDts.Length)
            _recentFrameDtCount++;
        if (_prevTickDt > 0f && MathF.Abs(safeDt - _prevTickDt) > 0.0015f)
            _varDtHoldTimer = 2.0f;
        else if (_varDtHoldTimer > 0f)
            _varDtHoldTimer = MathF.Max(0f, _varDtHoldTimer - safeDt);
        _prevTickDt = safeDt;
        if (_hasLastTickPos && HorizontalDist(_lastTickPlayerPos, player.Position) <= 1.5f)
        {
            _prevTickPlayerPos = _lastTickPlayerPos;
            _hasPrevTickPos = true;
        }
        else
        {
            _hasPrevTickPos = false;
        }
        bool largePositionTeleport = _hasLastTickPos && HorizontalDist(_lastTickPlayerPos, player.Position) > 12.0f;
        bool inOrExitingLaunchFlight = _wasInLaunchFlight || course.InLaunchFlight || course.Phase == LiveCoursePhase.InLaunchFlight || player.OccupiedInEvent;
        if (player.BetweenAreas || (largePositionTeleport && !inOrExitingLaunchFlight))
        {
            ResetManeuverState();
            _wasInLaunchFlight = false;
            _sameManeuverFailCount = 0;
            _lastFailedTakeoff = Vector3.Zero;
            _lastFailedLanding = Vector3.Zero;
            LastLandingErrorXZ = 0f;
            LastLandingErrorY = 0f;
            _consecutiveOffRouteReplans = 0;
            _consecutiveStuckReplans = 0;
            _stuckTimer = 0f;
            _stuckAnchorPos = player.Position;
            _committedWalkTrophyEntityId = 0;
        }
        _lastTickPlayerPos = player.Position;
        _hasLastTickPos = true;

        if (_mode == AutoPilotMode.Off)
            return MakeIdleOutput();

        if (course.Phase is LiveCoursePhase.GoalReached or LiveCoursePhase.Exited)
        {
            Stop(AutoPilotSubState.PausedOnGoal, "Goal reached");
            return MakeIdleOutput();
        }

        var activeRoute = _trackedRoute ?? course.CurrentRoute;
        bool nearUpdraftSeg = activeRoute != null && _autoSegIdx >= 0 &&
            ((_autoSegIdx < activeRoute.Segments.Count && activeRoute.Segments[_autoSegIdx].Kind == RouteSegmentKind.Updraft) ||
             (_autoSegIdx + 1 < activeRoute.Segments.Count && activeRoute.Segments[_autoSegIdx + 1].Kind == RouteSegmentKind.Updraft));

        Vector3 entryPadPos = default;
        bool onEntrySpawnIsland = course.CollectedTrophyCount == 0 &&
            LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(
                course.TerritoryId,
                player.Position,
                course.EntryLaunchPadPosition,
                out entryPadPos);

        if (course.Phase == LiveCoursePhase.InLaunchFlight ||
            course.InLaunchFlight ||
            (player.OccupiedInEvent && (nearUpdraftSeg || onEntrySpawnIsland)))
        {
            _wasInLaunchFlight = true;
            _subState = AutoPilotSubState.InLaunchFlight;
            _lastStatusText = "In launch pad flight";
            _stuckTimer = 0f;
            _stuckAnchorPos = player.Position;
            return new AutoPilotOutput(
                false,
                Vector2.Zero,
                SpeedMode.Stand,
                false,
                false,
                false,
                _subState,
                _autoSegIdx,
                _autoWpIdx,
                LastLandingErrorXZ,
                LastLandingErrorY,
                _lastStatusText);
        }

        if (_wasInLaunchFlight &&
            player.State == JumpState.Grounded &&
            !player.BetweenAreas &&
            !player.OccupiedInEvent &&
            !course.IsEmergencyReplanInProgress)
        {
            _wasInLaunchFlight = false;
            var landedRoute = _trackedRoute ?? course.CurrentRoute;
            if (landedRoute != null &&
                _autoSegIdx >= 0 &&
                _autoSegIdx < landedRoute.Segments.Count &&
                landedRoute.Segments[_autoSegIdx] is { Kind: RouteSegmentKind.Updraft, Maneuver: { } upM })
            {
                LastLandingErrorXZ = HorizontalDist(player.Position, upM.LandingPoint);
                LastLandingErrorY = MathF.Abs(player.Position.Y - upM.LandingPoint.Y);
                _autoSegIdx++;
                _autoWpIdx = 0;
                ResetManeuverState();
            }
            else if (landedRoute != null &&
                     _autoSegIdx >= 0 &&
                     _autoSegIdx + 1 < landedRoute.Segments.Count &&
                     landedRoute.Segments[_autoSegIdx + 1] is { Kind: RouteSegmentKind.Updraft, Maneuver: { } nextUpM })
            {
                LastLandingErrorXZ = HorizontalDist(player.Position, nextUpM.LandingPoint);
                LastLandingErrorY = MathF.Abs(player.Position.Y - nextUpM.LandingPoint.Y);
                _autoSegIdx += 2;
                _autoWpIdx = 0;
                ResetManeuverState();
            }
            else if (landedRoute != null)
            {
                LastLandingErrorXZ = 0f;
                LastLandingErrorY = 0f;
                BindToRoute(landedRoute, course, player.Position);
            }

            if (_mode == AutoPilotMode.StepSingleManeuver)
            {
                Stop(AutoPilotSubState.PausedOnStepComplete, $"Step flight landed (errXZ={LastLandingErrorXZ:F2}y)");
                return MakeIdleOutput();
            }

            if (landedRoute != null &&
                (LastLandingErrorXZ > 2.50f || LastLandingErrorY > 1.50f) &&
                _autoSegIdx < landedRoute.Segments.Count &&
                DistanceToSegmentEntry(landedRoute.Segments[_autoSegIdx], player.Position) > 3.0f)
            {
                _lastStatusText = $"Updraft landing drift (errXZ={LastLandingErrorXZ:F2}y); replanning";
                return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
            }
        }

        if (onEntrySpawnIsland && !player.BetweenAreas && !player.OccupiedInEvent)
        {
            if (Options.RequireLegacyMoveMode && !player.IsLegacyMoveMode)
            {
                Stop(AutoPilotSubState.PausedOnStuck, "Paused: Standard Move Mode unsupported (enable Legacy Type)");
                return MakeIdleOutput();
            }

            bool routeStartsOnSpawnIsland =
                course.Phase == LiveCoursePhase.Active &&
                course.CurrentRoute is { Segments.Count: > 0 } &&
                course.StartPosition != Vector3.Zero &&
                MathF.Abs(player.Position.Y - course.StartPosition.Y) <= 3.5f &&
                HorizontalDist(player.Position, course.StartPosition) <= 26.0f;

            if (!routeStartsOnSpawnIsland)
            {
                _stuckTimer = 0f;
                _stuckAnchorPos = player.Position;
                _consecutiveOffRouteReplans = 0;

                Vector2 toPad = new(entryPadPos.X - player.Position.X, entryPadPos.Z - player.Position.Z);
                float dPad = toPad.Length();
                if (player.State is JumpState.Ascending or JumpState.Falling && dPad <= 3.0f)
                {
                    _wasInLaunchFlight = true;
                    _subState = AutoPilotSubState.InLaunchFlight;
                    _lastStatusText = "Entry launch pad airborne";
                    return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                }

                if (dPad <= 0.25f)
                {
                    _subState = AutoPilotSubState.ApproachUpdraft;
                    _lastStatusText = "Triggering entry launch pad";
                    return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                }

                SpeedMode entryCruise = player.HasMoonspore
                    ? SpeedMode.Moonspore
                    : (player.HasSprint
                        ? SpeedMode.Sprint
                        : (!player.HasJog && Options.EnableDynamicSpeedAdaptation
                            ? SpeedMode.Run
                            : CharacterPhysicsSimulator.GetBaseCruiseSpeedMode(course.ActiveProfile)));
                bool entrySprint = Options.EnableAutonomousSprint &&
                                   !player.HasJog &&
                                   !player.HasSprint &&
                                   player.CanUseSprint &&
                                   dPad >= 4.0f &&
                                   player.TimeSec - _lastSprintTriggerTime >= 0.30f;
                if (entrySprint)
                    _lastSprintTriggerTime = player.TimeSec;

                _subState = AutoPilotSubState.ApproachUpdraft;
                _lastStatusText = $"Approaching entry launch pad ({dPad:F1}y)";
                return MakeControlOutput(toPad / dPad, entryCruise, false, entrySprint, false);
            }
        }

        if (course.Phase != LiveCoursePhase.Active ||
            player.BetweenAreas ||
            player.OccupiedInEvent ||
            course.CurrentRoute == null ||
            course.CurrentRoute.Segments.Count == 0)
        {
            if (player.BetweenAreas)
            {
                _consecutiveOffRouteReplans = 0;
                _consecutiveStuckReplans = 0;
                _maneuverPhase = ManeuverPhase.AlignRunway;
                _jumpSent = false;
                _leftGround = false;
            }
            _lastStatusText = $"Waiting ({course.Phase})";
            return new AutoPilotOutput(
                false,
                Vector2.Zero,
                SpeedMode.Stand,
                false,
                false,
                false,
                _subState,
                _autoSegIdx,
                _autoWpIdx,
                LastLandingErrorXZ,
                LastLandingErrorY,
                _lastStatusText);
        }

        if (Options.RequireLegacyMoveMode && !player.IsLegacyMoveMode)
        {
            Stop(AutoPilotSubState.PausedOnStuck, "Paused: Standard Move Mode unsupported (enable Legacy Type)");
            return MakeIdleOutput();
        }

        if (course.IsEmergencyReplanInProgress)
        {
            _stuckTimer = 0f;
            _stuckAnchorPos = player.Position;
            _frameHitchHoldTimer = 0f;
            _subState = AutoPilotSubState.AlignRunway;
            _lastStatusText = "Replanning route (async)...";
            return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
        }

        var route = course.CurrentRoute;
        bool activelyAirborneInManeuver =
            _trackedRoute != null &&
            _autoSegIdx >= 0 &&
            (_jumpSent || _leftGround || _driverState.JumpCommanded || _driverState.LeftGround || _directLeftGround) &&
            player.State != JumpState.Grounded;

        // Defer mid-air AOI discovery route rebinding until touchdown (fixes 20261219_210009 t=36.96s state wipe)
        if (!activelyAirborneInManeuver &&
            (course.ReplanCount != _trackedReplanCount ||
             !ReferenceEquals(route, _trackedRoute) ||
             _autoSegIdx < 0))
        {
            BindToRoute(route, course, player.Position);
        }
        route = _trackedRoute ?? route;

        bool pendingLandedManeuverCompletion = (_driverState.LeftGround || _leftGround) && player.State == JumpState.Grounded;
        AutoPilotOutput stepOut;
        if (!pendingLandedManeuverCompletion &&
            Options.WaitForTrophyAck &&
            TryGetTrophyDwellOutput(course, player, safeDt, out var dwellOutput))
        {
            stepOut = dwellOutput;
            if (stepOut.DesiredSpeed == SpeedMode.Stand)
            {
                _stuckTimer = 0f;
                _stuckAnchorPos = player.Position;
                return stepOut;
            }
        }
        else
        {
            SpeedMode cruise = player.HasMoonspore
                ? SpeedMode.Moonspore
                : (player.HasSprint
                    ? SpeedMode.Sprint
                    : (!player.HasJog && Options.EnableDynamicSpeedAdaptation
                        ? SpeedMode.Run
                        : CharacterPhysicsSimulator.GetBaseCruiseSpeedMode(course.ActiveProfile)));

            stepOut = EvaluateSegments(course, route, player, cruise, safeDt);
        }
        if (_mode == AutoPilotMode.Off)
            return stepOut;

        if (stepOut.RequestReplan)
        {
            _cleanMoveTimer = 0f;
            _consecutiveOffRouteReplans++;
            if (_consecutiveOffRouteReplans >= Options.MaxConsecutiveStuckReplans)
            {
                Stop(AutoPilotSubState.PausedOnStuck, "Paused: off-route / unreachable anchor");
                return MakeIdleOutput();
            }
            return stepOut;
        }

        if (_autoSegIdx != _prevAutoSegIdx)
        {
            _prevAutoSegIdx = _autoSegIdx;
            _consecutiveOffRouteReplans = 0;
            _cleanMoveTimer = 0f;
            _holdSprintExpirySegIdx = -1;
        }
        else if (stepOut.WantsControl && Vector3.Distance(player.Position, _stuckAnchorPos) >= 0.20f)
        {
            _cleanMoveTimer += safeDt;
            if (_cleanMoveTimer >= 1.5f)
                _consecutiveOffRouteReplans = 0;
        }

        bool waitingAtGoal = stepOut.SubState == AutoPilotSubState.GoalApproach &&
                             HorizontalDist(player.Position, course.GoalPosition) <= 0.35f;
        bool waitingOnUpdraftPad = stepOut.SubState == AutoPilotSubState.ApproachUpdraft &&
                                   stepOut.DesiredSpeed == SpeedMode.Stand;
        bool waitingInTrophyStand = stepOut.SubState == AutoPilotSubState.TrophyDwell &&
                                    stepOut.DesiredSpeed == SpeedMode.Stand;
        if (stepOut.WantsControl &&
            !waitingAtGoal &&
            !waitingOnUpdraftPad &&
            !waitingInTrophyStand &&
            stepOut.SubState is not (AutoPilotSubState.WaitSprint or AutoPilotSubState.WaitGimmickCycle or AutoPilotSubState.InLaunchFlight) &&
            player.State is JumpState.Grounded or JumpState.Landing)
        {
            if (Vector3.Distance(player.Position, _stuckAnchorPos) >= 0.20f)
            {
                _stuckAnchorPos = player.Position;
                _stuckTimer = 0f;
                _consecutiveStuckReplans = 0;
            }
            else
            {
                _stuckTimer += safeDt;
                if (_stuckTimer >= Options.StuckReplanTimeoutSec)
                {
                    _stuckTimer = 0f;
                    _consecutiveStuckReplans++;
                    if (_consecutiveStuckReplans >= Options.MaxConsecutiveStuckReplans)
                    {
                        Stop(AutoPilotSubState.PausedOnStuck, "Paused: stuck repeatedly");
                        return MakeIdleOutput();
                    }

                    _lastStatusText = $"Stuck recovery replan #{_consecutiveStuckReplans}";
                    return stepOut with { RequestReplan = true, StatusText = _lastStatusText };
                }
            }
        }
        else
        {
            _stuckAnchorPos = player.Position;
            _stuckTimer = 0f;
        }

        return stepOut;
    }

    private AutoPilotOutput EvaluateSegments(
        LiveCourseStateSnapshot course,
        PlannedRoute route,
        LivePlayerSnapshot player,
        SpeedMode cruise,
        float dt)
    {
        for (int iter = 0; iter < 4; iter++)
        {
            if (iter > 0 &&
                Options.WaitForTrophyAck &&
                TryGetTrophyDwellOutput(course, player, dt, out var postStepDwell))
            {
                if (postStepDwell.DesiredSpeed == SpeedMode.Stand)
                {
                    _stuckTimer = 0f;
                    _stuckAnchorPos = player.Position;
                }
                return postStepDwell;
            }
            if (_autoSegIdx >= route.Segments.Count)
            {
                bool hasGenuinelyUnvisitedTrophy = HasGenuinelyUnvisitedNonGoalTrophy(course, out bool hasInFlightPendingAckTrophy);
                if (hasGenuinelyUnvisitedTrophy)
                {
                    if (_prematureGoalReplanAtCount != course.ReplanCount)
                    {
                        _prematureGoalReplanAtCount = course.ReplanCount;
                        _subState = AutoPilotSubState.Walking;
                        _lastStatusText = $"Uncollected trophies remain ({course.CollectedTrophyCount}/{course.DiscoveredTrophyCount}); replanning";
                        return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, requestReplan: true);
                    }

                    Stop(AutoPilotSubState.PausedOnStuck, "Paused before Goal: missed trophy behind one-way drop (respawn to collect)");
                    return MakeIdleOutput();
                }

                if (hasInFlightPendingAckTrophy &&
                    HorizontalDist(player.Position, course.GoalPosition) <= 1.85f &&
                    MathF.Abs(player.Position.Y - course.GoalPosition.Y) <= 2.0f)
                {
                    _subState = AutoPilotSubState.TrophyDwell;
                    _lastStatusText = "Waiting final trophy ACK before Goal";
                    return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                }

                _subState = AutoPilotSubState.GoalApproach;
                Vector2 toGoal = new(course.GoalPosition.X - player.Position.X, course.GoalPosition.Z - player.Position.Z);
                float dGoal = toGoal.Length();
                if (dGoal <= 0.25f)
                {
                    _lastStatusText = $"Waiting Goal completion ({dGoal:F2}y)";
                    return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                }
                Vector2 dir = dGoal > 1e-4f ? toGoal / dGoal : Vector2.Zero;
                _lastStatusText = $"Approaching Goal ({dGoal:F1}y)";
                return MakeControlOutput(dir, dGoal < 0.65f ? SpeedMode.Walk : cruise, false, false, false);
            }

            var seg = route.Segments[_autoSegIdx];

            if (seg.Kind == RouteSegmentKind.Walk)
            {
                if (TryEvaluateWalkSegment(course, route, seg, player, cruise, dt, out var walkOut))
                    return walkOut;
                continue;
            }
            else if (seg.Kind == RouteSegmentKind.SpeedBoost)
            {
                if (TryEvaluateSpeedBoostSegment(seg, player, cruise, out var boostOut))
                    return boostOut;
                continue;
            }
            else if (seg.Kind == RouteSegmentKind.Updraft && seg.Maneuver != null)
            {
                if (TryEvaluateUpdraftSegment(course, route, seg, player, cruise, dt, out var updraftOut))
                    return updraftOut;
                continue;
            }
            else if (seg.Maneuver != null)
            {
                if (TryEvaluateManeuverSegment(course, route, seg, player, cruise, dt, out var manOut))
                    return manOut;
                continue;
            }
            else
            {
                _autoSegIdx++;
                _autoWpIdx = 0;
                ResetManeuverState();
                continue;
            }
        }

        return MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
    }

    private void ResetExecutionState(bool clearRouteBinding)
    {
        ResetManeuverState();
        _fellDuringWalk = false;
        _fellStartPos = Vector3.Zero;
        _microDropRecoveriesInSeg = 0;
        _wasInLaunchFlight = false;
        _updraftStandTimer = 0f;
        _lastSprintTriggerTime = -999f;
        _lastWalkHopTime = -999f;
        _lastWalkSegForHop = -1;
        _lastWalkWpForHop = -1;
        _dwellEntityId = 0;
        _committedWalkTrophyEntityId = 0;
        _dwellTimer = 0f;
        _dwellEntryY = 0f;
        _dwellStallTimer = 0f;
        _dwellFlushHoldTimer = 0f;
        _frameHitchHoldTimer = 0f;
        _dwellTimedOutEntities.Clear();
        _stuckTimer = 0f;
        _consecutiveStuckReplans = 0;
        _consecutiveOffRouteReplans = 0;
        _cleanMoveTimer = 0f;
        _prevAutoSegIdx = -1;
        _postHopWideSearch = false;
        _lastFailedTakeoff = Vector3.Zero;
        _lastFailedLanding = Vector3.Zero;
        _hasRunRerouteAttempt = false;
        _lastRunRerouteAttemptTakeoff = Vector3.Zero;
        _waitingForSprintCooldown = false;
        _waitSprintReadyGraceTimer = 0f;
        _holdSprintExpirySegIdx = -1;
        _prematureGoalReplanAtCount = -1;
        _sameManeuverFailCount = 0;
        _walkSnagBypassTimer = 0f;
        _walkSnagBypassDir = Vector2.Zero;
        _walkSnagBypassAttempts = 0;
        _walkSnagBypassOrigin = Vector3.Zero;
        _layerMismatchTimer = 0f;
        _hasLastTickPos = false;
        _hasPrevTickPos = false;
        if (clearRouteBinding)
        {
            _dwellAsyncFlushedAtSec.Clear();
            _trackedReplanCount = -1;
        }
    }

    private void ResetManeuverState()
    {
        _maneuverPhase = ManeuverPhase.AlignRunway;
        _jumpSent = false;
        _leftGround = false;
        _startupTimer = 0f;
        _airWaitTimer = 0f;
        _runwayStallTimer = 0f;
        _runwayLastPos = Vector3.Zero;
        _maneuverRetryCount = 0;
        _walkBlockTimer = 0f;
        _walkFlatBlockTimer = 0f;
        _walkSnagBypassTimer = 0f;
        _walkSnagBypassDir = Vector2.Zero;
        _walkSnagBypassSpeed = SpeedMode.Walk;
        _walkSnagBypassAttempts = 0;
        _walkSnagBypassOrigin = Vector3.Zero;
        _layerMismatchTimer = 0f;
        _walkHopCountForWp = 0;
        _walkHopActive = false;
        _walkHopLeftGround = false;
        _walkHopAfterBackstep = false;
        _walkHopDir = Vector2.Zero;
        _walkHopSpeed = SpeedMode.Walk;
        _backedOffForRunway = false;
        _backOffTimer = 0f;
        _backOffTarget = Vector3.Zero;
        _alignBrakeTimer = 0f;
        _rollingTakeoffActive = false;
        _accelStartPos = Vector3.Zero;
        _hasAccelStartPos = false;
        _microDropRecoveriesInSeg = 0;
        _fellDuringWalk = false;
        _fellStartPos = Vector3.Zero;
        if (_havokSnappedSegIdx != _autoSegIdx)
        {
            _havokSnappedSegIdx = -1;
            _havokSnappedLipY = 0f;
        }
        _driverState.Reset();
        _standingOnUpdraft = false;
        _updraftStandTimer = 0f;
        _directLeftGround = false;
        if (_havokSnappedSegIdx == _autoSegIdx)
            _driverState.ApplyLiveHavokLipSnap(_havokSnappedLipY);
    }

    private void QueueBlacklistFailure(Vector3 takeoff, Vector3 landing, string reason)
    {
        _hasPendingBlacklistFailure = true;
        _pendingBlacklistTakeoff = takeoff;
        _pendingBlacklistLanding = landing;
        _pendingBlacklistReason = reason;
    }

    private void ResetTransientTimers()
    {
        ResetManeuverState();
        _fellDuringWalk = false;
        _fellStartPos = Vector3.Zero;
        _microDropRecoveriesInSeg = 0;
        _wasInLaunchFlight = false;
        _updraftStandTimer = 0f;
        _lastSprintTriggerTime = -999f;
        _lastWalkHopTime = -999f;
        _lastWalkSegForHop = -1;
        _lastWalkWpForHop = -1;
        _dwellEntityId = 0;
        _committedWalkTrophyEntityId = 0;
        _dwellTimer = 0f;
        _dwellEntryY = 0f;
        _dwellStallTimer = 0f;
        _stuckTimer = 0f;
        _consecutiveStuckReplans = 0;
        _consecutiveOffRouteReplans = 0;
        _cleanMoveTimer = 0f;
        _prevAutoSegIdx = -1;
        _postHopWideSearch = false;
        _hasRunRerouteAttempt = false;
        _lastRunRerouteAttemptTakeoff = Vector3.Zero;
        _waitingForSprintCooldown = false;
        _waitSprintReadyGraceTimer = 0f;
        _holdSprintExpirySegIdx = -1;
        _prematureGoalReplanAtCount = -1;
    }

    private AutoPilotOutput MakeIdleOutput() => new(
        false,
        Vector2.Zero,
        SpeedMode.Stand,
        false,
        false,
        false,
        _subState,
        _autoSegIdx,
        _autoWpIdx,
        LastLandingErrorXZ,
        LastLandingErrorY,
        _lastStatusText);

    private AutoPilotOutput MakeControlOutput(
        Vector2 dirXZ,
        SpeedMode speed,
        bool triggerJump,
        bool triggerSprint,
        bool requestReplan) => new(
        true,
        dirXZ,
        speed,
        triggerJump,
        triggerSprint,
        requestReplan,
        _subState,
        _autoSegIdx,
        _autoWpIdx,
        LastLandingErrorXZ,
        LastLandingErrorY,
        _lastStatusText);

    private bool IsTrophyPendingOrTimedOut(LiveCourseStateSnapshot course, uint entityId) =>
        _dwellTimedOutEntities.Contains(entityId) ||
        (_dwellAsyncFlushedAtSec.TryGetValue(entityId, out float flushedAt) &&
         (course.SessionTimeSec - flushedAt) < Options.AsyncTrophyPendingWindowSec);

    private bool HasGenuinelyUnvisitedNonGoalTrophy(LiveCourseStateSnapshot course, out bool hasInFlightPendingAckTrophy)
    {
        bool hasUnvisited = false;
        hasInFlightPendingAckTrophy = false;
        for (int tIdx = 0; tIdx < course.TrackedTrophies.Count; tIdx++)
        {
            var tr = course.TrackedTrophies[tIdx];
            if (tr.Collected || tr.SlotIndex < 0)
                continue;
            if (_dwellAsyncFlushedAtSec.TryGetValue(tr.EntityId, out float flushedAt) &&
                (course.SessionTimeSec - flushedAt) < Options.AsyncTrophyPendingWindowSec)
            {
                hasInFlightPendingAckTrophy = true;
                continue;
            }
            if (_dwellTimedOutEntities.Contains(tr.EntityId))
                continue;
            if (HorizontalDist(tr.Position, course.GoalPosition) > 2.50f)
            {
                hasUnvisited = true;
                break;
            }
        }
        return hasUnvisited;
    }

    private static Vector2 HorizontalDir(Vector3 from, Vector3 to) =>
        PolylineGeometry.HorizontalDir(from, to);

    private static float NormalizeAngleRad(float angle) =>
        PolylineGeometry.NormalizeAngleRad(angle);

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        PolylineGeometry.HorizontalDist(a, b);
}
