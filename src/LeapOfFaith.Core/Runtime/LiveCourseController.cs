using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;
using LeapOfFaith.Core.Capture;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.V3;

namespace LeapOfFaith.Core.Runtime;

/// <summary>
/// Pure C# real-time state machine for Leap of Faith course tracking, incremental trophy discovery,
/// automatic Jog/Run profile switching, dual trophy confirmation, gimmick timers, and off-route recovery.
/// </summary>
public sealed class LiveCourseController
{
    private const float TrophySnapPreferredDist = 1.50f;
    private const float TrophySnapFallbackDist = 2.50f;
    private const float VariantSwitchMaxError = 1.25f;
    private const float NoJogSwitchDelaySec = 0.35f;
    private const float OffRouteThresholdDist = 4.50f;
    private const float OffRouteRecoveryDelaySec = 3.00f;
    private const float RecoveryCooldownSec = 1.50f;
    private const float PacketAckMaxDistXZ = 8.00f;
    private const float FallbackDwellDistXZ = 1.25f;
    private const float FallbackDwellDistY = 1.75f;
    private const float FallbackDwellRequiredSec = 0.35f;
    private const float FallbackGoalRadius = 2.50f;
    private const float FallbackGoalDwellSec = 0.25f;
    private const float AsyncTrophyAckRollbackSec = 1.50f;

    private sealed class MutableTrophyState
    {
        public required uint EntityId { get; init; }
        public uint BaseId { get; set; }
        public Vector3 Position { get; set; }
        public int SlotIndex { get; set; } = -1;
        public bool CurrentlyInAoi { get; set; }
        public bool Collected { get; set; }
        public bool ConfirmedByPacket { get; set; }
        public int? ServerSlotIndex { get; set; }
        public float DiscoveredTimeSec { get; set; }
        public float? CollectedTimeSec { get; set; }
        public float CloseDwellSeconds { get; set; }
        public float? PendingAckSinceSec { get; set; }
    }

    private sealed class MutableClockState
    {
        public uint Param2 { get; init; }
        public float LastPulseTimeSec { get; set; }
        public float EstimatedPeriodSec { get; set; } = FfxivPhysicsConstants.MushroomCyclePeriodSec;
        public int PulseCount { get; set; }
        private float _intervalSum;
        private int _intervalCount;

        public void RecordPulse(float timeSec)
        {
            if (PulseCount > 0)
            {
                float dt = timeSec - LastPulseTimeSec;
                if (dt is >= 8.5f and <= 12.0f)
                {
                    _intervalSum += dt;
                    _intervalCount++;
                    EstimatedPeriodSec = Math.Clamp(_intervalSum / _intervalCount, 9.0f, 11.5f);
                }
            }
            LastPulseTimeSec = timeSec;
            PulseCount++;
        }
    }

    private sealed record PendingAsyncReplanResult(
        int Generation,
        uint TerritoryId,
        Vector3 SolvedOriginPos,
        List<int> SolvedRemainingSlots,
        ZeroBakeSolveReport Report,
        string Reason,
        bool IsEmergency = false,
        bool IsHorizonSpliced = false,
        int PrefixSegmentCount = 0,
        int CommittedSlot = -1,
        PlannedRoute? TailRoute = null,
        bool ApplyHorizonLock = false,
        bool SolvedFromCourseStart = false,
        bool IsPartialSubset = false);

    private readonly object _zeroBakeSolveLock = new();
    private readonly HashSet<int> _unreachableExcludedSlots = new();
    private PendingAsyncReplanResult? _pendingAsyncReplan;
    private int _asyncReplanGeneration;
    private int _asyncReplanInFlight;
    private int _emergencyAsyncReplanInFlight;
    private int _emergencyAsyncSolvedFromStart;
    private bool _asyncReplanFollowUpNeeded;
    private bool _asyncReplanFollowUpApplyHorizonLock;

    private readonly RuntimeCacheRepository? _repository;
    private ZeroBakeCourseContext? _zeroBakeContext;
    private readonly Dictionary<uint, MutableTrophyState> _trophies = new();
    private readonly HashSet<int> _seenServerSlots = new();
    private readonly Dictionary<uint, MutableClockState> _gimmickClocks = new();

    private LiveCoursePhase _phase = LiveCoursePhase.Inactive;
    private uint _territoryId;
    private string? _variantCode;
    private bool _variantConfident;
    private float _variantMatchError;
    private MacroPoiTable? _activeTable;
    private MovementProfile _activeProfile = MovementProfile.Jog;

    private bool _hasPlayerSnapshot;
    private LivePlayerSnapshot _lastPlayer;
    private bool _hasPrevPlayerPos;
    private Vector3 _prevPlayerPos;
    private bool _hasLastActiveCoursePos;
    private Vector3 _lastActiveCoursePos;
    private float _sessionTimeSec;
    private float _noJogTimer;
    private float _offRouteTimer;
    private float _lastRecoveryTimeSec = -100f;
    private float _goalDwellTimer;
    private bool _goalCreditReceived;
    private MovementSpeedWarningKind _speedWarning = MovementSpeedWarningKind.None;
    private bool _inLaunchFlight;
    private bool _packetTrackingSeen;
    private Vector3? _observedGoalPos;
    private Vector3? _observedEntryPadPos;

    private float _moonsporeRemainingSec;
    private bool _prevMoonsporeActive;

    private float _estimatedSprintRemSec;
    private float _estimatedSprintCooldownRemSec;
    private bool _prevSprintActive;
    private int _lastPlannedSpeedRegime = -1;
    private float _lastDynamicSpeedReplanSec = -100f;
    private readonly FailedManeuverBlacklist _failedManeuvers = new();

    private PlannedRoute? _currentRoute;
    private List<MacroLegSpan> _currentLegSpans = [];
    private int _currentSegIdx;
    private int _currentWpIdx;
    private int _lastVisitedPoi;
    private int _replanCount;
    private double _lastSolveUs;
    private double _maxSolveUs;
    private string _statusNote = "Idle";
    private JumpEdge? _lastAttemptedManeuver;
    private float _lastAttemptedManeuverTimeSec = -100f;
    private bool _deferredDiscoveryReplanPending;
    private bool _deferredAckRollbackReplanPending;

    public LiveCourseController(RuntimeCacheRepository? repository = null)
    {
        _repository = repository;
    }

    public bool HasZeroBakeContext => _zeroBakeContext != null;
    public bool DeferReplanForCommittedManeuver { get; set; }
    public int SynchronousZeroBakeReplanCount { get; private set; }

    public LiveCoursePhase Phase => _phase;
    public uint TerritoryId => _territoryId;
    public string? VariantCode => _variantCode;
    public MovementProfile ActiveProfile => _activeProfile;
    public bool EnableDynamicSpeedRouting { get; set; }
    public bool AllowAutonomousSprintInPlanning { get; set; } = true;
    public bool UseAsyncBackgroundReplan { get; set; }
    public double LiveAsyncReplanBudgetMs { get; set; } = 2500.0;
    public bool EnableHorizonLock { get; set; } = true;
    public float HorizonLockOverrideSavingSec { get; set; } = 3.0f;
    public DtScenarioProfile DtProfile { get; set; } = DtScenarioProfile.Standard;
    public FailedManeuverBlacklist FailedManeuvers => _failedManeuvers;

    public void RegisterFailedManeuver(Vector3 takeoff, Vector3 landing, string reason = "RuntimeFailure")
    {
        _failedManeuvers.RegisterFailure(takeoff, landing, reason);
    }

    public void EnterTerritory(uint territoryId, float timeSec = 0f)
    {
        _territoryId = territoryId;
        _trophies.Clear();
        _seenServerSlots.Clear();
        _gimmickClocks.Clear();

        _variantCode = null;
        _variantConfident = false;
        _variantMatchError = 0f;
        _activeTable = null;
        _activeProfile = MovementProfile.Jog;

        _hasPlayerSnapshot = false;
        _lastPlayer = default;
        _hasPrevPlayerPos = false;
        _prevPlayerPos = default;
        _hasLastActiveCoursePos = false;
        _lastActiveCoursePos = default;
        _sessionTimeSec = timeSec;
        _noJogTimer = 0f;
        _offRouteTimer = 0f;
        _lastRecoveryTimeSec = -100f;
        _goalDwellTimer = 0f;
        _goalCreditReceived = false;
        _speedWarning = MovementSpeedWarningKind.None;
        _inLaunchFlight = false;
        _packetTrackingSeen = false;
        _observedGoalPos = null;
        _observedEntryPadPos = null;
        _moonsporeRemainingSec = 0f;
        _prevMoonsporeActive = false;
        _estimatedSprintRemSec = 0f;
        _estimatedSprintCooldownRemSec = 0f;
        _prevSprintActive = false;
        _lastPlannedSpeedRegime = -1;
        _lastDynamicSpeedReplanSec = -100f;
        _failedManeuvers.Clear();
        _unreachableExcludedSlots.Clear();
        Interlocked.Increment(ref _asyncReplanGeneration);
        Interlocked.Exchange(ref _pendingAsyncReplan, null);
        Volatile.Write(ref _emergencyAsyncReplanInFlight, 0);
        Volatile.Write(ref _emergencyAsyncSolvedFromStart, 0);
        _asyncReplanFollowUpNeeded = false;
        _asyncReplanFollowUpApplyHorizonLock = false;

        _currentRoute = null;
        _currentLegSpans = [];
        _currentSegIdx = 0;
        _currentWpIdx = 0;
        _lastVisitedPoi = 0;
        _replanCount = 0;
        SynchronousZeroBakeReplanCount = 0;
        _lastSolveUs = 0;
        _maxSolveUs = 0;
        _zeroBakeContext = null;
        _lastAttemptedManeuver = null;
        _lastAttemptedManeuverTimeSec = -100f;
        _deferredDiscoveryReplanPending = false;
        _deferredAckRollbackReplanPending = false;

        if (LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(territoryId))
        {
            _phase = LiveCoursePhase.WaitingForTrophies;
            _statusNote = _repository != null && _repository.HasTerritory(territoryId)
                ? $"Waiting for trophy spawns in {LeapOfFaithProtocolConstants.GetDisplayName(territoryId)}"
                : $"Zero-Bake standby in {LeapOfFaithProtocolConstants.GetDisplayName(territoryId)}";
        }
        else
        {
            _phase = LiveCoursePhase.Inactive;
            _statusNote = "Not in Leap of Faith territory";
        }
    }

    public void AttachZeroBakeContext(
        ZeroBakeCourseContext ctx,
        string variantCode,
        bool confident,
        ZeroBakeSolveReport? precomputedInitial = null)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        _zeroBakeContext = ctx;
        _variantCode = variantCode;
        _variantConfident = confident;
        _variantMatchError = 0f;
        _activeProfile = _hasPlayerSnapshot && !_lastPlayer.HasJog && !_lastPlayer.HasSprint
            ? MovementProfile.Run
            : MovementProfile.Jog;

        AssignZeroBakeTrophySlots(ctx);
        if (_phase is LiveCoursePhase.WaitingForTrophies or LiveCoursePhase.Inactive)
            _phase = _inLaunchFlight ? LiveCoursePhase.InLaunchFlight : LiveCoursePhase.Active;

        var remaining = GetUncollectedSlotIndices();
        bool canUsePrecomputed = precomputedInitial != null &&
                                 precomputedInitial.Route.GoalReachable &&
                                 remaining.Count == precomputedInitial.Route.TrophyOrder.Count &&
                                 remaining.All(s => precomputedInitial.Route.TrophyOrder.Contains(s));

        if (canUsePrecomputed)
        {
            _currentRoute = precomputedInitial!.Route;
            _currentLegSpans = [];
            _currentSegIdx = 0;
            _currentWpIdx = 0;
            _replanCount++;
            _lastSolveUs = precomputedInitial.TotalSolveMs * 1000.0;
            _maxSolveUs = Math.Max(_maxSolveUs, _lastSolveUs);
            _lastPlannedSpeedRegime = _hasPlayerSnapshot ? ComputeSpeedRegimeCode(_lastPlayer) : -1;
            _statusNote = $"Zero-Bake {variantCode} ({precomputedInitial.TotalSolveMs:F0}ms)";
        }
        else if (precomputedInitial != null && precomputedInitial.Route is { GoalReachable: true, Segments.Count: > 0 })
        {
            _currentRoute = precomputedInitial.Route;
            _currentLegSpans = [];
            _currentSegIdx = 0;
            _currentWpIdx = 0;
            _replanCount++;
            _lastSolveUs = precomputedInitial.TotalSolveMs * 1000.0;
            _maxSolveUs = Math.Max(_maxSolveUs, _lastSolveUs);
            _lastPlannedSpeedRegime = _hasPlayerSnapshot ? ComputeSpeedRegimeCode(_lastPlayer) : -1;
            _statusNote = $"Zero-Bake {variantCode} ({precomputedInitial.TotalSolveMs:F0}ms)";
            if (UseAsyncBackgroundReplan)
                QueueAsyncZeroBakeReplan($"Zero-Bake {variantCode} (+AOI sync)", applyHorizonLock: true);
            else
                ReplanZeroBake(fromStart: IsPreCourseOffSurfaceOrEntryFlight(), reason: $"Zero-Bake {variantCode}");
        }
        else
        {
            if (UseAsyncBackgroundReplan)
                QueueEmergencyAsyncZeroBakeReplan($"Zero-Bake {variantCode}", fromStart: IsPreCourseOffSurfaceOrEntryFlight());
            else
                ReplanZeroBake(fromStart: IsPreCourseOffSurfaceOrEntryFlight(), reason: $"Zero-Bake {variantCode}");
        }
    }

    public void MarkPacketTrackingActive()
    {
        _packetTrackingSeen = true;
    }

    public void NotifyRespawnAtStart()
    {
        if (_phase is LiveCoursePhase.Inactive or LiveCoursePhase.Exited)
            return;

        _lastRecoveryTimeSec = _sessionTimeSec;
        _offRouteTimer = 0f;
        _lastVisitedPoi = 0;
        _deferredDiscoveryReplanPending = false;
        _deferredAckRollbackReplanPending = false;
        RegisterPendingFallManeuverIfRecent();
        if (_zeroBakeContext != null)
        {
            if (UseAsyncBackgroundReplan)
                QueueEmergencyAsyncZeroBakeReplan("Respawn at Start", fromStart: true);
            else
                ReplanZeroBake(fromStart: true, reason: "Respawn at Start", applyHorizonLock: false);
        }
        else if (_activeTable != null)
            ReplanFromPoiOrFallback(0);
        _statusNote = (UseAsyncBackgroundReplan && _zeroBakeContext != null)
            ? "Respawn detected; replanning from Start (async)..."
            : "Respawn detected; replanned from Start";
    }

    public void ForceReplan()
    {
        if (_phase is LiveCoursePhase.Inactive or LiveCoursePhase.Exited)
            return;

        _deferredDiscoveryReplanPending = false;
        _deferredAckRollbackReplanPending = false;
        if (_zeroBakeContext != null)
        {
            bool fromStart = ShouldSolveEmergencyFromCourseStart();
            if (UseAsyncBackgroundReplan)
                QueueEmergencyAsyncZeroBakeReplan("Forced Zero-Bake replan", fromStart: fromStart);
            else
                ReplanZeroBake(fromStart: fromStart, reason: "Forced Zero-Bake replan", applyHorizonLock: false);
            return;
        }

        if (_activeTable == null)
            return;

        RecoverToBestPoint(forceReplan: true);
    }

    public void SyncProgressFromAutoPilot(int segIdx, int wpIdx)
    {
        if (_currentRoute == null || _currentRoute.Segments.Count == 0)
            return;

        int clampedSeg = Math.Clamp(segIdx, 0, _currentRoute.Segments.Count - 1);
        var seg = _currentRoute.Segments[clampedSeg];
        int maxWp = seg.Kind == RouteSegmentKind.Walk && seg.Waypoints.Count > 0 ? seg.Waypoints.Count - 1 : 0;
        _currentSegIdx = clampedSeg;
        _currentWpIdx = Math.Clamp(wpIdx, 0, maxWp);
        RecordLastAttemptedManeuver(seg);
    }

    public void SyncVisibleObjects(IReadOnlyList<LiveObjectSnapshot> visibleObjects, float timeSec)
    {
        if (_phase is LiveCoursePhase.Inactive or LiveCoursePhase.Exited)
            return;

        _sessionTimeSec = MathF.Max(_sessionTimeSec, timeSec);
        var seenEntities = new HashSet<uint>(visibleObjects.Count);
        bool newlyDiscovered = false;

        for (int i = 0; i < visibleObjects.Count; i++)
        {
            var obj = visibleObjects[i];
            if (LeapOfFaithProtocolConstants.IsGoalBaseId(obj.BaseId))
            {
                if (LeapOfFaithProtocolConstants.IsValidGoalPosition(obj.Position))
                    _observedGoalPos ??= obj.Position;
                continue;
            }

            if (LeapOfFaithProtocolConstants.IsEntryLaunchPadObject(_territoryId, obj.BaseId, obj.Position))
            {
                if (LeapOfFaithProtocolConstants.TryGetEntryLaunchPadSpec(_territoryId, out var padSpec) &&
                    padSpec.UseObservedObjectPosition)
                {
                    _observedEntryPadPos ??= obj.Position;
                }
                continue;
            }

            if (!LeapOfFaithProtocolConstants.IsTrophyBaseId(obj.BaseId))
                continue;

            seenEntities.Add(obj.EntityId);
            if (UpsertTrophy(obj, timeSec))
                newlyDiscovered = true;
        }

        foreach (var kv in _trophies)
        {
            if (!seenEntities.Contains(kv.Key))
                kv.Value.CurrentlyInAoi = false;
        }

        if (newlyDiscovered)
        {
            bool canStartAsyncDiscovery =
                UseAsyncBackgroundReplan &&
                _zeroBakeContext != null;

            if (canStartAsyncDiscovery)
                EvaluateDiscoveryAndPlan(timeSec);
            else if (DeferReplanForCommittedManeuver)
                _deferredDiscoveryReplanPending = true;
            else
                EvaluateDiscoveryAndPlan(timeSec);
        }
    }

    public void OnObjectSpawnOrUpdate(LiveObjectSnapshot obj, float timeSec)
    {
        if (_phase is LiveCoursePhase.Inactive or LiveCoursePhase.Exited)
            return;

        _sessionTimeSec = MathF.Max(_sessionTimeSec, timeSec);

        if (LeapOfFaithProtocolConstants.IsGoalBaseId(obj.BaseId))
        {
            if (LeapOfFaithProtocolConstants.IsValidGoalPosition(obj.Position))
                _observedGoalPos ??= obj.Position;
            return;
        }

        if (LeapOfFaithProtocolConstants.IsEntryLaunchPadObject(_territoryId, obj.BaseId, obj.Position))
        {
            if (LeapOfFaithProtocolConstants.TryGetEntryLaunchPadSpec(_territoryId, out var padSpec) &&
                padSpec.UseObservedObjectPosition)
            {
                _observedEntryPadPos ??= obj.Position;
            }
            return;
        }

        if (!LeapOfFaithProtocolConstants.IsTrophyBaseId(obj.BaseId))
            return;

        bool newlyDiscovered = UpsertTrophy(obj, timeSec);
        if (newlyDiscovered)
        {
            bool canStartAsyncDiscovery =
                UseAsyncBackgroundReplan &&
                _zeroBakeContext != null;

            if (canStartAsyncDiscovery)
                EvaluateDiscoveryAndPlan(timeSec);
            else if (DeferReplanForCommittedManeuver)
                _deferredDiscoveryReplanPending = true;
            else
                EvaluateDiscoveryAndPlan(timeSec);
        }
    }

    public void OnObjectDespawn(uint entityId, float timeSec)
    {
        if (_phase is LiveCoursePhase.Inactive or LiveCoursePhase.Exited)
            return;

        _sessionTimeSec = MathF.Max(_sessionTimeSec, timeSec);
        if (_trophies.TryGetValue(entityId, out var trophy))
            trophy.CurrentlyInAoi = false;
    }

    public void OnCapturedPacket(CapturedPacketEntry pkt)
    {
        if (_phase == LiveCoursePhase.Inactive)
            return;

        if (pkt.Dir != "Rx" || pkt.SrcEntity != pkt.DstEntity || string.IsNullOrEmpty(pkt.PayloadHex))
            return;

        if (LeapOfFaithProtocolConstants.TryParseRxSelfEvent(pkt.PayloadHex, out var parsed))
            OnParsedRxEvent(parsed, pkt.TimeSec);
    }

    public void OnParsedRxEvent(in ParsedRxSelfEvent evt, float timeSec)
    {
        if (_phase == LiveCoursePhase.Inactive)
            return;

        _sessionTimeSec = MathF.Max(_sessionTimeSec, timeSec);
        _packetTrackingSeen = true;

        switch (evt.Kind)
        {
            case RxSelfEventKind.ServerTrophyAck:
                HandleServerTrophyAck(evt.TrophyAck, timeSec);
                break;

            case RxSelfEventKind.GoalOrExit:
                HandleGoalOrExit(evt.GoalOrExit, timeSec);
                break;

            case RxSelfEventKind.LaunchPadState:
                HandleLaunchPadState(evt.LaunchPad, timeSec);
                break;

            case RxSelfEventKind.GimmickClock:
                HandleGimmickClock(evt.GimmickClock, timeSec);
                break;
        }
    }

    public void UpdatePlayer(LivePlayerSnapshot player)
    {
        if (_phase is LiveCoursePhase.Inactive or LiveCoursePhase.Exited)
            return;

        float dt = _hasPlayerSnapshot
            ? Math.Clamp(player.TimeSec - _lastPlayer.TimeSec, 0f, 0.25f)
            : 0f;

        _sessionTimeSec = MathF.Max(_sessionTimeSec, player.TimeSec);
        if (_hasPlayerSnapshot && !_lastPlayer.BetweenAreas && !player.BetweenAreas)
        {
            _prevPlayerPos = _lastPlayer.Position;
            _hasPrevPlayerPos = true;
        }
        _lastPlayer = player;
        _hasPlayerSnapshot = true;

        if (_zeroBakeContext != null || _repository == null)
        {
            _activeProfile = (player.HasJog || player.HasSprint || player.HasMoonspore)
                ? MovementProfile.Jog
                : MovementProfile.Run;
        }

        UpdateMoonsporeTimer(player, dt);
        UpdateSprintTimersAndDynamicSpeedRouting(player, dt);
        UpdateSpeedWarningState(player, dt);

        if (Volatile.Read(ref _emergencyAsyncReplanInFlight) != 0 ||
            IsPreCourseOffSurfaceOrEntryFlight() ||
            (!DeferReplanForCommittedManeuver && player.State == JumpState.Grounded && !_inLaunchFlight))
            TryConsumePendingAsyncReplan(player);

        if (_deferredAckRollbackReplanPending &&
            !DeferReplanForCommittedManeuver &&
            !_inLaunchFlight &&
            player.State == JumpState.Grounded)
        {
            _deferredAckRollbackReplanPending = false;
            if (_zeroBakeContext != null)
            {
                if (UseAsyncBackgroundReplan)
                    QueueEmergencyAsyncZeroBakeReplan("Trophy ACK timeout rollback");
                else
                    ReplanZeroBake(fromStart: false, reason: "Trophy ACK timeout rollback");
            }
            else if (_activeTable != null)
            {
                ReplanRemainingRoute(preserveProgressAnchor: _currentRoute != null);
            }
        }

        if (_deferredDiscoveryReplanPending && !DeferReplanForCommittedManeuver)
        {
            _deferredDiscoveryReplanPending = false;
            EvaluateDiscoveryAndPlan(_sessionTimeSec);
        }

        if (_phase == LiveCoursePhase.GoalReached)
            return;

        if (!_packetTrackingSeen)
            UpdateFallbackTrophyDwell(player, dt);
        else
            UpdatePendingTrophyAcks(player);

        UpdateFallbackGoalDetection(player, dt);

        if (_phase == LiveCoursePhase.Active && _currentRoute != null && _currentRoute.Segments.Count > 0)
            UpdateRouteProgressionAndRecovery(player, dt);

        if (!player.BetweenAreas && !player.OccupiedInEvent && !_inLaunchFlight)
        {
            _lastActiveCoursePos = player.Position;
            _hasLastActiveCoursePos = true;
        }
    }

    public LiveCourseStateSnapshot GetSnapshot()
    {
        var trophyList = _trophies.Values
            .Select(t => new TrackedTrophySlot(
                t.EntityId,
                t.BaseId,
                LeapOfFaithProtocolConstants.GetTrophyTierLabel(t.BaseId),
                t.SlotIndex,
                t.Position,
                GetPlannedVisitOrder(t.SlotIndex),
                t.CurrentlyInAoi,
                t.Collected,
                t.ConfirmedByPacket,
                t.ServerSlotIndex,
                t.DiscoveredTimeSec,
                t.CollectedTimeSec,
                t.CloseDwellSeconds))
            .OrderBy(t => t.PlannedVisitOrder > 0 ? 0 : 1)
            .ThenBy(t => t.PlannedVisitOrder)
            .ThenBy(t => t.Collected ? 1 : 0)
            .ThenBy(t => t.DiscoveredTimeSec)
            .ToList();

        var clockList = _gimmickClocks.Values
            .OrderBy(c => c.Param2)
            .Select(c => new GimmickClockState(c.Param2, c.LastPulseTimeSec, c.EstimatedPeriodSec, c.PulseCount))
            .ToList();

        Vector3 startPos = _zeroBakeContext?.Scene.StartPosition ?? _activeTable?.StartVec ?? Vector3.Zero;
        Vector3 goalPos = _observedGoalPos ?? _zeroBakeContext?.Scene.Goal.Position ?? _activeTable?.GoalFloorVec ?? Vector3.Zero;

        return new LiveCourseStateSnapshot(
            _phase,
            _territoryId,
            LeapOfFaithProtocolConstants.GetDisplayName(_territoryId),
            _variantCode,
            _variantConfident,
            _variantMatchError,
            _activeProfile,
            _packetTrackingSeen,
            _inLaunchFlight,
            _sessionTimeSec,
            _trophies.Count,
            _trophies.Values.Count(t => t.Collected),
            _trophies.Values.Count(t => t.ConfirmedByPacket),
            _replanCount,
            _lastSolveUs,
            _maxSolveUs,
            ComputeRemainingEstimatedSeconds(),
            _currentSegIdx,
            _currentWpIdx,
            startPos,
            goalPos,
            _observedGoalPos.HasValue,
            _prevMoonsporeActive || _moonsporeRemainingSec > 0.05f,
            _moonsporeRemainingSec,
            _currentRoute,
            _currentLegSpans.ToList(),
            trophyList,
            clockList,
            ComputeNextManeuverCue(),
            _statusNote,
            _goalCreditReceived,
            _speedWarning,
            GetEffectiveSprintRemainingSec(),
            GetEffectiveSprintCooldownRemainingSec(),
            _hasPlayerSnapshot && _lastPlayer.CanUseSprint,
            BuildActiveSpeedTimeline().DescribeActiveState(),
            _failedManeuvers.Count,
            _observedEntryPadPos,
            IsEmergencyReplanInProgress: Volatile.Read(ref _emergencyAsyncReplanInFlight) != 0);
    }

    public PlayerSpeedTimeline BuildActiveSpeedTimeline()
    {
        if (!_hasPlayerSnapshot)
            return PlayerSpeedTimeline.DefaultJog;

        return new PlayerSpeedTimeline(
            _lastPlayer.HasJog,
            _lastPlayer.HasSprint,
            GetEffectiveSprintRemainingSec(),
            _lastPlayer.CanUseSprint,
            GetEffectiveSprintCooldownRemainingSec(),
            _prevMoonsporeActive || _moonsporeRemainingSec > 0.05f,
            _moonsporeRemainingSec,
            AllowAutonomousSprintInPlanning);
    }

    private float GetEffectiveSprintRemainingSec()
    {
        if (!_hasPlayerSnapshot || !_lastPlayer.HasSprint)
            return 0f;
        return _lastPlayer.SprintRemainingSec > 0.01f
            ? _lastPlayer.SprintRemainingSec
            : _estimatedSprintRemSec;
    }

    private float GetEffectiveSprintCooldownRemainingSec()
    {
        if (!_hasPlayerSnapshot)
            return 0f;
        if (_lastPlayer.CanUseSprint)
            return 0f;
        return _lastPlayer.SprintCooldownRemainingSec > 0.01f
            ? _lastPlayer.SprintCooldownRemainingSec
            : _estimatedSprintCooldownRemSec;
    }

    private void UpdateSprintTimersAndDynamicSpeedRouting(LivePlayerSnapshot player, float dt)
    {
        if (player.HasSprint)
        {
            if (!_prevSprintActive)
            {
                _estimatedSprintRemSec = FfxivPhysicsConstants.SprintDurationSec;
                _estimatedSprintCooldownRemSec = FfxivPhysicsConstants.SprintCooldownSec;
            }
            else if (dt > 0f)
            {
                _estimatedSprintRemSec = MathF.Max(0f, _estimatedSprintRemSec - dt);
                _estimatedSprintCooldownRemSec = MathF.Max(0f, _estimatedSprintCooldownRemSec - dt);
            }
            if (player.SprintRemainingSec > 0.01f)
                _estimatedSprintRemSec = player.SprintRemainingSec;
            _prevSprintActive = true;
        }
        else
        {
            _prevSprintActive = false;
            _estimatedSprintRemSec = 0f;
            if (dt > 0f)
                _estimatedSprintCooldownRemSec = MathF.Max(0f, _estimatedSprintCooldownRemSec - dt);
        }

        if (player.CanUseSprint)
            _estimatedSprintCooldownRemSec = 0f;
        else if (player.SprintCooldownRemainingSec > 0.01f)
            _estimatedSprintCooldownRemSec = player.SprintCooldownRemainingSec;

        if (player.HasJog || player.HasSprint || player.HasMoonspore)
            _failedManeuvers.RemoveByReason("RequiresJogWhileInRun");

        if (!EnableDynamicSpeedRouting ||
            (_activeTable == null && _zeroBakeContext == null) ||
            _phase != LiveCoursePhase.Active ||
            player.BetweenAreas ||
            player.OccupiedInEvent ||
            _inLaunchFlight ||
            player.State != JumpState.Grounded ||
            DeferReplanForCommittedManeuver)
        {
            return;
        }

        int currentRegime = ComputeSpeedRegimeCode(player);
        if (_lastPlannedSpeedRegime < 0)
        {
            _lastPlannedSpeedRegime = currentRegime;
            if (currentRegime != 0 && _currentRoute != null)
            {
                _lastDynamicSpeedReplanSec = player.TimeSec;
                if (_zeroBakeContext != null)
                    QueueAsyncZeroBakeReplan("Speed state sync");
                else
                    TryReplanViaDynamicPortalGraph("Speed state sync");
            }
            return;
        }

        if (currentRegime != _lastPlannedSpeedRegime &&
            player.TimeSec - _lastDynamicSpeedReplanSec >= 0.55f)
        {
            _lastPlannedSpeedRegime = currentRegime;
            _lastDynamicSpeedReplanSec = player.TimeSec;
            if (_zeroBakeContext != null)
                QueueAsyncZeroBakeReplan($"Speed transition -> {BuildActiveSpeedTimeline().DescribeActiveState()}");
            else
                TryReplanViaDynamicPortalGraph($"Speed transition -> {BuildActiveSpeedTimeline().DescribeActiveState()}");
        }
    }

    private int ComputeSpeedRegimeCode(in LivePlayerSnapshot player)
    {
        if (_zeroBakeContext == null && player.HasMoonspore)
            return 2;
        if (player.HasJog || player.HasSprint || (_zeroBakeContext != null && player.HasMoonspore) || (AllowAutonomousSprintInPlanning && player.CanUseSprint))
            return 0;
        return 1;
    }

    private bool TryReplanViaDynamicPortalGraph(string reasonNote)
    {
        if (_activeTable == null || !_hasPlayerSnapshot)
            return false;

        var timeline = BuildActiveSpeedTimeline();
        float heading = _lastPlayer.SpeedXZ >= 0.8f
            ? MathF.Atan2(_lastPlayer.Velocity.X, _lastPlayer.Velocity.Z)
            : _lastPlayer.YawRad;

        if (!_activeTable.GetOrBuildPortalGraph().TrySolveDynamicRoute(
                _lastPlayer.Position,
                heading,
                GetUncollectedSlotIndices(),
                in timeline,
                _failedManeuvers.Count > 0 ? _failedManeuvers : null,
                out PlannedRoute dynRoute,
                out List<MacroLegSpan> dynSpans,
                out double solveUs,
                preferredFirstSlot: GetCommittedNextTrophySlot()) ||
            !dynRoute.GoalReachable ||
            dynRoute.Segments.Count == 0)
        {
            return false;
        }

        _currentRoute = dynRoute;
        _currentLegSpans = dynSpans;
        _currentSegIdx = 0;
        _currentWpIdx = 0;
        _replanCount++;
        _lastSolveUs = solveUs;
        _maxSolveUs = Math.Max(_maxSolveUs, solveUs);
        _statusNote = $"{reasonNote} ({solveUs:F0}us)";
        return true;
    }

    private bool UpsertTrophy(LiveObjectSnapshot obj, float timeSec)
    {
        if (_trophies.TryGetValue(obj.EntityId, out var existing))
        {
            existing.Position = obj.Position;
            existing.CurrentlyInAoi = true;
            if (!_packetTrackingSeen &&
                !existing.Collected &&
                (obj.Visibility != 0 || obj.RenderFlags != 0 || obj.EventState != 0) &&
                _hasPlayerSnapshot)
            {
                float dXZ = HorizontalDist(_lastPlayer.Position, obj.Position);
                float dY = MathF.Abs(_lastPlayer.Position.Y - obj.Position.Y);
                if (dXZ <= 4.0f && dY <= 3.0f)
                    MarkTrophyCollectedFallback(existing, timeSec);
            }
            return false;
        }

        _trophies[obj.EntityId] = new MutableTrophyState
        {
            EntityId = obj.EntityId,
            BaseId = obj.BaseId,
            Position = obj.Position,
            SlotIndex = -1,
            CurrentlyInAoi = true,
            DiscoveredTimeSec = timeSec
        };
        return true;
    }

    private void EvaluateDiscoveryAndPlan(float timeSec)
    {
        if (_trophies.Count == 0)
            return;

        if (_zeroBakeContext != null)
        {
            AssignZeroBakeTrophySlots(_zeroBakeContext);
            QueueAsyncZeroBakeReplan("Trophy discovery", applyHorizonLock: true);
            return;
        }

        if (_repository == null)
            return;

        bool needsVariantMatch =
            _activeTable == null ||
            !_variantConfident ||
            AnyTrophyUnassignedToCurrentVariant();

        if (needsVariantMatch)
        {
            var positions = _trophies.Values.Select(t => t.Position).ToList();
            int minReq = Math.Min(3, positions.Count);
            var match = _repository.MatchVariant(_territoryId, positions, VariantSwitchMaxError, minReq);
            if (match != null)
            {
                bool shouldAdopt =
                    _activeTable == null ||
                    !string.Equals(_variantCode, match.VariantCode, StringComparison.OrdinalIgnoreCase) ||
                    match.IsConfident;

                if (shouldAdopt)
                {
                    var table = _repository.GetTable(_territoryId, match.VariantCode, _activeProfile);
                    if (table != null)
                    {
                        _variantCode = match.VariantCode;
                        _variantConfident = match.IsConfident;
                        _variantMatchError = match.MeanError;
                        _activeTable = table;
                        AssignTrophySlots(table);

                        if (_phase == LiveCoursePhase.WaitingForTrophies)
                            _phase = _inLaunchFlight ? LiveCoursePhase.InLaunchFlight : LiveCoursePhase.Active;

                        _statusNote = $"Matched {table.VariantCode} ({match.MatchedCount}/{positions.Count}, err={match.MeanError:F2}y)";
                        ReplanRemainingRoute(preserveProgressAnchor: _currentRoute != null);
                        return;
                    }
                }
            }
        }

        if (_activeTable != null)
        {
            AssignTrophySlots(_activeTable);
            ReplanRemainingRoute(preserveProgressAnchor: _currentRoute != null);
        }
    }

    private bool AnyTrophyUnassignedToCurrentVariant()
    {
        if (_activeTable == null)
            return true;

        var usedSlots = new HashSet<int>(_trophies.Values.Where(t => t.SlotIndex >= 0).Select(t => t.SlotIndex));
        foreach (var t in _trophies.Values)
        {
            if (t.SlotIndex >= 0)
                continue;

            bool canSnap = false;
            for (int s = 0; s < _activeTable.Slots.Count; s++)
            {
                if (usedSlots.Contains(s))
                    continue;
                if (Vector3.Distance(t.Position, _activeTable.Slots[s].PositionVec) <= TrophySnapFallbackDist)
                {
                    canSnap = true;
                    usedSlots.Add(s);
                    break;
                }
            }
            if (!canSnap)
                return true;
        }
        return false;
    }

    private void AssignTrophySlots(MacroPoiTable table)
    {
        foreach (var t in _trophies.Values)
            t.SlotIndex = -1;

        var pairs = new List<(MutableTrophyState Trophy, int Slot, float Dist)>(_trophies.Count * table.Slots.Count);
        foreach (var t in _trophies.Values)
        {
            for (int s = 0; s < table.Slots.Count; s++)
            {
                float d = Vector3.Distance(t.Position, table.Slots[s].PositionVec);
                if (d <= TrophySnapFallbackDist)
                    pairs.Add((t, s, d));
            }
        }

        pairs.Sort((a, b) => a.Dist.CompareTo(b.Dist));
        var usedSlots = new HashSet<int>();

        foreach (var p in pairs)
        {
            if (p.Dist <= TrophySnapPreferredDist && p.Trophy.SlotIndex < 0 && usedSlots.Add(p.Slot))
                p.Trophy.SlotIndex = p.Slot;
        }

        foreach (var p in pairs)
        {
            if (p.Trophy.SlotIndex < 0 && usedSlots.Add(p.Slot))
                p.Trophy.SlotIndex = p.Slot;
        }
    }

    public bool TryConfirmTrophyFromClientMemory(int observedDirectorCollectedCount, float timeSec)
    {
        if (observedDirectorCollectedCount <= 0 || observedDirectorCollectedCount > 10)
            return false;
        if (_phase != LiveCoursePhase.Active || _inLaunchFlight || !_hasPlayerSnapshot || _lastPlayer.State != JumpState.Grounded)
            return false;

        int alreadyCollected = 0;
        foreach (var t in _trophies.Values)
        {
            if (t.Collected)
                alreadyCollected++;
        }
        if (observedDirectorCollectedCount <= alreadyCollected)
            return false;

        Vector3? goalPos = _observedGoalPos ?? _zeroBakeContext?.Scene.Goal.Position ?? _activeTable?.GoalFloorVec;
        if (goalPos.HasValue &&
            HorizontalDist(_lastPlayer.Position, goalPos.Value) <= 2.25f &&
            MathF.Abs(_lastPlayer.Position.Y - goalPos.Value.Y) <= 2.0f)
        {
            return false;
        }

        MutableTrophyState? bestPending = null;
        float bestPendingDist = float.MaxValue;
        MutableTrophyState? bestNear = null;
        float bestNearDist = float.MaxValue;

        foreach (var t in _trophies.Values)
        {
            if (t.Collected)
                continue;
            float dXZ = HorizontalDist(_lastPlayer.Position, t.Position);
            float dY = MathF.Abs(_lastPlayer.Position.Y - t.Position.Y);
            if (dY > 1.45f)
                continue;
            if (t.PendingAckSinceSec.HasValue && dXZ <= 1.50f && dXZ < bestPendingDist)
            {
                bestPendingDist = dXZ;
                bestPending = t;
            }
            if (dXZ <= 1.10f && dXZ < bestNearDist)
            {
                bestNearDist = dXZ;
                bestNear = t;
            }
        }

        var target = bestPending ?? bestNear;
        if (target == null)
            return false;

        bool wasPendingAck = target.PendingAckSinceSec.HasValue;
        target.Collected = true;
        target.CollectedTimeSec = timeSec;
        target.PendingAckSinceSec = null;

        _statusNote = $"Confirmed (Director mem #{observedDirectorCollectedCount}) {LeapOfFaithProtocolConstants.GetTrophyTierLabel(target.BaseId)}";
        ApplyPostTrophyConfirmationRouting(target, wasPendingAck, $"Director mem #{observedDirectorCollectedCount}");
        return true;
    }

    private void HandleServerTrophyAck(ServerTrophyAckEvent ack, float timeSec)
    {
        if (!_seenServerSlots.Add(ack.ServerSlotIndex))
            return;

        MutableTrophyState? target = FindNearestUncollectedTrophyForAck();
        if (target == null)
            return;

        bool wasPendingAck = target.PendingAckSinceSec.HasValue;
        target.Collected = true;
        target.ConfirmedByPacket = true;
        target.ServerSlotIndex = ack.ServerSlotIndex;
        target.CollectedTimeSec = timeSec;
        target.PendingAckSinceSec = null;

        _statusNote = $"ACK slot={ack.ServerSlotIndex} ({LeapOfFaithProtocolConstants.GetTrophyTierLabel(target.BaseId)})";
        ApplyPostTrophyConfirmationRouting(target, wasPendingAck, $"Trophy ACK #{ack.ServerSlotIndex}");
    }

    private void ApplyPostTrophyConfirmationRouting(MutableTrophyState target, bool wasPendingAck, string replanReason)
    {
        if (_zeroBakeContext != null && _phase != LiveCoursePhase.GoalReached)
        {
            if (CanContinueCurrentZeroBakeRouteAfterAck(target.SlotIndex, wasPendingAck))
                return;
            if (UseAsyncBackgroundReplan)
                QueueEmergencyAsyncZeroBakeReplan(replanReason);
            else
                ReplanZeroBake(fromStart: false, reason: replanReason);
            return;
        }
        if (_activeTable != null && _phase != LiveCoursePhase.GoalReached)
        {
            if (_inLaunchFlight ||
                DeferReplanForCommittedManeuver ||
                (_hasPlayerSnapshot && (_lastPlayer.OccupiedInEvent || _lastPlayer.State != JumpState.Grounded)))
            {
                return;
            }
            bool playerNearAckedTrophy = _hasPlayerSnapshot &&
                                         HorizontalDist(_lastPlayer.Position, target.Position) <= 2.6f &&
                                         MathF.Abs(_lastPlayer.Position.Y - target.Position.Y) <= 1.35f;
            if (!playerNearAckedTrophy && _hasPlayerSnapshot && _currentRoute != null && _currentRoute.Segments.Count > 0)
            {
                if (_currentSegIdx >= 0 &&
                    _currentSegIdx < _currentRoute.Segments.Count &&
                    DistanceToSegment(_currentRoute.Segments[_currentSegIdx], _lastPlayer.Position) <= 2.5f)
                {
                    return;
                }

                int keepSeg = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, _currentRoute.Segments.Count, out float keepDist);
                if (keepSeg >= 0 && keepDist <= 2.5f)
                {
                    var seg = _currentRoute.Segments[keepSeg];
                    float? entryY = seg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost
                        ? (seg.Waypoints.Count > 0 ? seg.Waypoints[0].Y : null)
                        : seg.Maneuver?.RunwayStart.Y;
                    if (entryY.HasValue && MathF.Abs(_lastPlayer.Position.Y - entryY.Value) <= 1.35f)
                    {
                        _currentSegIdx = keepSeg;
                        _currentWpIdx = FindNearestWaypointIndex(seg, _lastPlayer.Position);
                        return;
                    }
                }
            }

            int fromPoi = playerNearAckedTrophy && target.SlotIndex >= 0
                ? target.SlotIndex + 1
                : FindNearestDiscoveredPoiIndex(maxHorizontalDist: 6.0f, maxDeltaY: 1.45f);
            if (fromPoi < 0)
            {
                fromPoi = target.SlotIndex >= 0
                    ? target.SlotIndex + 1
                    : FindNearestDiscoveredPoiIndex(maxHorizontalDist: 8.0f, maxDeltaY: 4.5f);
            }
            if (fromPoi < 0)
                fromPoi = _lastVisitedPoi;
            _lastVisitedPoi = fromPoi;
            ReplanFromPoiOrFallback(fromPoi);
        }
    }

    private MutableTrophyState? FindNearestUncollectedTrophyForAck()
    {
        if (!_hasPlayerSnapshot)
            return null;

        // First match FIFO against trophies already touched and awaiting async ServerTrophyAck
        MutableTrophyState? earliestPending = null;
        float earliestPendingSec = float.MaxValue;
        foreach (var t in _trophies.Values)
        {
            if (t.Collected || !t.PendingAckSinceSec.HasValue)
                continue;
            if (t.PendingAckSinceSec.Value < earliestPendingSec)
            {
                earliestPendingSec = t.PendingAckSinceSec.Value;
                earliestPending = t;
            }
        }
        if (earliestPending != null)
            return earliestPending;

        MutableTrophyState? bestPreferred = null;
        float bestPreferredDist3D = float.MaxValue;
        MutableTrophyState? bestFallback = null;
        float bestFallbackDistXZ = float.MaxValue;

        foreach (var t in _trophies.Values)
        {
            if (t.Collected)
                continue;

            float dXZ = HorizontalDist(_lastPlayer.Position, t.Position);
            if (dXZ > PacketAckMaxDistXZ)
                continue;

            float dY = MathF.Abs(_lastPlayer.Position.Y - t.Position.Y);
            float d3D = Vector3.Distance(_lastPlayer.Position, t.Position);

            if (dY <= 5.0f && d3D < bestPreferredDist3D)
            {
                bestPreferredDist3D = d3D;
                bestPreferred = t;
            }
            if (dXZ < bestFallbackDistXZ)
            {
                bestFallbackDistXZ = dXZ;
                bestFallback = t;
            }
        }

        return bestPreferred ?? bestFallback;
    }

    private bool HasUncollectedTrophies()
    {
        foreach (var t in _trophies.Values)
        {
            if (!t.Collected)
                return true;
        }
        return false;
    }

    private void HandleGoalOrExit(GoalOrExitEvent evt, float timeSec)
    {
        switch (evt.Kind)
        {
            case GoalOrExitEventKind.GoalReached:
                if (_phase == LiveCoursePhase.Exited)
                    break;

                _goalCreditReceived = true;
                if (HasUncollectedTrophies())
                {
                    int collected = _trophies.Values.Count(t => t.Collected);
                    _statusNote = $"Goal passed early ({collected}/{_trophies.Count} trophies); continuing route";
                    break;
                }

                _phase = LiveCoursePhase.GoalReached;
                _inLaunchFlight = false;
                _statusNote = $"Goal reached ({evt.Kind}) at {timeSec:F2}s";
                break;

            case GoalOrExitEventKind.GoalRewardBanner:
                if (_phase != LiveCoursePhase.Exited)
                {
                    _goalCreditReceived = true;
                    _phase = LiveCoursePhase.GoalReached;
                    _inLaunchFlight = false;
                    _statusNote = $"Goal reached ({evt.Kind}) at {timeSec:F2}s";
                }
                break;

            case GoalOrExitEventKind.DutyExit:
                _phase = LiveCoursePhase.Exited;
                _inLaunchFlight = false;
                _statusNote = $"Exited duty at {timeSec:F2}s";
                break;
        }
    }

    private void HandleLaunchPadState(LaunchPadStateEvent evt, float timeSec)
    {
        switch (evt.Kind)
        {
            case LaunchPadSyncKind.LaunchArcStarted:
                _inLaunchFlight = true;
                if (_phase == LiveCoursePhase.Active)
                    _phase = LiveCoursePhase.InLaunchFlight;
                _statusNote = $"Launch pad flight started (w1={evt.Param1})";
                break;

            case LaunchPadSyncKind.ControlLocked:
                break;

            case LaunchPadSyncKind.ControlRestored:
                bool wasFlying = _inLaunchFlight;
                _inLaunchFlight = false;
                if (_phase == LiveCoursePhase.InLaunchFlight)
                    _phase = (_activeTable != null || _zeroBakeContext != null) ? LiveCoursePhase.Active : LiveCoursePhase.WaitingForTrophies;

                if (wasFlying && (_activeTable != null || _zeroBakeContext != null) && _hasPlayerSnapshot)
                    ResyncProgressAfterFlightOrRespawn();
                break;
        }
    }

    private void HandleGimmickClock(GimmickClockEvent evt, float timeSec)
    {
        if (!_gimmickClocks.TryGetValue(evt.Param2, out var clock))
        {
            clock = new MutableClockState { Param2 = evt.Param2 };
            _gimmickClocks[evt.Param2] = clock;
        }
        clock.RecordPulse(timeSec);
    }

    private void UpdateMoonsporeTimer(LivePlayerSnapshot player, float dt)
    {
        if (player.HasMoonspore)
        {
            if (player.MoonsporeRemainingSec > 0f)
                _moonsporeRemainingSec = player.MoonsporeRemainingSec;
            else if (!_prevMoonsporeActive)
                _moonsporeRemainingSec = FfxivPhysicsConstants.MoonsporeDurationSec;
            else
                _moonsporeRemainingSec = MathF.Max(0f, _moonsporeRemainingSec - dt);

            _prevMoonsporeActive = true;
        }
        else
        {
            _prevMoonsporeActive = false;
            _moonsporeRemainingSec = 0f;
        }
    }

    private void UpdateSpeedWarningState(LivePlayerSnapshot player, float dt)
    {
        if (player.BetweenAreas || player.OccupiedInEvent || _inLaunchFlight)
            return;

        if (player.HasJog)
        {
            _noJogTimer = 0f;
            _speedWarning = MovementSpeedWarningKind.None;
            return;
        }

        if (player.HasSprint)
        {
            _noJogTimer = 0f;
            bool nextNeedsSprint = ComputeNextManeuverCue()?.RequiredSpeed == SpeedMode.Sprint;
            _speedWarning = nextNeedsSprint ? MovementSpeedWarningKind.None : MovementSpeedWarningKind.SprintActive;
            return;
        }

        _noJogTimer += dt;
        if (_noJogTimer >= NoJogSwitchDelaySec)
            _speedWarning = MovementSpeedWarningKind.NoJogBuff;
    }

    private void UpdateFallbackTrophyDwell(LivePlayerSnapshot player, float dt)
    {
        if (dt <= 0f)
            return;

        foreach (var t in _trophies.Values)
        {
            if (t.Collected)
                continue;

            float dXZ = HorizontalDist(player.Position, t.Position);
            float dY = MathF.Abs(player.Position.Y - t.Position.Y);
            if (dXZ <= FallbackDwellDistXZ && dY <= FallbackDwellDistY)
            {
                t.CloseDwellSeconds += dt;
                if (t.CloseDwellSeconds >= FallbackDwellRequiredSec)
                    MarkTrophyCollectedFallback(t, player.TimeSec);
            }
            else
            {
                t.CloseDwellSeconds = 0f;
            }
        }
    }

    private void MarkTrophyCollectedFallback(MutableTrophyState trophy, float timeSec)
    {
        trophy.Collected = true;
        trophy.ConfirmedByPacket = false;
        trophy.CollectedTimeSec = timeSec;
        _statusNote = $"Collected (fallback) {LeapOfFaithProtocolConstants.GetTrophyTierLabel(trophy.BaseId)}";

        if (_zeroBakeContext != null && _phase != LiveCoursePhase.GoalReached)
        {
            if (CanContinueCurrentZeroBakeRouteAfterAck(trophy.SlotIndex))
                return;
            if (UseAsyncBackgroundReplan)
                QueueEmergencyAsyncZeroBakeReplan("Trophy collected (fallback)");
            else
                ReplanZeroBake(fromStart: false, reason: "Trophy collected (fallback)");
            return;
        }
        if (_activeTable != null && _phase != LiveCoursePhase.GoalReached)
        {
            int fromPoi = trophy.SlotIndex >= 0
                ? trophy.SlotIndex + 1
                : FindNearestDiscoveredPoiIndex(maxHorizontalDist: 8.0f, maxDeltaY: 4.5f);
            if (fromPoi < 0)
                fromPoi = _lastVisitedPoi;
            _lastVisitedPoi = fromPoi;
            ReplanFromPoiOrFallback(fromPoi);
        }
    }

    private void UpdateFallbackGoalDetection(LivePlayerSnapshot player, float dt)
    {
        if ((_packetTrackingSeen && !_goalCreditReceived) ||
            _phase is not (LiveCoursePhase.Active or LiveCoursePhase.WaitingForTrophies))
        {
            return;
        }

        Vector3? goalPos = _observedGoalPos ?? _zeroBakeContext?.Scene.Goal.Position ?? _activeTable?.GoalFloorVec;
        if (!goalPos.HasValue)
            return;

        bool allCollected = _trophies.Count > 0 && _trophies.Values.All(t => t.Collected);
        float dXZ = HorizontalDist(player.Position, goalPos.Value);
        float dY = MathF.Abs(player.Position.Y - goalPos.Value.Y);

        if (dXZ <= FallbackGoalRadius && dY <= FallbackGoalRadius && (allCollected || _trophies.Count == 0))
        {
            _goalDwellTimer += dt;
            if (_goalDwellTimer >= FallbackGoalDwellSec)
            {
                _phase = LiveCoursePhase.GoalReached;
                _inLaunchFlight = false;
                _statusNote = _goalCreditReceived
                    ? $"Goal reached (returned after all trophies) at {player.TimeSec:F2}s"
                    : $"Goal reached (proximity fallback) at {player.TimeSec:F2}s";
            }
        }
        else
        {
            _goalDwellTimer = 0f;
        }
    }

    private Vector3 GetCourseRespawnPosition()
    {
        if (_zeroBakeContext != null)
        {
            if (_territoryId == LeapOfFaithProtocolConstants.SylphstepTerritoryId &&
                _zeroBakeContext.Scene.Updrafts.Count > 0 &&
                _zeroBakeContext.Scene.Updrafts[0].Label.StartsWith("Entry Launch", StringComparison.Ordinal))
            {
                return _zeroBakeContext.Scene.Updrafts[0].DestinationPosition;
            }
            return _zeroBakeContext.Scene.StartPosition;
        }
        return _activeTable?.StartVec ?? Vector3.Zero;
    }

    private void UpdateRouteProgressionAndRecovery(LivePlayerSnapshot player, float dt)
    {
        if (_currentRoute == null || _currentRoute.Segments.Count == 0 || (_activeTable == null && _zeroBakeContext == null))
            return;

        AdvanceSegmentProgress(player.Position);

        if (player.BetweenAreas ||
            player.OccupiedInEvent ||
            _inLaunchFlight ||
            IsPreCourseOffSurfaceOrEntryFlight())
        {
            _offRouteTimer = 0f;
            return;
        }

        Vector3 startRef = _zeroBakeContext?.Scene.StartPosition ?? _activeTable!.StartVec;
        Vector3 respawnRef = GetCourseRespawnPosition();
        float distToSeg = DistanceToSegment(_currentRoute.Segments[_currentSegIdx], player.Position);

        bool nearStartOrRespawn = Vector3.Distance(player.Position, startRef) <= 4.5f ||
                                  Vector3.Distance(player.Position, respawnRef) <= 4.5f;
        bool teleportedToRespawn = nearStartOrRespawn &&
                                   ((_hasPrevPlayerPos && Vector3.Distance(_prevPlayerPos, player.Position) > 15.0f) ||
                                    (_hasLastActiveCoursePos && Vector3.Distance(_lastActiveCoursePos, player.Position) > 15.0f));
        bool emergInFlight = Volatile.Read(ref _emergencyAsyncReplanInFlight) != 0;
        bool emergFromStart = emergInFlight && Volatile.Read(ref _emergencyAsyncSolvedFromStart) != 0;
        if ((teleportedToRespawn && !emergFromStart) ||
            (!emergInFlight &&
             _currentSegIdx >= 3 &&
             distToSeg > 5.0f &&
             nearStartOrRespawn &&
             player.TimeSec - _lastRecoveryTimeSec >= RecoveryCooldownSec))
        {
            _lastRecoveryTimeSec = player.TimeSec;
            _offRouteTimer = 0f;
            _lastVisitedPoi = 0;
            RegisterPendingFallManeuverIfRecent();
            ReplanFromPoiOrFallback(0);
            _statusNote = (UseAsyncBackgroundReplan && _zeroBakeContext != null)
                ? "Respawn detected; replanning from Start (async)..."
                : "Respawn detected; replanned from Start";
            return;
        }

        if (emergInFlight)
        {
            _offRouteTimer = 0f;
            return;
        }

        float floorRefY = MathF.Min(startRef.Y, respawnRef.Y);
        bool fellBelowStart =
            player.Position.Y < floorRefY - 6.0f &&
            distToSeg > 4.0f &&
            !player.IsJumping;

        if (distToSeg > OffRouteThresholdDist)
            _offRouteTimer += dt;
        else
            _offRouteTimer = 0f;

        if ((fellBelowStart || _offRouteTimer >= OffRouteRecoveryDelaySec) &&
            player.TimeSec - _lastRecoveryTimeSec >= RecoveryCooldownSec)
        {
            _lastRecoveryTimeSec = player.TimeSec;
            _offRouteTimer = 0f;
            if (fellBelowStart)
            {
                RegisterPendingFallManeuverIfRecent();
                if (_zeroBakeContext != null &&
                    _zeroBakeContext.Surface.FindNearestNode(player.Position, maxRadiusXZ: 4.5f, maxDeltaY: 4.5f) < 0)
                {
                    ReplanFromPoiOrFallback(0);
                    return;
                }
            }
            RecoverToBestPoint(forceReplan: false);
        }
    }

    private void ResyncProgressAfterFlightOrRespawn()
    {
        if ((_activeTable == null && _zeroBakeContext == null) || !_hasPlayerSnapshot)
            return;

        Vector3 startRef = _zeroBakeContext?.Scene.StartPosition ?? _activeTable!.StartVec;
        Vector3 respawnRef = GetCourseRespawnPosition();
        if (Vector3.Distance(_lastPlayer.Position, startRef) <= 4.5f ||
            Vector3.Distance(_lastPlayer.Position, respawnRef) <= 4.5f)
        {
            if (_zeroBakeContext != null && _lastAttemptedManeuver == null && !HasAnyCollectedTrophy())
            {
                TryConsumePendingAsyncReplan(_lastPlayer);
                if (_currentRoute is { GoalReachable: true, Segments.Count: > 0 })
                {
                    int entrySeg = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, Math.Min(4, _currentRoute.Segments.Count), out float entryDist);
                    if (entrySeg >= 0 && entryDist <= 4.5f)
                    {
                        _currentSegIdx = entrySeg;
                        _currentWpIdx = FindNearestWaypointIndex(_currentRoute.Segments[entrySeg], _lastPlayer.Position);
                        if (RouteCoversExactly(_currentRoute, GetUncollectedSlotIndices()))
                        {
                            _statusNote = "Entry launch landed; route ready";
                            return;
                        }
                        _statusNote = "Entry launch landed; syncing trophies (async)";
                        QueueAsyncZeroBakeReplan("Post-launch trophy sync", applyHorizonLock: true);
                        return;
                    }
                }

                if (UseAsyncBackgroundReplan && Volatile.Read(ref _emergencyAsyncReplanInFlight) != 0)
                {
                    _asyncReplanFollowUpNeeded = true;
                    _statusNote = "Entry launch landed; awaiting async Zero-Bake...";
                    return;
                }
            }

            _lastVisitedPoi = 0;
            RegisterPendingFallManeuverIfRecent();
            ReplanFromPoiOrFallback(0);
            _statusNote = (UseAsyncBackgroundReplan && _zeroBakeContext != null)
                ? "Returned to Start; replanning (async)..."
                : "Returned to Start; replanned";
            return;
        }

        if (_currentRoute != null && _currentRoute.Segments.Count > 0)
        {
            int firstLegLimit = GetFirstLegSegmentCount();
            int bestIdx = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, firstLegLimit, out float bestDist);
            if (bestIdx < 0 || bestDist > 4.5f)
                bestIdx = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, _currentRoute.Segments.Count, out bestDist);
            if (bestIdx >= 0 && bestDist <= 4.5f)
            {
                _currentSegIdx = bestIdx;
                _currentWpIdx = FindNearestWaypointIndex(_currentRoute.Segments[bestIdx], _lastPlayer.Position);
                return;
            }
        }

        RecoverToBestPoint(forceReplan: true);
    }

    private void RecoverToBestPoint(bool forceReplan)
    {
        if (_zeroBakeContext != null)
        {
            bool fromStart = ShouldSolveEmergencyFromCourseStart();
            if (UseAsyncBackgroundReplan)
                QueueEmergencyAsyncZeroBakeReplan("Zero-Bake recovery", fromStart: fromStart);
            else
                ReplanZeroBake(fromStart: fromStart, reason: "Zero-Bake recovery");
            return;
        }

        if (_activeTable == null || !_hasPlayerSnapshot)
        {
            ReplanFromPoiOrFallback(0);
            return;
        }

        if (EnableDynamicSpeedRouting || _failedManeuvers.Count > 0)
        {
            if ((forceReplan || _failedManeuvers.Count > 0 || !_lastPlayer.HasJog || _lastPlayer.HasSprint) &&
                TryReplanViaDynamicPortalGraph(_failedManeuvers.Count > 0
                    ? $"Rerouted around {_failedManeuvers.Count} blacklisted jump(s)"
                    : "Dynamic speed recovery"))
            {
                return;
            }

            if (HasUncollectedTrophies() && _failedManeuvers.Count > 0)
            {
                int clearedSoft = _failedManeuvers.RemoveSoftExecutionFailures();
                if (clearedSoft > 0 && TryReplanViaDynamicPortalGraph($"Cleared {clearedSoft} soft blacklist entr(ies) to keep trophies reachable"))
                    return;
            }

            if (_failedManeuvers.Count > 0)
                _failedManeuvers.RemoveByReason("RequiresJogWhileInRun");
        }

        if (!forceReplan && _currentRoute != null && _currentRoute.Segments.Count > 0)
        {
            int firstLegLimit = GetFirstLegSegmentCount();
            int nearestSeg = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, firstLegLimit, out float nearestDist, maxDeltaY: 1.35f);
            if (nearestSeg < 0 || nearestDist > 3.5f)
                nearestSeg = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, _currentRoute.Segments.Count, out nearestDist, maxDeltaY: 1.35f);
            if (nearestSeg >= 0 && nearestDist <= 3.5f)
            {
                _currentSegIdx = nearestSeg;
                _currentWpIdx = FindNearestWaypointIndex(_currentRoute.Segments[nearestSeg], _lastPlayer.Position);
                _statusNote = $"Resynced to segment {nearestSeg + 1}";
                return;
            }
        }

        int nearestPoi = FindNearestDiscoveredPoiIndex(maxHorizontalDist: 4.2f, maxDeltaY: 1.15f);
        int anchorPoi = nearestPoi >= 0 ? nearestPoi : _lastVisitedPoi;
        ReplanFromPoiOrFallback(anchorPoi);
        bool snappedToRoute = false;
        if (_currentRoute != null && _currentRoute.Segments.Count > 0)
        {
            int firstLegLimit = GetFirstLegSegmentCount();
            int snapSeg = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, firstLegLimit, out float snapDist, maxDeltaY: 1.35f);
            if (snapSeg < 0 || snapDist > 4.5f)
                snapSeg = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, _currentRoute.Segments.Count, out snapDist, maxDeltaY: 1.35f);
            if (snapSeg >= 0 && snapDist <= 4.5f)
            {
                _currentSegIdx = snapSeg;
                _currentWpIdx = FindNearestWaypointIndex(_currentRoute.Segments[snapSeg], _lastPlayer.Position);
                snappedToRoute = true;
            }
        }
        bool nearStart = HorizontalDist(_lastPlayer.Position, _activeTable.StartVec) <= 4.5f &&
                         MathF.Abs(_lastPlayer.Position.Y - _activeTable.StartVec.Y) <= 1.35f;
        if (nearestPoi < 0 && !snappedToRoute && !nearStart &&
            _activeTable.TryBuildPlatformRecoveryRoute(_lastPlayer.Position, GetUncollectedSlotIndices(), out var recRoute, out int recPid, out int recPoi) &&
            recRoute != null)
        {
            _currentRoute = recRoute;
            _currentLegSpans = [];
            _currentSegIdx = 0;
            _currentWpIdx = 0;
            _statusNote = $"Platform-recovered P{recPid} -> POI {recPoi}";
            return;
        }
        _statusNote = nearestPoi >= 0
            ? $"Recovered from POI {nearestPoi}"
            : (snappedToRoute || nearStart ? $"Recovered from anchor POI {anchorPoi}" : "Off-route (no nearby path anchor)");
    }

    private void ReplanRemainingRoute(bool preserveProgressAnchor)
    {
        if (_activeTable == null)
            return;

        int nearestPoi = -1;
        if (preserveProgressAnchor && _hasPlayerSnapshot)
        {
            nearestPoi = FindNearestDiscoveredPoiIndex(maxHorizontalDist: 4.2f, maxDeltaY: 1.15f);
            if (nearestPoi >= 0)
            {
                ReplanFromPoiOrFallback(nearestPoi);
                return;
            }
        }

        int anchorPoi = preserveProgressAnchor ? _lastVisitedPoi : 0;
        ReplanFromPoiOrFallback(anchorPoi);
        bool snappedToRoute = false;
        if (preserveProgressAnchor && _hasPlayerSnapshot && _currentRoute != null && _currentRoute.Segments.Count > 0)
        {
            int firstLegLimit = GetFirstLegSegmentCount();
            int snapSeg = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, firstLegLimit, out float snapDist, maxDeltaY: 1.35f);
            if (snapSeg < 0 || snapDist > 4.5f)
                snapSeg = FindNearestSegmentEntryIndex(_currentRoute.Segments, _lastPlayer.Position, _currentRoute.Segments.Count, out snapDist, maxDeltaY: 1.35f);
            if (snapSeg >= 0 && snapDist <= 4.5f)
            {
                _currentSegIdx = snapSeg;
                _currentWpIdx = FindNearestWaypointIndex(_currentRoute.Segments[snapSeg], _lastPlayer.Position);
                snappedToRoute = true;
            }
        }

        if (preserveProgressAnchor && _hasPlayerSnapshot && nearestPoi < 0 && !snappedToRoute)
        {
            bool nearStart = HorizontalDist(_lastPlayer.Position, _activeTable.StartVec) <= 4.5f &&
                             MathF.Abs(_lastPlayer.Position.Y - _activeTable.StartVec.Y) <= 1.35f;
            if (!nearStart &&
                _activeTable.TryBuildPlatformRecoveryRoute(_lastPlayer.Position, GetUncollectedSlotIndices(), out var recRoute, out int recPid, out int recPoi) &&
                recRoute != null)
            {
                _currentRoute = recRoute;
                _currentLegSpans = [];
                _currentSegIdx = 0;
                _currentWpIdx = 0;
                _statusNote = $"Platform-recovered P{recPid} -> POI {recPoi}";
            }
        }
    }

    private void ReplanFromPoiOrFallback(int fromPoi)
    {
        if (_zeroBakeContext != null)
        {
            bool fromStart = fromPoi == 0;
            string reason = fromStart ? "Respawn Zero-Bake" : "Zero-Bake replan";
            if (UseAsyncBackgroundReplan)
                QueueEmergencyAsyncZeroBakeReplan(reason, fromStart: fromStart);
            else
                ReplanZeroBake(fromStart: fromStart, reason: reason);
            return;
        }

        if (_activeTable == null)
            return;

        bool needsRunOnlyPortalRoute = EnableDynamicSpeedRouting && ComputeSpeedRegimeCode(_lastPlayer) == 1;
        if (_hasPlayerSnapshot &&
            (_failedManeuvers.Count > 0 || needsRunOnlyPortalRoute) &&
            TryReplanViaDynamicPortalGraph("Dynamic portal route"))
        {
            _lastPlannedSpeedRegime = ComputeSpeedRegimeCode(_lastPlayer);
            return;
        }

        var remainingSlots = GetUncollectedSlotIndices();
        var result = _activeTable.SolveSubsetFromPoi(fromPoi, remainingSlots);
        if (!result.Route.GoalReachable && fromPoi != 0)
            result = _activeTable.SolveSubsetFromPoi(0, remainingSlots);

        if (EnableDynamicSpeedRouting &&
            _hasPlayerSnapshot &&
            _activeTable.HasConditionalSprintSkips &&
            (_lastPlayer.HasSprint || (AllowAutonomousSprintInPlanning && _lastPlayer.CanUseSprint)))
        {
            var timeline = BuildActiveSpeedTimeline();
            float heading = _lastPlayer.SpeedXZ >= 0.8f
                ? MathF.Atan2(_lastPlayer.Velocity.X, _lastPlayer.Velocity.Z)
                : _lastPlayer.YawRad;

            if (_activeTable.GetOrBuildPortalGraph().TrySolveDynamicRoute(
                    _lastPlayer.Position,
                    heading,
                    remainingSlots,
                    in timeline,
                    _failedManeuvers.Count > 0 ? _failedManeuvers : null,
                    out var dynRoute,
                    out var dynSpans,
                    out double dynSolveUs,
                    preferredFirstSlot: GetCommittedNextTrophySlot()) &&
                dynRoute.GoalReachable &&
                dynRoute.Segments.Any(s => s.Maneuver is { Speed: SpeedMode.Sprint }) &&
                dynRoute.TotalEstimatedSeconds <= result.Route.TotalEstimatedSeconds - 0.85f)
            {
                _currentRoute = dynRoute;
                _currentLegSpans = dynSpans;
                _currentSegIdx = 0;
                _currentWpIdx = 0;
                _replanCount++;
                _lastSolveUs = dynSolveUs;
                _maxSolveUs = Math.Max(_maxSolveUs, dynSolveUs);
                _lastPlannedSpeedRegime = ComputeSpeedRegimeCode(_lastPlayer);
                _statusNote = $"Dynamic Sprint skip route ({dynRoute.TotalEstimatedSeconds:F2}s vs {result.Route.TotalEstimatedSeconds:F2}s, {dynSolveUs:F0}us)";
                return;
            }
        }

        _currentRoute = result.Route;
        _currentLegSpans = result.LegSpans ?? [];
        _currentSegIdx = 0;
        _currentWpIdx = 0;
        _replanCount++;
        _lastSolveUs = result.SolveMicroseconds;
        _maxSolveUs = Math.Max(_maxSolveUs, result.SolveMicroseconds);
    }

    private int GetCommittedNextTrophySlot()
    {
        if (_currentRoute == null || _currentRoute.TrophyOrder.Count == 0)
            return -1;

        for (int i = 0; i < _currentRoute.TrophyOrder.Count; i++)
        {
            int slot = _currentRoute.TrophyOrder[i];
            foreach (var t in _trophies.Values)
            {
                if (!t.Collected && t.SlotIndex == slot)
                    return slot;
            }
        }
        return -1;
    }

    private void UpdatePendingTrophyAcks(LivePlayerSnapshot player)
    {
        if (_zeroBakeContext == null)
            return;
        bool needRollbackReplan = false;
        int rolledBackSlot = -1;

        foreach (var t in _trophies.Values)
        {
            if (t.Collected)
            {
                t.PendingAckSinceSec = null;
                continue;
            }

            if (!t.PendingAckSinceSec.HasValue)
            {
                if (player.State == JumpState.Grounded &&
                    HorizontalDist(player.Position, t.Position) <= 0.28f &&
                    MathF.Abs(player.Position.Y - t.Position.Y) <= 1.35f)
                {
                    t.PendingAckSinceSec = player.TimeSec;
                }
            }
            else if ((player.TimeSec - t.PendingAckSinceSec.Value) >= AsyncTrophyAckRollbackSec)
            {
                t.PendingAckSinceSec = null;
                needRollbackReplan = true;
                rolledBackSlot = t.SlotIndex;
            }
        }

        if (needRollbackReplan)
        {
            _statusNote = $"Trophy ACK timeout (slot={rolledBackSlot}); rolling back & replanning";
            if (DeferReplanForCommittedManeuver || _inLaunchFlight || player.State != JumpState.Grounded)
            {
                _deferredAckRollbackReplanPending = true;
            }
            else if (_zeroBakeContext != null)
            {
                if (UseAsyncBackgroundReplan)
                    QueueEmergencyAsyncZeroBakeReplan("Trophy ACK timeout rollback");
                else
                    ReplanZeroBake(fromStart: false, reason: "Trophy ACK timeout rollback");
            }
            else if (_activeTable != null)
            {
                ReplanRemainingRoute(preserveProgressAnchor: _currentRoute != null);
            }
        }
    }

    private List<int> GetUncollectedSlotIndices(bool excludeActivePendingAck = true)
    {
        var list = new List<int>(_trophies.Count);
        foreach (var t in _trophies.Values)
        {
            if (t.Collected || t.SlotIndex < 0)
                continue;
            if (excludeActivePendingAck &&
                _packetTrackingSeen &&
                t.PendingAckSinceSec.HasValue &&
                (_sessionTimeSec - t.PendingAckSinceSec.Value) < AsyncTrophyAckRollbackSec)
            {
                continue;
            }
            list.Add(t.SlotIndex);
        }
        list.Sort();
        return list;
    }

    private int FindNearestDiscoveredPoiIndex(float maxHorizontalDist, float maxDeltaY)
    {
        if (_activeTable == null || !_hasPlayerSnapshot)
            return -1;

        int bestPoi = -1;
        float bestDist3D = float.MaxValue;
        Vector3 pos = _lastPlayer.Position;

        if (HorizontalDist(pos, _activeTable.StartVec) <= maxHorizontalDist &&
            MathF.Abs(pos.Y - _activeTable.StartVec.Y) <= maxDeltaY)
        {
            bestDist3D = Vector3.Distance(pos, _activeTable.StartVec);
            bestPoi = 0;
        }

        foreach (var t in _trophies.Values)
        {
            if (!t.Collected)
                continue;
            if (t.SlotIndex < 0 || t.SlotIndex >= _activeTable.Slots.Count)
                continue;
            var slot = _activeTable.Slots[t.SlotIndex];
            if (!slot.IsReachable)
                continue;

            Vector3 poiPos = slot.PositionVec;
            if (HorizontalDist(pos, poiPos) > maxHorizontalDist ||
                MathF.Abs(pos.Y - poiPos.Y) > maxDeltaY)
                continue;

            float d3 = Vector3.Distance(pos, poiPos);
            if (d3 < bestDist3D)
            {
                bestDist3D = d3;
                bestPoi = t.SlotIndex + 1;
            }
        }

        return bestPoi;
    }

    private int GetFirstLegSegmentCount()
    {
        if (_currentLegSpans.Count > 0)
            return Math.Min(_currentRoute?.Segments.Count ?? 0, _currentLegSpans[0].StartSegmentIndex + _currentLegSpans[0].SegmentCount);
        return _currentRoute?.Segments.Count ?? 0;
    }

    private void AdvanceSegmentProgress(Vector3 pos)
    {
        if (_currentRoute == null || _currentRoute.Segments.Count == 0)
            return;

        int legEndLimit = GetCurrentLegEndSegmentIndex();
        int lookaheadLimit = Math.Min(_currentRoute.Segments.Count - 1, Math.Max(_currentSegIdx + 3, legEndLimit));
        for (int s = _currentSegIdx + 1; s <= lookaheadLimit; s++)
        {
            var seg = _currentRoute.Segments[s];
            Vector3 anchor = seg.Kind == RouteSegmentKind.Walk && seg.Waypoints.Count > 0
                ? seg.Waypoints[0]
                : (seg.Maneuver?.RunwayStart ?? Vector3.Zero);
            if (anchor != Vector3.Zero &&
                HorizontalDist(pos, anchor) <= 1.25f &&
                MathF.Abs(pos.Y - anchor.Y) <= 1.50f)
            {
                _currentSegIdx = s;
                _currentWpIdx = 0;
            }
        }

        while (_currentSegIdx < _currentRoute.Segments.Count)
        {
            var seg = _currentRoute.Segments[_currentSegIdx];
            if (seg.Kind == RouteSegmentKind.Walk)
            {
                if (seg.Waypoints.Count == 0)
                {
                    if (_currentSegIdx + 1 < _currentRoute.Segments.Count)
                    {
                        _currentSegIdx++;
                        _currentWpIdx = 0;
                        continue;
                    }
                    break;
                }

                while (_currentWpIdx < seg.Waypoints.Count)
                {
                    var wp = seg.Waypoints[_currentWpIdx];
                    if (HorizontalDist(pos, wp) <= 1.35f && MathF.Abs(pos.Y - wp.Y) <= 1.50f)
                    {
                        _currentWpIdx++;
                        continue;
                    }
                    break;
                }

                if (_currentWpIdx >= seg.Waypoints.Count && _currentSegIdx + 1 < _currentRoute.Segments.Count)
                {
                    _currentSegIdx++;
                    _currentWpIdx = 0;
                    continue;
                }
                break;
            }
            else if (seg.Maneuver != null)
            {
                var landing = seg.Maneuver.LandingPoint;
                if (HorizontalDist(pos, landing) <= 1.65f &&
                    MathF.Abs(pos.Y - landing.Y) <= 1.50f &&
                    _currentSegIdx + 1 < _currentRoute.Segments.Count)
                {
                    _currentSegIdx++;
                    _currentWpIdx = 0;
                    continue;
                }
                break;
            }
            else
            {
                break;
            }
        }

        if (_currentSegIdx >= 0 && _currentSegIdx < _currentRoute.Segments.Count)
            RecordLastAttemptedManeuver(_currentRoute.Segments[_currentSegIdx]);
    }

    private void RecordLastAttemptedManeuver(RouteSegment seg)
    {
        if (seg.Kind is (RouteSegmentKind.Jump or RouteSegmentKind.DropOff) && seg.Maneuver != null)
        {
            _lastAttemptedManeuver = seg.Maneuver;
            _lastAttemptedManeuverTimeSec = _sessionTimeSec;
        }
    }

    private void RegisterPendingFallManeuverIfRecent()
    {
        if (_lastAttemptedManeuver != null && (_sessionTimeSec - _lastAttemptedManeuverTimeSec) <= 12.0f)
        {
            _failedManeuvers.RegisterFailure(
                _lastAttemptedManeuver.TakeoffPoint,
                _lastAttemptedManeuver.LandingPoint,
                FailedManeuverBlacklist.FallReason);
            _lastAttemptedManeuver = null;
        }
    }

    private void AssignZeroBakeTrophySlots(ZeroBakeCourseContext ctx)
    {
        foreach (var t in _trophies.Values)
            t.SlotIndex = -1;

        var pairs = new List<(MutableTrophyState Trophy, int Slot, float Dist)>(_trophies.Count * ctx.Scene.Trophies.Count);
        foreach (var t in _trophies.Values)
        {
            for (int s = 0; s < ctx.Scene.Trophies.Count; s++)
            {
                Vector3 sp = ctx.Scene.Trophies[s].Position;
                float dXZ = HorizontalDist(t.Position, sp);
                float dY = MathF.Abs(t.Position.Y - sp.Y);
                if (dXZ <= 2.5f && dY <= 3.5f)
                    pairs.Add((t, s, Vector3.Distance(t.Position, sp)));
            }
        }

        pairs.Sort((a, b) => a.Dist.CompareTo(b.Dist));
        var usedSlots = new HashSet<int>();
        foreach (var p in pairs)
        {
            if (p.Trophy.SlotIndex < 0 && usedSlots.Add(p.Slot))
                p.Trophy.SlotIndex = p.Slot;
        }
    }

    private UpdraftClockObservation? BuildUpdraftClockObservation()
    {
        if (_gimmickClocks.Count == 0)
            return null;

        MutableClockState? best = null;
        foreach (var c in _gimmickClocks.Values)
        {
            // Param2 1,2 drive the blue Moonspore pads, about half a period out of phase with the red launchers (3,4)
            if (_territoryId == LeapOfFaithProtocolConstants.SylphstepTerritoryId && (c.Param2 is 1u or 2u))
                continue;
            if (best == null || c.LastPulseTimeSec > best.LastPulseTimeSec)
                best = c;
        }
        return best != null ? new UpdraftClockObservation(best.LastPulseTimeSec, best.EstimatedPeriodSec) : null;
    }

    private bool CanContinueCurrentZeroBakeRouteAfterAck(int ackedSlot, bool wasPendingAck = false)
    {
        if (_currentRoute is not { GoalReachable: true, Segments.Count: > 0 } || !_hasPlayerSnapshot)
            return false;

        // Every remaining uncollected slot must still be planned in the current route order,
        // except far-downstream AOI discoveries which can refresh asynchronously without stalling.
        var remaining = GetUncollectedSlotIndices();
        int nextPlannedSlot = -1;
        for (int i = 0; i < _currentRoute.TrophyOrder.Count; i++)
        {
            if (remaining.Contains(_currentRoute.TrophyOrder[i]))
            {
                nextPlannedSlot = _currentRoute.TrophyOrder[i];
                break;
            }
        }

        Vector3 nextPlannedPos = Vector3.Zero;
        if (nextPlannedSlot >= 0)
        {
            if (_zeroBakeContext != null && nextPlannedSlot < _zeroBakeContext.Scene.Trophies.Count)
            {
                nextPlannedPos = _zeroBakeContext.Scene.Trophies[nextPlannedSlot].Position;
            }
            else
            {
                foreach (var t in _trophies.Values)
                {
                    if (!t.Collected && t.SlotIndex == nextPlannedSlot)
                    {
                        nextPlannedPos = t.Position;
                        break;
                    }
                }
            }
        }

        bool hasFarUnplannedAoiTrophy = false;
        for (int i = 0; i < remaining.Count; i++)
        {
            int remSlot = remaining[i];
            if (!_unreachableExcludedSlots.Contains(remSlot) && !_currentRoute.TrophyOrder.Contains(remSlot))
            {
                if (nextPlannedSlot < 0)
                    return false;

                MutableTrophyState? remTrophy = null;
                foreach (var t in _trophies.Values)
                {
                    if (!t.Collected && t.SlotIndex == remSlot)
                    {
                        remTrophy = t;
                        break;
                    }
                }

                float dRem = remTrophy != null ? HorizontalDist(_lastPlayer.Position, remTrophy.Position) : 0f;
                float dNext = HorizontalDist(_lastPlayer.Position, nextPlannedPos);
                if (remTrophy != null && dRem > 25.0f && dRem > dNext + 12.0f)
                    hasFarUnplannedAoiTrophy = true;
                else
                    return false;
            }
        }

        // If we know the acked slot, check it matches the expected upcoming slot or is near the player
        bool isAirborneOrCommitted = _inLaunchFlight ||
                                     DeferReplanForCommittedManeuver ||
                                     (_hasPlayerSnapshot && (_lastPlayer.OccupiedInEvent || _lastPlayer.State != JumpState.Grounded));
        if (ackedSlot >= 0)
        {
            int ackOrderIdx = _currentRoute.TrophyOrder.IndexOf(ackedSlot);
            // Every remaining slot was checked above, so the counts need not match: another trophy may also be awaiting
            // its ACK (fewer remaining than planned) or an unreachable slot may be excluded (more remaining than planned).
            bool alreadyExcludedByPendingAck = ackOrderIdx < 0 && wasPendingAck;
            if (!alreadyExcludedByPendingAck)
            {
                bool hasEarlierUncollected = false;
                if (ackOrderIdx > 0)
                {
                    for (int i = 0; i < ackOrderIdx; i++)
                    {
                        if (remaining.Contains(_currentRoute.TrophyOrder[i]))
                        {
                            hasEarlierUncollected = true;
                            break;
                        }
                    }
                }
                if (ackOrderIdx < 0 || hasEarlierUncollected)
                {
                    if (isAirborneOrCommitted)
                    {
                        _deferredDiscoveryReplanPending = true;
                        return true;
                    }
                    return false;
                }
            }
        }

        if (isAirborneOrCommitted)
        {
            if (hasFarUnplannedAoiTrophy && _zeroBakeContext != null)
                QueueAsyncZeroBakeReplan("Trophy ACK (+AOI sync)", applyHorizonLock: true);
            return true;
        }

        // Verify player is still close to the active route window (previous, current, or next 5 segments)
        int endSeg = Math.Min(_currentRoute.Segments.Count, _currentSegIdx + 6);
        int startSeg = Math.Clamp(_currentSegIdx - 1, 0, Math.Max(0, _currentRoute.Segments.Count - 1));
        for (int s = startSeg; s < endSeg; s++)
        {
            var seg = _currentRoute.Segments[s];
            if (DistanceToSegment(seg, _lastPlayer.Position) <= 4.5f)
            {
                if (hasFarUnplannedAoiTrophy && _zeroBakeContext != null)
                    QueueAsyncZeroBakeReplan("Trophy ACK (+AOI sync)", applyHorizonLock: true);
                return true;
            }
            if (seg.Kind == RouteSegmentKind.Updraft &&
                seg.Maneuver != null &&
                (Vector3.Distance(_lastPlayer.Position, seg.Maneuver.RunwayStart) <= 4.5f ||
                 Vector3.Distance(_lastPlayer.Position, seg.Maneuver.LandingPoint) <= 4.5f))
            {
                if (hasFarUnplannedAoiTrophy && _zeroBakeContext != null)
                    QueueAsyncZeroBakeReplan("Trophy ACK (+AOI sync)", applyHorizonLock: true);
                return true;
            }
        }
        return false;
    }

    private readonly record struct HorizonPrefixPlan(
        List<RouteSegment> PrefixSegments,
        Vector3 PrefixEndPos,
        float PrefixTotalSec,
        float RemainingToTNextSec,
        int CommittedSlot);

    private readonly record struct HorizonLockSolveOutcome(
        ZeroBakeSolveReport Report,
        bool IsHorizonSpliced,
        int PrefixSegmentCount,
        int CommittedSlot,
        PlannedRoute? TailRoute,
        bool GlobalOverrodeLock,
        float SavingSec);

    private static float ComputePolylineLengthXZ(IReadOnlyList<Vector3> pts, int startIdx = 0)
    {
        float len = 0f;
        for (int i = Math.Max(0, startIdx); i + 1 < pts.Count; i++)
            len += HorizontalDist(pts[i], pts[i + 1]);
        return len;
    }

    private static PlayerSpeedTimeline ProjectSpeedTimelineForward(in PlayerSpeedTimeline timeline, float deltaSec)
    {
        float d = MathF.Max(0f, deltaSec);
        bool hasJog = timeline.HasJog;
        bool hasSprint = timeline.HasSprint;
        float sprintRem = timeline.SprintRemainingSec;
        bool canUseSprint = timeline.CanUseSprint;
        float cdRem = timeline.SprintCooldownRemainingSec;
        bool hasMoon = timeline.HasMoonspore;
        float moonRem = timeline.MoonsporeRemainingSec;

        if (hasMoon)
        {
            moonRem -= d;
            if (moonRem <= 0f)
            {
                hasMoon = false;
                moonRem = 0f;
            }
        }

        if (hasSprint && d > 0f)
        {
            if (sprintRem > 0f && d >= sprintRem)
            {
                hasSprint = false;
                sprintRem = 0f;
                hasJog = true;
            }
            else if (sprintRem > 0f)
            {
                sprintRem -= d;
            }
        }

        if (hasSprint)
        {
            cdRem = MathF.Max(0f, cdRem - d);
            canUseSprint = false;
        }
        else if (cdRem > 0f)
        {
            cdRem = MathF.Max(0f, cdRem - d);
            if (cdRem <= 0.01f)
                canUseSprint = true;
        }

        return new PlayerSpeedTimeline(
            hasJog,
            hasSprint,
            sprintRem,
            canUseSprint,
            cdRem,
            hasMoon,
            moonRem,
            timeline.AllowAutonomousSprint);
    }

    private static bool TryBuildHorizonPrefix(
        ZeroBakeCourseContext ctx,
        PlannedRoute currentRoute,
        int curSegIdx,
        int curWpIdx,
        Vector3 originPos,
        IReadOnlyList<int> remaining,
        out HorizonPrefixPlan prefix)
    {
        prefix = default;
        if (remaining.Count < 2 || currentRoute is not { GoalReachable: true, Segments.Count: > 0 })
            return false;

        int committedSlot = -1;
        for (int i = 0; i < currentRoute.TrophyOrder.Count; i++)
        {
            int slot = currentRoute.TrophyOrder[i];
            if (slot >= 0 && slot < ctx.Scene.Trophies.Count && remaining.Contains(slot))
            {
                committedSlot = slot;
                break;
            }
        }
        if (committedSlot < 0)
            return false;

        Vector3 targetPos = ctx.Scene.Trophies[committedSlot].Position;
        int startSeg = Math.Clamp(curSegIdx, 0, currentRoute.Segments.Count - 1);
        int tSegIdx = -1;
        int hitWpIdx = -1;
        Vector3 chordHitPt = default;
        bool isChordHit = false;

        for (int s = startSeg; s < currentRoute.Segments.Count; s++)
        {
            var seg = currentRoute.Segments[s];
            if (seg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost && seg.Waypoints.Count > 0)
            {
                int startWp = s == startSeg ? Math.Clamp(curWpIdx, 0, seg.Waypoints.Count - 1) : 0;
                for (int wi = startWp; wi < seg.Waypoints.Count; wi++)
                {
                    Vector3 wp = seg.Waypoints[wi];
                    if (HorizontalDist(wp, targetPos) <= 0.85f && MathF.Abs(wp.Y - targetPos.Y) <= 1.80f)
                    {
                        tSegIdx = s;
                        hitWpIdx = wi;
                        break;
                    }
                }
                if (tSegIdx >= 0)
                    break;

                for (int wi = startWp; wi + 1 < seg.Waypoints.Count; wi++)
                {
                    Vector3 cp = ClosestPointOnSegment(targetPos, seg.Waypoints[wi], seg.Waypoints[wi + 1]);
                    if (HorizontalDist(cp, targetPos) <= 0.85f && MathF.Abs(cp.Y - targetPos.Y) <= 1.80f)
                    {
                        tSegIdx = s;
                        hitWpIdx = wi;
                        chordHitPt = cp;
                        isChordHit = true;
                        break;
                    }
                }
                if (tSegIdx >= 0)
                    break;
            }
            else if (seg.Maneuver != null)
            {
                Vector3 lp = seg.Maneuver.LandingPoint;
                if (HorizontalDist(lp, targetPos) <= 0.85f && MathF.Abs(lp.Y - targetPos.Y) <= 1.80f)
                {
                    tSegIdx = s;
                    hitWpIdx = -1;
                    break;
                }
            }
        }

        if (tSegIdx < 0)
            return false;

        var prefixSegments = new List<RouteSegment>(tSegIdx + 1);
        for (int s = 0; s < tSegIdx; s++)
            prefixSegments.Add(currentRoute.Segments[s]);

        var hitSeg = currentRoute.Segments[tSegIdx];
        Vector3 prefixEndPos;
        if (hitWpIdx >= 0)
        {
            if (!isChordHit && hitWpIdx == hitSeg.Waypoints.Count - 1)
            {
                prefixSegments.Add(hitSeg);
                prefixEndPos = hitSeg.Waypoints[^1];
            }
            else
            {
                var trimmedWps = new List<Vector3>(hitWpIdx + (isChordHit ? 2 : 1));
                for (int wi = 0; wi <= hitWpIdx; wi++)
                    trimmedWps.Add(hitSeg.Waypoints[wi]);
                if (isChordHit && HorizontalDist(trimmedWps[^1], chordHitPt) > 0.02f)
                    trimmedWps.Add(chordHitPt);

                float fullLen = ComputePolylineLengthXZ(hitSeg.Waypoints);
                float trimLen = ComputePolylineLengthXZ(trimmedWps);
                float estSec = fullLen > 1e-4f
                    ? hitSeg.EstimatedSeconds * Math.Clamp(trimLen / fullLen, 0f, 1f)
                    : hitSeg.EstimatedSeconds;
                prefixSegments.Add(new RouteSegment
                {
                    Kind = hitSeg.Kind,
                    Waypoints = trimmedWps,
                    Maneuver = hitSeg.Maneuver,
                    EstimatedSeconds = estSec
                });
                prefixEndPos = trimmedWps[^1];
            }
        }
        else
        {
            prefixSegments.Add(hitSeg);
            prefixEndPos = hitSeg.Maneuver!.LandingPoint;
        }

        float prefixTotalSec = 0f;
        float remToTNextSec = 0f;
        for (int s = 0; s < prefixSegments.Count; s++)
        {
            var seg = prefixSegments[s];
            prefixTotalSec += seg.EstimatedSeconds;
            if (s < startSeg)
                continue;

            if (s == startSeg && seg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost && seg.Waypoints.Count >= 2)
            {
                float fullLen = ComputePolylineLengthXZ(seg.Waypoints);
                if (fullLen > 1e-4f)
                {
                    int wpIdx = Math.Clamp(curWpIdx, 0, seg.Waypoints.Count - 1);
                    float remLen = ComputePolylineLengthXZ(seg.Waypoints, wpIdx);
                    float dToWp = HorizontalDist(originPos, seg.Waypoints[wpIdx]);
                    if (dToWp <= 5.0f)
                        remLen += dToWp;
                    remToTNextSec += seg.EstimatedSeconds * Math.Clamp(remLen / fullLen, 0f, 1f);
                }
                else
                {
                    remToTNextSec += seg.EstimatedSeconds;
                }
            }
            else
            {
                remToTNextSec += seg.EstimatedSeconds;
            }
        }

        prefix = new HorizonPrefixPlan(
            prefixSegments,
            prefixEndPos,
            prefixTotalSec,
            MathF.Max(0f, remToTNextSec),
            committedSlot);
        return true;
    }

    private bool HasAnyCollectedTrophy()
    {
        foreach (var t in _trophies.Values)
        {
            if (t.Collected)
                return true;
        }
        return false;
    }

    private bool ShouldSolveEmergencyFromCourseStart()
    {
        if (IsPreCourseOffSurfaceOrEntryFlight())
            return true;

        var ctx = _zeroBakeContext;
        if (ctx == null || !_hasPlayerSnapshot)
            return false;

        Vector3 startRef = ctx.Scene.StartPosition;
        Vector3 respawnRef = GetCourseRespawnPosition();
        if (Vector3.Distance(_lastPlayer.Position, startRef) <= 4.5f ||
            Vector3.Distance(_lastPlayer.Position, respawnRef) <= 4.5f)
        {
            return true;
        }

        float floorRefY = MathF.Min(startRef.Y, respawnRef.Y);
        if (_lastPlayer.Position.Y < floorRefY - 6.0f &&
            ctx.Surface.FindNearestNode(_lastPlayer.Position, maxRadiusXZ: 4.5f, maxDeltaY: 4.5f) < 0)
        {
            return true;
        }

        return false;
    }

    private bool IsPreCourseOffSurfaceOrEntryFlight()
    {
        var ctx = _zeroBakeContext;
        if (ctx == null)
            return false;
        if (!_hasPlayerSnapshot)
            return true;
        if (_lastAttemptedManeuver != null || HasAnyCollectedTrophy())
            return false;

        if (LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(_territoryId, _lastPlayer.Position, _observedEntryPadPos, out _) &&
            ctx.Surface.FindNearestNode(_lastPlayer.Position, maxRadiusXZ: 4.5f, maxDeltaY: 4.5f) < 0)
        {
            return true;
        }

        if (_inLaunchFlight &&
            _currentSegIdx <= 1 &&
            Vector3.Distance(_lastPlayer.Position, ctx.Scene.StartPosition) > 4.5f &&
            ctx.Surface.FindNearestNode(_lastPlayer.Position, maxRadiusXZ: 4.5f, maxDeltaY: 4.5f) < 0)
        {
            return true;
        }

        return false;
    }

    private static bool RouteCoversExactly(PlannedRoute route, List<int> remainingSlots)
    {
        if (route.TrophyOrder.Count != remainingSlots.Count)
            return false;
        for (int i = 0; i < remainingSlots.Count; i++)
        {
            if (!route.TrophyOrder.Contains(remainingSlots[i]))
                return false;
        }
        return true;
    }

    private static bool RouteCoversAllRemainingFromSubset(
        PlannedRoute route,
        List<int> solvedSubset,
        List<int> currentRemaining)
    {
        for (int i = 0; i < solvedSubset.Count; i++)
        {
            int slot = solvedSubset[i];
            if (currentRemaining.Contains(slot) && !route.TrophyOrder.Contains(slot))
                return false;
        }
        return route.TrophyOrder.Count > 0 || currentRemaining.Count == 0;
    }

    private bool IsNearStartOrRespawn(ZeroBakeCourseContext ctx, Vector3 pos)
    {
        Vector3 startPos = ctx.Scene.StartPosition;
        Vector3 respawnPos = GetCourseRespawnPosition();
        return (HorizontalDist(pos, startPos) <= 5.0f && MathF.Abs(pos.Y - startPos.Y) <= 3.0f) ||
               (HorizontalDist(pos, respawnPos) <= 5.0f && MathF.Abs(pos.Y - respawnPos.Y) <= 3.0f);
    }

    private ZeroBakeSolveReport TrySolveReachableSubsetFallback(
        ZeroBakeCourseContext ctx,
        Vector3 originPos,
        List<int> remaining,
        in PlayerSpeedTimeline timeline,
        UpdraftClockObservation? updraftObs,
        FailedManeuverBlacklist? bl,
        float sessionSec,
        double budgetMs,
        DtScenarioProfile dtProf,
        ZeroBakeSolveReport failedReport,
        out bool isPartialSubset,
        out List<int> solvedSlots,
        Func<bool>? isCancelled = null)
    {
        isPartialSubset = false;
        solvedSlots = remaining;

        if (IsNearStartOrRespawn(ctx, originPos))
        {
            Vector3 fallbackOrigin = GetCourseRespawnPosition();
            var startReport = ZeroBakeTourSolver.Solve(
                ctx, fallbackOrigin, remaining, in timeline, updraftObs, bl, sessionSec,
                solveBudgetMs: budgetMs, dtProfile: dtProf);
            if (!startReport.Route.GoalReachable && bl != null && isCancelled?.Invoke() != true)
            {
                startReport = ZeroBakeTourSolver.Solve(
                    ctx, fallbackOrigin, remaining, in timeline, updraftObs, externalBlacklist: null, sessionSec,
                    solveBudgetMs: budgetMs, dtProfile: dtProf);
            }
            if (!startReport.Route.GoalReachable && fallbackOrigin != ctx.Scene.StartPosition && isCancelled?.Invoke() != true)
            {
                startReport = ZeroBakeTourSolver.Solve(
                    ctx, ctx.Scene.StartPosition, remaining, in timeline, updraftObs, externalBlacklist: null, sessionSec,
                    solveBudgetMs: budgetMs, dtProfile: dtProf);
            }
            return startReport;
        }

        // Mid-course (far from start/respawn): NEVER fall back to StartPosition!
        // Solve the reachable downstream subset instead so AutoPilot keeps driving cleanly.
        var subset = failedReport.Route.ReachableTrophyIndices;
        if (subset.Count > 0 && subset.Count < remaining.Count && isCancelled?.Invoke() != true)
        {
            var subsetList = new List<int>(subset);
            double subBudget = Math.Min(1500.0, budgetMs);
            var subReport = ZeroBakeTourSolver.Solve(
                ctx, originPos, subsetList, in timeline, updraftObs, bl, sessionSec,
                solveBudgetMs: subBudget, dtProfile: dtProf);
            if (!subReport.Route.GoalReachable && bl != null && isCancelled?.Invoke() != true)
            {
                subReport = ZeroBakeTourSolver.Solve(
                    ctx, originPos, subsetList, in timeline, updraftObs, externalBlacklist: null, sessionSec,
                    solveBudgetMs: subBudget, dtProfile: dtProf);
            }
            if (subReport.Route.GoalReachable && subReport.Route.Segments.Count > 0)
            {
                isPartialSubset = true;
                solvedSlots = subsetList;
                return subReport;
            }
        }

        return failedReport;
    }

    private HorizonLockSolveOutcome SolveZeroBakeWithOptionalHorizonLock(
        ZeroBakeCourseContext ctx,
        Vector3 originPos,
        IReadOnlyList<int> remaining,
        in PlayerSpeedTimeline timeline,
        UpdraftClockObservation? updraftObs,
        FailedManeuverBlacklist? bl,
        float sessionSec,
        double budgetMs,
        DtScenarioProfile dtProf,
        bool applyHorizonLock,
        PlannedRoute? currentRouteSnapshot,
        int curSegIdx,
        int curWpIdx,
        Func<bool>? isCancelled = null)
    {
        HorizonPrefixPlan prefix = default;
        bool hasPrefix = applyHorizonLock &&
                         EnableHorizonLock &&
                         currentRouteSnapshot != null &&
                         TryBuildHorizonPrefix(ctx, currentRouteSnapshot, curSegIdx, curWpIdx, originPos, remaining, out prefix);

        if (!hasPrefix)
        {
            ZeroBakeSolveReport plainReport;
            lock (_zeroBakeSolveLock)
            {
                if (isCancelled?.Invoke() == true)
                {
                    return new HorizonLockSolveOutcome(
                        new ZeroBakeSolveReport(new PlannedRoute { GoalReachable = false }, 0, 0, 0, 0, 0),
                        IsHorizonSpliced: false, PrefixSegmentCount: 0, CommittedSlot: -1, TailRoute: null, GlobalOverrodeLock: false, SavingSec: 0f);
                }
                plainReport = ZeroBakeTourSolver.Solve(
                    ctx, originPos, remaining, in timeline, updraftObs, bl, sessionSec,
                    solveBudgetMs: budgetMs, dtProfile: dtProf);
            }
            return new HorizonLockSolveOutcome(
                plainReport,
                IsHorizonSpliced: false,
                PrefixSegmentCount: 0,
                CommittedSlot: -1,
                TailRoute: null,
                GlobalOverrodeLock: false,
                SavingSec: 0f);
        }

        var tailSlots = new List<int>(remaining.Count - 1);
        for (int i = 0; i < remaining.Count; i++)
        {
            if (remaining[i] != prefix.CommittedSlot)
                tailSlots.Add(remaining[i]);
        }
        var tailTimeline = ProjectSpeedTimelineForward(in timeline, prefix.RemainingToTNextSec + 0.45f);

        ZeroBakeSolveReport tailReport;
        ZeroBakeSolveReport globalReport;
        lock (_zeroBakeSolveLock)
        {
            if (isCancelled?.Invoke() == true)
            {
                return new HorizonLockSolveOutcome(
                    new ZeroBakeSolveReport(new PlannedRoute { GoalReachable = false }, 0, 0, 0, 0, 0),
                    IsHorizonSpliced: false, PrefixSegmentCount: 0, CommittedSlot: -1, TailRoute: null, GlobalOverrodeLock: false, SavingSec: 0f);
            }
            tailReport = ZeroBakeTourSolver.Solve(
                ctx, prefix.PrefixEndPos, tailSlots, in tailTimeline, updraftObs, bl, sessionSec + prefix.RemainingToTNextSec,
                solveBudgetMs: budgetMs, dtProfile: dtProf);
            if (isCancelled?.Invoke() == true)
            {
                return new HorizonLockSolveOutcome(
                    new ZeroBakeSolveReport(new PlannedRoute { GoalReachable = false }, tailReport.TotalSolveMs, tailReport.LazyPasses, tailReport.VerifiedPortalCount, tailReport.RejectedPortalCount, tailReport.PlannedSprintActivations),
                    IsHorizonSpliced: false, PrefixSegmentCount: 0, CommittedSlot: -1, TailRoute: null, GlobalOverrodeLock: false, SavingSec: 0f);
            }
            globalReport = ZeroBakeTourSolver.Solve(
                ctx, originPos, remaining, in timeline, updraftObs, bl, sessionSec,
                solveBudgetMs: budgetMs, dtProfile: dtProf);
        }

        float splicedRemainingSec = prefix.RemainingToTNextSec + tailReport.Route.TotalEstimatedSeconds;
        float savingSec = globalReport.Route.GoalReachable && tailReport.Route.GoalReachable
            ? splicedRemainingSec - globalReport.Route.TotalEstimatedSeconds
            : 0f;
        bool earlyOrNewDiscovery = !HasAnyCollectedTrophy() ||
                                   (currentRouteSnapshot != null && remaining.Count > currentRouteSnapshot.TrophyOrder.Count);
        float effectiveOverrideSec = (earlyOrNewDiscovery && prefix.RemainingToTNextSec >= 2.0f)
            ? MathF.Min(HorizonLockOverrideSavingSec, 1.15f)
            : HorizonLockOverrideSavingSec;
        bool globalOverrides = !tailReport.Route.GoalReachable ||
                               (globalReport.Route.GoalReachable && savingSec >= effectiveOverrideSec);

        if (!globalOverrides && tailReport.Route.GoalReachable)
        {
            var splicedSegments = new List<RouteSegment>(prefix.PrefixSegments.Count + tailReport.Route.Segments.Count);
            splicedSegments.AddRange(prefix.PrefixSegments);
            splicedSegments.AddRange(tailReport.Route.Segments);

            var splicedOrder = new List<int>(1 + tailReport.Route.TrophyOrder.Count) { prefix.CommittedSlot };
            for (int i = 0; i < tailReport.Route.TrophyOrder.Count; i++)
            {
                int s = tailReport.Route.TrophyOrder[i];
                if (s != prefix.CommittedSlot && !splicedOrder.Contains(s))
                    splicedOrder.Add(s);
            }

            var splicedReachable = new List<int>(1 + tailReport.Route.ReachableTrophyIndices.Count) { prefix.CommittedSlot };
            for (int i = 0; i < tailReport.Route.ReachableTrophyIndices.Count; i++)
            {
                int s = tailReport.Route.ReachableTrophyIndices[i];
                if (s != prefix.CommittedSlot && !splicedReachable.Contains(s))
                    splicedReachable.Add(s);
            }

            var splicedRoute = new PlannedRoute
            {
                GoalReachable = tailReport.Route.GoalReachable,
                TrophyOrder = splicedOrder,
                ReachableTrophyIndices = splicedReachable,
                Diagnostics = tailReport.Route.Diagnostics,
                Segments = splicedSegments,
                TotalEstimatedSeconds = prefix.PrefixTotalSec + tailReport.Route.TotalEstimatedSeconds
            };

            var splicedReport = new ZeroBakeSolveReport(
                splicedRoute,
                tailReport.TotalSolveMs + globalReport.TotalSolveMs,
                tailReport.LazyPasses + globalReport.LazyPasses,
                tailReport.VerifiedPortalCount + globalReport.VerifiedPortalCount,
                tailReport.RejectedPortalCount + globalReport.RejectedPortalCount,
                tailReport.PlannedSprintActivations + globalReport.PlannedSprintActivations);

            return new HorizonLockSolveOutcome(
                splicedReport,
                IsHorizonSpliced: true,
                PrefixSegmentCount: prefix.PrefixSegments.Count,
                CommittedSlot: prefix.CommittedSlot,
                TailRoute: tailReport.Route,
                GlobalOverrodeLock: false,
                SavingSec: savingSec);
        }

        var combinedGlobalReport = globalReport with
        {
            TotalSolveMs = tailReport.TotalSolveMs + globalReport.TotalSolveMs,
            LazyPasses = tailReport.LazyPasses + globalReport.LazyPasses,
            VerifiedPortalCount = tailReport.VerifiedPortalCount + globalReport.VerifiedPortalCount,
            RejectedPortalCount = tailReport.RejectedPortalCount + globalReport.RejectedPortalCount,
            PlannedSprintActivations = tailReport.PlannedSprintActivations + globalReport.PlannedSprintActivations
        };
        return new HorizonLockSolveOutcome(
            combinedGlobalReport,
            IsHorizonSpliced: false,
            PrefixSegmentCount: 0,
            CommittedSlot: -1,
            TailRoute: null,
            GlobalOverrodeLock: true,
            SavingSec: savingSec);
    }

    private void QueueAsyncZeroBakeReplan(string reason, bool applyHorizonLock = false)
    {
        var ctx = _zeroBakeContext;
        if (ctx == null)
            return;

        if (!UseAsyncBackgroundReplan)
        {
            ReplanZeroBake(fromStart: IsPreCourseOffSurfaceOrEntryFlight(), reason: reason, applyHorizonLock: applyHorizonLock);
            return;
        }

        if (_currentRoute is not { GoalReachable: true, Segments.Count: > 0 })
        {
            QueueEmergencyAsyncZeroBakeReplan(reason, fromStart: IsPreCourseOffSurfaceOrEntryFlight());
            return;
        }

        AssignZeroBakeTrophySlots(ctx);
        if (Interlocked.CompareExchange(ref _asyncReplanInFlight, 1, 0) != 0)
        {
            _asyncReplanFollowUpNeeded = true;
            _asyncReplanFollowUpApplyHorizonLock |= applyHorizonLock;
            return;
        }

        _asyncReplanFollowUpNeeded = false;
        _asyncReplanFollowUpApplyHorizonLock = false;
        int gen = Interlocked.Increment(ref _asyncReplanGeneration);
        uint territoryId = _territoryId;
        bool solveFromStart = IsPreCourseOffSurfaceOrEntryFlight();
        Vector3 originPos = solveFromStart ? ctx.Scene.StartPosition : _lastPlayer.Position;
        bool effectiveHorizonLock = applyHorizonLock && !solveFromStart;
        var remaining = GetUncollectedSlotIndices();
        var timeline = BuildActiveSpeedTimeline();
        var updraftObs = BuildUpdraftClockObservation();
        FailedManeuverBlacklist? blClone = _failedManeuvers.Count > 0 ? _failedManeuvers.Clone() : null;
        float sessionSec = _sessionTimeSec;
        DtScenarioProfile dtProf = DtProfile;
        double budgetMs = LiveAsyncReplanBudgetMs;
        PlannedRoute? routeSnapshot = _currentRoute;
        int curSegSnapshot = _currentSegIdx;
        int curWpSnapshot = _currentWpIdx;

        Task.Run(() =>
        {
            using var _bg = ZeroBakeExecutionContext.EnterLiveBackgroundScope();
            try
            {
                bool IsCancelled() => gen != Volatile.Read(ref _asyncReplanGeneration);
                var outcome = SolveZeroBakeWithOptionalHorizonLock(
                    ctx,
                    originPos,
                    remaining,
                    in timeline,
                    updraftObs,
                    blClone,
                    sessionSec,
                    budgetMs,
                    dtProf,
                    effectiveHorizonLock,
                    routeSnapshot,
                    curSegSnapshot,
                    curWpSnapshot,
                    IsCancelled);

                if (IsCancelled())
                    return;

                bool isPartialSubset = false;
                List<int> solvedSlots = remaining;
                ZeroBakeSolveReport finalReport = outcome.Report;
                if (!finalReport.Route.GoalReachable && !solveFromStart)
                {
                    lock (_zeroBakeSolveLock)
                    {
                        if (IsCancelled())
                            return;
                        finalReport = TrySolveReachableSubsetFallback(
                            ctx, originPos, remaining, in timeline, updraftObs, blClone, sessionSec, budgetMs, dtProf,
                            finalReport, out isPartialSubset, out solvedSlots, IsCancelled);
                    }
                    if (IsCancelled())
                        return;
                }

                string taggedReason = isPartialSubset
                    ? $"{reason} [partial {solvedSlots.Count}/{remaining.Count}]"
                    : (outcome.IsHorizonSpliced
                        ? $"{reason} [hlock]"
                        : (outcome.GlobalOverrodeLock ? $"{reason} [hlock-override -{outcome.SavingSec:F1}s]" : reason));

                Volatile.Write(ref _pendingAsyncReplan, new PendingAsyncReplanResult(
                    gen,
                    territoryId,
                    originPos,
                    solvedSlots,
                    finalReport,
                    taggedReason,
                    IsEmergency: false,
                    IsHorizonSpliced: !isPartialSubset && outcome.IsHorizonSpliced,
                    PrefixSegmentCount: isPartialSubset ? 0 : outcome.PrefixSegmentCount,
                    CommittedSlot: isPartialSubset ? -1 : outcome.CommittedSlot,
                    TailRoute: isPartialSubset ? null : outcome.TailRoute,
                    ApplyHorizonLock: effectiveHorizonLock,
                    SolvedFromCourseStart: solveFromStart,
                    IsPartialSubset: isPartialSubset));
            }
            catch
            {
                // Keep active route untouched on transient background solve error.
            }
            finally
            {
                Volatile.Write(ref _asyncReplanInFlight, 0);
            }
        });
    }

    private void QueueEmergencyAsyncZeroBakeReplan(string reason, bool fromStart = false)
    {
        var ctx = _zeroBakeContext;
        if (ctx == null)
            return;

        _deferredDiscoveryReplanPending = false;
        _deferredAckRollbackReplanPending = false;
        bool solveFromStart = fromStart || ShouldSolveEmergencyFromCourseStart();
        if (!UseAsyncBackgroundReplan)
        {
            ReplanZeroBake(fromStart: solveFromStart, reason: reason, applyHorizonLock: false);
            return;
        }

        if (_hasPlayerSnapshot)
        {
            _activeProfile = (_lastPlayer.HasJog || _lastPlayer.HasSprint || _lastPlayer.HasMoonspore)
                ? MovementProfile.Jog
                : MovementProfile.Run;
        }
        AssignZeroBakeTrophySlots(ctx);

        int gen = Interlocked.Increment(ref _asyncReplanGeneration);
        Interlocked.Exchange(ref _pendingAsyncReplan, null);
        _asyncReplanFollowUpNeeded = false;
        _asyncReplanFollowUpApplyHorizonLock = false;
        Volatile.Write(ref _emergencyAsyncSolvedFromStart, solveFromStart ? 1 : 0);
        Volatile.Write(ref _emergencyAsyncReplanInFlight, 1);

        uint territoryId = _territoryId;
        Vector3 originPos = solveFromStart
            ? (IsPreCourseOffSurfaceOrEntryFlight() ? ctx.Scene.StartPosition : GetCourseRespawnPosition())
            : _lastPlayer.Position;
        var remaining = GetUncollectedSlotIndices();
        var timeline = BuildActiveSpeedTimeline();
        var updraftObs = BuildUpdraftClockObservation();
        FailedManeuverBlacklist? blClone = _failedManeuvers.Count > 0 ? _failedManeuvers.Clone() : null;
        float sessionSec = _sessionTimeSec;
        DtScenarioProfile dtProf = DtProfile;
        double budgetMs = LiveAsyncReplanBudgetMs;
        _statusNote = $"{reason} (async)...";

        Task.Run(() =>
        {
            using var _bg = ZeroBakeExecutionContext.EnterLiveBackgroundScope();
            try
            {
                ZeroBakeSolveReport report;
                bool isPartialSubset = false;
                List<int> solvedSlots = remaining;
                bool IsCancelled() => gen != Volatile.Read(ref _asyncReplanGeneration);
                lock (_zeroBakeSolveLock)
                {
                    if (IsCancelled())
                        return;

                    report = ZeroBakeTourSolver.Solve(
                        ctx, originPos, remaining, in timeline, updraftObs, blClone, sessionSec,
                        solveBudgetMs: budgetMs, dtProfile: dtProf);

                    if (!report.Route.GoalReachable && blClone != null && blClone.Count > 0)
                    {
                        if (IsCancelled())
                            return;
                        int countBeforeSoftClear = blClone.Count;
                        blClone.RemoveSoftExecutionFailures();
                        if (blClone.Count == 0)
                        {
                            blClone = null;
                            report = ZeroBakeTourSolver.Solve(
                                ctx, originPos, remaining, in timeline, updraftObs, externalBlacklist: null, sessionSec,
                                solveBudgetMs: budgetMs, dtProfile: dtProf);
                        }
                        else if (blClone.Count < countBeforeSoftClear)
                        {
                            report = ZeroBakeTourSolver.Solve(
                                ctx, originPos, remaining, in timeline, updraftObs, blClone, sessionSec,
                                solveBudgetMs: budgetMs, dtProfile: dtProf);
                        }
                    }

                    if (!report.Route.GoalReachable && blClone != null)
                    {
                        if (IsCancelled())
                            return;
                        report = ZeroBakeTourSolver.Solve(
                            ctx, originPos, remaining, in timeline, updraftObs, externalBlacklist: null, sessionSec,
                            solveBudgetMs: budgetMs, dtProfile: dtProf);
                    }

                    if (!report.Route.GoalReachable && !solveFromStart)
                    {
                        if (IsCancelled())
                            return;
                        report = TrySolveReachableSubsetFallback(
                            ctx, originPos, remaining, in timeline, updraftObs, blClone, sessionSec, budgetMs, dtProf,
                            report, out isPartialSubset, out solvedSlots, IsCancelled);
                    }
                }

                if (gen == Volatile.Read(ref _asyncReplanGeneration))
                {
                    Volatile.Write(ref _pendingAsyncReplan, new PendingAsyncReplanResult(
                        gen, territoryId, originPos, solvedSlots, report, reason,
                        IsEmergency: true,
                        SolvedFromCourseStart: solveFromStart,
                        IsPartialSubset: isPartialSubset));
                }
                else
                {
                    Volatile.Write(ref _emergencyAsyncReplanInFlight, 0);
                    Volatile.Write(ref _emergencyAsyncSolvedFromStart, 0);
                }
            }
            catch
            {
                if (gen == Volatile.Read(ref _asyncReplanGeneration))
                {
                    Volatile.Write(ref _emergencyAsyncReplanInFlight, 0);
                    Volatile.Write(ref _emergencyAsyncSolvedFromStart, 0);
                }
            }
        });
    }

    private void TryConsumePendingAsyncReplan(LivePlayerSnapshot player)
    {
        var res = Interlocked.Exchange(ref _pendingAsyncReplan, null);
        if (res == null)
            return;

        bool preCourseBindAtStart = res.SolvedFromCourseStart && IsPreCourseOffSurfaceOrEntryFlight() && _zeroBakeContext != null;
        Vector3 respawnPos = _zeroBakeContext != null ? GetCourseRespawnPosition() : Vector3.Zero;
        bool abyssPendingRespawnBind = res.SolvedFromCourseStart &&
                                       _zeroBakeContext != null &&
                                       Vector3.Distance(res.SolvedOriginPos, respawnPos) <= 1.0f &&
                                       player.Position.Y < respawnPos.Y - 6.0f;
        Vector3 bindRefPos = preCourseBindAtStart
            ? _zeroBakeContext!.Scene.StartPosition
            : (abyssPendingRespawnBind ? respawnPos : player.Position);

        if (res.IsEmergency)
        {
            Volatile.Write(ref _emergencyAsyncReplanInFlight, 0);
            Volatile.Write(ref _emergencyAsyncSolvedFromStart, 0);
            if (res.Generation != Volatile.Read(ref _asyncReplanGeneration) ||
                res.TerritoryId != _territoryId)
            {
                return;
            }

            if (res.Report.Route is { GoalReachable: true, Segments.Count: > 0 })
            {
                int eBindSeg = FindNearestSegmentEntryIndex(
                    res.Report.Route.Segments,
                    bindRefPos,
                    Math.Min(6, res.Report.Route.Segments.Count),
                    out float eBindDist,
                    maxDeltaY: 1.45f);
                bool canBindNearPlayer = res.SolvedFromCourseStart ||
                                         (eBindSeg >= 0 && eBindDist <= 4.5f) ||
                                         (FindNearestSegmentEntryIndex(res.Report.Route.Segments, bindRefPos, 1, out float seg0Dist, maxDeltaY: 2.5f) >= 0 && seg0Dist <= 5.0f);
                if (canBindNearPlayer)
                {
                    if (eBindSeg < 0 || eBindDist > 4.5f)
                        eBindSeg = 0;
                    _currentRoute = res.Report.Route;
                    _currentLegSpans = [];
                    _currentSegIdx = eBindSeg;
                    _currentWpIdx = FindNearestWaypointIndex(res.Report.Route.Segments[eBindSeg], bindRefPos);
                    _unreachableExcludedSlots.Clear();
                    if (res.IsPartialSubset)
                    {
                        var curRem = GetUncollectedSlotIndices();
                        for (int i = 0; i < curRem.Count; i++)
                        {
                            if (!res.Report.Route.TrophyOrder.Contains(curRem[i]))
                                _unreachableExcludedSlots.Add(curRem[i]);
                        }
                    }
                    _replanCount++;
                    _lastSolveUs = res.Report.TotalSolveMs * 1000.0;
                    _maxSolveUs = Math.Max(_maxSolveUs, _lastSolveUs);
                    _lastPlannedSpeedRegime = ComputeSpeedRegimeCode(player);
                    string partialTag = res.IsPartialSubset ? $" [partial {res.SolvedRemainingSlots.Count}/{GetUncollectedSlotIndices().Count}]" : string.Empty;
                    _statusNote = $"{res.Reason} [async-emerg]{partialTag} ({res.Report.TotalSolveMs:F0}ms, G={res.Report.Route.GoalReachable})";
                }
                else
                {
                    _statusNote = $"{res.Reason}: route too far from player ({eBindDist:F1}y); keeping current route";
                }
            }
            else
            {
                _statusNote = $"{res.Reason}: unreachable trophy behind one-way drop (respawn required)";
            }

            if (_asyncReplanFollowUpNeeded && Volatile.Read(ref _asyncReplanInFlight) == 0 && _zeroBakeContext != null)
            {
                bool followUpLock = _asyncReplanFollowUpApplyHorizonLock;
                _asyncReplanFollowUpNeeded = false;
                _asyncReplanFollowUpApplyHorizonLock = false;
                QueueAsyncZeroBakeReplan("Async route refresh", applyHorizonLock: followUpLock);
            }
            return;
        }

        if (res.Generation != Volatile.Read(ref _asyncReplanGeneration) ||
            res.TerritoryId != _territoryId)
        {
            if (_asyncReplanFollowUpNeeded && _zeroBakeContext != null)
            {
                bool followUpLock = _asyncReplanFollowUpApplyHorizonLock;
                _asyncReplanFollowUpNeeded = false;
                _asyncReplanFollowUpApplyHorizonLock = false;
                QueueAsyncZeroBakeReplan("Async route refresh", applyHorizonLock: followUpLock);
            }
            return;
        }

        var currentRemaining = GetUncollectedSlotIndices();
        bool validRoute = res.Report.Route is { GoalReachable: true, Segments.Count: > 0 } &&
                          (res.IsPartialSubset
                              ? RouteCoversAllRemainingFromSubset(res.Report.Route, res.SolvedRemainingSlots, currentRemaining)
                              : RouteCoversExactly(res.Report.Route, currentRemaining));

        int bindSeg = -1;
        float bindDist = float.MaxValue;
        PlannedRoute? routeToAdopt = null;
        string statusSuffix = "[async]";
        if (validRoute)
        {
            int searchLimit = res.IsHorizonSpliced
                ? Math.Min(res.Report.Route.Segments.Count, Math.Max(6, Math.Max(_currentSegIdx, res.PrefixSegmentCount) + 3))
                : Math.Min(6, res.Report.Route.Segments.Count);
            bindSeg = FindNearestSegmentEntryIndex(
                res.Report.Route.Segments,
                bindRefPos,
                searchLimit,
                out bindDist,
                maxDeltaY: 1.45f);
            if (bindSeg >= 0 && bindDist <= 3.5f)
                routeToAdopt = res.Report.Route;
            else
                validRoute = false;
        }

        if (!validRoute &&
            res.IsHorizonSpliced &&
            res.CommittedSlot >= 0 &&
            !currentRemaining.Contains(res.CommittedSlot) &&
            res.TailRoute is { GoalReachable: true, Segments.Count: > 0 } tailRoute &&
            RouteCoversExactly(tailRoute, currentRemaining))
        {
            bindSeg = FindNearestSegmentEntryIndex(
                tailRoute.Segments,
                bindRefPos,
                Math.Min(6, tailRoute.Segments.Count),
                out bindDist,
                maxDeltaY: 1.45f);
            if (bindSeg >= 0 && bindDist <= 3.5f)
            {
                routeToAdopt = tailRoute;
                validRoute = true;
                statusSuffix = "[async-tail]";
            }
        }

        if (validRoute && routeToAdopt != null)
        {
            _currentRoute = routeToAdopt;
            _currentLegSpans = [];
            _currentSegIdx = bindSeg;
            _currentWpIdx = FindNearestWaypointIndex(routeToAdopt.Segments[bindSeg], bindRefPos);
            _unreachableExcludedSlots.Clear();
            if (res.IsPartialSubset)
            {
                for (int i = 0; i < currentRemaining.Count; i++)
                {
                    if (!routeToAdopt.TrophyOrder.Contains(currentRemaining[i]))
                        _unreachableExcludedSlots.Add(currentRemaining[i]);
                }
            }
            _replanCount++;
            _lastSolveUs = res.Report.TotalSolveMs * 1000.0;
            _maxSolveUs = Math.Max(_maxSolveUs, _lastSolveUs);
            _lastPlannedSpeedRegime = ComputeSpeedRegimeCode(player);
            _statusNote = $"{res.Reason} {statusSuffix} ({res.Report.TotalSolveMs:F0}ms)";
        }
        else if (Volatile.Read(ref _asyncReplanInFlight) == 0)
        {
            bool followUpLock = _asyncReplanFollowUpNeeded ? _asyncReplanFollowUpApplyHorizonLock : res.ApplyHorizonLock;
            _asyncReplanFollowUpNeeded = false;
            _asyncReplanFollowUpApplyHorizonLock = false;
            QueueAsyncZeroBakeReplan("Async route refresh", applyHorizonLock: followUpLock);
            return;
        }

        if (_asyncReplanFollowUpNeeded && Volatile.Read(ref _asyncReplanInFlight) == 0)
        {
            bool followUpLock = _asyncReplanFollowUpApplyHorizonLock;
            _asyncReplanFollowUpNeeded = false;
            _asyncReplanFollowUpApplyHorizonLock = false;
            QueueAsyncZeroBakeReplan("Async route refresh", applyHorizonLock: followUpLock);
        }
    }

    private void ReplanZeroBake(bool fromStart, string? reason = null, bool applyHorizonLock = false)
    {
        var ctx = _zeroBakeContext;
        if (ctx == null)
            return;

        SynchronousZeroBakeReplanCount++;

        Interlocked.Increment(ref _asyncReplanGeneration);
        Interlocked.Exchange(ref _pendingAsyncReplan, null);
        Volatile.Write(ref _emergencyAsyncReplanInFlight, 0);
        Volatile.Write(ref _emergencyAsyncSolvedFromStart, 0);
        _asyncReplanFollowUpNeeded = false;
        _asyncReplanFollowUpApplyHorizonLock = false;
        if (fromStart)
        {
            _deferredDiscoveryReplanPending = false;
            _deferredAckRollbackReplanPending = false;
        }

        if (_hasPlayerSnapshot)
        {
            _activeProfile = (_lastPlayer.HasJog || _lastPlayer.HasSprint || _lastPlayer.HasMoonspore)
                ? MovementProfile.Jog
                : MovementProfile.Run;
        }

        AssignZeroBakeTrophySlots(ctx);
        Vector3 originPos = (fromStart || !_hasPlayerSnapshot)
            ? (IsPreCourseOffSurfaceOrEntryFlight() ? ctx.Scene.StartPosition : GetCourseRespawnPosition())
            : _lastPlayer.Position;
        var remaining = GetUncollectedSlotIndices();
        var timeline = BuildActiveSpeedTimeline();
        var updraftObs = BuildUpdraftClockObservation();
        FailedManeuverBlacklist? bl = _failedManeuvers.Count > 0 ? _failedManeuvers : null;

        bool useHorizonLock = applyHorizonLock && !fromStart && _currentRoute is { GoalReachable: true, Segments.Count: > 0 };
        var outcome = SolveZeroBakeWithOptionalHorizonLock(
            ctx,
            originPos,
            remaining,
            in timeline,
            updraftObs,
            bl,
            _sessionTimeSec,
            budgetMs: 3400.0,
            DtProfile,
            useHorizonLock,
            _currentRoute,
            _currentSegIdx,
            _currentWpIdx);
        ZeroBakeSolveReport report = outcome.Report;

        bool isPartialSubset = false;
        if (!report.Route.GoalReachable)
        {
            lock (_zeroBakeSolveLock)
            {
                if (!report.Route.GoalReachable && _failedManeuvers.Count > 0)
                {
                    int countBeforeSoftClear = _failedManeuvers.Count;
                    _failedManeuvers.RemoveSoftExecutionFailures();
                    if (_failedManeuvers.Count == 0)
                    {
                        bl = null;
                        report = ZeroBakeTourSolver.Solve(
                            ctx, originPos, remaining, in timeline, updraftObs, externalBlacklist: null, _sessionTimeSec,
                            solveBudgetMs: 3400.0, dtProfile: DtProfile);
                    }
                    else if (_failedManeuvers.Count < countBeforeSoftClear)
                    {
                        bl = _failedManeuvers;
                        report = ZeroBakeTourSolver.Solve(
                            ctx, originPos, remaining, in timeline, updraftObs, bl, _sessionTimeSec,
                            solveBudgetMs: 3400.0, dtProfile: DtProfile);
                    }
                }

                if (!report.Route.GoalReachable && bl != null)
                {
                    report = ZeroBakeTourSolver.Solve(
                        ctx, originPos, remaining, in timeline, updraftObs, externalBlacklist: null, _sessionTimeSec,
                        solveBudgetMs: 3400.0, dtProfile: DtProfile);
                }

                if (!report.Route.GoalReachable && !fromStart)
                {
                    report = TrySolveReachableSubsetFallback(
                        ctx, originPos, remaining, in timeline, updraftObs, bl, _sessionTimeSec, 3400.0, DtProfile,
                        report, out isPartialSubset, out _);
                }
            }
        }

        if (report.Route.GoalReachable && report.Route.Segments.Count > 0)
        {
            if (outcome.IsHorizonSpliced && ReferenceEquals(report.Route, outcome.Report.Route))
            {
                int searchLimit = Math.Min(report.Route.Segments.Count, Math.Max(6, Math.Max(_currentSegIdx, outcome.PrefixSegmentCount) + 3));
                int bindSeg = _hasPlayerSnapshot
                    ? FindNearestSegmentEntryIndex(report.Route.Segments, _lastPlayer.Position, searchLimit, out float bindDist, maxDeltaY: 1.45f)
                    : 0;
                if (bindSeg < 0 || !_hasPlayerSnapshot)
                    bindSeg = Math.Clamp(_currentSegIdx, 0, report.Route.Segments.Count - 1);
                _currentRoute = report.Route;
                _currentLegSpans = [];
                _currentSegIdx = bindSeg;
                _currentWpIdx = _hasPlayerSnapshot
                    ? FindNearestWaypointIndex(report.Route.Segments[bindSeg], _lastPlayer.Position)
                    : 0;
            }
            else
            {
                _currentRoute = report.Route;
                _currentLegSpans = [];
                _currentSegIdx = 0;
                _currentWpIdx = 0;
            }
            _unreachableExcludedSlots.Clear();
            if (isPartialSubset)
            {
                for (int i = 0; i < remaining.Count; i++)
                {
                    if (!report.Route.TrophyOrder.Contains(remaining[i]))
                        _unreachableExcludedSlots.Add(remaining[i]);
                }
            }
        }
        else if (_currentRoute == null)
        {
            _currentRoute = report.Route;
            _currentLegSpans = [];
            _currentSegIdx = 0;
            _currentWpIdx = 0;
        }
        _replanCount++;
        _lastSolveUs = report.TotalSolveMs * 1000.0;
        _maxSolveUs = Math.Max(_maxSolveUs, _lastSolveUs);
        if (_hasPlayerSnapshot)
            _lastPlannedSpeedRegime = ComputeSpeedRegimeCode(_lastPlayer);
        string lockTag = isPartialSubset
            ? $" [partial {report.Route.TrophyOrder.Count}/{remaining.Count}]"
            : (outcome.IsHorizonSpliced
                ? " [hlock]"
                : (outcome.GlobalOverrodeLock ? $" [hlock-override -{outcome.SavingSec:F1}s]" : string.Empty));
        _statusNote = $"{reason ?? "Zero-Bake"}{lockTag} ({report.TotalSolveMs:F0}ms, G={report.Route.GoalReachable})";
    }

    private int GetCurrentLegEndSegmentIndex()
    {
        for (int i = 0; i < _currentLegSpans.Count; i++)
        {
            var span = _currentLegSpans[i];
            if (_currentSegIdx >= span.StartSegmentIndex && _currentSegIdx < span.StartSegmentIndex + span.SegmentCount)
                return span.StartSegmentIndex + span.SegmentCount - 1;
        }
        return _currentRoute?.Segments.Count - 1 ?? 0;
    }

    private int GetPlannedVisitOrder(int slotIndex)
    {
        if (slotIndex < 0 || _currentRoute == null)
            return 0;

        int idx = _currentRoute.TrophyOrder.IndexOf(slotIndex);
        return idx >= 0 ? idx + 1 : 0;
    }

    private float ComputeRemainingEstimatedSeconds()
    {
        if (_currentRoute == null || _currentRoute.Segments.Count == 0)
            return 0f;

        float sum = 0f;
        for (int i = _currentSegIdx; i < _currentRoute.Segments.Count; i++)
            sum += _currentRoute.Segments[i].EstimatedSeconds;
        return sum;
    }

    private NextManeuverCue? ComputeNextManeuverCue()
    {
        if (_currentRoute == null || _currentSegIdx >= _currentRoute.Segments.Count)
            return null;

        for (int i = _currentSegIdx; i < _currentRoute.Segments.Count; i++)
        {
            var seg = _currentRoute.Segments[i];
            if (seg.Kind == RouteSegmentKind.Walk || seg.Maneuver == null)
                continue;

            var m = seg.Maneuver;
            float distRunway = _hasPlayerSnapshot ? HorizontalDist(_lastPlayer.Position, m.RunwayStart) : 0f;
            float distTakeoff = _hasPlayerSnapshot ? HorizontalDist(_lastPlayer.Position, m.TakeoffPoint) : 0f;
            float deltaY = _hasPlayerSnapshot ? m.TakeoffPoint.Y - _lastPlayer.Position.Y : 0f;
            float headingErr = 0f;
            if (_hasPlayerSnapshot)
            {
                float playerHeading = _lastPlayer.SpeedXZ >= 1.0f
                    ? MathF.Atan2(_lastPlayer.Velocity.X, _lastPlayer.Velocity.Z)
                    : _lastPlayer.YawRad;
                headingErr = NormalizeAngleRad(m.HeadingRad - playerHeading);
            }

            return new NextManeuverCue(
                i,
                seg.Kind,
                m.Kind,
                m.Speed,
                m.StandDuringStartup,
                m.RunwayStart,
                m.TakeoffPoint,
                m.LandingPoint,
                m.HeadingRad,
                distRunway,
                distTakeoff,
                deltaY,
                headingErr,
                m.LipOrigin != default ? m.LipOrigin : m.TakeoffPoint,
                m.TargetLiftoffSpeed,
                m.MinLiftoffSpeed,
                m.MaxLiftoffSpeed,
                m.SafeLateralHalfWidth,
                m.FailureProbability,
                _hasPlayerSnapshot ? _lastPlayer.SpeedXZ : 0f);
        }

        return null;
    }

    private static int FindNearestSegmentEntryIndex(
        IReadOnlyList<RouteSegment> segments,
        Vector3 pos,
        int maxSegIdxExclusive,
        out float bestDist,
        float maxDeltaY = 1.35f)
    {
        int bestIdx = -1;
        bestDist = float.MaxValue;
        int limit = Math.Min(segments.Count, maxSegIdxExclusive);

        for (int i = 0; i < limit; i++)
        {
            var seg = segments[i];
            float d = float.MaxValue;
            Vector3 closestPt = pos;
            if (seg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost)
            {
                d = ClosestPointOnPolyline(seg.Waypoints, pos, out closestPt);
            }
            else if (seg.Maneuver != null)
            {
                closestPt = ClosestPointOnSegment(pos, seg.Maneuver.RunwayStart, seg.Maneuver.TakeoffPoint);
                d = Vector3.Distance(pos, closestPt);
            }

            if (d == float.MaxValue || MathF.Abs(closestPt.Y - pos.Y) > maxDeltaY)
                continue;

            if (d < bestDist)
            {
                bestDist = d;
                bestIdx = i;
            }
        }
        return bestIdx;
    }

    private static int FindNearestWaypointIndex(RouteSegment seg, Vector3 pos, float maxDeltaY = 1.35f)
    {
        if (seg.Kind != RouteSegmentKind.Walk || seg.Waypoints.Count == 0)
            return 0;

        int bestChordNext = -1;
        float bestChordLat = float.MaxValue;
        for (int i = 0; i + 1 < seg.Waypoints.Count; i++)
        {
            Vector3 a = seg.Waypoints[i];
            Vector3 b = seg.Waypoints[i + 1];
            Vector2 abXZ = new(b.X - a.X, b.Z - a.Z);
            float lenXZ = abXZ.Length();
            if (lenXZ <= 0.08f)
                continue;

            Vector2 dirXZ = abXZ / lenXZ;
            Vector2 relXZ = new(pos.X - a.X, pos.Z - a.Z);
            float along = Vector2.Dot(relXZ, dirXZ);
            if (along < 0.08f || along > lenXZ + 0.20f)
                continue;

            float t = Math.Clamp(along / lenXZ, 0f, 1f);
            float projY = a.Y + (b.Y - a.Y) * t;
            float lat = MathF.Abs(relXZ.X * dirXZ.Y - relXZ.Y * dirXZ.X);
            if (lat <= 0.85f && MathF.Abs(projY - pos.Y) <= maxDeltaY)
            {
                if (bestChordNext < 0 || lat < bestChordLat - 0.05f || (MathF.Abs(lat - bestChordLat) <= 0.05f && i + 1 > bestChordNext))
                {
                    bestChordLat = lat;
                    bestChordNext = i + 1;
                }
            }
        }

        if (bestChordNext >= 0)
            return bestChordNext;

        int bestIdx = -1;
        float bestDist = float.MaxValue;
        for (int i = 0; i < seg.Waypoints.Count; i++)
        {
            if (MathF.Abs(seg.Waypoints[i].Y - pos.Y) > maxDeltaY)
                continue;
            float d = Vector3.Distance(pos, seg.Waypoints[i]);
            if (d < bestDist)
            {
                bestDist = d;
                bestIdx = i;
            }
        }

        if (bestIdx < 0)
        {
            bestIdx = 0;
            bestDist = float.MaxValue;
            for (int i = 0; i < seg.Waypoints.Count; i++)
            {
                float d = Vector3.Distance(pos, seg.Waypoints[i]);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestIdx = i;
                }
            }
        }

        if (bestIdx + 1 < seg.Waypoints.Count &&
            MathF.Abs(seg.Waypoints[bestIdx + 1].Y - pos.Y) <= maxDeltaY)
        {
            Vector3 toNext = seg.Waypoints[bestIdx + 1] - seg.Waypoints[bestIdx];
            Vector3 fromCurr = pos - seg.Waypoints[bestIdx];
            if (Vector2.Dot(new Vector2(toNext.X, toNext.Z), new Vector2(fromCurr.X, fromCurr.Z)) > 0f)
                bestIdx++;
        }

        return bestIdx;
    }

    private static float ClosestPointOnPolyline(IReadOnlyList<Vector3> pts, Vector3 pos, out Vector3 closestPt)
    {
        closestPt = pos;
        if (pts.Count == 0)
            return float.MaxValue;
        if (pts.Count == 1)
        {
            closestPt = pts[0];
            return Vector3.Distance(pos, pts[0]);
        }

        float best = float.MaxValue;
        for (int i = 0; i + 1 < pts.Count; i++)
        {
            Vector3 c = ClosestPointOnSegment(pos, pts[i], pts[i + 1]);
            float d = Vector3.Distance(pos, c);
            if (d < best)
            {
                best = d;
                closestPt = c;
            }
        }
        return best;
    }

    private static Vector3 ClosestPointOnSegment(Vector3 p, Vector3 a, Vector3 b) =>
        PolylineGeometry.ClosestPointOnSegment3D(p, a, b);

    private static float DistanceToPolyline(IReadOnlyList<Vector3> pts, Vector3 pos) =>
        PolylineGeometry.DistanceToPolyline3D(pts, pos);

    private static float PointToSegmentDistance(Vector3 p, Vector3 a, Vector3 b) =>
        PolylineGeometry.PointToSegmentDistance3D(p, a, b);

    private static float DistanceToSegment(RouteSegment seg, Vector3 pos)
    {
        float best = float.MaxValue;
        if (seg.Kind == RouteSegmentKind.Walk)
            return DistanceToPolyline(seg.Waypoints, pos);

        if (seg.Maneuver != null)
        {
            best = MathF.Min(best, Vector3.Distance(pos, seg.Maneuver.RunwayStart));
            best = MathF.Min(best, Vector3.Distance(pos, seg.Maneuver.TakeoffPoint));
            best = MathF.Min(best, Vector3.Distance(pos, seg.Maneuver.LandingPoint));
            var arc = TrajectoryArcSampler.SampleManeuverArc(seg.Maneuver, 8);
            for (int i = 0; i < arc.Count; i++)
                best = MathF.Min(best, Vector3.Distance(pos, arc[i]));
        }
        return best;
    }

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        PolylineGeometry.HorizontalDist(a, b);

    private static float NormalizeAngleRad(float angle) =>
        PolylineGeometry.NormalizeAngleRad(angle);
}
