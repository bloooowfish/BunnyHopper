using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;
using Dalamud.Game.ClientState.Conditions;
using Dalamud.Plugin.Services;
using FFXIVClientStructs.FFXIV.Client.Game.Control;
using FFXIVClientStructs.FFXIV.Client.Game.Event;
using LeapOfFaith.Core.Capture;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using LeapOfFaith.Extractor;
using BunnyHopper.Capture;

namespace BunnyHopper.Runtime;

/// <summary>
/// Connects Dalamud framework/object/packet/movement services to LiveCourseController and
/// LiveAutoPilotController for real-time Leap of Faith route tracking, overlay state, and auto-move testing.
/// </summary>
public sealed class LivePrototypeCoordinator : IDisposable
{
    private sealed record PendingZeroBakeResult(
        uint TerritoryId,
        string VariantCode,
        bool Confident,
        ZeroBakeCourseContext Ctx,
        ZeroBakeSolveReport InitialReport,
        double ExtractMs,
        double BuildMs);

    private readonly IPluginLog _log;
    private readonly IFramework _framework;
    private readonly IClientState _clientState;
    private readonly IObjectTable _objectTable;
    private readonly ICondition _condition;
    private readonly IGameGui _gameGui;
    private readonly IDataManager _dataManager;
    private readonly Configuration _config;
    private readonly ZonePacketCapture _packetCapture;
    private readonly TelemetryCaptureManager _captureManager;
    private readonly NativeMovementExecutor _movementExecutor;
    private readonly GoalAutoExitDriver _goalAutoExit = new();
    private readonly LiveAutoPilotController _autoPilot = new();
    private readonly ConcurrentQueue<ParsedRxSelfEvent> _rxQueue = new();
    private readonly List<LiveObjectSnapshot> _objectBuffer = new(32);
    private readonly object _syncLock = new();

    private readonly VariantStageProbeCatalog? _probeCatalog;
    private RuntimeCacheRepository? _repository;
    private LiveCourseController _controller;
    private CancellationTokenSource? _zeroBakeCts;
    private bool _zeroBakeStartedForTerritory;
    private PendingZeroBakeResult? _pendingZeroBakeResult;
    private long _sessionStartTicks;
    private long _prevFrameTicks;
    private Vector3 _prevPos;
    private Vector3 _prevPrevPos;
    private float _prevFrameDt;
    private bool _hasPrevPrevPos;
    private float _prevFilteredSpeedXZ;
    private uint _activeTerritoryId;
    private AutoPilotMode _lastLoggedMode = AutoPilotMode.Off;
    private AutoPilotSubState _lastLoggedSubState = AutoPilotSubState.Idle;
    private bool _autoCollisionAuditDone;
    private LiveCollisionAuditor.IncrementalRouteAuditJob? _activeCollisionAuditJob;
    private Vector2 _lastAutoDirXZ;
    private SpeedMode _lastAutoSpeed = SpeedMode.Stand;
    private int _havokProbedSegIdx = -1;
    private float _havokMismatchCooldownUntil;
    private bool _autoStartedThisTerritory;
    private float _territoryDtEma = 1f / 60f;
    private int _territoryDtSamples;
    private bool _lowFps30ModeActive;
    private int _directorBaselineTodoSum = -1;
    private int _lastObservedDirectorCollectedCount;
    private int _directorMemoryAheadFrames;

    public bool CacheLoaded { get; private set; }
    public bool HasZeroBakeContext => _controller.HasZeroBakeContext;
    public bool IsRouteEngineReady => _config.UseZeroBakeEngine ? (_probeCatalog != null && (_controller.HasZeroBakeContext || CacheLoaded)) : CacheLoaded;
    public string CacheStatusMessage { get; private set; } = "Cache not loaded";
    public double CacheLoadMs { get; private set; }
    public int CacheVariantCount { get; private set; }
    public int CacheTableCount { get; private set; }

    public bool MoveHooksActive => _movementExecutor.HooksActive;
    public bool LegacyMoveMode => _movementExecutor.LegacyMode;
    public string MoveHookStatus => _movementExecutor.StatusNote;
    public JumpState LiveJumpState { get; private set; }
    public Vector3 LivePlayerPosition { get; private set; }
    public float LivePlayerSpeedXZ { get; private set; }
    public AutoPilotMode AutoPilotMode => _autoPilot.Mode;
    public AutoPilotOutput LatestAutoPilotOutput { get; private set; }
    public CollisionAuditReport? LastCollisionAudit { get; private set; }

    public LiveCourseStateSnapshot LatestSnapshot { get; private set; }

    public LivePrototypeCoordinator(
        IPluginLog log,
        IFramework framework,
        IClientState clientState,
        IObjectTable objectTable,
        ICondition condition,
        ISigScanner sigScanner,
        IGameInteropProvider hookProvider,
        IGameConfig gameConfig,
        IGameGui gameGui,
        IDataManager dataManager,
        Configuration config,
        ZonePacketCapture packetCapture,
        TelemetryCaptureManager captureManager)
    {
        _log = log;
        _framework = framework;
        _clientState = clientState;
        _objectTable = objectTable;
        _condition = condition;
        _gameGui = gameGui;
        _dataManager = dataManager;
        _config = config;
        _packetCapture = packetCapture;
        _captureManager = captureManager;
        _movementExecutor = new NativeMovementExecutor(log, sigScanner, hookProvider, objectTable, gameConfig);
        _probeCatalog = LoadEmbeddedProbeCatalog();
        _controller = new LiveCourseController { UseAsyncBackgroundReplan = true };

        LatestSnapshot = CreateInactiveSnapshot(0);
        LatestAutoPilotOutput = CreateIdleAutoOutput();

        if (_config.UseZeroBakeEngine && _probeCatalog != null)
        {
            CacheLoaded = true;
            CacheVariantCount = 27;
            CacheTableCount = 27;
            CacheStatusMessage = "Zero-Bake v0.3 ready (27 variants, 0 MB cache)";
            _log.Information($"[LivePrototypeCoordinator] {CacheStatusMessage}");
        }
        else if (_config.AutoLoadRuntimeCache && !string.IsNullOrWhiteSpace(_config.RuntimeCachePath))
        {
            TryLoadCache(_config.RuntimeCachePath);
        }

        _packetCapture.LiveRxSelfEvent += OnLiveRxSelfEvent;
        _clientState.TerritoryChanged += OnTerritoryChanged;
        _framework.Update += OnFrameworkUpdate;

        EnterTerritory(_clientState.TerritoryType);
    }

    public bool ReloadCache(string path)
    {
        bool ok = TryLoadCache(path);
        if (ok)
            EnterTerritory(_clientState.TerritoryType);
        return ok;
    }

    public void ForceReplan()
    {
        lock (_syncLock)
        {
            _controller?.ForceReplan();
            if (_controller != null)
                LatestSnapshot = _controller.GetSnapshot();
        }
    }

    public void StartAutoContinuous()
    {
        if (!MoveHooksActive)
            return;

        lock (_syncLock)
        {
            _goalAutoExit.Reset();
            SyncAutoPilotOptionsFromConfig();
            _autoPilot.StartContinuous();
            _lastLoggedMode = _autoPilot.Mode;
            _lastLoggedSubState = _autoPilot.SubState;
            LatestAutoPilotOutput = CreateIdleAutoOutput(_autoPilot.SubState, _autoPilot.LastStatusText);
            _log.Info($"[AutoPilot] Start Continuous (seg={(LatestSnapshot?.CurrentSegmentIndex ?? 0) + 1}, phase={LatestSnapshot?.Phase})");
        }
    }

    public void StartAutoStep()
    {
        if (!MoveHooksActive)
            return;

        lock (_syncLock)
        {
            _goalAutoExit.Reset();
            SyncAutoPilotOptionsFromConfig();
            _autoPilot.StartStepSingleManeuver();
            _lastLoggedMode = _autoPilot.Mode;
            _lastLoggedSubState = _autoPilot.SubState;
            LatestAutoPilotOutput = CreateIdleAutoOutput(_autoPilot.SubState, _autoPilot.LastStatusText);
            _log.Info($"[AutoPilot] Start Step (seg={(LatestSnapshot?.CurrentSegmentIndex ?? 0) + 1}, phase={LatestSnapshot?.Phase})");
        }
    }

    public void StopAutoMove(string reason = "Stopped")
    {
        lock (_syncLock)
        {
            _goalAutoExit.Reset();
            _autoPilot.Stop(AutoPilotSubState.Idle, reason);
            _lastLoggedMode = _autoPilot.Mode;
            _lastLoggedSubState = _autoPilot.SubState;
            LatestAutoPilotOutput = CreateIdleAutoOutput(_autoPilot.SubState, _autoPilot.LastStatusText);
            _log.Info($"[AutoPilot] Stop: {reason}");
        }
        _movementExecutor.ReleaseControl();
    }

    public void ResetSession()
    {
        EnterTerritory(_clientState.TerritoryType);
    }

    public CollisionAuditReport RunLiveCollisionAudit()
    {
        string outDir = !string.IsNullOrWhiteSpace(_captureManager.ActiveSessionDir)
            ? _captureManager.ActiveSessionDir
            : (!string.IsNullOrWhiteSpace(_captureManager.LastSavedDir) ? _captureManager.LastSavedDir : _config.OutputDirectory);

        LiveCourseStateSnapshot snap;
        lock (_syncLock)
        {
            snap = LatestSnapshot;
        }

        Vector3? playerPos = _objectTable.LocalPlayer?.Position;
        var report = LiveCollisionAuditor.AuditRoute(snap, outDir, playerPos);
        LastCollisionAudit = report;
        _log.Information($"[LiveCollisionAuditor] {report.SummaryText}");
        return report;
    }

    public void Dispose()
    {
        _framework.Update -= OnFrameworkUpdate;
        _clientState.TerritoryChanged -= OnTerritoryChanged;
        _packetCapture.LiveRxSelfEvent -= OnLiveRxSelfEvent;
        _packetCapture.SetLiveRxEnabled(false);
        CancelZeroBakeWorker();
        _autoPilot.ClearLiveCollisionGeometry();
        _activeCollisionAuditJob = null;
        _autoPilot.Reset();
        _movementExecutor.Dispose();
    }

    private VariantStageProbeCatalog? LoadEmbeddedProbeCatalog()
    {
        try
        {
            using var stream = typeof(LivePrototypeCoordinator).Assembly
                .GetManifestResourceStream("BunnyHopper.Resources.variant_stage_probes.json");
            if (stream == null)
            {
                _log.Warning("[LivePrototypeCoordinator] Embedded variant_stage_probes.json not found.");
                return null;
            }
            return VariantStageProbeCatalog.LoadJsonStream(stream);
        }
        catch (Exception ex)
        {
            _log.Warning(ex, "[LivePrototypeCoordinator] Failed to load embedded variant_stage_probes.json.");
            return null;
        }
    }

    private void CancelZeroBakeWorker()
    {
        var cts = _zeroBakeCts;
        _zeroBakeCts = null;
        if (cts != null)
        {
            try
            {
                cts.Cancel();
                cts.Dispose();
            }
            catch
            {
                // ignored
            }
        }
    }

    private static bool TryResolveMapKind(uint territoryId, out LeapMapKind kind)
    {
        if (territoryId == LeapOfFaithProtocolConstants.BelahdiaTerritoryId) { kind = LeapMapKind.Belahdia; return true; }
        if (territoryId == LeapOfFaithProtocolConstants.NymTerritoryId) { kind = LeapMapKind.Nym; return true; }
        if (territoryId == LeapOfFaithProtocolConstants.SylphstepTerritoryId) { kind = LeapMapKind.Sylphstep; return true; }
        kind = default;
        return false;
    }

    private void StartZeroBakeWorker(
        uint territoryId,
        LeapMapKind mapKind,
        string variantCode,
        bool confident,
        Vector3 playerPos,
        PlayerSpeedTimeline timeline,
        List<Vector3> observedTrophies,
        DtScenarioProfile dtProfile)
    {
        CancelZeroBakeWorker();
        var cts = new CancellationTokenSource();
        _zeroBakeCts = cts;
        var token = cts.Token;

        _log.Information($"[ZeroBake] Probed T{territoryId} -> {variantCode} (confident={confident}, dtProfile={dtProfile}); building on background thread...");
        Task.Run(() =>
        {
            using var _bg = ZeroBakeExecutionContext.EnterLiveBackgroundScope();
            try
            {
                if (token.IsCancellationRequested)
                    return;

                var sw = Stopwatch.StartNew();
                var extractor = SqPackCourseExtractor.FromGameData(_dataManager.GameData);
                var scene = extractor.Extract(mapKind, variantCode);
                double extractMs = sw.Elapsed.TotalMilliseconds;
                if (token.IsCancellationRequested)
                    return;

                sw.Restart();
                var ctx = ZeroBakeCourseContext.Build(scene);
                double buildMs = sw.Elapsed.TotalMilliseconds;
                if (token.IsCancellationRequested)
                    return;

                var initialSlots = new List<int>(observedTrophies.Count);
                for (int ti = 0; ti < observedTrophies.Count; ti++)
                {
                    Vector3 op = observedTrophies[ti];
                    int bestSlot = -1;
                    float bestDist = float.MaxValue;
                    for (int s = 0; s < scene.Trophies.Count; s++)
                    {
                        if (ctx.TrophyNodeIds[s] < 0 || initialSlots.Contains(s))
                            continue;
                        Vector3 sp = scene.Trophies[s].Position;
                        float dXZ = MathF.Sqrt((op.X - sp.X) * (op.X - sp.X) + (op.Z - sp.Z) * (op.Z - sp.Z));
                        if (dXZ <= 2.5f && MathF.Abs(op.Y - sp.Y) <= 3.5f && dXZ < bestDist)
                        {
                            bestDist = dXZ;
                            bestSlot = s;
                        }
                    }
                    if (bestSlot >= 0)
                        initialSlots.Add(bestSlot);
                }

                bool onSpawnIsland = LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(territoryId, playerPos, null, out _);
                Vector3 solveOrigin = (onSpawnIsland && ctx.Surface.FindNearestNode(playerPos, maxRadiusXZ: 4.5f, maxDeltaY: 4.5f) < 0)
                    ? scene.StartPosition
                    : playerPos;
                var initialReport = ZeroBakeTourSolver.Solve(
                    ctx, solveOrigin, initialSlots, in timeline,
                    solveBudgetMs: _controller.LiveAsyncReplanBudgetMs,
                    dtProfile: dtProfile);
                if (token.IsCancellationRequested)
                    return;

                lock (_syncLock)
                {
                    if (!token.IsCancellationRequested && _activeTerritoryId == territoryId)
                    {
                        _pendingZeroBakeResult = new PendingZeroBakeResult(
                            territoryId, variantCode, confident, ctx, initialReport, extractMs, buildMs);
                    }
                }
            }
            catch (Exception ex)
            {
                _log.Error(ex, $"[ZeroBake] Failed to build T{territoryId} {variantCode}");
            }
        }, token);
    }

    private bool TryLoadCache(string path)
    {
        try
        {
            var sw = Stopwatch.StartNew();
            var repo = RuntimeCacheRepository.LoadAuto(path);
            sw.Stop();

            lock (_syncLock)
            {
                _repository = repo;
                _controller = new LiveCourseController(repo) { UseAsyncBackgroundReplan = true };
            }

            CacheLoaded = true;
            CacheLoadMs = sw.Elapsed.TotalMilliseconds;
            CacheVariantCount = repo.VariantCount;
            CacheTableCount = repo.TableCount;
            CacheStatusMessage = $"Loaded {repo.VariantCount} variants / {repo.TableCount} tables in {CacheLoadMs:F1}ms";
            _log.Information($"[LivePrototypeCoordinator] {CacheStatusMessage} ({repo.SourceDescription})");
            return true;
        }
        catch (Exception ex)
        {
            CacheLoaded = false;
            CacheLoadMs = 0;
            CacheVariantCount = 0;
            CacheTableCount = 0;
            CacheStatusMessage = $"Cache load failed: {ex.Message}";
            _log.Warning(ex, $"[LivePrototypeCoordinator] Failed to load runtime cache from '{path}'.");
            return false;
        }
    }

    private void OnTerritoryChanged(uint territoryId)
    {
        EnterTerritory(territoryId);
    }

    private void EnterTerritory(uint territoryId)
    {
        while (_rxQueue.TryDequeue(out _))
        {
        }

        lock (_syncLock)
        {
            _activeTerritoryId = territoryId;
            _sessionStartTicks = Stopwatch.GetTimestamp();
            _prevFrameTicks = 0;
            _prevPos = Vector3.Zero;
            _prevPrevPos = Vector3.Zero;
            _prevFrameDt = 0f;
            _hasPrevPrevPos = false;
            _prevFilteredSpeedXZ = 0f;
            LivePlayerPosition = Vector3.Zero;
            LivePlayerSpeedXZ = 0f;
            LastCollisionAudit = null;
            _autoCollisionAuditDone = false;
            _activeCollisionAuditJob = null;
            _lastAutoDirXZ = Vector2.Zero;
            _lastAutoSpeed = SpeedMode.Stand;
            _havokProbedSegIdx = -1;
            _havokMismatchCooldownUntil = 0f;
            _autoStartedThisTerritory = false;
            _territoryDtEma = 1f / 60f;
            _territoryDtSamples = 0;
            _lowFps30ModeActive = false;
            _directorBaselineTodoSum = -1;
            _lastObservedDirectorCollectedCount = 0;
            _directorMemoryAheadFrames = 0;
            _zeroBakeStartedForTerritory = false;
            _pendingZeroBakeResult = null;
            CancelZeroBakeWorker();
            _autoPilot.ClearLiveCollisionGeometry();
            _goalAutoExit.Reset();
            _autoPilot.Reset();
            LatestAutoPilotOutput = CreateIdleAutoOutput();
            _movementExecutor.ReleaseControl();

            bool isLof = LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(territoryId);
            _packetCapture.SetLiveRxEnabled(_config.EnableLiveGuide && isLof);

            if (_controller != null)
            {
                _controller.EnterTerritory(territoryId, 0f);
                LatestSnapshot = _controller.GetSnapshot();
            }
            else
            {
                LatestSnapshot = CreateInactiveSnapshot(territoryId);
            }
        }
    }

    private void OnLiveRxSelfEvent(ParsedRxSelfEvent evt)
    {
        if (!_config.EnableLiveGuide)
            return;

        _rxQueue.Enqueue(evt);
    }

    private unsafe void OnFrameworkUpdate(IFramework framework)
    {
        if (!_config.EnableLiveGuide)
        {
            _packetCapture.SetLiveRxEnabled(false);
            _autoPilot.Reset();
            _movementExecutor.ReleaseControl();
            return;
        }

        uint territoryId = _clientState.TerritoryType;
        if (territoryId != _activeTerritoryId)
            EnterTerritory(territoryId);

        if (!LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(territoryId))
        {
            _movementExecutor.ReleaseControl();
            return;
        }

        _packetCapture.SetLiveRxEnabled(true);

        var lp = _objectTable.LocalPlayer;
        if (lp == null)
        {
            _movementExecutor.ReleaseControl();
            return;
        }

        long nowUtcMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        long nowTicks = Stopwatch.GetTimestamp();
        if (_sessionStartTicks == 0)
            _sessionStartTicks = nowTicks;
        float timeSec = MathF.Max(0f, (float)((nowTicks - _sessionStartTicks) / (double)Stopwatch.Frequency));

        Vector3 pos = lp.Position;
        float yaw = lp.Rotation;
        float dt = _prevFrameTicks > 0
            ? MathF.Max(1e-4f, (float)((nowTicks - _prevFrameTicks) / (double)Stopwatch.Frequency))
            : (1f / 60f);
        if (_prevFrameTicks > 0 && dt > 0.001f && dt < 0.20f)
        {
            _territoryDtSamples++;
            _territoryDtEma = _territoryDtSamples == 1 ? dt : (_territoryDtEma * 0.85f + dt * 0.15f);
        }
        Vector3 vel = _prevFrameTicks > 0 ? (pos - _prevPos) / dt : Vector3.Zero;
        float speedXZ = MathF.Sqrt(vel.X * vel.X + vel.Z * vel.Z);
        LivePlayerPosition = pos;
        LivePlayerSpeedXZ = speedXZ;

        bool isJumping = false;
        bool isWalking = false;
        try
        {
            var ctrl = Control.Instance();
            if (ctrl != null)
                isWalking = ctrl->IsWalking || ctrl->IsWalkingDuringAutorun;
            var nativeLp = Control.GetLocalPlayer();
            if (nativeLp != null)
                isJumping = nativeLp->IsJumping();
        }
        catch
        {
            // ignored
        }

        bool hasJog = false;
        bool hasSprint = false;
        float sprintRem = 0f;
        bool hasMoonspore = false;
        float moonsporeRem = 0f;

        foreach (var st in lp.StatusList)
        {
            uint id = st.StatusId;
            if (id == 0)
                continue;
            if (id == LeapOfFaithProtocolConstants.StatusJog)
                hasJog = true;
            else if (id == LeapOfFaithProtocolConstants.StatusSprint)
            {
                hasSprint = true;
                sprintRem = MathF.Max(0f, st.RemainingTime);
            }
            else if (id == LeapOfFaithProtocolConstants.StatusMoonspore)
            {
                hasMoonspore = true;
                moonsporeRem = MathF.Max(0f, st.RemainingTime);
            }
        }

        _movementExecutor.ReadSprintActionState(out bool canUseSprint, out float sprintCdRem);

        bool betweenAreas = _condition[ConditionFlag.BetweenAreas];
        bool occupiedInEvent = _condition[ConditionFlag.OccupiedInEvent];
        JumpState jumpState = NativeMovementExecutor.ReadNativeJumpState(isJumping, vel.Y);
        LiveJumpState = jumpState;

        _objectBuffer.Clear();
        foreach (var obj in _objectTable.EventObjects)
        {
            if (obj == null)
                continue;

            uint baseId = obj.BaseId;
            if (!LeapOfFaithProtocolConstants.IsTrophyBaseId(baseId) &&
                !LeapOfFaithProtocolConstants.IsGoalBaseId(baseId) &&
                !LeapOfFaithProtocolConstants.IsEntryLaunchPadObject(territoryId, baseId, obj.Position))
            {
                continue;
            }

            byte evState = 0;
            byte vis = 0;
            ulong renderFlags = 0;
            if (obj.Address != nint.Zero)
            {
                var nativeObj = (FFXIVClientStructs.FFXIV.Client.Game.Object.GameObject*)obj.Address;
                evState = nativeObj->EventState;
                vis = nativeObj->Visibility;
                renderFlags = (ulong)nativeObj->RenderFlags;
            }

            _objectBuffer.Add(new LiveObjectSnapshot(obj.EntityId, baseId, obj.Position, evState, vis, renderFlags));
        }

        lock (_syncLock)
        {
            if (_pendingZeroBakeResult != null && _pendingZeroBakeResult.TerritoryId == territoryId)
            {
                var res = _pendingZeroBakeResult;
                _pendingZeroBakeResult = null;
                _controller.AttachZeroBakeContext(res.Ctx, res.VariantCode, res.Confident, res.InitialReport);
                _autoPilot.LiveCollisionMesh = res.Ctx.Scene.Collision;
                _autoPilot.LiveGoalMarker = res.Ctx.Scene.Goal;
                CacheLoaded = true;
                CacheStatusMessage = $"Zero-Bake {res.VariantCode} ({res.ExtractMs + res.BuildMs + res.InitialReport.TotalSolveMs:F0}ms)";
                _log.Information($"[ZeroBake] Ready T{territoryId} {res.VariantCode} (Ext={res.ExtractMs:F0}ms Bld={res.BuildMs:F0}ms Slv={res.InitialReport.TotalSolveMs:F0}ms Goal={res.InitialReport.Route.GoalReachable})");
            }

            if (_config.UseZeroBakeEngine &&
                _probeCatalog != null &&
                !_zeroBakeStartedForTerritory &&
                !betweenAreas &&
                LiveCollisionAuditor.IsCollisionReady() &&
                TryResolveMapKind(territoryId, out var mapKind))
            {
                var obsTrophies = new List<Vector3>(10);
                for (int i = 0; i < _objectBuffer.Count; i++)
                {
                    if (LeapOfFaithProtocolConstants.IsTrophyBaseId(_objectBuffer[i].BaseId))
                        obsTrophies.Add(_objectBuffer[i].Position);
                }

                var match = _probeCatalog.DisambiguateVariant(
                    territoryId,
                    obsTrophies,
                    origin => LiveCollisionAuditor.ProbeWalkableFloorDown(origin));

                if (match != null && (match.IsConfident || timeSec >= 1.5f))
                {
                    _zeroBakeStartedForTerritory = true;
                    _lowFps30ModeActive = _territoryDtSamples >= 8 && _territoryDtEma > (1f / 45f);
                    var dtProfile = _lowFps30ModeActive ? DtScenarioProfile.LowFps30Inclusive : DtScenarioProfile.Standard;
                    _controller.DtProfile = dtProfile;
                    var tl = _controller.BuildActiveSpeedTimeline();
                    StartZeroBakeWorker(territoryId, mapKind, match.VariantCode, match.IsConfident, pos, tl, obsTrophies, dtProfile);
                }
            }

            if (_packetCapture.ZoneRxActive && _packetCapture.RxHookCallCount > 0)
                _controller.MarkPacketTrackingActive();

            _controller.SyncVisibleObjects(_objectBuffer, timeSec);

            while (_rxQueue.TryDequeue(out var parsedRx))
                _controller.OnParsedRxEvent(parsedRx, timeSec);

            _controller.EnableDynamicSpeedRouting = _config.EnableDynamicSpeedRouting;
            _controller.AllowAutonomousSprintInPlanning = _config.AutoUseSprint;
            _controller.UseAsyncBackgroundReplan = true;

            if (_autoPilot.Mode != AutoPilotMode.Off && _prevFrameTicks > 0)
            {
                MovementProfile liveVelProfile = (hasJog || hasSprint || hasMoonspore)
                    ? MovementProfile.Jog
                    : _controller.ActiveProfile;
                Vector2 compVelXZ = LeapOfFaith.Core.Control.VelocityLagCompensator.EstimateFilteredGroundVelocityXZ(
                    _prevPrevPos,
                    _prevPos,
                    pos,
                    _prevFrameDt,
                    dt,
                    _hasPrevPrevPos,
                    _prevFilteredSpeedXZ,
                    jumpState,
                    _lastAutoDirXZ,
                    _lastAutoSpeed,
                    liveVelProfile,
                    hasSprint,
                    hasMoonspore);
                vel = new Vector3(compVelXZ.X, vel.Y, compVelXZ.Y);
                speedXZ = compVelXZ.Length();
            }

            var playerSnap = new LivePlayerSnapshot(
                timeSec,
                pos,
                yaw,
                vel,
                speedXZ,
                isJumping,
                isWalking,
                hasJog,
                hasSprint,
                hasMoonspore,
                moonsporeRem,
                betweenAreas,
                occupiedInEvent,
                jumpState,
                sprintRem,
                canUseSprint,
                sprintCdRem,
                _movementExecutor.LegacyMode);

            // Single UpdatePlayer call per frame (eliminates double route-progression pass)
            _controller.DeferReplanForCommittedManeuver = _autoPilot.IsManeuverCommitted;
            _controller.UpdatePlayer(playerSnap);
            var courseSnap = _controller.GetSnapshot();

            // Redundant Director memory confirmation fallback if ZoneRx 0x6D packet is delayed or missed
            if (!betweenAreas &&
                !occupiedInEvent &&
                courseSnap.Phase == LiveCoursePhase.Active &&
                TryReadClientDirectorCollectedTrophyCount(timeSec, courseSnap.CollectedTrophyCount, out int memCollected))
            {
                if (memCollected > courseSnap.CollectedTrophyCount)
                {
                    if (memCollected == _lastObservedDirectorCollectedCount)
                        _directorMemoryAheadFrames++;
                    else
                    {
                        _lastObservedDirectorCollectedCount = memCollected;
                        _directorMemoryAheadFrames = 1;
                    }

                    if (_directorMemoryAheadFrames >= 3 &&
                        _controller.TryConfirmTrophyFromClientMemory(memCollected, timeSec))
                    {
                        _directorMemoryAheadFrames = 0;
                        courseSnap = _controller.GetSnapshot();
                    }
                }
                else
                {
                    _lastObservedDirectorCollectedCount = memCollected;
                    _directorMemoryAheadFrames = 0;
                }
            }
            else
            {
                _directorMemoryAheadFrames = 0;
            }

            bool engineReadyForAutoStart = _config.UseZeroBakeEngine ? _controller.HasZeroBakeContext : CacheLoaded;
            if (_config.AutoStartOnEntry &&
                !_autoStartedThisTerritory &&
                _autoPilot.Mode == AutoPilotMode.Off &&
                MoveHooksActive &&
                engineReadyForAutoStart &&
                !betweenAreas &&
                !occupiedInEvent &&
                timeSec >= 0.35f &&
                courseSnap.Phase is LiveCoursePhase.WaitingForTrophies or LiveCoursePhase.Active)
            {
                _autoStartedThisTerritory = true;
                SyncAutoPilotOptionsFromConfig();
                _goalAutoExit.Reset();
                _autoPilot.StartContinuous();
                _lastLoggedMode = _autoPilot.Mode;
                _lastLoggedSubState = _autoPilot.SubState;
                _log.Info($"[AutoPilot] Auto-started on entry in T{territoryId} (phase={courseSnap.Phase})");
            }

            if (_autoPilot.Mode != AutoPilotMode.Off)
            {
                if (_config.PauseAutoMoveOnManualInput && _movementExecutor.ConsumeUserInputDetected())
                    _autoPilot.NotifyManualInput();

                // Active Havok pre-takeoff gate: snap LipOrigin.Y and trigger local reroute on >0.16y mismatch
                if (courseSnap.CurrentRoute != null && courseSnap.CurrentRoute.Segments.Count > 0)
                {
                    int curSeg = Math.Clamp(courseSnap.CurrentSegmentIndex, 0, courseSnap.CurrentRoute.Segments.Count - 1);
                    int probeSegIdx = -1;
                    for (int offset = 0; offset <= 1; offset++)
                    {
                        int idx = curSeg + offset;
                        if (idx >= courseSnap.CurrentRoute.Segments.Count)
                            break;
                        var candSeg = courseSnap.CurrentRoute.Segments[idx];
                        if (candSeg.Kind is LeapOfFaith.Core.Planning.RouteSegmentKind.Jump or LeapOfFaith.Core.Planning.RouteSegmentKind.DropOff && candSeg.Maneuver != null)
                        {
                            Vector3 lip = candSeg.Maneuver.LipOrigin != default ? candSeg.Maneuver.LipOrigin : candSeg.Maneuver.TakeoffPoint;
                            float dxH = lip.X - pos.X;
                            float dzH = lip.Z - pos.Z;
                            if (dxH * dxH + dzH * dzH <= 3.5f * 3.5f)
                            {
                                probeSegIdx = idx;
                                break;
                            }
                        }
                    }

                    if (probeSegIdx >= 0 && probeSegIdx != _havokProbedSegIdx)
                    {
                        _havokProbedSegIdx = probeSegIdx;
                        var mProbe = courseSnap.CurrentRoute.Segments[probeSegIdx].Maneuver!;
                        if (LiveCollisionAuditor.VerifyAndSnapUpcomingJump(mProbe, out float snappedLipY, out float maxDy))
                        {
                            _autoPilot.ApplyLiveHavokLipSnap(probeSegIdx, snappedLipY);
                        }
                        else if (timeSec >= _havokMismatchCooldownUntil)
                        {
                            _log.Info($"[HavokGate] Mismatch seg={probeSegIdx + 1} maxDy={maxDy:F2}y -> Blacklist + ForceReplan");
                            _havokMismatchCooldownUntil = timeSec + 1.5f;
                            _havokProbedSegIdx = -1;
                            _controller.RegisterFailedManeuver(mProbe.TakeoffPoint, mProbe.LandingPoint, $"HavokDy={maxDy:F2}y");
                            _controller.ForceReplan();
                            courseSnap = _controller.GetSnapshot();
                        }
                    }
                }

                SyncAutoPilotOptionsFromConfig();
                var autoOut = _autoPilot.Tick(courseSnap, playerSnap, dt);
                _lastAutoDirXZ = autoOut.WantsControl ? autoOut.DesiredDirXZ : Vector2.Zero;
                _lastAutoSpeed = autoOut.WantsControl ? autoOut.DesiredSpeed : SpeedMode.Stand;

                if (autoOut.TriggerJump)
                {
                    float desiredYaw = autoOut.DesiredDirXZ.LengthSquared() > 1e-6f
                        ? MathF.Atan2(autoOut.DesiredDirXZ.X, autoOut.DesiredDirXZ.Y)
                        : yaw;
                    float yawErr = MathF.Abs(NormalizeAngleRad(desiredYaw - yaw));
                    _log.Info($"[AutoPilot] Jump seg={autoOut.ActiveSegmentIndex + 1} spd={autoOut.DesiredSpeed} liveSpd={speedXZ:F2} yawErr={yawErr:F2} ({autoOut.StatusText})");
                }

                if (_lastLoggedSubState is AutoPilotSubState.WaitAirborne or AutoPilotSubState.InLaunchFlight &&
                    autoOut.SubState != _lastLoggedSubState)
                {
                    _log.Info($"[AutoPilot] Landed errXZ={autoOut.LastLandingErrorXZ:F2}y dY={autoOut.LastLandingErrorY:F2}y -> {autoOut.SubState} ({autoOut.StatusText})");
                }

                if (autoOut.RequestReplan)
                    _log.Info($"[AutoPilot] RequestReplan seg={autoOut.ActiveSegmentIndex + 1}: {autoOut.StatusText}");

                _lastLoggedSubState = autoOut.SubState;
                _lastLoggedMode = _autoPilot.Mode;

                if (autoOut.RequestReplan)
                {
                    _havokProbedSegIdx = -1;
                    if (_autoPilot.TryConsumeFailedManeuverForBlacklist(out var badTo, out var badLa, out var badReason))
                    {
                        _log.Info($"[AutoPilot] Blacklisting maneuver ({badReason}): {badTo} -> {badLa}");
                        _controller.RegisterFailedManeuver(badTo, badLa, badReason);
                    }
                    _controller.ForceReplan();
                    courseSnap = _controller.GetSnapshot();
                }
                else if (autoOut.WantsControl)
                {
                    _controller.SyncProgressFromAutoPilot(autoOut.ActiveSegmentIndex, autoOut.ActiveWaypointIndex);
                    courseSnap = _controller.GetSnapshot();
                }

                LatestAutoPilotOutput = autoOut;
                if (_autoPilot.Mode == AutoPilotMode.Off &&
                    _autoPilot.SubState == AutoPilotSubState.PausedOnGoal &&
                    _config.AutoExitOnGoal)
                {
                    _goalAutoExit.Arm(timeSec);
                    _goalAutoExit.Tick(timeSec, territoryId, in courseSnap, _objectTable, _gameGui, betweenAreas, occupiedInEvent, isJumping, _movementExecutor);
                    if (!string.IsNullOrEmpty(_goalAutoExit.StatusText))
                        LatestAutoPilotOutput = LatestAutoPilotOutput with { StatusText = _goalAutoExit.StatusText };
                }
                else
                {
                    _movementExecutor.ApplyOutput(_autoPilot.Mode, autoOut, betweenAreas, occupiedInEvent);
                }
            }
            else
            {
                if (_lastLoggedMode != AutoPilotMode.Off)
                {
                    _log.Info($"[AutoPilot] Stopped ({_autoPilot.SubState}: {_autoPilot.LastStatusText})");
                    _lastLoggedMode = AutoPilotMode.Off;
                    _lastLoggedSubState = _autoPilot.SubState;
                }
                _lastAutoDirXZ = Vector2.Zero;
                _lastAutoSpeed = SpeedMode.Stand;
                LatestAutoPilotOutput = CreateIdleAutoOutput(_autoPilot.SubState, _autoPilot.LastStatusText, _autoPilot.LastLandingErrorXZ, _autoPilot.LastLandingErrorY);
                if (_autoPilot.SubState == AutoPilotSubState.PausedOnGoal &&
                    _config.AutoExitOnGoal &&
                    _goalAutoExit.IsActive)
                {
                    _goalAutoExit.Tick(timeSec, territoryId, in courseSnap, _objectTable, _gameGui, betweenAreas, occupiedInEvent, isJumping, _movementExecutor);
                    if (!string.IsNullOrEmpty(_goalAutoExit.StatusText))
                        LatestAutoPilotOutput = LatestAutoPilotOutput with { StatusText = _goalAutoExit.StatusText };
                }
                else
                {
                    _movementExecutor.ReleaseControl();
                }
            }

            if (_captureManager.IsCapturing)
            {
                var apSnap = LatestAutoPilotOutput;
                _captureManager.RecordAutoPilotFrame(new AutoPilotTraceFrame(
                    _captureManager.GetSessionElapsedSec(),
                    nowUtcMs,
                    dt,
                    _autoPilot.Mode.ToString(),
                    apSnap.SubState.ToString(),
                    apSnap.ActiveSegmentIndex,
                    apSnap.ActiveWaypointIndex,
                    apSnap.DesiredDirXZ.X,
                    apSnap.DesiredDirXZ.Y,
                    apSnap.DesiredSpeed.ToString(),
                    apSnap.TriggerJump,
                    apSnap.TriggerSprint,
                    apSnap.RequestReplan,
                    pos.X,
                    pos.Y,
                    pos.Z,
                    speedXZ,
                    yaw,
                    _movementExecutor.ReadCurrentCameraDirH(),
                    _movementExecutor.LegacyMode,
                    _movementExecutor.LastUserInputDetected,
                    apSnap.StatusText));
            }

            LatestSnapshot = courseSnap;
        }

        if (!_autoCollisionAuditDone &&
            _config.AutoAuditLiveCollisionOnEntry &&
            _captureManager.IsCapturing &&
            !betweenAreas &&
            timeSec >= 1.0f &&
            LatestSnapshot.Phase == LiveCoursePhase.Active &&
            LatestSnapshot.VariantConfident &&
            LatestSnapshot.CurrentRoute != null &&
            LatestSnapshot.StartPosition != Vector3.Zero &&
            (Vector2.Distance(new Vector2(pos.X, pos.Z), new Vector2(LatestSnapshot.StartPosition.X, LatestSnapshot.StartPosition.Z)) <= 25.0f ||
             LatestSnapshot.CollectedTrophyCount > 0) &&
            LiveCollisionAuditor.IsCollisionReady())
        {
            _autoCollisionAuditDone = true;
            string outDir = !string.IsNullOrWhiteSpace(_captureManager.ActiveSessionDir)
                ? _captureManager.ActiveSessionDir
                : (!string.IsNullOrWhiteSpace(_captureManager.LastSavedDir) ? _captureManager.LastSavedDir : _config.OutputDirectory);
            LiveCourseStateSnapshot snap;
            lock (_syncLock)
            {
                snap = LatestSnapshot;
            }
            _activeCollisionAuditJob = LiveCollisionAuditor.BeginIncrementalAudit(snap, outDir, pos);
        }

        if (_activeCollisionAuditJob != null && !betweenAreas && LiveCollisionAuditor.IsCollisionReady())
        {
            if (_activeCollisionAuditJob.Step(maxProbes: 24, out var completedReport))
            {
                _activeCollisionAuditJob = null;
                if (completedReport != null)
                {
                    LastCollisionAudit = completedReport;
                    _log.Information($"[LiveCollisionAuditor] {completedReport.SummaryText}");
                }
            }
        }

        _prevPrevPos = _prevPos;
        _hasPrevPrevPos = _prevFrameTicks > 0;
        _prevFrameDt = dt;
        _prevFilteredSpeedXZ = speedXZ;
        _prevPos = pos;
        _prevFrameTicks = nowTicks;
    }

    private void SyncAutoPilotOptionsFromConfig()
    {
        _autoPilot.Options = _autoPilot.Options with
        {
            WaitForTrophyAck = _config.AutoMoveWaitForTrophyAck,
            CompensateJumpDispatchFrame = true,
            UseClosedLoopDriver = _config.UseClosedLoopJumpDriver,
            EnableAutonomousSprint = _config.AutoUseSprint,
            EnableDynamicSpeedAdaptation = _config.EnableDynamicSpeedRouting,
            RequireLegacyMoveMode = _config.RequireLegacyMoveMode,
            AllowLowFps30Mode = _lowFps30ModeActive,
            UseAsyncTrophyAck = false
        };
    }

    private unsafe bool TryReadClientDirectorCollectedTrophyCount(
        float timeSec,
        int controllerCollectedCount,
        out int collectedCount)
    {
        collectedCount = 0;
        try
        {
            var ef = EventFramework.Instance();
            if (ef == null)
                return false;

            var dirList = ef->DirectorModule.DirectorList;
            int count = dirList.Count;
            if (count <= 0 || count > 64)
                return false;

            Director* lofDirector = null;
            for (int i = 0; i < count; i++)
            {
                Director* d = dirList[i].Value;
                if (d != null && LeapOfFaithProtocolConstants.IsDirectorId(d->Info.EventId.Id))
                {
                    lofDirector = d;
                    break;
                }
            }
            if (lofDirector == null)
                return false;

            var todos = lofDirector->DirectorTodos;
            int todoCount = todos.Count;
            if (todoCount <= 0 || todoCount > 32)
                return false;

            int rawSum = 0;
            bool sawNumericTodo = false;
            for (int i = 0; i < todoCount; i++)
            {
                var todo = todos[i];
                if (!todo.Enabled)
                    continue;
                if (todo.Type is TodoType.Number or TodoType.Fraction or TodoType.FractionBar or TodoType.LargeGrayNumber or TodoType.LargeGrayFraction)
                {
                    if (todo.CurrentCount >= 0 && todo.CurrentCount <= 10)
                    {
                        rawSum += todo.CurrentCount;
                        sawNumericTodo = true;
                    }
                }
            }

            if (!sawNumericTodo)
                return false;

            if (_directorBaselineTodoSum < 0 && timeSec < 5.0f && controllerCollectedCount == 0)
                _directorBaselineTodoSum = rawSum;

            int baseline = _directorBaselineTodoSum >= 0 ? _directorBaselineTodoSum : 0;
            int adjusted = rawSum - baseline;
            if (adjusted < 0 || adjusted > 10)
                return false;

            collectedCount = adjusted;
            return true;
        }
        catch
        {
            return false;
        }
    }

    private static float NormalizeAngleRad(float angle) =>
        PolylineGeometry.NormalizeAngleRad(angle);

    private static AutoPilotOutput CreateIdleAutoOutput(
        AutoPilotSubState subState = AutoPilotSubState.Idle,
        string statusText = "Idle",
        float errXZ = 0f,
        float errY = 0f) => new(
        false,
        Vector2.Zero,
        SpeedMode.Stand,
        false,
        false,
        false,
        subState,
        0,
        0,
        errXZ,
        errY,
        statusText);

    private static LiveCourseStateSnapshot CreateInactiveSnapshot(uint territoryId) => new(
        LiveCoursePhase.Inactive,
        territoryId,
        LeapOfFaithProtocolConstants.GetDisplayName(territoryId),
        null,
        false,
        0f,
        MovementProfile.Jog,
        false,
        false,
        0f,
        0,
        0,
        0,
        0,
        0.0,
        0.0,
        0f,
        0,
        0,
        Vector3.Zero,
        Vector3.Zero,
        false,
        false,
        0f,
        null,
        [],
        [],
        [],
        null,
        "Idle");
}
