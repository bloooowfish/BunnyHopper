using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using System.Threading;
using System.Threading.Channels;
using System.Threading.Tasks;
using Dalamud.Game.ClientState.Conditions;
using Dalamud.Game.ClientState.Objects.Types;
using Dalamud.Plugin.Services;
using FFXIVClientStructs.FFXIV.Client.Game.Control;
using LeapOfFaith.Core.Capture;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.Runtime;

namespace LeapOfFaith.Recorder.Capture;

public sealed class TelemetryCaptureManager : IDisposable
{
    private static bool IsNonTrophyEventObj(uint baseId) =>
        LeapOfFaithProtocolConstants.IsNonTrophyEventObj(baseId);

    private static unsafe (byte EventState, byte Visibility, ulong RenderFlags) ReadNativeObjectState(IGameObject obj)
    {
        if (obj.Address == nint.Zero)
            return (0, 0, 0);

        var nativeObj = (FFXIVClientStructs.FFXIV.Client.Game.Object.GameObject*)obj.Address;
        return (nativeObj->EventState, nativeObj->Visibility, (ulong)nativeObj->RenderFlags);
    }

    public sealed class TrackedObjectState
    {
        public required uint EntityId { get; init; }
        public uint BaseId { get; set; }
        public uint DataId { get; set; }
        public string ObjectKind { get; set; } = string.Empty;
        public string Name { get; set; } = string.Empty;
        public Vector3 Position { get; set; }
        public bool IsTargetable { get; set; }
        public byte EventState { get; set; }
        public byte Visibility { get; set; }
        public ulong RenderFlags { get; set; }
        public bool InProximity { get; set; }
        public float LastDistXZ { get; set; }
        public float LastDistY { get; set; }
        public int TrophyBitIndex { get; set; } = -1;
        public bool Collected { get; set; }
    }

    private sealed class SessionWriterState : IDisposable
    {
        public required string SessionDir { get; init; }
        public required CaptureSessionMeta Meta { get; init; }
        public required Channel<TelemetryFrame> TelemetryChannel { get; init; }
        public required Channel<WorldObjectEvent> ObjectChannel { get; init; }
        public required Channel<CapturedPacketEntry> PacketChannel { get; init; }
        public required Channel<AutoPilotTraceFrame> AutoPilotChannel { get; init; }
        public required Task PumpTask { get; init; }
        public List<RecordedFrame> RecordedFrames { get; } = new(4096);

        public void Dispose()
        {
            TelemetryChannel.Writer.TryComplete();
            ObjectChannel.Writer.TryComplete();
            PacketChannel.Writer.TryComplete();
            AutoPilotChannel.Writer.TryComplete();
            try
            {
                PumpTask.Wait(TimeSpan.FromSeconds(5));
            }
            catch
            {
                // ignored on teardown
            }
        }
    }

    private readonly IPluginLog _log;
    private readonly IFramework _framework;
    private readonly IClientState _clientState;
    private readonly IObjectTable _objectTable;
    private readonly ICondition _condition;
    private readonly Configuration _config;
    private readonly ZonePacketCapture _packetCapture;
    private readonly object _stateLock = new();

    private SessionWriterState? _session;
    private Vector3 _prevPos;
    private long _sessionStartTicks;
    private long _prevFrameTicks;
    private long _apFrameCounter;
    private uint[] _lastStatusSet = [];
    private readonly Dictionary<uint, TrackedObjectState> _trackedObjs = new();
    private int _nextTrophyBit;
    private ushort _trophyMask;

    public bool IsCapturing { get; private set; }
    public string ActiveSessionDir => _session?.SessionDir ?? string.Empty;
    public float ElapsedSec { get; private set; }
    public long FrameCount { get; private set; }
    public long AutoPilotFrameCount { get; private set; }
    public long PacketCountRx { get; private set; }
    public long PacketCountTx { get; private set; }
    public long ObjectEventCount { get; private set; }
    public string LastSavedDir { get; private set; } = string.Empty;

    public Vector3 LivePosition { get; private set; }
    public float LiveYawRad { get; private set; }
    public float LiveSpeedXZ { get; private set; }
    public float LiveVy { get; private set; }
    public bool LiveIsJumping { get; private set; }
    public bool LiveIsWalking { get; private set; }
    public bool LiveHasJog { get; private set; }
    public bool LiveHasSprint { get; private set; }

    public TelemetryCaptureManager(
        IPluginLog log,
        IFramework framework,
        IClientState clientState,
        IObjectTable objectTable,
        ICondition condition,
        Configuration config,
        ZonePacketCapture packetCapture)
    {
        _log = log;
        _framework = framework;
        _clientState = clientState;
        _objectTable = objectTable;
        _condition = condition;
        _config = config;
        _packetCapture = packetCapture;

        _packetCapture.PacketCaptured += OnPacketCaptured;
        _clientState.TerritoryChanged += OnTerritoryChanged;
        _framework.Update += OnFrameworkUpdate;
    }

    public static bool IsLeapOfFaithTerritory(uint territoryId) =>
        LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(territoryId);

    public List<TrackedObjectState> GetTrackedObjectsSnapshot()
    {
        lock (_stateLock)
        {
            return _trackedObjs.Values
                .OrderBy(o => o.LastDistXZ)
                .Select(o => new TrackedObjectState
                {
                    EntityId = o.EntityId,
                    BaseId = o.BaseId,
                    DataId = o.DataId,
                    ObjectKind = o.ObjectKind,
                    Name = o.Name,
                    Position = o.Position,
                    IsTargetable = o.IsTargetable,
                    EventState = o.EventState,
                    Visibility = o.Visibility,
                    RenderFlags = o.RenderFlags,
                    InProximity = o.InProximity,
                    LastDistXZ = o.LastDistXZ,
                    LastDistY = o.LastDistY,
                    TrophyBitIndex = o.TrophyBitIndex,
                    Collected = o.Collected
                })
                .ToList();
        }
    }

    public bool StartCapture(string? reason = null)
    {
        lock (_stateLock)
        {
            if (IsCapturing)
                return false;

            long nowUtcMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
            uint territoryId = _clientState.TerritoryType;
            var lp = _objectTable.LocalPlayer;
            Vector3 startPos = lp?.Position ?? Vector3.Zero;

            string stamp = DateTimeOffset.FromUnixTimeMilliseconds(nowUtcMs).ToLocalTime().ToString("yyyyMMdd_HHmmss");
            string dirName = $"{stamp}_T{territoryId}";
            string sessionDir = Path.Combine(_config.OutputDirectory, dirName);
            Directory.CreateDirectory(sessionDir);

            var meta = new CaptureSessionMeta
            {
                SessionId = dirName,
                PluginVersion = Plugin.PluginVersion,
                GameVersion = _packetCapture.GameVersion,
                StartedUtcMs = nowUtcMs,
                TerritoryId = territoryId,
                LocalPlayerEntityId = lp?.EntityId ?? 0,
                StartPosition = [startPos.X, startPos.Y, startPos.Z],
                PacketHooksActive = _packetCapture.ZoneRxActive && _packetCapture.ZoneTxActive,
                UnscramblerActive = _packetCapture.UnscramblerActive,
                ObfuscationOverrideUsed = _packetCapture.ObfuscationOverrideUsed,
                Notes = reason ?? string.Empty
            };

            File.WriteAllText(
                Path.Combine(sessionDir, "meta.json"),
                JsonSerializer.Serialize(meta, CaptureJson.IndentedOptions));

            var telChan = Channel.CreateUnbounded<TelemetryFrame>(new UnboundedChannelOptions { SingleReader = true });
            var objChan = Channel.CreateUnbounded<WorldObjectEvent>(new UnboundedChannelOptions { SingleReader = true });
            var pktChan = Channel.CreateUnbounded<CapturedPacketEntry>(new UnboundedChannelOptions { SingleReader = true });
            var apChan = Channel.CreateUnbounded<AutoPilotTraceFrame>(new UnboundedChannelOptions { SingleReader = true });

            var pump = Task.WhenAll(
                PumpJsonlAsync(Path.Combine(sessionDir, "telemetry.jsonl"), telChan.Reader),
                PumpJsonlAsync(Path.Combine(sessionDir, "objects.jsonl"), objChan.Reader),
                PumpJsonlAsync(Path.Combine(sessionDir, "packets.jsonl"), pktChan.Reader),
                PumpJsonlAsync(Path.Combine(sessionDir, "autopilot.jsonl"), apChan.Reader));

            _session = new SessionWriterState
            {
                SessionDir = sessionDir,
                Meta = meta,
                TelemetryChannel = telChan,
                ObjectChannel = objChan,
                PacketChannel = pktChan,
                AutoPilotChannel = apChan,
                PumpTask = pump
            };

            long nowTicks = Stopwatch.GetTimestamp();
            _prevPos = startPos;
            _sessionStartTicks = nowTicks;
            _prevFrameTicks = nowTicks;
            _lastStatusSet = [];
            _trackedObjs.Clear();
            _nextTrophyBit = 0;
            _trophyMask = 0;
            ElapsedSec = 0f;
            FrameCount = 0;
            _apFrameCounter = 0;
            AutoPilotFrameCount = 0;
            PacketCountRx = 0;
            PacketCountTx = 0;
            ObjectEventCount = 0;
            IsCapturing = true;

            if (_config.CaptureZonePackets)
            {
                _packetCapture.BeginSession(nowUtcMs);
                meta.ObfuscationOverrideUsed = _packetCapture.ObfuscationOverrideUsed;
            }

            if (lp != null)
                EmitObjectSnapshot(lp, 0f, nowUtcMs, isInitialSnapshot: true);

            _log.Information($"[TelemetryCaptureManager] Capture started -> {sessionDir}");
            return true;
        }
    }

    public string StopCapture(bool waitForFlush = false)
    {
        SessionWriterState? finished;
        lock (_stateLock)
        {
            if (!IsCapturing || _session == null)
                return string.Empty;

            _packetCapture.EndSession();
            IsCapturing = false;
            finished = _session;
            _session = null;
        }

        long endUtcMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        finished.Meta.EndedUtcMs = endUtcMs;
        finished.Meta.ObfuscationOverrideUsed = _packetCapture.ObfuscationOverrideUsed;

        finished.TelemetryChannel.Writer.TryComplete();
        finished.ObjectChannel.Writer.TryComplete();
        finished.PacketChannel.Writer.TryComplete();
        finished.AutoPilotChannel.Writer.TryComplete();

        string savedDir = finished.SessionDir;
        long frameCount = FrameCount;
        long rxCount = PacketCountRx;
        long txCount = PacketCountTx;
        LastSavedDir = savedDir;

        void FinalizeCaptureFiles()
        {
            try
            {
                finished.PumpTask.Wait(TimeSpan.FromSeconds(5));
            }
            catch
            {
                // ignored on teardown
            }

            try
            {
                File.WriteAllText(
                    Path.Combine(savedDir, "meta.json"),
                    JsonSerializer.Serialize(finished.Meta, CaptureJson.IndentedOptions));

                var run = new RecordedRun
                {
                    CourseName = $"Capture T{finished.Meta.TerritoryId}",
                    TerritoryId = finished.Meta.TerritoryId,
                    VariantCode = "live",
                    Notes = finished.Meta.Notes,
                    Frames = finished.RecordedFrames
                };
                run.SaveJson(Path.Combine(savedDir, "recorded_run.json"));
            }
            catch (Exception ex)
            {
                _log.Error(ex, "[TelemetryCaptureManager] Error writing final capture metadata.");
            }

            _log.Information($"[TelemetryCaptureManager] Capture saved ({frameCount} frames, Rx={rxCount}, Tx={txCount}) -> {savedDir}");
        }

        if (waitForFlush)
            FinalizeCaptureFiles();
        else
            Task.Run(FinalizeCaptureFiles);

        return savedDir;
    }

    public void Dispose()
    {
        _framework.Update -= OnFrameworkUpdate;
        _clientState.TerritoryChanged -= OnTerritoryChanged;
        _packetCapture.PacketCaptured -= OnPacketCaptured;
        StopCapture(waitForFlush: true);
    }

    private void OnTerritoryChanged(uint territoryId)
    {
        if (!_config.AutoCaptureLeapOfFaith)
            return;

        if (IsLeapOfFaithTerritory(territoryId))
        {
            if (IsCapturing)
                StopCapture();
            StartCapture($"Auto-entered Leap of Faith T{territoryId}");
        }
        else if (IsCapturing)
        {
            StopCapture();
        }
    }

    public float GetSessionElapsedSec() =>
        IsCapturing && _sessionStartTicks > 0
            ? MathF.Max(0f, (float)((Stopwatch.GetTimestamp() - _sessionStartTicks) / (double)Stopwatch.Frequency))
            : 0f;

    public void RecordAutoPilotFrame(AutoPilotTraceFrame frame)
    {
        var session = _session;
        if (!IsCapturing || session == null)
            return;

        session.AutoPilotChannel.Writer.TryWrite(frame);
        AutoPilotFrameCount = Interlocked.Increment(ref _apFrameCounter);
    }

    private void OnPacketCaptured(CapturedPacketEntry entry)
    {
        var session = _session;
        if (!IsCapturing || session == null)
            return;

        if (entry.Dir == "Rx")
            Interlocked.Increment(ref _pktRxCounter);
        else
            Interlocked.Increment(ref _pktTxCounter);

        PacketCountRx = Interlocked.Read(ref _pktRxCounter);
        PacketCountTx = Interlocked.Read(ref _pktTxCounter);
        session.PacketChannel.Writer.TryWrite(entry);
    }

    private long _pktRxCounter;
    private long _pktTxCounter;

    private unsafe void OnFrameworkUpdate(IFramework framework)
    {
        var lp = _objectTable.LocalPlayer;
        if (lp == null)
            return;

        long nowUtcMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        long nowTicks = Stopwatch.GetTimestamp();
        Vector3 pos = lp.Position;
        float yaw = lp.Rotation;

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
        var statuses = new List<uint>(8);
        foreach (var st in lp.StatusList)
        {
            uint id = st.StatusId;
            if (id == 0)
                continue;
            statuses.Add(id);
            if (id == LeapOfFaithProtocolConstants.StatusJog) hasJog = true;
            else if (id == LeapOfFaithProtocolConstants.StatusSprint) hasSprint = true;
        }

        float dt = _prevFrameTicks > 0
            ? MathF.Max(1e-4f, (float)((nowTicks - _prevFrameTicks) / (double)Stopwatch.Frequency))
            : (1f / 60f);
        Vector3 vel = _prevFrameTicks > 0 ? (pos - _prevPos) / dt : Vector3.Zero;
        float speedXZ = MathF.Sqrt(vel.X * vel.X + vel.Z * vel.Z);

        LivePosition = pos;
        LiveYawRad = yaw;
        LiveSpeedXZ = speedXZ;
        LiveVy = vel.Y;
        LiveIsJumping = isJumping;
        LiveIsWalking = isWalking;
        LiveHasJog = hasJog;
        LiveHasSprint = hasSprint;

        bool betweenAreas = _condition[ConditionFlag.BetweenAreas];
        bool occupiedInEvent = _condition[ConditionFlag.OccupiedInEvent];
        JumpState jumpState = NativeMovementExecutor.ReadNativeJumpState(isJumping, vel.Y);

        lock (_stateLock)
        {
            if (IsCapturing && _session != null)
            {
                float timeSec = _sessionStartTicks > 0
                    ? MathF.Max(0f, (float)((nowTicks - _sessionStartTicks) / (double)Stopwatch.Frequency))
                    : 0f;
                ElapsedSec = timeSec;

                UpdateObjectTracking(lp, timeSec, nowUtcMs, isJumping);

                uint[]? statusDelta = null;
                uint[] curStatuses = statuses.ToArray();
                if (!curStatuses.AsSpan().SequenceEqual(_lastStatusSet))
                {
                    _lastStatusSet = curStatuses;
                    statusDelta = curStatuses;
                }

                var frame = new TelemetryFrame(
                    timeSec,
                    nowUtcMs,
                    pos.X,
                    pos.Y,
                    pos.Z,
                    yaw,
                    vel.X,
                    vel.Y,
                    vel.Z,
                    speedXZ,
                    isJumping,
                    isWalking,
                    hasJog,
                    hasSprint,
                    betweenAreas,
                    occupiedInEvent,
                    jumpState,
                    _trophyMask,
                    statusDelta);

                _session.TelemetryChannel.Writer.TryWrite(frame);
                _session.RecordedFrames.Add(new RecordedFrame(
                    timeSec,
                    pos.X,
                    pos.Y,
                    pos.Z,
                    yaw,
                    vel.X,
                    vel.Y,
                    vel.Z,
                    jumpState,
                    _trophyMask));

                FrameCount++;
                PacketCountRx = Interlocked.Read(ref _pktRxCounter);
                PacketCountTx = Interlocked.Read(ref _pktTxCounter);
            }
            else
            {
                RefreshIdlePreviewObjects(pos);
            }
        }

        _prevPos = pos;
        _prevFrameTicks = nowTicks;
    }

    private void RefreshIdlePreviewObjects(Vector3 playerPos)
    {
        _trackedObjs.Clear();
        foreach (var obj in _objectTable.EventObjects)
        {
            if (obj == null) continue;
            float dx = obj.Position.X - playerPos.X;
            float dz = obj.Position.Z - playerPos.Z;
            var (evState, vis, renderFlags) = ReadNativeObjectState(obj);
            _trackedObjs[obj.EntityId] = new TrackedObjectState
            {
                EntityId = obj.EntityId,
                BaseId = obj.BaseId,
                DataId = obj.BaseId,
                ObjectKind = obj.ObjectKind.ToString(),
                Name = obj.Name.TextValue,
                Position = obj.Position,
                IsTargetable = obj.IsTargetable,
                EventState = evState,
                Visibility = vis,
                RenderFlags = renderFlags,
                LastDistXZ = MathF.Sqrt(dx * dx + dz * dz),
                LastDistY = obj.Position.Y - playerPos.Y
            };
        }
    }

    private void EmitObjectSnapshot(IGameObject lp, float timeSec, long nowUtcMs, bool isInitialSnapshot)
    {
        if (isInitialSnapshot)
        {
            _pktRxCounter = 0;
            _pktTxCounter = 0;
        }
        UpdateObjectTracking(lp, timeSec, nowUtcMs, LiveIsJumping, initialSnapshot: isInitialSnapshot);
    }

    private void UpdateObjectTracking(IGameObject lp, float timeSec, long nowUtcMs, bool playerIsJumping, bool initialSnapshot = false)
    {
        var session = _session;
        if (session == null)
            return;

        Vector3 pPos = lp.Position;
        var seenIds = new HashSet<uint>();
        float proxRadius = MathF.Max(0.5f, _config.ProximityRadiusXZ);

        foreach (var obj in _objectTable.EventObjects)
        {
            if (obj == null)
                continue;

            uint eid = obj.EntityId;
            seenIds.Add(eid);

            float dx = obj.Position.X - pPos.X;
            float dz = obj.Position.Z - pPos.Z;
            float dXZ = MathF.Sqrt(dx * dx + dz * dz);
            float dY = obj.Position.Y - pPos.Y;
            bool inProx = dXZ <= proxRadius && MathF.Abs(dY) <= 3.0f;
            var (evState, vis, renderFlags) = ReadNativeObjectState(obj);

            if (!_trackedObjs.TryGetValue(eid, out var tracked))
            {
                int bitIdx = (!IsNonTrophyEventObj(obj.BaseId) && _nextTrophyBit < 16) ? _nextTrophyBit++ : -1;
                tracked = new TrackedObjectState
                {
                    EntityId = eid,
                    BaseId = obj.BaseId,
                    DataId = obj.BaseId,
                    ObjectKind = obj.ObjectKind.ToString(),
                    Name = obj.Name.TextValue,
                    Position = obj.Position,
                    IsTargetable = obj.IsTargetable,
                    EventState = evState,
                    Visibility = vis,
                    RenderFlags = renderFlags,
                    InProximity = inProx,
                    LastDistXZ = dXZ,
                    LastDistY = dY,
                    TrophyBitIndex = bitIdx
                };
                _trackedObjs[eid] = tracked;

                EmitObjectEvent(session, timeSec, nowUtcMs, initialSnapshot ? "Snapshot" : "Spawn", tracked, playerIsJumping);
                if (inProx)
                    EmitObjectEvent(session, timeSec, nowUtcMs, "ProximityEnter", tracked, playerIsJumping);
            }
            else
            {
                tracked.Position = obj.Position;
                tracked.LastDistXZ = dXZ;
                tracked.LastDistY = dY;

                if (tracked.IsTargetable != obj.IsTargetable)
                {
                    tracked.IsTargetable = obj.IsTargetable;
                    EmitObjectEvent(session, timeSec, nowUtcMs, "TargetableChanged", tracked, playerIsJumping);
                }

                if (tracked.EventState != evState || tracked.Visibility != vis || tracked.RenderFlags != renderFlags)
                {
                    tracked.EventState = evState;
                    tracked.Visibility = vis;
                    tracked.RenderFlags = renderFlags;

                    if (!tracked.Collected && !IsNonTrophyEventObj(tracked.BaseId) && (vis != 0 || renderFlags != 0 || evState != 0))
                    {
                        tracked.Collected = true;
                        if (tracked.TrophyBitIndex >= 0 && tracked.TrophyBitIndex < 16)
                            _trophyMask |= (ushort)(1 << tracked.TrophyBitIndex);
                    }

                    EmitObjectEvent(session, timeSec, nowUtcMs, "StateChanged", tracked, playerIsJumping);
                }

                if (tracked.InProximity != inProx)
                {
                    tracked.InProximity = inProx;
                    EmitObjectEvent(session, timeSec, nowUtcMs, inProx ? "ProximityEnter" : "ProximityLeave", tracked, playerIsJumping);
                }
            }
        }

        var removedIds = new List<uint>();
        foreach (var kv in _trackedObjs)
        {
            if (!seenIds.Contains(kv.Key))
            {
                float dx = kv.Value.Position.X - pPos.X;
                float dz = kv.Value.Position.Z - pPos.Z;
                float distXZ = MathF.Sqrt(dx * dx + dz * dz);
                kv.Value.LastDistXZ = distXZ;
                kv.Value.LastDistY = kv.Value.Position.Y - pPos.Y;

                if (!kv.Value.Collected && !IsNonTrophyEventObj(kv.Value.BaseId) && distXZ <= 25.0f)
                {
                    kv.Value.Collected = true;
                    if (kv.Value.TrophyBitIndex >= 0 && kv.Value.TrophyBitIndex < 16)
                        _trophyMask |= (ushort)(1 << kv.Value.TrophyBitIndex);
                }

                EmitObjectEvent(session, timeSec, nowUtcMs, "Despawn", kv.Value, playerIsJumping);
                removedIds.Add(kv.Key);
            }
        }

        foreach (uint rid in removedIds)
            _trackedObjs.Remove(rid);
    }

    private void EmitObjectEvent(SessionWriterState session, float timeSec, long nowUtcMs, string kind, TrackedObjectState obj, bool playerIsJumping)
    {
        session.ObjectChannel.Writer.TryWrite(new WorldObjectEvent(
            timeSec,
            nowUtcMs,
            kind,
            obj.EntityId,
            obj.BaseId,
            obj.DataId,
            obj.ObjectKind,
            obj.Name,
            obj.Position.X,
            obj.Position.Y,
            obj.Position.Z,
            obj.LastDistXZ,
            obj.LastDistY,
            playerIsJumping,
            obj.EventState,
            obj.Visibility,
            obj.RenderFlags));
        ObjectEventCount++;
    }

    private static async Task PumpJsonlAsync<T>(string path, ChannelReader<T> reader)
    {
        await using var writer = new StreamWriter(path, append: false);
        await foreach (var item in reader.ReadAllAsync())
        {
            await writer.WriteLineAsync(JsonSerializer.Serialize(item, CaptureJson.DefaultOptions));
        }
        await writer.FlushAsync();
    }
}
