using System;
using System.IO;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
using Dalamud.Hooking;
using Dalamud.Plugin.Services;
using FFXIVClientStructs.FFXIV.Client.System.Framework;
using LeapOfFaith.Core.Capture;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.Native;
using Unscrambler;
using Unscrambler.Constants;
using Unscrambler.Derivation;
using Unscrambler.Unscramble;

namespace LeapOfFaith.Recorder.Capture;

public sealed unsafe class ZonePacketCapture : IDisposable
{
    private const string GenericRxSignature = "E8 ?? ?? ?? ?? 4C 8B 47 10 44 8B 4F 1C 45";
    private const string GenericTxSignature = "40 53 56 48 83 EC 38 48 8B D9 48 8B F2 8B";

    private delegate nuint RxPrototype(byte* data, byte* a2, nuint a3, nuint a4, nuint a5);
    private delegate nuint TxPrototype(byte* data, nint a2);

    [StructLayout(LayoutKind.Sequential, Pack = 1)]
    private struct FrameHeader
    {
        public fixed byte Prefix[16];
        public ulong TimeValue;
        public uint TotalSize;
        public ushort Protocol;
        public ushort Count;
        public byte Version;
        public byte Compression;
        public ushort Unknown;
        public uint DecompressedLength;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 1)]
    private struct PacketElementHeader
    {
        public uint Size;
        public uint SrcEntity;
        public uint DstEntity;
        public ushort Type;
        public ushort Padding;
    }

    [StructLayout(LayoutKind.Sequential, Pack = 1)]
    private struct PacketIpcHeader
    {
        public ushort Unknown;
        public ushort Type;
        public ushort Padding01;
        public ushort ServerId;
        public uint Timestamp;
        public uint Padding02;
    }

    [StructLayout(LayoutKind.Explicit)]
    private struct DispatcherKeysView
    {
        [FieldOffset(0x18)] public uint GameSessionRandom;
        [FieldOffset(0x1C)] public uint LastPacketRandom;
        [FieldOffset(0x20)] public uint Key0;
        [FieldOffset(0x24)] public uint Key1;
        [FieldOffset(0x28)] public uint Key2;
    }

    private enum CompressionType : byte
    {
        None = 0,
        Zlib = 1,
        Oodle = 2
    }

    private enum PacketType : ushort
    {
        Ipc = 3
    }

    private readonly IPluginLog _log;
    private readonly Hook<RxPrototype>? _zoneRxHook;
    private readonly Hook<TxPrototype>? _zoneTxHook;
    private readonly VersionConstants? _versionConstants;
    private readonly IKeyGenerator? _keyGenerator;
    private readonly IUnscrambler? _unscrambler;
    private readonly object _rxLock = new();
    private readonly object _txLock = new();
    private readonly byte[] _rxScratch = new byte[65536];
    private readonly byte[] _txScratch = new byte[65536];

    private long _sessionStartUtcMs;
    private volatile bool _capturing;
    private volatile bool _liveRxEnabled;
    private long _rxHookCalls;
    private long _txHookCalls;

    public string GameVersion { get; }
    public bool ZoneRxActive { get; }
    public bool ZoneTxActive { get; }
    public bool UnscramblerActive { get; }
    public bool ObfuscationOverrideUsed { get; private set; }
    public bool LiveRxEnabled => _liveRxEnabled;
    public string StatusNote { get; } = string.Empty;
    public string HookSummary { get; } = string.Empty;
    public long RxHookCallCount => Interlocked.Read(ref _rxHookCalls);
    public long TxHookCallCount => Interlocked.Read(ref _txHookCalls);

    public event Action<CapturedPacketEntry>? PacketCaptured;
    public event Action<ParsedRxSelfEvent>? LiveRxSelfEvent;

    public ZonePacketCapture(IPluginLog log, ISigScanner sigScanner, IGameInteropProvider hooks)
    {
        _log = log;
        GameVersion = ReadRunningGameVersion();

        try
        {
            _versionConstants = VersionConstants.ForGameVersion(GameVersion);
            _keyGenerator = KeyGeneratorFactory.ForGameVersion(GameVersion);
            _unscrambler = UnscramblerFactory.ForGameVersion(GameVersion);
            UnscramblerActive = _versionConstants != null && _keyGenerator != null && _unscrambler != null;
        }
        catch (Exception ex)
        {
            UnscramblerActive = false;
            StatusNote = $"Unscrambler init skipped for version '{GameVersion}': {ex.Message}";
            _log.Warning(ex, "[ZonePacketCapture] Unscrambler initialization failed; raw packets only.");
        }

        try
        {
            nint moduleBase = sigScanner.Module.BaseAddress;
            nint searchTextBase = sigScanner.TextSectionBase;
            nint liveTextBase = moduleBase + (nint)sigScanner.TextSectionOffset;
            int textSize = sigScanner.TextSectionSize;

            _log.Information(
                $"[ZonePacketCapture] Scan bases: IsCopy={sigScanner.IsCopy}, ModuleBase=0x{moduleBase:X}, SearchText=0x{searchTextBase:X}, LiveText=0x{liveTextBase:X}, TextSize=0x{textSize:X}");

            string rxRvaStr = "-";
            string txRvaStr = "-";

            var rxPtrs = TextSectionMultiScanner.ScanText(searchTextBase, liveTextBase, textSize, GenericRxSignature, 3);
            if (rxPtrs.Count >= 3)
            {
                nint rxTarget = rxPtrs[2];
                rxRvaStr = $"0x{(long)(rxTarget - moduleBase):X}";
                _log.Information(
                    $"[ZonePacketCapture] GenericRx matched {rxPtrs.Count}: RVAs=[{string.Join(", ", rxPtrs.ConvertAll(p => $"0x{(long)(p - moduleBase):X}"))}], hooking [2]={rxRvaStr}");
                _zoneRxHook = hooks.HookFromAddress<RxPrototype>(rxTarget, ZoneRxDetour);
                _zoneRxHook.Enable();
                ZoneRxActive = true;
            }
            else
            {
                _log.Warning($"[ZonePacketCapture] Expected 3 GenericRx matches, found {rxPtrs.Count}.");
            }

            var txPtrs = TextSectionMultiScanner.ScanText(searchTextBase, liveTextBase, textSize, GenericTxSignature, 2);
            if (txPtrs.Count >= 2)
            {
                nint txTarget = txPtrs[1];
                txRvaStr = $"0x{(long)(txTarget - moduleBase):X}";
                _log.Information(
                    $"[ZonePacketCapture] GenericTx matched {txPtrs.Count}: RVAs=[{string.Join(", ", txPtrs.ConvertAll(p => $"0x{(long)(p - moduleBase):X}"))}], hooking [1]={txRvaStr}");
                _zoneTxHook = hooks.HookFromAddress<TxPrototype>(txTarget, ZoneTxDetour);
                _zoneTxHook.Enable();
                ZoneTxActive = true;
            }
            else
            {
                _log.Warning($"[ZonePacketCapture] Expected 2 GenericTx matches, found {txPtrs.Count}.");
            }

            HookSummary = $"Rx={rxRvaStr}, Tx={txRvaStr}";
        }
        catch (Exception ex)
        {
            StatusNote = $"Packet hook setup failed: {ex.Message}";
            _log.Warning(ex, "[ZonePacketCapture] Failed to hook ZoneRx/ZoneTx.");
        }

        SyncKeysFromLiveDispatcher();
    }

    public bool SyncKeysFromLiveDispatcher()
    {
        if (_keyGenerator == null)
            return false;

        try
        {
            var framework = Framework.Instance();
            if (framework == null)
                return false;
            var nmp = framework->NetworkModuleProxy;
            if (nmp == null)
                return false;
            var rcb = nmp->ReceiverCallback;
            if (rcb == null)
                return false;

            var dispatcher = (DispatcherKeysView*)&rcb->PacketDispatcher;
            uint gameRandom = dispatcher->GameSessionRandom;
            uint packetRandom = dispatcher->LastPacketRandom;
            bool overrideActive = dispatcher->Key0 >= gameRandom + packetRandom;
            ObfuscationOverrideUsed = overrideActive;

            if (overrideActive)
            {
                _keyGenerator.Keys[0] = (byte)(dispatcher->Key0 - gameRandom - packetRandom);
                _keyGenerator.Keys[1] = (byte)(dispatcher->Key1 - gameRandom - packetRandom);
                _keyGenerator.Keys[2] = (byte)(dispatcher->Key2 - gameRandom - packetRandom);
            }
            else
            {
                _keyGenerator.Keys[0] = 0;
                _keyGenerator.Keys[1] = 0;
                _keyGenerator.Keys[2] = 0;
            }

            _log.Information(
                $"[ZonePacketCapture] Live key sync: override={overrideActive}, gameVer={GameVersion}, keys=[{_keyGenerator.Keys[0]},{_keyGenerator.Keys[1]},{_keyGenerator.Keys[2]}]");
            return true;
        }
        catch (Exception ex)
        {
            _log.Warning(ex, "[ZonePacketCapture] Failed reading PacketDispatcher keys.");
            return false;
        }
    }

    public void BeginSession(long sessionStartUtcMs)
    {
        SyncKeysFromLiveDispatcher();
        _sessionStartUtcMs = sessionStartUtcMs;
        _capturing = true;
    }

    public void EndSession()
    {
        _capturing = false;
    }

    public void SetLiveRxEnabled(bool enabled)
    {
        if (enabled && !_liveRxEnabled)
            SyncKeysFromLiveDispatcher();
        _liveRxEnabled = enabled;
    }

    public void Dispose()
    {
        _capturing = false;
        _zoneRxHook?.Disable();
        _zoneTxHook?.Disable();
        _zoneRxHook?.Dispose();
        _zoneTxHook?.Dispose();
    }

    private nuint ZoneRxDetour(byte* data, byte* a2, nuint a3, nuint a4, nuint a5)
    {
        Interlocked.Increment(ref _rxHookCalls);
        nuint ret = _zoneRxHook!.Original(data, a2, a3, a4, a5);
        try
        {
            if (data != null && *(uint*)(data + 28) == 0)
            {
                byte* framePtr = (byte*)*(nint*)(data + 16);
                if (framePtr != null)
                {
                    lock (_rxLock)
                        ProcessFrame("Rx", framePtr);
                }
            }
        }
        catch (Exception ex)
        {
            _log.Error(ex, "[ZonePacketCapture] ZoneRxDetour error.");
        }
        return ret;
    }

    private nuint ZoneTxDetour(byte* data, nint a2)
    {
        Interlocked.Increment(ref _txHookCalls);
        try
        {
            if (_capturing && data != null)
            {
                nuint* ptr = (nuint*)data + 4;
                byte* framePtr = (byte*)*ptr;
                if (framePtr != null)
                {
                    lock (_txLock)
                        ProcessFrame("Tx", framePtr);
                }
            }
        }
        catch (Exception ex)
        {
            _log.Error(ex, "[ZonePacketCapture] ZoneTxDetour error.");
        }
        return _zoneTxHook!.Original(data, a2);
    }

    private void ProcessFrame(string direction, byte* framePtr)
    {
        int headerSize = Unsafe.SizeOf<FrameHeader>();
        FrameHeader header = Unsafe.ReadUnaligned<FrameHeader>(framePtr);
        if (header.TotalSize < (uint)headerSize || header.TotalSize > 1024 * 1024)
            return;

        if (header.Compression != (byte)CompressionType.None)
            return;

        var data = new ReadOnlySpan<byte>(framePtr + headerSize, (int)header.TotalSize - headerSize);
        int pktHdrSize = Unsafe.SizeOf<PacketElementHeader>();
        int ipcHdrSize = Unsafe.SizeOf<PacketIpcHeader>();
        int offset = 0;

        bool isRx = direction == "Rx";
        bool captureNow = _capturing;
        bool liveRxNow = isRx && _liveRxEnabled;
        long nowUtcMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        float timeSec = captureNow ? MathF.Max(0f, (nowUtcMs - _sessionStartUtcMs) * 0.001f) : 0f;

        for (int i = 0; i < header.Count; i++)
        {
            if (offset + pktHdrSize > data.Length)
                break;

            PacketElementHeader pktHdr = MemoryMarshal.Read<PacketElementHeader>(data.Slice(offset, pktHdrSize));
            if (pktHdr.Size < (uint)pktHdrSize || offset + (int)pktHdr.Size > data.Length)
                break;

            var pktBody = data.Slice(offset + pktHdrSize, (int)pktHdr.Size - pktHdrSize);
            ushort opcode = 0;
            ushort serverId = 0;
            uint ipcTs = 0;
            bool isIpc = pktHdr.Type == (ushort)PacketType.Ipc && pktBody.Length >= ipcHdrSize;

            byte[] scratchBuf = isRx ? _rxScratch : _txScratch;
            Span<byte> mutableCopy = Span<byte>.Empty;
            if (isIpc)
            {
                PacketIpcHeader ipc = MemoryMarshal.Read<PacketIpcHeader>(pktBody.Slice(0, ipcHdrSize));
                if (pktBody.Length <= scratchBuf.Length)
                {
                    mutableCopy = scratchBuf.AsSpan(0, pktBody.Length);
                    pktBody.CopyTo(mutableCopy);
                    opcode = _unscrambler != null
                        ? OpcodeUtility.GetOpcodeFromPacketAtIpcStart(mutableCopy)
                        : ipc.Type;
                }
                else
                {
                    opcode = ipc.Type;
                }
                serverId = ipc.ServerId;
                ipcTs = ipc.Timestamp;
            }

            // Always track UnknownObfuscationInitOpcode on ZoneRx even while idle so zone hops stay synchronized
            if (isRx && isIpc && !mutableCopy.IsEmpty && _versionConstants != null && _keyGenerator != null &&
                opcode == _versionConstants.UnknownObfuscationInitOpcode)
            {
                _keyGenerator.GenerateFromUnknownInitializer(mutableCopy);
                ObfuscationOverrideUsed = false;
            }

            if (captureNow || liveRxNow)
            {
                bool unscrambled = false;
                ReadOnlySpan<byte> finalSpan = pktBody;

                if (isRx && isIpc && !mutableCopy.IsEmpty && UnscramblerActive && _versionConstants != null && _keyGenerator != null && _unscrambler != null &&
                    _versionConstants.ObfuscatedOpcodes.ContainsValue(opcode) &&
                    (_keyGenerator.ObfuscationEnabled || ObfuscationOverrideUsed))
                {
                    byte opcodeKey = (byte)_keyGenerator.GetOpcodeBasedKey(opcode);
                    _unscrambler.Unscramble(mutableCopy, _keyGenerator.Keys[0], _keyGenerator.Keys[1], _keyGenerator.Keys[2], opcodeKey);
                    finalSpan = mutableCopy;
                    unscrambled = true;
                }

                if (liveRxNow &&
                    isIpc &&
                    pktHdr.SrcEntity == pktHdr.DstEntity &&
                    finalSpan.Length >= 32 &&
                    LeapOfFaithProtocolConstants.TryParseRxSelfEvent(finalSpan, out var parsedRx))
                {
                    LiveRxSelfEvent?.Invoke(parsedRx);
                }

                if (captureNow)
                {
                    string hex = finalSpan.Length > 0 ? Convert.ToHexString(finalSpan) : string.Empty;
                    PacketCaptured?.Invoke(new CapturedPacketEntry(
                        timeSec,
                        nowUtcMs,
                        direction,
                        pktHdr.Type,
                        opcode,
                        pktHdr.SrcEntity,
                        pktHdr.DstEntity,
                        serverId,
                        ipcTs,
                        unscrambled,
                        finalSpan.Length,
                        hex));
                }
            }

            offset += (int)pktHdr.Size;
        }
    }

    private static string ReadRunningGameVersion()
    {
        try
        {
            string? exe = Environment.ProcessPath;
            if (!string.IsNullOrEmpty(exe))
            {
                string? dir = Directory.GetParent(exe)?.FullName;
                if (!string.IsNullOrEmpty(dir))
                {
                    string verPath = Path.Combine(dir, "ffxivgame.ver");
                    if (File.Exists(verPath))
                        return File.ReadAllText(verPath).Trim();
                }
            }
        }
        catch
        {
            // ignored
        }
        return "0000.00.00.0000.0000";
    }
}
