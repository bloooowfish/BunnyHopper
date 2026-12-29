using System;
using System.Collections.Generic;
using System.Text.Json;
using System.Text.Json.Serialization;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Capture;

public static class CaptureJson
{
    public static readonly JsonSerializerOptions DefaultOptions = new()
    {
        WriteIndented = false,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        Converters = { new JsonStringEnumConverter() }
    };

    public static readonly JsonSerializerOptions IndentedOptions = new()
    {
        WriteIndented = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        Converters = { new JsonStringEnumConverter() }
    };
}

public sealed class CaptureSessionMeta
{
    public string SessionId { get; set; } = string.Empty;
    public string PluginVersion { get; set; } = string.Empty;
    public string GameVersion { get; set; } = string.Empty;
    public long StartedUtcMs { get; set; }
    public long EndedUtcMs { get; set; }
    public uint TerritoryId { get; set; }
    public uint LocalPlayerEntityId { get; set; }
    public float[] StartPosition { get; set; } = [0f, 0f, 0f];
    public bool PacketHooksActive { get; set; }
    public bool UnscramblerActive { get; set; }
    public bool ObfuscationOverrideUsed { get; set; }
    public string Notes { get; set; } = string.Empty;
}

public sealed record TelemetryFrame(
    float TimeSec,
    long UtcMs,
    float X,
    float Y,
    float Z,
    float YawRad,
    float Vx,
    float Vy,
    float Vz,
    float SpeedXZ,
    bool IsJumping,
    bool IsWalking,
    bool HasJog,
    bool HasSprint,
    bool BetweenAreas,
    bool OccupiedInEvent,
    JumpState State,
    ushort TrophyMask,
    uint[]? StatusIds = null);

public sealed record WorldObjectEvent(
    float TimeSec,
    long UtcMs,
    string EventKind,
    uint EntityId,
    uint BaseId,
    uint DataId,
    string ObjectKind,
    string Name,
    float X,
    float Y,
    float Z,
    float PlayerDistXZ,
    float PlayerDistY,
    bool PlayerIsJumping,
    byte? EventState = null,
    byte? Visibility = null,
    ulong? RenderFlags = null);

public sealed record CapturedPacketEntry(
    float TimeSec,
    long UtcMs,
    string Dir,
    ushort PacketType,
    ushort Opcode,
    uint SrcEntity,
    uint DstEntity,
    ushort ServerId,
    uint IpcTimestamp,
    bool Unscrambled,
    int Length,
    string PayloadHex);

public sealed record AutoPilotTraceFrame(
    float TimeSec,
    long UtcMs,
    float DtSec,
    string Mode,
    string SubState,
    int ActiveSeg,
    int ActiveWp,
    float DesiredDirX,
    float DesiredDirZ,
    string DesiredSpeed,
    bool TriggerJump,
    bool TriggerSprint,
    bool RequestReplan,
    float PlayerX,
    float PlayerY,
    float PlayerZ,
    float SpeedXZ,
    float YawRad,
    float CameraDirH,
    bool LegacyMode,
    bool UserInputDetected,
    string StatusText);
