using System;
using System.Buffers.Binary;
using System.Globalization;
using System.Numerics;

namespace LeapOfFaith.Core.Runtime;

public enum GoalOrExitEventKind
{
    GoalReached = 0,
    DutyExit = 1,
    GoalRewardBanner = 2
}

public enum LaunchPadSyncKind
{
    LaunchArcStarted = 0,
    ControlLocked = 1,
    ControlRestored = 2
}

public enum RxSelfEventKind
{
    None = 0,
    ServerTrophyAck = 1,
    GoalOrExit = 2,
    LaunchPadState = 3,
    GimmickClock = 4
}

public readonly record struct ServerTrophyAckEvent(uint DirectorId, int ServerSlotIndex);

public readonly record struct GoalOrExitEvent(GoalOrExitEventKind Kind, uint DirectorId, uint Param1, uint Param2);

public readonly record struct LaunchPadStateEvent(LaunchPadSyncKind Kind, uint Category, uint Param1, uint Param2);

public readonly record struct GimmickClockEvent(uint DirectorId, uint SubCommand, uint Param2);

public readonly record struct ParsedRxSelfEvent(
    RxSelfEventKind Kind,
    ServerTrophyAckEvent TrophyAck,
    GoalOrExitEvent GoalOrExit,
    LaunchPadStateEvent LaunchPad,
    GimmickClockEvent GimmickClock);

public readonly record struct EntryLaunchPadSpec(
    uint TerritoryId,
    uint LaunchPadBaseId,
    Vector3 SpawnOrigin,
    Vector3 DefaultPadPosition,
    float MaxSpawnIslandRadiusXZ,
    float MaxSpawnIslandDeltaY,
    bool UseObservedObjectPosition = true);

/// <summary>
/// Single Source of Truth for Leap of Faith territory IDs, Director IDs, EventObj BaseIds,
/// Status IDs, and Rx self-packet parsers across Core, Extractor, and Dalamud runtime plugins.
/// </summary>
public static class LeapOfFaithProtocolConstants
{
    public const uint BelahdiaTerritoryId = 792;
    public const uint NymTerritoryId = 899;
    public const uint SylphstepTerritoryId = 1098;

    public const uint BelahdiaDirectorId = 0x8004000C;
    public const uint NymDirectorId = 0x80040018;
    public const uint SylphstepDirectorId = 0x80040027;

    public const uint DirectorIdMask = 0xFFFF0000;
    public const uint DirectorIdPrefix = 0x80040000;

    public const uint StatusSprint = 50;
    public const uint StatusJog = 4209;
    public const uint StatusMoonspore = 3512;

    public const uint GoldTrophyBaseId = 2009588;
    public const uint SilverTrophyBaseId = 2009589;
    public const uint BronzeTrophyBaseId = 2009590;

    public const uint GoalBaseId = 2009601;
    public const string MountainClimbingResultAddonName = "MountainClimbingResult";
    public const uint MountainClimbingResultExitNodeId = 49u;
    public const uint BelahdiaLaunchPadBaseId = 2009650;
    public const uint NymGimmickBaseIdMin = 2010950;
    public const uint NymGimmickBaseIdMax = 2010999;
    public const uint SylphstepLaunchPadBaseId = 2013311;

    public const float MinValidGoalY = -200.0f;

    public const int IpcHeaderSize = 16;
    public const int ExpectedActorControlSelfLength = 56;
    public const int ExpectedDirectorUpdateLength = 32;

    public static bool IsLeapOfFaithTerritory(uint territoryId) =>
        territoryId is BelahdiaTerritoryId or NymTerritoryId or SylphstepTerritoryId;

    public static bool TryGetMapSlug(uint territoryId, out string slug)
    {
        switch (territoryId)
        {
            case BelahdiaTerritoryId:
                slug = "belahdia";
                return true;
            case NymTerritoryId:
                slug = "nym";
                return true;
            case SylphstepTerritoryId:
                slug = "sylphstep";
                return true;
            default:
                slug = string.Empty;
                return false;
        }
    }

    public static string GetDisplayName(uint territoryId) => territoryId switch
    {
        BelahdiaTerritoryId => "Belahdia (792)",
        NymTerritoryId => "Nym (899)",
        SylphstepTerritoryId => "Sylphstep (1098)",
        _ => $"Territory {territoryId}"
    };

    public static bool TryGetDirectorId(uint territoryId, out uint directorId)
    {
        switch (territoryId)
        {
            case BelahdiaTerritoryId:
                directorId = BelahdiaDirectorId;
                return true;
            case NymTerritoryId:
                directorId = NymDirectorId;
                return true;
            case SylphstepTerritoryId:
                directorId = SylphstepDirectorId;
                return true;
            default:
                directorId = 0;
                return false;
        }
    }

    public static bool IsDirectorId(uint value) => (value & DirectorIdMask) == DirectorIdPrefix;

    public static bool IsTrophyBaseId(uint baseId) =>
        baseId is GoldTrophyBaseId or SilverTrophyBaseId or BronzeTrophyBaseId;

    public static string GetTrophyTierLabel(uint baseId) => baseId switch
    {
        GoldTrophyBaseId => "Gold",
        SilverTrophyBaseId => "Silver",
        BronzeTrophyBaseId => "Bronze",
        _ => "Unknown"
    };

    public static bool IsGoalBaseId(uint baseId) => baseId == GoalBaseId;

    public static bool IsValidGoalPosition(Vector3 position) => position.Y > MinValidGoalY;

    public static bool TryGetEntryLaunchPadSpec(uint territoryId, out EntryLaunchPadSpec spec)
    {
        switch (territoryId)
        {
            case BelahdiaTerritoryId:
                spec = new EntryLaunchPadSpec(
                    BelahdiaTerritoryId,
                    BelahdiaLaunchPadBaseId,
                    new Vector3(-71.76f, -59.90f, -53.49f),
                    new Vector3(-65.56f, -59.81f, -56.36f),
                    24.0f,
                    3.0f,
                    UseObservedObjectPosition: true);
                return true;

            case NymTerritoryId:
                spec = new EntryLaunchPadSpec(
                    NymTerritoryId,
                    NymGimmickBaseIdMin,
                    new Vector3(-2.48f, 141.00f, -3.61f),
                    new Vector3(5.45f, 141.15f, 5.65f),
                    24.0f,
                    3.0f,
                    UseObservedObjectPosition: false);
                return true;

            case SylphstepTerritoryId:
                spec = new EntryLaunchPadSpec(
                    SylphstepTerritoryId,
                    SylphstepLaunchPadBaseId,
                    new Vector3(-0.28f, 28.50f, 25.36f),
                    new Vector3(0.00f, 28.61f, 6.00f),
                    26.0f,
                    3.0f,
                    UseObservedObjectPosition: true);
                return true;

            default:
                spec = default;
                return false;
        }
    }

    public static bool IsEntryLaunchPadObject(uint territoryId, uint baseId, Vector3 position)
    {
        if (!TryGetEntryLaunchPadSpec(territoryId, out var spec) || baseId != spec.LaunchPadBaseId)
            return false;

        float dx = position.X - spec.DefaultPadPosition.X;
        float dz = position.Z - spec.DefaultPadPosition.Z;
        return dx * dx + dz * dz <= 6.0f * 6.0f &&
               MathF.Abs(position.Y - spec.DefaultPadPosition.Y) <= 2.5f;
    }

    public static bool IsOnEntrySpawnIsland(
        uint territoryId,
        Vector3 playerPos,
        Vector3? observedPadPos,
        out Vector3 targetPadPos)
    {
        if (!TryGetEntryLaunchPadSpec(territoryId, out var spec))
        {
            targetPadPos = default;
            return false;
        }

        targetPadPos = (spec.UseObservedObjectPosition && observedPadPos.HasValue) ? observedPadPos.Value : spec.DefaultPadPosition;
        if (MathF.Abs(playerPos.Y - spec.SpawnOrigin.Y) > spec.MaxSpawnIslandDeltaY)
            return false;

        float dxS = playerPos.X - spec.SpawnOrigin.X;
        float dzS = playerPos.Z - spec.SpawnOrigin.Z;
        if (dxS * dxS + dzS * dzS <= spec.MaxSpawnIslandRadiusXZ * spec.MaxSpawnIslandRadiusXZ)
            return true;

        float dxP = playerPos.X - targetPadPos.X;
        float dzP = playerPos.Z - targetPadPos.Z;
        return dxP * dxP + dzP * dzP <= 16.0f * 16.0f;
    }

    public static bool IsNonTrophyEventObj(uint baseId) =>
        baseId == GoalBaseId ||
        baseId == BelahdiaLaunchPadBaseId ||
        baseId == SylphstepLaunchPadBaseId ||
        (baseId >= NymGimmickBaseIdMin && baseId <= NymGimmickBaseIdMax);

    public static bool ShouldHoldAfterGoalExitConfirm(bool yesConfirmed, float elapsedSinceYesClickSec, float holdWindowSec = 4.50f) =>
        yesConfirmed && elapsedSinceYesClickSec >= 0f && elapsedSinceYesClickSec < holdWindowSec;

    public static bool ShouldHoldAfterResultExitClick(bool resultExitClicked, float elapsedSinceClickSec, float suppressWindowSec) =>
        resultExitClicked && elapsedSinceClickSec >= 0f && elapsedSinceClickSec <= suppressWindowSec;

    public static bool TryParseServerTrophyAck(ReadOnlySpan<byte> payload, out ServerTrophyAckEvent evt)
    {
        if (TryReadWords(payload, out uint w0, out uint w1, out uint w2, out uint w3) &&
            w0 == 0x0000006Du &&
            IsDirectorId(w1) &&
            w2 == 0u &&
            w3 <= 15u)
        {
            evt = new ServerTrophyAckEvent(w1, (int)w3);
            return true;
        }

        evt = default;
        return false;
    }

    public static bool TryParseServerTrophyAck(string payloadHex, out ServerTrophyAckEvent evt)
    {
        if (TryReadWordsFromHex(payloadHex, out int byteLen, out uint w0, out uint w1, out uint w2, out uint w3) &&
            byteLen >= 32 &&
            w0 == 0x0000006Du &&
            IsDirectorId(w1) &&
            w2 == 0u &&
            w3 <= 15u)
        {
            evt = new ServerTrophyAckEvent(w1, (int)w3);
            return true;
        }

        evt = default;
        return false;
    }

    public static bool TryParseGoalOrExitEvent(ReadOnlySpan<byte> payload, out GoalOrExitEvent evt)
    {
        if (TryReadWords(payload, out uint w0, out uint w1, out uint w2, out uint w3))
        {
            if (w0 == 0x0000006Du && IsDirectorId(w1) && w2 == 1u)
            {
                evt = new GoalOrExitEvent(GoalOrExitEventKind.GoalReached, w1, w2, w3);
                return true;
            }

            if (w0 == 0x00000065u && IsDirectorId(w1))
            {
                evt = new GoalOrExitEvent(GoalOrExitEventKind.DutyExit, w1, w2, w3);
                return true;
            }

            if (payload.Length == ExpectedActorControlSelfLength &&
                w0 == 0x00000205u && w1 == 0x0000129Fu && w2 == 0u && w3 == 0u)
            {
                evt = new GoalOrExitEvent(GoalOrExitEventKind.GoalRewardBanner, 0u, w1, w2);
                return true;
            }
        }

        evt = default;
        return false;
    }

    public static bool TryParseGoalOrExitEvent(string payloadHex, out GoalOrExitEvent evt)
    {
        if (TryReadWordsFromHex(payloadHex, out int byteLen, out uint w0, out uint w1, out uint w2, out uint w3))
        {
            if (w0 == 0x0000006Du && IsDirectorId(w1) && w2 == 1u)
            {
                evt = new GoalOrExitEvent(GoalOrExitEventKind.GoalReached, w1, w2, w3);
                return true;
            }

            if (w0 == 0x00000065u && IsDirectorId(w1))
            {
                evt = new GoalOrExitEvent(GoalOrExitEventKind.DutyExit, w1, w2, w3);
                return true;
            }

            if (byteLen == ExpectedActorControlSelfLength &&
                w0 == 0x00000205u && w1 == 0x0000129Fu && w2 == 0u && w3 == 0u)
            {
                evt = new GoalOrExitEvent(GoalOrExitEventKind.GoalRewardBanner, 0u, w1, w2);
                return true;
            }
        }

        evt = default;
        return false;
    }

    public static bool TryParseLaunchPadState(ReadOnlySpan<byte> payload, out LaunchPadStateEvent evt)
    {
        if (payload.Length == ExpectedActorControlSelfLength &&
            TryReadWords(payload, out uint w0, out uint w1, out uint w2, out _))
        {
            return TryMatchLaunchPadWords(w0, w1, w2, out evt);
        }

        evt = default;
        return false;
    }

    public static bool TryParseLaunchPadState(string payloadHex, out LaunchPadStateEvent evt)
    {
        if (TryReadWordsFromHex(payloadHex, out int byteLen, out uint w0, out uint w1, out uint w2, out _) &&
            byteLen == ExpectedActorControlSelfLength)
        {
            return TryMatchLaunchPadWords(w0, w1, w2, out evt);
        }

        evt = default;
        return false;
    }

    public static bool TryParseGimmickClock(ReadOnlySpan<byte> payload, out GimmickClockEvent evt)
    {
        if (TryReadWords(payload, out uint w0, out uint w1, out uint w2, out _) &&
            IsDirectorId(w0) &&
            w1 == 0x00080004u &&
            w2 is >= 1u and <= 4u)
        {
            evt = new GimmickClockEvent(w0, w1, w2);
            return true;
        }

        evt = default;
        return false;
    }

    public static bool TryParseGimmickClock(string payloadHex, out GimmickClockEvent evt)
    {
        if (TryReadWordsFromHex(payloadHex, out _, out uint w0, out uint w1, out uint w2, out _) &&
            IsDirectorId(w0) &&
            w1 == 0x00080004u &&
            w2 is >= 1u and <= 4u)
        {
            evt = new GimmickClockEvent(w0, w1, w2);
            return true;
        }

        evt = default;
        return false;
    }

    public static bool TryParseRxSelfEvent(ReadOnlySpan<byte> payload, out ParsedRxSelfEvent evt)
    {
        if (TryParseServerTrophyAck(payload, out var ack))
        {
            evt = new ParsedRxSelfEvent(RxSelfEventKind.ServerTrophyAck, ack, default, default, default);
            return true;
        }

        if (TryParseGoalOrExitEvent(payload, out var goalOrExit))
        {
            evt = new ParsedRxSelfEvent(RxSelfEventKind.GoalOrExit, default, goalOrExit, default, default);
            return true;
        }

        if (TryParseLaunchPadState(payload, out var launchPad))
        {
            evt = new ParsedRxSelfEvent(RxSelfEventKind.LaunchPadState, default, default, launchPad, default);
            return true;
        }

        if (TryParseGimmickClock(payload, out var clock))
        {
            evt = new ParsedRxSelfEvent(RxSelfEventKind.GimmickClock, default, default, default, clock);
            return true;
        }

        evt = default;
        return false;
    }

    public static bool TryParseRxSelfEvent(string payloadHex, out ParsedRxSelfEvent evt)
    {
        if (TryParseServerTrophyAck(payloadHex, out var ack))
        {
            evt = new ParsedRxSelfEvent(RxSelfEventKind.ServerTrophyAck, ack, default, default, default);
            return true;
        }

        if (TryParseGoalOrExitEvent(payloadHex, out var goalOrExit))
        {
            evt = new ParsedRxSelfEvent(RxSelfEventKind.GoalOrExit, default, goalOrExit, default, default);
            return true;
        }

        if (TryParseLaunchPadState(payloadHex, out var launchPad))
        {
            evt = new ParsedRxSelfEvent(RxSelfEventKind.LaunchPadState, default, default, launchPad, default);
            return true;
        }

        if (TryParseGimmickClock(payloadHex, out var clock))
        {
            evt = new ParsedRxSelfEvent(RxSelfEventKind.GimmickClock, default, default, default, clock);
            return true;
        }

        evt = default;
        return false;
    }

    private static bool TryMatchLaunchPadWords(uint w0, uint w1, uint w2, out LaunchPadStateEvent evt)
    {
        if (w0 == 0x000000ECu)
        {
            evt = new LaunchPadStateEvent(LaunchPadSyncKind.LaunchArcStarted, w0, w1, w2);
            return true;
        }

        if (w0 == 0x00000107u && w1 == 1u)
        {
            evt = new LaunchPadStateEvent(LaunchPadSyncKind.ControlLocked, w0, w1, w2);
            return true;
        }

        if ((w0 == 0x00000107u && w1 == 0u) ||
            (w0 == 0x000000FDu && w2 == 1u) ||
            (w0 == 0x00000104u && w1 == 0u))
        {
            evt = new LaunchPadStateEvent(LaunchPadSyncKind.ControlRestored, w0, w1, w2);
            return true;
        }

        evt = default;
        return false;
    }

    private static bool TryReadWords(ReadOnlySpan<byte> payload, out uint w0, out uint w1, out uint w2, out uint w3)
    {
        if (payload.Length < 32)
        {
            w0 = w1 = w2 = w3 = 0;
            return false;
        }

        w0 = BinaryPrimitives.ReadUInt32LittleEndian(payload.Slice(16, 4));
        w1 = BinaryPrimitives.ReadUInt32LittleEndian(payload.Slice(20, 4));
        w2 = BinaryPrimitives.ReadUInt32LittleEndian(payload.Slice(24, 4));
        w3 = BinaryPrimitives.ReadUInt32LittleEndian(payload.Slice(28, 4));
        return true;
    }

    private static bool TryReadWordsFromHex(
        string payloadHex,
        out int byteLen,
        out uint w0,
        out uint w1,
        out uint w2,
        out uint w3)
    {
        if (string.IsNullOrEmpty(payloadHex) || payloadHex.Length < 64 || (payloadHex.Length & 1) != 0)
        {
            byteLen = 0;
            w0 = w1 = w2 = w3 = 0;
            return false;
        }

        byteLen = payloadHex.Length >> 1;
        var span = payloadHex.AsSpan();
        if (!TryReadHexU32(span, 16, out w0) ||
            !TryReadHexU32(span, 20, out w1) ||
            !TryReadHexU32(span, 24, out w2) ||
            !TryReadHexU32(span, 28, out w3))
        {
            w0 = w1 = w2 = w3 = 0;
            return false;
        }

        return true;
    }

    private static bool TryReadHexU32(ReadOnlySpan<char> hex, int byteOffset, out uint value)
    {
        int idx = byteOffset * 2;
        if (!byte.TryParse(hex.Slice(idx, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out byte b0) ||
            !byte.TryParse(hex.Slice(idx + 2, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out byte b1) ||
            !byte.TryParse(hex.Slice(idx + 4, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out byte b2) ||
            !byte.TryParse(hex.Slice(idx + 6, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out byte b3))
        {
            value = 0;
            return false;
        }

        value = (uint)(b0 | (b1 << 8) | (b2 << 16) | (b3 << 24));
        return true;
    }
}
