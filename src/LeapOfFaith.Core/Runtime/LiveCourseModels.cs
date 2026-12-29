using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Runtime;

public enum LiveCoursePhase
{
    Inactive = 0,
    WaitingForTrophies = 1,
    Active = 2,
    InLaunchFlight = 3,
    GoalReached = 4,
    Exited = 5
}

public enum MovementSpeedWarningKind
{
    None = 0,
    NoJogBuff = 1,
    SprintActive = 2
}

public readonly record struct LivePlayerSnapshot(
    float TimeSec,
    Vector3 Position,
    float YawRad,
    Vector3 Velocity,
    float SpeedXZ,
    bool IsJumping,
    bool IsWalking,
    bool HasJog,
    bool HasSprint,
    bool HasMoonspore,
    float MoonsporeRemainingSec,
    bool BetweenAreas,
    bool OccupiedInEvent,
    JumpState State,
    float SprintRemainingSec = 0f,
    bool CanUseSprint = false,
    float SprintCooldownRemainingSec = 0f,
    bool IsLegacyMoveMode = true);

public readonly record struct LiveObjectSnapshot(
    uint EntityId,
    uint BaseId,
    Vector3 Position,
    byte EventState = 0,
    byte Visibility = 0,
    ulong RenderFlags = 0);

public sealed record TrackedTrophySlot(
    uint EntityId,
    uint BaseId,
    string TierLabel,
    int SlotIndex,
    Vector3 Position,
    int PlannedVisitOrder,
    bool CurrentlyInAoi,
    bool Collected,
    bool ConfirmedByPacket,
    int? ServerSlotIndex,
    float DiscoveredTimeSec,
    float? CollectedTimeSec,
    float CloseDwellSeconds);

public sealed record GimmickClockState(
    uint Param2,
    float LastPulseTimeSec,
    float EstimatedPeriodSec,
    int PulseCount)
{
    public float GetSecondsUntilNextPulse(float currentTimeSec)
    {
        if (PulseCount <= 0 || EstimatedPeriodSec <= 0.1f)
            return 0f;
        float elapsed = MathF.Max(0f, currentTimeSec - LastPulseTimeSec);
        float rem = EstimatedPeriodSec - (elapsed % EstimatedPeriodSec);
        return rem >= EstimatedPeriodSec - 0.01f ? 0f : rem;
    }
}

public sealed record NextManeuverCue(
    int SegmentIndex,
    RouteSegmentKind SegmentKind,
    JumpEdgeKind EdgeKind,
    SpeedMode RequiredSpeed,
    bool StandDuringStartup,
    Vector3 RunwayStart,
    Vector3 TakeoffPoint,
    Vector3 LandingPoint,
    float HeadingRad,
    float DistanceToRunwayXZ,
    float DistanceToTakeoffXZ,
    float DeltaYToTakeoff,
    float HeadingErrorRad,
    Vector3 LipOrigin = default,
    float TargetLiftoffSpeed = 0f,
    float MinLiftoffSpeed = 0f,
    float MaxLiftoffSpeed = 0f,
    float SafeLateralHalfWidth = 0f,
    float FailureProbability = 0f,
    float CurrentPlayerSpeedXZ = 0f);

public sealed record LiveCourseStateSnapshot(
    LiveCoursePhase Phase,
    uint TerritoryId,
    string MapName,
    string? VariantCode,
    bool VariantConfident,
    float VariantMatchError,
    MovementProfile ActiveProfile,
    bool PacketTrackingActive,
    bool InLaunchFlight,
    float SessionTimeSec,
    int DiscoveredTrophyCount,
    int CollectedTrophyCount,
    int PacketConfirmedCount,
    int ReplanCount,
    double LastSolveMicroseconds,
    double MaxSolveMicroseconds,
    float RemainingEstimatedSeconds,
    int CurrentSegmentIndex,
    int CurrentWaypointIndex,
    Vector3 StartPosition,
    Vector3 GoalPosition,
    bool GoalObserved,
    bool HasMoonspore,
    float MoonsporeRemainingSec,
    PlannedRoute? CurrentRoute,
    List<MacroLegSpan> CurrentLegSpans,
    List<TrackedTrophySlot> TrackedTrophies,
    List<GimmickClockState> GimmickClocks,
    NextManeuverCue? NextManeuver,
    string StatusNote,
    bool GoalCreditReceived = false,
    MovementSpeedWarningKind SpeedWarning = MovementSpeedWarningKind.None,
    float SprintRemainingSec = 0f,
    float SprintCooldownRemainingSec = 0f,
    bool CanUseSprint = false,
    string ActiveSpeedStateLabel = "Jog 7.2y/s",
    int BlacklistedManeuverCount = 0,
    Vector3? EntryLaunchPadPosition = null,
    bool IsEmergencyReplanInProgress = false);
