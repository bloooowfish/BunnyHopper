using System.Numerics;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Runtime;

public enum AutoPilotMode
{
    Off = 0,
    StepSingleManeuver = 1,
    Continuous = 2
}

public enum AutoPilotSubState
{
    Idle = 0,
    Walking = 1,
    TrophyDwell = 2,
    AlignRunway = 3,
    WaitSprint = 4,
    AccelerateAndJump = 5,
    StandStartup = 6,
    WaitAirborne = 7,
    ApproachUpdraft = 8,
    InLaunchFlight = 9,
    SpeedBoostPad = 10,
    GoalApproach = 11,
    PausedOnStepComplete = 12,
    PausedOnManualInput = 13,
    PausedOnGoal = 14,
    PausedOnStuck = 15,
    WaitGimmickCycle = 16
}

public readonly record struct AutoPilotOutput(
    bool WantsControl,
    Vector2 DesiredDirXZ,
    SpeedMode DesiredSpeed,
    bool TriggerJump,
    bool TriggerSprint,
    bool RequestReplan,
    AutoPilotSubState SubState,
    int ActiveSegmentIndex,
    int ActiveWaypointIndex,
    float LastLandingErrorXZ,
    float LastLandingErrorY,
    string StatusText);

public sealed record AutoPilotOptions(
    bool WaitForTrophyAck = true,
    float TrophyAckWaitTimeoutSec = 2.4f,
    float RunwayAlignToleranceXZ = 0.05f,
    float WalkArriveToleranceXZ = 0.18f,
    float CornerArriveToleranceXZ = 0.08f,
    float StuckReplanTimeoutSec = 2.5f,
    int MaxConsecutiveStuckReplans = 3,
    bool CompensateJumpDispatchFrame = false,
    bool UseClosedLoopDriver = false,
    bool EnableAutonomousSprint = true,
    bool EnableDynamicSpeedAdaptation = true,
    bool RequireLegacyMoveMode = true,
    bool EnableFrameHitchGate = true,
    bool AllowLowFps30Mode = false,
    bool UseAsyncTrophyAck = false,
    float AsyncTrophyFlushHoldSec = 0.055f,
    float AsyncTrophyPendingWindowSec = 1.50f,
    bool EnableLandingMomentumCarry = true);
