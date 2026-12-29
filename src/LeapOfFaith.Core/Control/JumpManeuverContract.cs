using System;
using System.Numerics;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Control;

/// <summary>
/// Dual first-class product objectives sharing a single physical graph and maneuver contract pool.
/// </summary>
public enum RouteObjectiveMode : byte
{
    /// <summary>
    /// Flagship unattended execution: strict failure probability cap (P_max &lt;= 0.008) and full respawn recovery penalty.
    /// </summary>
    AutoPilot = 0,

    /// <summary>
    /// Human 3D visual guide: higher turn-continuity weighting and human visual correction allowance (P_max &lt;= 0.10).
    /// </summary>
    HumanGuide = 1
}

/// <summary>
/// Single immutable execution contract produced by the offline ballistic planner and consumed identically
/// by ClosedLoopManeuverDriver inside offline validation, CourseSimulationRunner, LiveAutoPilotController,
/// and WorldOverlayRenderer. Eliminates all ad-hoc runwayLen / isUltraShortRamp / isMidTightRamp branches.
/// </summary>
public readonly record struct JumpManeuverContract(
    int FromNodeId,
    int ToNodeId,
    int FromPlatformId,
    int ToPlatformId,
    JumpEdgeKind Kind,
    SpeedMode Mode,
    Vector3 ApproachAnchor,       // Walk segment handoff point upstream of LipOrigin
    Vector3 LipOrigin,            // Nominal takeoff edge point on source platform (Havok-snappable in live runtime)
    Vector3 NominalLandingPoint,  // Expected center landing point on target platform
    Vector2 AxisDirXZ,            // Unit horizontal jump axis
    float TargetLiftoffSpeed,     // Safety-centered horizontal liftoff speed v* (y/s)
    float MinLiftoffSpeed,        // Lower feasible liftoff speed v_min (y/s)
    float MaxLiftoffSpeed,        // Upper feasible liftoff speed v_max (y/s)
    float FlightTimeNom,          // Descending flight duration T_air (s)
    float TargetLandDistXZ,       // Horizontal distance from LipOrigin to NominalLandingPoint (y)
    float LandMarginFront,        // Undershoot clearance on target platform m_parallel^- (y)
    float LandMarginBack,         // Overshoot clearance on target platform m_parallel^+ (y)
    float SafeLateralHalfWidth,   // Minimum left/right clearance m_perp (y)
    float FailureProbability,     // Continuous directional Gaussian failure probability P_fail in [0, 1]
    float PhysicalSeconds,        // Pure kinematic duration (s)
    float AutoExpectedCost,       // Base expected cost for AutoPilot (excluding incoming heading turn delta)
    float GuideExpectedCost,      // Base expected cost for HumanGuide (excluding incoming heading turn delta)
    Vector3 WalkableTakeoffPoint = default) // Physical walkable lip edge on source platform (distinct from airborne LipOrigin)
{
    public float HeadingRad => MathF.Atan2(AxisDirXZ.X, AxisDirXZ.Y);

    public float GetBaseCost(RouteObjectiveMode objective) =>
        objective == RouteObjectiveMode.HumanGuide ? GuideExpectedCost : AutoExpectedCost;

    /// <summary>
    /// Enforces the strict velocity window invariant (0 &lt;= MinLiftoffSpeed &lt;= TargetLiftoffSpeed &lt;= MaxLiftoffSpeed)
    /// so legacy or partial-ramp cache records with TargetLiftoffSpeed &lt; MinLiftoffSpeed never create
    /// an unlaunchable braking-before-trigger deadlock band in ClosedLoopManeuverDriver.
    /// </summary>
    public JumpManeuverContract Sanitize()
    {
        if (Mode == SpeedMode.Stand)
            return this;

        float rawMin = MathF.Max(0f, MinLiftoffSpeed);
        float rawTarget = MathF.Max(0f, TargetLiftoffSpeed);
        float rawMax = MathF.Max(rawTarget, MaxLiftoffSpeed);

        if (rawMax <= 0.05f && FlightTimeNom > 0.05f && TargetLandDistXZ > 0.05f)
            rawMax = TargetLandDistXZ / FlightTimeNom;

        // If simulated TargetLiftoffSpeed succeeded below analytical chord MinLiftoffSpeed (e.g. Nym 2-3 tSpd=5.00 < minS=5.76
        // due to actualLiftoffPos overhang shift or capsule foot-rim catch), heal MinLiftoffSpeed down to the proven speed.
        float cleanMin = rawTarget > 0.05f ? MathF.Min(rawMin, rawTarget) : rawMin;
        float cleanMax = MathF.Max(cleanMin, rawMax);
        float cleanTarget = rawTarget > 0.05f
            ? Math.Clamp(rawTarget, cleanMin, cleanMax)
            : 0.5f * (cleanMin + cleanMax);

        float cleanFlightTime = FlightTimeNom;
        if (Kind == JumpEdgeKind.Jump &&
            cleanTarget > 0.25f &&
            TargetLandDistXZ > 0.05f &&
            cleanTarget * cleanFlightTime < TargetLandDistXZ - 0.025f)
        {
            cleanFlightTime = TargetLandDistXZ / cleanTarget;
        }
        else if (Kind == JumpEdgeKind.Jump &&
                 Mode != SpeedMode.Sprint &&
                 cleanTarget >= 6.80f &&
                 TargetLandDistXZ >= 2.50f &&
                 cleanTarget * cleanFlightTime > TargetLandDistXZ + 0.15f)
        {
            cleanFlightTime = TargetLandDistXZ / cleanTarget;
        }

        if (MathF.Abs(cleanMin - MinLiftoffSpeed) <= 1e-5f &&
            MathF.Abs(cleanTarget - TargetLiftoffSpeed) <= 1e-5f &&
            MathF.Abs(cleanMax - MaxLiftoffSpeed) <= 1e-5f &&
            MathF.Abs(cleanFlightTime - FlightTimeNom) <= 1e-5f)
        {
            return this;
        }

        return this with
        {
            MinLiftoffSpeed = cleanMin,
            TargetLiftoffSpeed = cleanTarget,
            MaxLiftoffSpeed = cleanMax,
            FlightTimeNom = cleanFlightTime
        };
    }
}

/// <summary>
/// Frame-rate-independent kinematic observation passed into ClosedLoopManeuverDriver.
/// VelocityXZ must already include backward-difference acceleration lag compensation in live mode.
/// </summary>
public readonly record struct KinematicObservation(
    Vector3 Position,
    Vector2 VelocityXZ,
    float YawRad,
    JumpState JumpState,
    MovementProfile Profile,
    float FrameDt,
    float DispatchLatencySec,
    bool IsLegacyMoveMode,
    bool HasSprintBuff,
    bool HasMoonsporeBuff,
    bool IsVariableFrameRate = false);

public enum ManeuverDriverStatus : byte
{
    Approaching = 0,
    BrakingEnvelope = 1,
    Accelerating = 2,
    JumpTriggered = 3,
    Airborne = 4,
    Completed = 5,
    AbortedNeedReplan = 6
}

public struct ManeuverDriverState
{
    public bool JumpCommanded;
    public bool LeftGround;
    public float ElapsedInManeuver;
    public float AirWaitTimer;
    public float RuntimeSnappedLipY;
    public bool HasRuntimeSnappedLipY;
    public bool InBrakingLatch;
    public float BrakeHoldTimer;
    public byte BrakeOscillationCount;
    public bool ApproachAlignedLatch;
    public bool InLateralAlignLatch;
    public bool HasPeakGroundedY;
    public float PeakGroundedY;
    public bool AbortedDueToRunwayInstability;
    public float LastBrakeEntryTime;
    internal float PrevFrameDt;
    internal bool VariableDtDetected;
    internal byte StartupWalkTrimRemaining;

    public void Reset()
    {
        this = default;
    }

    public void ApplyLiveHavokLipSnap(float exactHavokFloorY)
    {
        RuntimeSnappedLipY = exactHavokFloorY;
        HasRuntimeSnappedLipY = true;
    }
}

public readonly record struct ManeuverControlResult(
    MoveCommand Command,
    ManeuverDriverStatus Status,
    float PredictedLiftoffSpeed,
    float PredictedLandDistXZ,
    float CrossTrackError);
