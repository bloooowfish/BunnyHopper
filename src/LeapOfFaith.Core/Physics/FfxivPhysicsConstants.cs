using System;

namespace LeapOfFaith.Core.Physics;

/// <summary>
/// Verified FFXIV client movement &amp; jump physics constants (from ffxiv_dx11.exe 0x1429D6510 &amp; MoveController).
/// </summary>
public static class FfxivPhysicsConstants
{
    public const float Gravity = -30.0f;
    public const float JumpInitialVelocity = 10.4f;
    public const float TerminalFallVelocity = -25.0f;
    public const float MaxWalkableSlopeRad = 0.9616765f; // ~55.1 deg
    public static readonly float MinWalkableNormalY = MathF.Cos(MaxWalkableSlopeRad); // ~0.57215
    public const float MaxStepHeight = 0.51f;
    public const float JumpStartupDelay = 0.0664f;
    public const float JumpLandingDelay = 0.0664f;
    public const float MaxFrameDeltaClamp = 0.083f;

    public const float GroundAcceleration = 30.0f;
    public const float WalkGroundAcceleration = 12.0f;  // WalkSpeed (2.4) / 0.20s; empirical p50=11.99 y/s^2 (n=316)
    public const float JogWalkSpeed = 2.88f;    // WalkSpeed * 1.2f when Jog is active
    public const float SprintWalkSpeed = 3.12f; // WalkSpeed * 1.3f when Sprint is active
    public const float VisualTurnRateMaxRad = 12.56f;
    public const float OnFootCollisionHeight = 1.251f; // MoveController on-foot capsule top offset (1.011 + 0.24)
    public const float UpperBodyWallRadius = 0.50f;     // Empirical Havok upper-body wall sphere radius (p50=0.500y)
    public const float UpperBodyWallCenterY = 1.011f;   // MoveController on-foot sphere center (1.011 - 0.500 = 0.511 ~ MaxStepHeight)
    public const ulong NativeCharacterCollisionMask = 0x2800;
    public const ulong NativeCharacterCollisionValue = 0x2000;

    public const float RunSpeed = 6.0f;
    public const float JogSpeed = 7.2f;       // Patch 7.2+ permanent out-of-combat +20% speed (RunSpeed * 1.2)
    public const float SprintSpeed = 7.8f;    // Out-of-combat +30% speed (RunSpeed * 1.3)
    public const float SprintDurationSec = 20.0f;
    public const float SprintCooldownSec = 60.0f;
    public const float WalkSpeed = 2.4f;
    public const float StandingSpeed = 0.0f;

    // Empirical live-capture constants (T1098/T899 verified across Walk/Run/Jog/Sprint & 72/180+fps)
    public const float WalkOffHorizontalSpeedRatio = 0.75f;  // Walk-off DropOff retains 0.750x ground XZ speed (15/15 events, p50=0.748)
    public const float ServerTrophyPickupRadiusXZ = 0.50f;   // Server Trophy ACK trigger radius (30/30 ACKs max d1=0.486y)

    public static float GetAirborneHorizontalSpeed(float groundSpeedXZ, bool isDropOff) =>
        isDropOff ? groundSpeedXZ * WalkOffHorizontalSpeedRatio : groundSpeedXZ;

    // Empirical Sylphstep mushroom gimmick constants (from live T1098 capture)
    public const float MoonsporeSpeed = 11.90f;          // Status 3512 (Moonspore Spurred), empirical p50=11.903 y/s
    public const float MoonsporeDurationSec = 15.00f;    // Empirical exact 15.00s buff duration
    public const uint MoonsporeStatusId = 3512;
    public const float MushroomCyclePeriodSec = 10.07f;  // Empirical 10.067s server DirectorUpdate cycle
    public const float RedMushroomEffectiveGravity = 28.0f;

    public static float EstimateRedMushroomFlightSeconds(System.Numerics.Vector3 start, System.Numerics.Vector3 dest, float apexClearance = 10.0f)
    {
        float apexY = MathF.Max(start.Y, dest.Y) + apexClearance;
        float hUp = MathF.Max(0.1f, apexY - start.Y);
        float hDown = MathF.Max(0.1f, apexY - dest.Y);
        return Math.Clamp((MathF.Sqrt(2f * hUp) + MathF.Sqrt(2f * hDown)) / MathF.Sqrt(RedMushroomEffectiveGravity), 1.80f, 4.00f);
    }

    public const float DefaultBodyRadius = 0.24f;
    public const float DefaultBodyHeight = 1.70f;
    public const float DefaultFootProbeOffset = 0.55f;

    /// <summary>Time from liftoff to peak jump height (v0 / |g| ≈ 0.3467s).</summary>
    public static float JumpApexTime => -JumpInitialVelocity / Gravity;

    /// <summary>Maximum vertical gain from takeoff to apex (v0^2 / (2|g|) ≈ 1.8027y).</summary>
    public static float JumpMaxHeight => JumpInitialVelocity * JumpInitialVelocity / (-2.0f * Gravity);

    /// <summary>
    /// Computes vertical position after <paramref name="airTime"/> seconds of ballistic flight
    /// from <paramref name="takeoffY"/> with initial vertical velocity <paramref name="initialVy"/>,
    /// respecting the terminal fall velocity clamp (-25.0 y/s).
    /// </summary>
    public static float ComputeAirY(float takeoffY, float airTime, float initialVy = JumpInitialVelocity)
    {
        if (airTime <= 0f)
            return takeoffY;

        float timeToTerminal = (TerminalFallVelocity - initialVy) / Gravity;
        if (timeToTerminal <= 0f)
            return takeoffY + TerminalFallVelocity * airTime;

        if (airTime <= timeToTerminal)
            return takeoffY + initialVy * airTime + 0.5f * Gravity * airTime * airTime;

        float yAtTerminal = takeoffY + initialVy * timeToTerminal + 0.5f * Gravity * timeToTerminal * timeToTerminal;
        return yAtTerminal + TerminalFallVelocity * (airTime - timeToTerminal);
    }

    /// <summary>
    /// Computes vertical velocity after <paramref name="airTime"/> seconds.
    /// </summary>
    public static float ComputeAirVelocityY(float airTime, float initialVy = JumpInitialVelocity) =>
        MathF.Max(TerminalFallVelocity, initialVy + Gravity * MathF.Max(0f, airTime));

    /// <summary>
    /// Solves for the descending flight time from takeoff until vertical displacement equals <paramref name="deltaY"/>.
    /// Returns null if <paramref name="deltaY"/> exceeds <see cref="JumpMaxHeight"/>.
    /// </summary>
    public static float? ComputeFlightTimeToDeltaY(float deltaY, float initialVy = JumpInitialVelocity)
    {
        // 0.5*g*t^2 + v0*t - deltaY = 0
        float a = 0.5f * Gravity;
        float b = initialVy;
        float c = -deltaY;
        float disc = b * b - 4f * a * c;
        if (disc < 0f)
            return null;

        float sqrtDisc = MathF.Sqrt(disc);
        // Since a < 0, the later (descending) root is (-b - sqrtDisc) / (2*a).
        float tDescend = (-b - sqrtDisc) / (2f * a);
        if (tDescend < 0f)
            return null;

        float timeToTerminal = (TerminalFallVelocity - initialVy) / Gravity;
        if (tDescend <= timeToTerminal)
            return tDescend;

        float yAtTerminal = initialVy * timeToTerminal + 0.5f * Gravity * timeToTerminal * timeToTerminal;
        if (deltaY > yAtTerminal)
            return tDescend;

        return timeToTerminal + (deltaY - yAtTerminal) / TerminalFallVelocity;
    }
}
