using System;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Control;

/// <summary>
/// Pure C# helpers for live-client velocity lag compensation and non-stalling Standard Mode steering.
/// </summary>
public static class VelocityLagCompensator
{
    /// <summary>
    /// Finite difference (pos - prevPos) / dt measures average speed at (t - dt/2), lagging instantaneous
    /// MoveController speed by +0.5 * a * dt (~0.25 y/s at 60Hz under 30 y/s^2 Jog acceleration).
    /// </summary>
    public static Vector2 EstimateInstantaneousGroundVelocityXZ(
        Vector3 prevPos,
        Vector3 curPos,
        float dt,
        JumpState jumpState,
        Vector2 activeCommandDirXZ,
        SpeedMode activeCommandMode,
        MovementProfile profile,
        bool hasSprint)
    {
        if (dt <= 1e-4f)
            return Vector2.Zero;

        Vector2 vFiniteDiff = new((curPos.X - prevPos.X) / dt, (curPos.Z - prevPos.Z) / dt);
        if (jumpState is not (JumpState.Grounded or JumpState.Startup) ||
            activeCommandMode == SpeedMode.Stand ||
            activeCommandDirXZ.LengthSquared() < 1e-6f)
        {
            return vFiniteDiff;
        }

        Vector2 cmdUnit = Vector2.Normalize(activeCommandDirXZ);
        float targetSpd = CharacterPhysicsSimulator.GetSpeedValue(activeCommandMode, profile, hasSprint);
        float curAlong = Vector2.Dot(vFiniteDiff, cmdUnit);
        if (curAlong < 0.05f || curAlong >= targetSpd - 0.02f)
            return vFiniteDiff;

        float accel = activeCommandMode == SpeedMode.Walk
            ? FfxivPhysicsConstants.WalkGroundAcceleration
            : FfxivPhysicsConstants.GroundAcceleration;
        float compensatedAlong = MathF.Min(targetSpd, curAlong + 0.5f * accel * MathF.Min(dt, 0.033f));
        Vector2 lateralPart = vFiniteDiff - cmdUnit * curAlong;
        return cmdUnit * compensatedAlong + lateralPart;
    }

    /// <summary>
    /// Multi-game / DWM tick-aliasing resilient ground velocity estimator.
    /// Switches to a 2-frame sliding displacement window when frame durations jitter or raw
    /// finite difference exceeds physical FFXIV speed/acceleration bounds, then applies
    /// lag compensation and a strict physical cap.
    /// </summary>
    public static Vector2 EstimateFilteredGroundVelocityXZ(
        Vector3 prevPrevPos,
        Vector3 prevPos,
        Vector3 curPos,
        float prevDt,
        float dt,
        bool hasPrevPrev,
        float prevFilteredSpeedXZ,
        JumpState jumpState,
        Vector2 activeCommandDirXZ,
        SpeedMode activeCommandMode,
        MovementProfile profile,
        bool hasSprint,
        bool hasMoonspore)
    {
        if (dt <= 1e-4f)
            return Vector2.Zero;

        Vector2 v1 = new((curPos.X - prevPos.X) / dt, (curPos.Z - prevPos.Z) / dt);
        float maxClientSpd = hasMoonspore
            ? FfxivPhysicsConstants.MoonsporeSpeed
            : (hasSprint
                ? FfxivPhysicsConstants.SprintSpeed
                : CharacterPhysicsSimulator.GetBaseCruiseSpeed(profile));
        float accel = activeCommandMode == SpeedMode.Walk
            ? FfxivPhysicsConstants.WalkGroundAcceleration
            : FfxivPhysicsConstants.GroundAcceleration;

        bool useTwoFrame = false;
        Vector2 vBase = v1;
        // One-frame displacement already equals the client speed for that frame, so it needs no lag term.
        float lagDt = 0f;
        if (hasPrevPrev &&
            prevDt is > 0.002f and < 0.085f &&
            dt is > 0.002f and < 0.085f)
        {
            float v1Len = v1.Length();
            bool jitteredDt = MathF.Abs(dt - prevDt) > 0.003f;
            bool overClientCap = v1Len > maxClientSpd + 0.25f;
            bool accelSpike = jumpState is JumpState.Grounded or JumpState.Startup &&
                              v1Len > prevFilteredSpeedXZ + accel * dt * 1.45f + 0.35f;
            if (jitteredDt || overClientCap || accelSpike)
            {
                float sumDt = dt + prevDt;
                vBase = new Vector2((curPos.X - prevPrevPos.X) / sumDt, (curPos.Z - prevPrevPos.Z) / sumDt);
                // Two-frame mean trails the current frame by accel * dt * prevDt / (dt + prevDt).
                lagDt = MathF.Min(dt * prevDt / sumDt, 0.0225f);
                useTwoFrame = true;
            }
        }

        if (jumpState is not (JumpState.Grounded or JumpState.Startup))
            return vBase;

        if (activeCommandMode == SpeedMode.Stand || activeCommandDirXZ.LengthSquared() < 1e-6f)
        {
            float standLen = vBase.Length();
            return standLen > maxClientSpd + 0.25f ? (vBase * (maxClientSpd / standLen)) : vBase;
        }

        Vector2 cmdUnit = Vector2.Normalize(activeCommandDirXZ);
        float targetSpd = hasMoonspore && activeCommandMode != SpeedMode.Walk
            ? FfxivPhysicsConstants.MoonsporeSpeed
            : (hasSprint
                ? (activeCommandMode == SpeedMode.Walk ? FfxivPhysicsConstants.SprintWalkSpeed : FfxivPhysicsConstants.SprintSpeed)
                : CharacterPhysicsSimulator.GetSpeedValue(activeCommandMode, profile, hasSprint: false));

        Vector2 result = vBase;
        float curAlong = Vector2.Dot(vBase, cmdUnit);
        if (curAlong >= 0.05f && curAlong < targetSpd - 0.02f)
        {
            float compensatedAlong = MathF.Min(targetSpd, curAlong + accel * lagDt);
            Vector2 lateralPart = vBase - cmdUnit * curAlong;
            result = cmdUnit * compensatedAlong + lateralPart;
        }
        else if (!useTwoFrame && curAlong >= targetSpd + 0.12f)
        {
            Vector2 lateralPart = vBase - cmdUnit * curAlong;
            result = cmdUnit * (targetSpd + 0.12f) + lateralPart;
        }

        float resLen = result.Length();
        if (resLen > 1e-4f)
        {
            float maxAllowedSpd = prevFilteredSpeedXZ >= maxClientSpd - 0.30f
                ? maxClientSpd + 0.12f
                : MathF.Min(maxClientSpd + 0.12f, MathF.Max(prevFilteredSpeedXZ + accel * MathF.Min(dt, 0.040f) * 1.40f + 0.40f, 1.25f));
            if (resLen > maxAllowedSpd)
                result *= maxAllowedSpd / resLen;
        }

        return result;
    }

    /// <summary>
    /// In Standard Mode (MoveMode == 0), synthesizes continuous character-local forward + strafe + turn inputs
    /// up to 75 deg (1.31 rad) so speed is preserved without stalling, reserving turn-in-place for > 75 deg reversals.
    /// </summary>
    public static void ComputeStandardModeInputs(
        float desiredWorldHeadingRad,
        float playerRotationRad,
        out float sumLeft,
        out float sumForward,
        out float sumTurnLeft,
        out byte haveBackwardOrStrafe)
    {
        float delta = PolylineGeometry.NormalizeAngleRad(desiredWorldHeadingRad - playerRotationRad);
        float absDelta = MathF.Abs(delta);

        if (absDelta > 1.31f)
        {
            sumLeft = 0f;
            sumForward = 0f;
            sumTurnLeft = Math.Clamp(delta * 4.0f, -1f, 1f);
            haveBackwardOrStrafe = 0;
            return;
        }

        sumLeft = MathF.Sin(delta);
        sumForward = MathF.Cos(delta);
        sumTurnLeft = Math.Clamp(delta * 2.8f, -1f, 1f);
        haveBackwardOrStrafe = (byte)(absDelta > 0.05f ? 1 : 0);
    }
}
