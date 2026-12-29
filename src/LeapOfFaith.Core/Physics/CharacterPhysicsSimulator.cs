using System;
using System.Numerics;
using LeapOfFaith.Core.Geometry;

namespace LeapOfFaith.Core.Physics;

/// <summary>
/// Matches Client::Game::Control::MoveControl jump state values observed at MoveController + 0xC0.
/// </summary>
public enum JumpState
{
    Grounded = 0,
    Startup = 1,
    Ascending = 3,
    Falling = 4,
    Landing = 5
}

public enum SpeedMode
{
    Stand = 0,
    Walk = 1,
    Run = 2,
    Jog = 3,
    Sprint = 4,
    Moonspore = 5
}

public enum MovementProfile
{
    Jog = 0,
    Run = 1
}

public readonly record struct MoveCommand(Vector2 DesiredDirXZ, SpeedMode Speed, bool PressJump);

public sealed record PhysicsConfig(
    float BodyRadius = FfxivPhysicsConstants.DefaultBodyRadius,
    float BodyHeight = FfxivPhysicsConstants.DefaultBodyHeight,
    float GroundAcceleration = 0f,
    MovementProfile SpeedProfile = MovementProfile.Run,
    bool EnforceContactNormalWallSweep = false,
    float WalkGroundAcceleration = 0f,
    float UpperBodyWallRadius = FfxivPhysicsConstants.DefaultBodyRadius)
{
    public static PhysicsConfig Realistic758(MovementProfile profile) => new(
        BodyRadius: FfxivPhysicsConstants.DefaultBodyRadius,
        BodyHeight: FfxivPhysicsConstants.OnFootCollisionHeight,
        GroundAcceleration: FfxivPhysicsConstants.GroundAcceleration,
        SpeedProfile: profile,
        EnforceContactNormalWallSweep: true,
        WalkGroundAcceleration: FfxivPhysicsConstants.WalkGroundAcceleration,
        UpperBodyWallRadius: FfxivPhysicsConstants.UpperBodyWallRadius);
}

public struct CharacterState
{
    public Vector3 Position;
    public float YawRad;
    public Vector3 Velocity;
    public JumpState State;
    public float StateTimer;
    public float TakeoffY;
    public float InitialVerticalVelocity;
    public Vector2 LockedAirVelocityXZ;
    public float AirTime;
    public bool LandedViaFootRim;
    public bool HitObstacleInAir;

    public static CharacterState CreateGrounded(Vector3 position, float yawRad = 0f) => new()
    {
        Position = position,
        YawRad = yawRad,
        Velocity = Vector3.Zero,
        State = JumpState.Grounded,
        StateTimer = 0f,
        TakeoffY = position.Y,
        InitialVerticalVelocity = 0f,
        LockedAirVelocityXZ = Vector2.Zero,
        AirTime = 0f,
        LandedViaFootRim = false,
        HitObstacleInAir = false
    };
}

/// <summary>
/// Closed-loop frame-by-frame FFXIV character movement and jump physics simulator.
/// </summary>
public sealed class CharacterPhysicsSimulator
{
    private readonly PhysicsConfig _config;

    public PhysicsConfig Config => _config;

    public CharacterPhysicsSimulator(PhysicsConfig? config = null)
    {
        _config = config ?? new PhysicsConfig();
    }

    public static float GetSpeedValue(SpeedMode mode) =>
        GetSpeedValue(mode, MovementProfile.Run, hasSprint: false);

    public static float GetSpeedValue(SpeedMode mode, MovementProfile profile, bool hasSprint = false) => mode switch
    {
        SpeedMode.Moonspore => FfxivPhysicsConstants.MoonsporeSpeed,
        SpeedMode.Sprint => FfxivPhysicsConstants.SprintSpeed,
        SpeedMode.Jog => FfxivPhysicsConstants.JogSpeed,
        SpeedMode.Run => FfxivPhysicsConstants.RunSpeed,
        SpeedMode.Walk => hasSprint
            ? FfxivPhysicsConstants.SprintWalkSpeed
            : (profile == MovementProfile.Jog ? FfxivPhysicsConstants.JogWalkSpeed : FfxivPhysicsConstants.WalkSpeed),
        _ => FfxivPhysicsConstants.StandingSpeed
    };

    public static SpeedMode GetBaseCruiseSpeedMode(MovementProfile profile) =>
        profile == MovementProfile.Run ? SpeedMode.Run : SpeedMode.Jog;

    public static float GetBaseCruiseSpeed(MovementProfile profile) =>
        profile == MovementProfile.Run ? FfxivPhysicsConstants.RunSpeed : FfxivPhysicsConstants.JogSpeed;

    public float GetGroundAcceleration(SpeedMode mode) =>
        mode == SpeedMode.Walk && _config.WalkGroundAcceleration > 0f
            ? _config.WalkGroundAcceleration
            : _config.GroundAcceleration;

    public void Step(ref CharacterState s, MoveCommand cmd, float frameDt, CollisionMesh mesh)
    {
        float dt = Math.Clamp(frameDt, 0f, FfxivPhysicsConstants.MaxFrameDeltaClamp);
        if (dt <= 0f)
            return;

        if (s.State is JumpState.Grounded or JumpState.Startup or JumpState.Landing)
        {
            StepGroundLike(ref s, cmd, dt, mesh);
        }
        else
        {
            StepAirborne(ref s, dt, mesh);
        }
    }

    private void StepGroundLike(ref CharacterState s, MoveCommand cmd, float dt, CollisionMesh mesh)
    {
        if (s.State == JumpState.Landing)
        {
            s.StateTimer += dt;
            if (s.StateTimer >= FfxivPhysicsConstants.JumpLandingDelay)
            {
                s.State = JumpState.Grounded;
                s.StateTimer = 0f;
            }
        }

        // Initiate Startup BEFORE horizontal step so pressing jump on a tiny pillar edge launches cleanly
        bool justStartedJump = false;
        if (s.State == JumpState.Grounded && cmd.PressJump)
        {
            s.State = JumpState.Startup;
            s.StateTimer = 0f;
            justStartedJump = true;
        }

        Vector2 dirXZ = cmd.DesiredDirXZ;
        float dirLenSq = dirXZ.LengthSquared();
        if (dirLenSq > 1e-8f)
        {
            dirXZ /= MathF.Sqrt(dirLenSq);
            s.YawRad = MathF.Atan2(dirXZ.X, dirXZ.Y);
        }
        else
        {
            dirXZ = Vector2.Zero;
        }

        float targetSpeed = dirLenSq > 1e-8f
            ? GetSpeedValue(cmd.Speed, _config.SpeedProfile)
            : 0f;
        float effectiveSpeed = targetSpeed;
        float accel = GetGroundAcceleration(cmd.Speed);
        if (accel > 0f)
        {
            float currentSpeed = new Vector2(s.Velocity.X, s.Velocity.Z).Length();
            effectiveSpeed = targetSpeed <= currentSpeed
                ? targetSpeed
                : MathF.Min(targetSpeed, currentSpeed + accel * dt);
            // Measured on 356 accelerating jumps: the client stops gaining speed on the liftoff tick.
            if (s.State == JumpState.Startup && !justStartedJump && s.StateTimer + dt >= FfxivPhysicsConstants.JumpStartupDelay)
                effectiveSpeed = MathF.Min(targetSpeed, currentSpeed);
        }
        Vector2 groundVelXZ = dirXZ * effectiveSpeed;

        // Horizontal movement with wall slide above MaxStepHeight
        Vector3 nextPos = MoveHorizontalWithSlide(s.Position, groundVelXZ * dt, mesh, out Vector2 resolvedDirScale);
        Vector2 effectiveVelXZ = groundVelXZ * resolvedDirScale;

        // Probe floor below target position (start high enough to detect unsteppable 0.52y..1.25y walls)
        float probeStart = s.Position.Y + 1.25f;
        float probeDist = 1.25f + 0.72f;

        if (mesh.RaycastDown(nextPos.X, probeStart, nextPos.Z, probeDist, out RaycastHit floorHit, walkableOnly: false))
        {
            if (floorHit.IsWalkable)
            {
                if (floorHit.Point.Y <= s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.01f)
                {
                    // Verify headroom before accepting step-up
                    if (!HasHeadroom(new Vector3(nextPos.X, floorHit.Point.Y, nextPos.Z), mesh))
                    {
                        nextPos = s.Position;
                        effectiveVelXZ = Vector2.Zero;
                    }
                    else
                    {
                        nextPos.Y = floorHit.Point.Y;
                    }

                    s.Position = nextPos;
                    s.Velocity = new Vector3(effectiveVelXZ.X, 0f, effectiveVelXZ.Y);
                }
                else
                {
                    // Too tall to step up -> block horizontal movement
                    s.Velocity = Vector3.Zero;
                }
            }
            else
            {
                // Steep slope (> 55.1 deg)
                Vector2 slopeNormalXZ = new(floorHit.Normal.X, floorHit.Normal.Z);
                float slopeNLenSq = slopeNormalXZ.LengthSquared();
                if (slopeNLenSq > 1e-8f)
                    slopeNormalXZ /= MathF.Sqrt(slopeNLenSq);

                Vector2 moveXZ = new(nextPos.X - s.Position.X, nextPos.Z - s.Position.Z);
                float vn = slopeNLenSq > 1e-8f ? Vector2.Dot(moveXZ, slopeNormalXZ) : -1f;

                if (floorHit.Point.Y > s.Position.Y + 0.02f ||
                    (floorHit.Point.Y >= s.Position.Y - 0.01f && vn < 0f))
                {
                    if (vn < 0f)
                    {
                        bool handledSteppableBevel = false;

                        // Steppable bevel check: if the bevel top is within MaxStepHeight and leads onto a walkable tread
                        // within 0.18y ahead with full headroom and wall clearance, climb cleanly instead of stalling/oscillating.
                        if (floorHit.Point.Y <= s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.01f &&
                            moveXZ.LengthSquared() > 1e-8f)
                        {
                            Vector2 moveDir = Vector2.Normalize(moveXZ);
                            float treadProbeStart = s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.08f;
                            float treadProbeLen = FfxivPhysicsConstants.MaxStepHeight + 0.35f;
                            float bestTreadY = floorHit.Point.Y;
                            bool foundWalkableTread = false;

                            int probeCount = floorHit.Normal.Y >= 0.50f ? 3 : 2;
                            for (int p = 0; p < probeCount; p++)
                            {
                                float probeDistAhead = p switch { 0 => 0.06f, 1 => 0.14f, _ => 0.24f };
                                Vector2 probeXZ = new Vector2(nextPos.X, nextPos.Z) + moveDir * probeDistAhead;
                                if (mesh.RaycastDown(probeXZ.X, treadProbeStart, probeXZ.Y, treadProbeLen, out RaycastHit treadHit, walkableOnly: true) &&
                                    treadHit.Point.Y <= s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.01f)
                                {
                                    bestTreadY = MathF.Max(bestTreadY, treadHit.Point.Y);
                                    foundWalkableTread = true;
                                    break;
                                }
                            }

                            if (foundWalkableTread)
                            {
                                Vector3 candidateFoot = new(nextPos.X, bestTreadY, nextPos.Z);
                                Vector3 startAtStepY = new(s.Position.X, bestTreadY, s.Position.Z);
                                if (HasHeadroom(candidateFoot, mesh) &&
                                    !CheckBodyWallSweep(startAtStepY, candidateFoot, mesh, out _))
                                {
                                    nextPos.Y = bestTreadY;
                                    s.Position = nextPos;
                                    s.Velocity = new Vector3(effectiveVelXZ.X, 0f, effectiveVelXZ.Y);
                                    handledSteppableBevel = true;
                                }
                            }
                        }

                        if (!handledSteppableBevel)
                        {
                            // Steep uphill: project motion purely tangentially along the slope face without backward kick
                            bool slid = false;
                            if (slopeNLenSq > 1e-8f)
                            {
                                Vector2 slidDelta = moveXZ - slopeNormalXZ * vn;
                                if (slidDelta.LengthSquared() >= 1e-6f)
                                {
                                    Vector3 slidPos = MoveHorizontalWithSlide(s.Position, slidDelta, mesh, out _);
                                    Vector2 actualDelta = new(slidPos.X - s.Position.X, slidPos.Z - s.Position.Z);
                                    if (Vector2.Dot(actualDelta, moveXZ) > 1e-5f &&
                                        mesh.RaycastDown(slidPos.X, probeStart, slidPos.Z, probeDist, out RaycastHit slidHit, walkableOnly: false) &&
                                        slidHit.IsWalkable &&
                                        slidHit.Point.Y <= s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.01f &&
                                        HasHeadroom(new Vector3(slidPos.X, slidHit.Point.Y, slidPos.Z), mesh))
                                    {
                                        slidPos.Y = slidHit.Point.Y;
                                        s.Position = slidPos;
                                        s.Velocity = new Vector3(actualDelta.X / dt, 0f, actualDelta.Y / dt);
                                        slid = true;
                                    }
                                }
                            }

                            if (!slid)
                                s.Velocity = Vector3.Zero;
                        }
                    }
                    else
                    {
                        // Overhanging steep face above feet while standing still or separating: re-probe floor beneath overhang
                        float lowerStart = s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.02f;
                        float lowerLen = FfxivPhysicsConstants.MaxStepHeight + 0.74f;
                        if (mesh.RaycastDown(nextPos.X, lowerStart, nextPos.Z, lowerLen, out RaycastHit lowerHit, walkableOnly: true) &&
                            lowerHit.Point.Y <= s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.01f &&
                            HasHeadroom(new Vector3(nextPos.X, lowerHit.Point.Y, nextPos.Z), mesh))
                        {
                            nextPos.Y = lowerHit.Point.Y;
                            s.Position = nextPos;
                            s.Velocity = new Vector3(effectiveVelXZ.X, 0f, effectiveVelXZ.Y);
                        }
                        else
                        {
                            if (s.State == JumpState.Startup)
                            {
                                // Live FFXIV holds Y flat and keeps accelerating horizontally across the ledge
                                // until the full JumpStartupDelay (66.4ms) elapses before lifting off.
                                nextPos.Y = s.Position.Y;
                                s.Position = nextPos;
                                s.Velocity = new Vector3(effectiveVelXZ.X, 0f, effectiveVelXZ.Y);
                            }
                            else
                            {
                                EnterAirborne(
                                    ref s,
                                    nextPos,
                                    effectiveVelXZ * FfxivPhysicsConstants.WalkOffHorizontalSpeedRatio,
                                    initialVy: 0f,
                                    airTime: 0f,
                                    JumpState.Falling);
                                return;
                            }
                        }
                    }
                }
                else
                {
                    if (floorHit.Point.Y >= s.Position.Y - 0.55f &&
                        TryBridgeHairlineSeam(ref s, nextPos, groundVelXZ, effectiveVelXZ, mesh, isBevelSliver: true, allowCapsuleRadiusReach: floorHit.Normal.Y >= 0.50f))
                    {
                        // Bridged across narrow downward/upward bevel sliver without falling/rubber-banding
                    }
                    else
                    {
                        // Moving downhill or away from steep bevel normal: hold flat during Startup, otherwise enter Falling
                        if (s.State == JumpState.Startup)
                        {
                            nextPos.Y = s.Position.Y;
                            s.Position = nextPos;
                            s.Velocity = new Vector3(effectiveVelXZ.X, 0f, effectiveVelXZ.Y);
                        }
                        else
                        {
                            EnterAirborne(
                                ref s,
                                nextPos,
                                effectiveVelXZ * FfxivPhysicsConstants.WalkOffHorizontalSpeedRatio,
                                initialVy: 0f,
                                airTime: 0f,
                                JumpState.Falling);
                            return;
                        }
                    }
                }
            }
        }
        else
        {
            if (!TryBridgeHairlineSeam(ref s, nextPos, groundVelXZ, effectiveVelXZ, mesh))
            {
                // Walked off a ledge: hold flat during Startup so full JumpStartupDelay finishes before liftoff
                if (s.State == JumpState.Startup)
                {
                    nextPos.Y = s.Position.Y;
                    s.Position = nextPos;
                    s.Velocity = new Vector3(effectiveVelXZ.X, 0f, effectiveVelXZ.Y);
                }
                else
                {
                    EnterAirborne(
                        ref s,
                        nextPos,
                        effectiveVelXZ * FfxivPhysicsConstants.WalkOffHorizontalSpeedRatio,
                        initialVy: 0f,
                        airTime: 0f,
                        JumpState.Falling);
                    return;
                }
            }
        }

        // Startup timer advance (skipped on the exact initiation tick to preserve 0.0664s startup delay)
        if (s.State == JumpState.Startup && !justStartedJump)
        {
            s.StateTimer += dt;
            if (s.StateTimer >= FfxivPhysicsConstants.JumpStartupDelay)
            {
                float excess = s.StateTimer - FfxivPhysicsConstants.JumpStartupDelay;
                if (excess > 1e-6f)
                    s.Position = new Vector3(s.Position.X - s.Velocity.X * excess, s.Position.Y, s.Position.Z - s.Velocity.Z * excess);
                EnterAirborne(
                    ref s,
                    s.Position,
                    effectiveVelXZ,
                    initialVy: FfxivPhysicsConstants.JumpInitialVelocity,
                    airTime: 0f,
                    JumpState.Ascending);

                if (excess > 1e-5f)
                {
                    StepAirborne(ref s, excess, mesh);
                }
            }
        }
    }

    private bool TryBridgeHairlineSeam(
        ref CharacterState s,
        Vector3 nextPos,
        Vector2 groundVelXZ,
        Vector2 effectiveVelXZ,
        CollisionMesh mesh,
        bool isBevelSliver = false,
        bool allowCapsuleRadiusReach = false)
    {
        if (s.State is not (JumpState.Grounded or JumpState.Landing) || groundVelXZ.LengthSquared() <= 1e-8f)
            return false;

        Vector2 moveDir = Vector2.Normalize(groundVelXZ);

        if (isBevelSliver)
        {
            float probeStartY = s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.08f;
            float probeLen = FfxivPhysicsConstants.MaxStepHeight + 0.65f;
            ReadOnlySpan<float> probeDists = allowCapsuleRadiusReach
                ? [0.08f, 0.14f, 0.24f]
                : [0.08f, 0.14f];
            for (int p = 0; p < probeDists.Length; p++)
            {
                Vector2 ahead = new Vector2(nextPos.X, nextPos.Z) + moveDir * probeDists[p];
                if (mesh.RaycastDown(ahead.X, probeStartY, ahead.Y, probeLen, out RaycastHit seamHit, walkableOnly: true) &&
                    seamHit.Point.Y <= s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.01f &&
                    seamHit.Point.Y >= s.Position.Y - 0.55f)
                {
                    Vector3 candidateFoot = new(nextPos.X, seamHit.Point.Y, nextPos.Z);
                    if (!HasHeadroom(candidateFoot, mesh))
                        continue;

                    if (seamHit.Point.Y > s.Position.Y + 0.02f &&
                        CheckBodyWallSweep(new Vector3(s.Position.X, seamHit.Point.Y, s.Position.Z), candidateFoot, mesh, out _))
                    {
                        continue;
                    }

                    nextPos.Y = seamHit.Point.Y;
                    s.Position = nextPos;
                    s.Velocity = new Vector3(effectiveVelXZ.X, 0f, effectiveVelXZ.Y);
                    return true;
                }
            }
            return false;
        }

        float flatProbeStartY = s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.08f;
        float flatProbeLen = FfxivPhysicsConstants.MaxStepHeight + 0.65f;
        Vector2 seamAhead = new Vector2(nextPos.X, nextPos.Z) + moveDir * 0.08f;
        if (mesh.RaycastDown(seamAhead.X, flatProbeStartY, seamAhead.Y, flatProbeLen, out RaycastHit flatHit, walkableOnly: true) &&
            flatHit.Point.Y <= s.Position.Y + FfxivPhysicsConstants.MaxStepHeight + 0.01f &&
            flatHit.Point.Y >= s.Position.Y - 0.55f &&
            HasHeadroom(new Vector3(nextPos.X, flatHit.Point.Y, nextPos.Z), mesh))
        {
            Vector3 candidateFoot = new(nextPos.X, flatHit.Point.Y, nextPos.Z);
            if (flatHit.Point.Y <= s.Position.Y + 0.02f ||
                !CheckBodyWallSweep(new Vector3(s.Position.X, flatHit.Point.Y, s.Position.Z), candidateFoot, mesh, out _))
            {
                nextPos.Y = flatHit.Point.Y;
                s.Position = nextPos;
                s.Velocity = new Vector3(effectiveVelXZ.X, 0f, effectiveVelXZ.Y);
                return true;
            }
        }
        return false;
    }

    private void StepAirborne(ref CharacterState s, float dt, CollisionMesh mesh)
    {
        // Zero air control: LockedAirVelocityXZ cannot be steered after liftoff.
        Vector3 prevPos = s.Position;
        float nextAirTime = s.AirTime + dt;
        float prevVy = FfxivPhysicsConstants.ComputeAirVelocityY(s.AirTime, s.InitialVerticalVelocity);
        float nextVy = FfxivPhysicsConstants.ComputeAirVelocityY(nextAirTime, s.InitialVerticalVelocity);
        float nextY = FfxivPhysicsConstants.ComputeAirY(s.TakeoffY, nextAirTime, s.InitialVerticalVelocity);
        bool isAscending = nextY > prevPos.Y;

        if (s.State == JumpState.Ascending && nextVy <= 0f)
            s.State = JumpState.Falling;

        Vector2 horizDelta = s.LockedAirVelocityXZ * dt;
        Vector3 horizPos = new(prevPos.X + horizDelta.X, prevPos.Y, prevPos.Z + horizDelta.Y);
        float sweepEndY = nextY;
        if (nextVy <= 0f)
        {
            float preRayTop = prevPos.Y + 0.12f;
            float preRayLen = MathF.Max(0.15f, preRayTop - nextY + 0.03f);
            if (mesh.RaycastDown(horizPos.X, preRayTop, horizPos.Z, preRayLen, out RaycastHit preLandHit, walkableOnly: false) &&
                preLandHit.IsWalkable &&
                preLandHit.Point.Y >= nextY - 0.03f &&
                preLandHit.Point.Y <= prevPos.Y + 0.15f)
            {
                sweepEndY = MathF.Max(nextY, preLandHit.Point.Y);
            }
        }
        Vector3 stepTarget = new(horizPos.X, sweepEndY, horizPos.Z);

        // Full-capsule overlapping 4-sphere sweep covering [Y + 0.06 .. Y + BodyHeight]
        if (TrySweepAirborneCapsule(
            prevPos,
            stepTarget,
            s.LockedAirVelocityXZ,
            isAscending,
            mesh,
            out SphereHit obsHit,
            out float hitOffset,
            out float hitRadius,
            out bool isCeilingHit))
        {
            s.HitObstacleInAir = true;
            if (isCeilingHit)
            {
                float maxAllowedY = MathF.Min(nextY, MathF.Max(prevPos.Y, obsHit.ContactPoint.Y - (hitOffset + hitRadius) - 0.02f));
                s.Position = new Vector3(prevPos.X, maxAllowedY, prevPos.Z);
                s.TakeoffY = maxAllowedY;
                s.InitialVerticalVelocity = 0f;
                s.AirTime = 0f;
                s.State = JumpState.Falling;
                s.Velocity = new Vector3(s.LockedAirVelocityXZ.X, 0f, s.LockedAirVelocityXZ.Y);
                return;
            }

            Vector2 nXZ = new(obsHit.CenterAtImpact.X - obsHit.ContactPoint.X, obsHit.CenterAtImpact.Z - obsHit.ContactPoint.Z);
            if (nXZ.LengthSquared() < 1e-8f)
                nXZ = new Vector2(obsHit.Normal.X, obsHit.Normal.Z);
            float nLenSq = nXZ.LengthSquared();
            if (nLenSq > 1e-8f)
            {
                nXZ /= MathF.Sqrt(nLenSq);
                float vn = Vector2.Dot(s.LockedAirVelocityXZ, nXZ);
                float spd = s.LockedAirVelocityXZ.Length();
                if (vn < 0f && -vn >= 0.35f * spd)
                {
                    horizPos = prevPos;
                    s.LockedAirVelocityXZ = Vector2.Zero;
                }
                else
                {
                    Vector2 dampedSlide = vn < 0f
                        ? (s.LockedAirVelocityXZ - nXZ * vn) * 0.5f
                        : s.LockedAirVelocityXZ * 0.5f;
                    Vector3 slideTarget = new(prevPos.X + dampedSlide.X * dt, sweepEndY, prevPos.Z + dampedSlide.Y * dt);
                    if (dampedSlide.LengthSquared() > 1e-6f &&
                        !TrySweepAirborneCapsule(prevPos, slideTarget, dampedSlide, isAscending, mesh, out _, out _, out _, out _))
                    {
                        horizPos = new Vector3(slideTarget.X, prevPos.Y, slideTarget.Z);
                        s.LockedAirVelocityXZ = dampedSlide;
                    }
                    else
                    {
                        horizPos = prevPos;
                        s.LockedAirVelocityXZ = Vector2.Zero;
                    }
                }
            }
            else
            {
                horizPos = prevPos;
                s.LockedAirVelocityXZ = Vector2.Zero;
            }
        }

        // Ascending foot-tunnel safety net: prevent feet at Y+0.04 from phasing upward through thin floating planks
        if (isAscending)
        {
            Vector3 rayStart = prevPos + new Vector3(0f, 0.04f, 0f);
            Vector3 rayEnd = new(horizPos.X, nextY + 0.04f, horizPos.Z);
            Vector3 rayDelta = rayEnd - rayStart;
            float rayLen = rayDelta.Length();
            if (rayLen > 1e-5f &&
                mesh.Raycast(rayStart, rayDelta / rayLen, rayLen, out RaycastHit tunnelHit, ignoreFlyThrough: true, walkableOnly: false, twoSided: true))
            {
                bool piercedWalkableFromBelow = tunnelHit.IsWalkable &&
                    Vector3.Dot(rayStart - tunnelHit.Point, tunnelHit.Normal) < -0.02f &&
                    Vector3.Dot(rayEnd - tunnelHit.Point, tunnelHit.Normal) > 0f;
                bool hitNonWalkable = !tunnelHit.IsWalkable &&
                    Vector3.Dot(rayDelta, tunnelHit.Normal) < -1e-4f;
                if (piercedWalkableFromBelow || hitNonWalkable)
                {
                    s.HitObstacleInAir = true;
                    s.Position = prevPos;
                    s.TakeoffY = prevPos.Y;
                    s.InitialVerticalVelocity = 0f;
                    s.AirTime = 0f;
                    s.LockedAirVelocityXZ = Vector2.Zero;
                    s.State = JumpState.Falling;
                    s.Velocity = Vector3.Zero;
                    return;
                }
            }
        }

        // Landing check while descending
        if (nextVy <= 0f)
        {
            float rayTop = prevPos.Y + 0.12f;
            float rayLen = MathF.Max(0.15f, rayTop - nextY + 0.03f);
            bool hitCenter = mesh.RaycastDown(horizPos.X, rayTop, horizPos.Z, rayLen, out RaycastHit landHit, walkableOnly: false);
            if (hitCenter && landHit.IsWalkable && landHit.Point.Y >= nextY - 0.03f && landHit.Point.Y <= prevPos.Y + 0.15f)
            {
                s.Position = new Vector3(horizPos.X, landHit.Point.Y, horizPos.Z);
                s.Velocity = new Vector3(s.LockedAirVelocityXZ.X, 0f, s.LockedAirVelocityXZ.Y);
                s.State = JumpState.Landing;
                s.StateTimer = 0f;
                s.LockedAirVelocityXZ = Vector2.Zero;
                s.AirTime = 0f;
                s.LandedViaFootRim = false;
                return;
            }

            // Conservative Havok foot-rim landing catch (r <= 0.16y < BodyRadius 0.24y) when center ray misses a ledge edge
            bool eligibleForFootRim = !hitCenter &&
                (s.InitialVerticalVelocity > 0f || nextAirTime >= 0.10f || (s.TakeoffY - nextY) >= 0.15f);
            bool allowBackHeel = s.InitialVerticalVelocity > 0f || nextAirTime >= 0.12f;
            if (eligibleForFootRim && TryFindFootRimLanding(horizPos, s.LockedAirVelocityXZ, allowBackHeel, rayTop, rayLen, nextY, prevPos.Y, mesh, out RaycastHit rimCatch))
            {
                s.Position = rimCatch.Point;
                s.Velocity = new Vector3(s.LockedAirVelocityXZ.X, 0f, s.LockedAirVelocityXZ.Y);
                s.State = JumpState.Landing;
                s.StateTimer = 0f;
                s.LockedAirVelocityXZ = Vector2.Zero;
                s.AirTime = 0f;
                s.LandedViaFootRim = true;
                return;
            }

            // Steep slope contact during fall: slide horizontally outward slightly
            if (hitCenter && !landHit.IsWalkable && landHit.Point.Y >= nextY - 0.03f)
            {
                Vector2 nXZ = new(landHit.Normal.X, landHit.Normal.Z);
                if (nXZ.LengthSquared() > 1e-6f)
                {
                    nXZ = Vector2.Normalize(nXZ);
                    s.LockedAirVelocityXZ = nXZ * 1.5f;
                }
            }
        }

        s.AirTime = nextAirTime;
        s.Position = new Vector3(horizPos.X, nextY, horizPos.Z);
        s.Velocity = new Vector3(s.LockedAirVelocityXZ.X, nextVy, s.LockedAirVelocityXZ.Y);
    }

    private bool TrySweepAirborneCapsule(
        Vector3 prevPos,
        Vector3 targetPos,
        Vector2 velXZ,
        bool isAscending,
        CollisionMesh mesh,
        out SphereHit earliestHit,
        out float hitOffset,
        out float hitRadius,
        out bool isCeilingHit)
    {
        earliestHit = default;
        hitOffset = 0f;
        hitRadius = _config.BodyRadius;
        isCeilingHit = false;

        float topOffset = MathF.Max(_config.BodyRadius + 0.04f, _config.BodyHeight - _config.BodyRadius);
        Span<float> offsets =
        [
            _config.BodyRadius + 0.04f,
            MathF.Min(0.66f, topOffset),
            MathF.Min(1.06f, topOffset),
            topOffset
        ];
        Span<float> radii =
        [
            MathF.Max(0.18f, _config.BodyRadius - 0.02f),
            _config.BodyRadius,
            _config.BodyRadius,
            _config.BodyRadius
        ];

        bool found = false;
        float bestFraction = float.MaxValue;

        for (int i = 0; i < offsets.Length; i++)
        {
            float off = offsets[i];
            float rad = radii[i];
            Vector3 s0 = prevPos + new Vector3(0f, off, 0f);
            Vector3 s1 = targetPos + new Vector3(0f, off, 0f);
            if (!mesh.SweepSphere(s0, s1, rad, out SphereHit h, skipStart: true))
                continue;

            bool blocking = false;
            bool ceiling = false;

            if (isAscending && h.Normal.Y < -0.25f)
            {
                blocking = true;
                ceiling = true;
            }
            else if (!h.IsWalkable && MathF.Abs(h.Normal.Y) < FfxivPhysicsConstants.MinWalkableNormalY)
            {
                Vector2 outXZ = new(h.CenterAtImpact.X - h.ContactPoint.X, h.CenterAtImpact.Z - h.ContactPoint.Z);
                if (outXZ.LengthSquared() < 1e-8f)
                    outXZ = new Vector2(h.Normal.X, h.Normal.Z);
                float outLenSq = outXZ.LengthSquared();
                if (outLenSq > 1e-8f)
                {
                    outXZ /= MathF.Sqrt(outLenSq);
                    if (velXZ.LengthSquared() > 1e-8f && Vector2.Dot(velXZ, outXZ) < -1e-4f)
                    {
                        blocking = true;
                    }
                }
            }

            if (!blocking)
                continue;

            if (h.Fraction < bestFraction || (MathF.Abs(h.Fraction - bestFraction) <= 1e-5f && ceiling && !isCeilingHit))
            {
                bestFraction = h.Fraction;
                earliestHit = h;
                hitOffset = off;
                hitRadius = rad;
                isCeilingHit = ceiling;
                found = true;
            }
        }

        // Empirical dual-zone Havok upper-body wall sphere (R=0.50 at h=1.011 -> bottom tangent 0.511 ~ MaxStepHeight).
        // Wall-only so ceilings at 1.30..1.50y are never false-rejected.
        if (_config.UpperBodyWallRadius > _config.BodyRadius + 1e-3f)
        {
            float upperOff = FfxivPhysicsConstants.UpperBodyWallCenterY;
            float upperRad = _config.UpperBodyWallRadius;
            Vector3 s0 = prevPos + new Vector3(0f, upperOff, 0f);
            Vector3 s1 = targetPos + new Vector3(0f, upperOff, 0f);
            if (mesh.SweepSphere(s0, s1, upperRad, out SphereHit hUpper, skipStart: true) &&
                !hUpper.IsWalkable &&
                MathF.Abs(hUpper.Normal.Y) < FfxivPhysicsConstants.MinWalkableNormalY)
            {
                Vector2 outXZ = new(hUpper.CenterAtImpact.X - hUpper.ContactPoint.X, hUpper.CenterAtImpact.Z - hUpper.ContactPoint.Z);
                if (outXZ.LengthSquared() < 1e-8f)
                    outXZ = new Vector2(hUpper.Normal.X, hUpper.Normal.Z);
                float outLenSq = outXZ.LengthSquared();
                if (outLenSq > 1e-8f)
                {
                    outXZ /= MathF.Sqrt(outLenSq);
                    if (velXZ.LengthSquared() > 1e-8f && Vector2.Dot(velXZ, outXZ) < -1e-4f && hUpper.Fraction < bestFraction)
                    {
                        bestFraction = hUpper.Fraction;
                        earliestHit = hUpper;
                        hitOffset = upperOff;
                        hitRadius = upperRad;
                        isCeilingHit = false;
                        found = true;
                    }
                }
            }
        }

        return found;
    }

    private bool TryFindFootRimLanding(
        Vector3 horizPos,
        Vector2 lockedAirVelXZ,
        bool allowBackHeel,
        float rayTop,
        float rayLen,
        float nextY,
        float prevY,
        CollisionMesh mesh,
        out RaycastHit bestHit)
    {
        bestHit = default;

        Span<Vector2> offsets = stackalloc Vector2[4];
        int offsetCount;
        if (lockedAirVelXZ.LengthSquared() > 1e-4f)
        {
            Vector2 velDir = Vector2.Normalize(lockedAirVelXZ);
            offsets[0] = velDir * 0.16f;
            offsetCount = 1;
            if (allowBackHeel)
            {
                offsets[1] = -velDir * 0.16f;
                offsetCount = 2;
            }
        }
        else
        {
            offsets[0] = new Vector2(0.16f, 0f);
            offsets[1] = new Vector2(-0.16f, 0f);
            offsets[2] = new Vector2(0f, 0.16f);
            offsets[3] = new Vector2(0f, -0.16f);
            offsetCount = 4;
        }

        float waistOffset = FfxivPhysicsConstants.MaxStepHeight + _config.BodyRadius + 0.04f;
        bool found = false;
        float bestDistSq = float.MaxValue;

        for (int i = 0; i < offsetCount; i++)
        {
            float px = horizPos.X + offsets[i].X;
            float pz = horizPos.Z + offsets[i].Y;

            if (!mesh.RaycastDown(px, rayTop, pz, rayLen, out RaycastHit rimHit, walkableOnly: true) ||
                rimHit.Point.Y < nextY - 0.03f ||
                rimHit.Point.Y > prevY + 0.15f)
            {
                continue;
            }

            Vector3 centerAtRimY = new(horizPos.X, rimHit.Point.Y + 0.30f, horizPos.Z);
            Vector3 catchAtRimY = new(rimHit.Point.X, rimHit.Point.Y + 0.30f, rimHit.Point.Z);
            Vector3 delta = catchAtRimY - centerAtRimY;
            float dist = delta.Length();
            if (dist > 1e-4f && mesh.Raycast(centerAtRimY, delta / dist, dist, out _, ignoreFlyThrough: true, walkableOnly: false, twoSided: true))
                continue;

            if (!HasHeadroom(rimHit.Point, mesh))
                continue;

            float maxStepTop = rimHit.Point.Y + FfxivPhysicsConstants.MaxStepHeight + 0.02f;
            if (mesh.CheckSphereOverlap(rimHit.Point + new Vector3(0f, waistOffset, 0f), 0.20f, out SphereHit obs) &&
                !(obs.IsWalkable && obs.ContactPoint.Y <= maxStepTop))
            {
                continue;
            }

            float dx = rimHit.Point.X - horizPos.X;
            float dz = rimHit.Point.Z - horizPos.Z;
            float dSq = dx * dx + dz * dz;
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestHit = rimHit;
                found = true;
            }
        }

        return found;
    }

    private static void EnterAirborne(
        ref CharacterState s,
        Vector3 takeoffPos,
        Vector2 lockedAirVelXZ,
        float initialVy,
        float airTime,
        JumpState state)
    {
        s.Position = takeoffPos;
        s.TakeoffY = takeoffPos.Y;
        s.InitialVerticalVelocity = initialVy;
        s.LockedAirVelocityXZ = lockedAirVelXZ;
        s.AirTime = airTime;
        s.State = state;
        s.StateTimer = 0f;
        s.LandedViaFootRim = false;
        s.HitObstacleInAir = false;
        s.Velocity = new Vector3(lockedAirVelXZ.X, initialVy, lockedAirVelXZ.Y);
    }

    private Vector3 MoveHorizontalWithSlide(Vector3 startPos, Vector2 deltaXZ, CollisionMesh mesh, out Vector2 speedScale)
    {
        speedScale = Vector2.One;
        if (deltaXZ.LengthSquared() < 1e-10f)
            return startPos;

        Vector2 remaining = deltaXZ;
        Vector3 current = startPos;

        for (int iter = 0; iter < 2; iter++)
        {
            Vector3 target = new(current.X + remaining.X, current.Y, current.Z + remaining.Y);
            if (!CheckBodyWallSweep(current, target, mesh, out SphereHit hit))
            {
                Vector2 netCheck = new(target.X - startPos.X, target.Z - startPos.Z);
                if (Vector2.Dot(netCheck, deltaXZ) < -1e-4f)
                {
                    speedScale = Vector2.Zero;
                    return startPos;
                }
                return target;
            }

            Vector2 nXZ = new(hit.CenterAtImpact.X - hit.ContactPoint.X, hit.CenterAtImpact.Z - hit.ContactPoint.Z);
            if (nXZ.LengthSquared() < 1e-8f)
                nXZ = new Vector2(hit.Normal.X, hit.Normal.Z);
            float nLenSq = nXZ.LengthSquared();
            if (nLenSq < 1e-8f)
            {
                speedScale = Vector2.Zero;
                return current;
            }

            nXZ /= MathF.Sqrt(nLenSq);
            float vn = Vector2.Dot(remaining, nXZ);
            if (vn < 0f)
            {
                remaining -= nXZ * vn;
                if (remaining.LengthSquared() < 1e-6f)
                {
                    speedScale = Vector2.Zero;
                    return current;
                }

                Vector2 nudged = remaining + nXZ * 0.001f;
                if (Vector2.Dot(nudged, deltaXZ) > 0f)
                    remaining = nudged;
            }
            else if (hit.Fraction == 0f)
            {
                float maxPush = deltaXZ.Length();
                if (0.002f <= maxPush)
                    remaining += nXZ * 0.002f;
                else
                {
                    speedScale = Vector2.Zero;
                    return current;
                }
            }

            speedScale = new Vector2(
                MathF.Abs(deltaXZ.X) > 1e-6f ? remaining.X / deltaXZ.X : 1f,
                MathF.Abs(deltaXZ.Y) > 1e-6f ? remaining.Y / deltaXZ.Y : 1f);
        }

        Vector3 finalTarget = new(current.X + remaining.X, current.Y, current.Z + remaining.Y);
        if (!CheckBodyWallSweep(current, finalTarget, mesh, out _))
        {
            Vector2 netCheck = new(finalTarget.X - startPos.X, finalTarget.Z - startPos.Z);
            if (Vector2.Dot(netCheck, deltaXZ) >= -1e-4f)
                return finalTarget;
        }

        speedScale = Vector2.Zero;
        return startPos;
    }

    private bool CheckBodyWallSweep(Vector3 start, Vector3 end, CollisionMesh mesh, out SphereHit hit)
    {
        Vector3 sweepEnd = end;
        if (mesh.RaycastDown(end.X, start.Y + FfxivPhysicsConstants.MaxStepHeight + 0.05f, end.Z, FfxivPhysicsConstants.MaxStepHeight + 0.10f, out RaycastHit endFloor, walkableOnly: true) &&
            endFloor.Point.Y > start.Y &&
            endFloor.Point.Y <= start.Y + FfxivPhysicsConstants.MaxStepHeight + 0.01f)
        {
            sweepEnd.Y = endFloor.Point.Y;
        }

        float maxStepTop = MathF.Max(start.Y, sweepEnd.Y) + FfxivPhysicsConstants.MaxStepHeight + 0.02f;
        Vector2 moveXZ = new(end.X - start.X, end.Z - start.Z);

        bool IsBlockingWall(in SphereHit h)
        {
            bool contactWalkable = h.IsWalkable &&
                (!_config.EnforceContactNormalWallSweep || h.Normal.Y >= FfxivPhysicsConstants.MinWalkableNormalY);
            if (contactWalkable && h.ContactPoint.Y <= maxStepTop + 0.22f)
                return false;

            Vector2 outXZ = new(h.CenterAtImpact.X - h.ContactPoint.X, h.CenterAtImpact.Z - h.ContactPoint.Z);
            if (outXZ.LengthSquared() < 1e-8f)
                outXZ = new Vector2(h.Normal.X, h.Normal.Z);

            // Allow separating/escaping away from a wall when already touching it
            if (Vector2.Dot(moveXZ, outXZ) > 1e-4f)
                return false;

            return true;
        }

        float waistOffset = FfxivPhysicsConstants.MaxStepHeight + _config.BodyRadius + 0.04f; // ~0.79y
        if (mesh.SweepSphere(
            start + new Vector3(0f, waistOffset, 0f),
            sweepEnd + new Vector3(0f, waistOffset, 0f),
            _config.BodyRadius,
            out hit,
            skipStart: true) &&
            IsBlockingWall(in hit))
        {
            return true;
        }

        float upperOffset = _config.BodyHeight - _config.BodyRadius - 0.05f;
        if (mesh.SweepSphere(
            start + new Vector3(0f, upperOffset, 0f),
            sweepEnd + new Vector3(0f, upperOffset, 0f),
            _config.BodyRadius,
            out hit,
            skipStart: true) &&
            IsBlockingWall(in hit))
        {
            return true;
        }

        if (_config.UpperBodyWallRadius > _config.BodyRadius + 1e-3f)
        {
            float wallSphereOffset = FfxivPhysicsConstants.UpperBodyWallCenterY;
            if (mesh.SweepSphere(
                start + new Vector3(0f, wallSphereOffset, 0f),
                sweepEnd + new Vector3(0f, wallSphereOffset, 0f),
                _config.UpperBodyWallRadius,
                out hit,
                skipStart: true) &&
                !hit.IsWalkable &&
                MathF.Abs(hit.Normal.Y) < FfxivPhysicsConstants.MinWalkableNormalY &&
                IsBlockingWall(in hit))
            {
                return true;
            }
        }

        hit = default;
        return false;
    }

    private bool HasHeadroom(Vector3 footPos, CollisionMesh mesh)
    {
        return !mesh.Raycast(
            footPos + new Vector3(0f, 0.35f, 0f),
            Vector3.UnitY,
            _config.BodyHeight - 0.40f,
            out _,
            ignoreFlyThrough: true,
            walkableOnly: false,
            twoSided: false);
    }
}
