using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Tests;

public class PhysicsTests
{
    private static CollisionMesh MakeFlatFloor(float halfSize = 20f, float y = 0f)
    {
        var tris = new List<CollisionTriangle>();
        var box = PrimitiveMeshes.CreateBoxFromBounds(new(-halfSize, y - 1f, -halfSize), new(halfSize, y, halfSize));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, "Floor", tris);
        return new CollisionMesh(tris);
    }

    [Fact]
    public void AnalyticalJumpConstants_MatchFfxivBinary()
    {
        Assert.Equal(-30.0f, FfxivPhysicsConstants.Gravity);
        Assert.Equal(10.4f, FfxivPhysicsConstants.JumpInitialVelocity);
        Assert.Equal(-25.0f, FfxivPhysicsConstants.TerminalFallVelocity);
        Assert.InRange(FfxivPhysicsConstants.JumpApexTime, 0.346f, 0.348f);
        Assert.InRange(FfxivPhysicsConstants.JumpMaxHeight, 1.800f, 1.805f);

        float? levelFlight = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(0f);
        Assert.NotNull(levelFlight);
        Assert.InRange(levelFlight!.Value, 0.692f, 0.695f);
        Assert.Null(FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(1.90f));
    }

    [Fact]
    public void Jump_StartupAndLandingDelays_AndZeroAirControl()
    {
        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(Vector3.Zero);
        const float dt = 1.0f / 60.0f;

        // Press jump while running forward (+Z)
        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Run, PressJump: true), dt, mesh);
        Assert.Equal(JumpState.Startup, s.State);

        // Stay in startup for < 0.0664s and move forward
        for (int i = 0; i < 3; i++)
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Run, PressJump: false), dt, mesh);
        Assert.Equal(JumpState.Startup, s.State);
        Assert.True(s.Position.Z > 0.25f);

        // Next tick crosses 0.0664s -> Ascending with locked velocity (0, 6.0)
        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Run, PressJump: false), dt, mesh);
        Assert.Equal(JumpState.Ascending, s.State);
        Vector2 locked = s.LockedAirVelocityXZ;
        Assert.InRange(locked.Y, 5.9f, 6.1f);

        // Attempt to steer sideways (+X) in mid-air -> zero effect
        float maxY = s.Position.Y;
        bool sawLanding = false;
        for (int i = 0; i < 120; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitX, SpeedMode.Run, PressJump: true), dt, mesh);
            maxY = MathF.Max(maxY, s.Position.Y);
            if (s.State == JumpState.Landing)
            {
                sawLanding = true;
                // Re-jump must NOT trigger during Landing delay
                sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Run, PressJump: true), dt, mesh);
                Assert.NotEqual(JumpState.Startup, s.State);
                break;
            }
        }

        Assert.True(sawLanding);
        Assert.InRange(maxY, 1.75f, 1.82f);
        Assert.InRange(MathF.Abs(s.Position.X), 0f, 0.01f); // zero mid-air sideways drift
    }

    [Fact]
    public void TerminalVelocity_ClampsAtMinus25()
    {
        float v = FfxivPhysicsConstants.ComputeAirVelocityY(5.0f, 0f);
        Assert.Equal(-25.0f, v);
    }

    [Fact]
    public void StepUp_AllowsWithin051_AndBlocks065()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(PrimitiveMeshes.CreateBoxFromBounds(new(-3f, -1f, -3f), new(3f, 0f, 1f)), Matrix4x4.Identity, ColliderMaterialFlags.None, "Low", tris);
        PrimitiveMeshes.AppendTransformed(PrimitiveMeshes.CreateBoxFromBounds(new(-3f, -1f, 1f), new(3f, 0.45f, 4f)), Matrix4x4.Identity, ColliderMaterialFlags.None, "Step45", tris);
        PrimitiveMeshes.AppendTransformed(PrimitiveMeshes.CreateBoxFromBounds(new(-3f, -1f, 4f), new(3f, 1.15f, 7f)), Matrix4x4.Identity, ColliderMaterialFlags.None, "Wall70", tris);
        var mesh = new CollisionMesh(tris);

        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, 0f));
        for (int i = 0; i < 120; i++)
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Run, false), 1f / 60f, mesh);

        // Stepped onto 0.45y pad, blocked before 1.15y (+0.70y) wall
        Assert.InRange(s.Position.Y, 0.44f, 0.46f);
        Assert.InRange(s.Position.Z, 1.5f, 4.0f);
    }

    [Fact]
    public void Slope_WalkableAt50Deg_UnwalkableAt60Deg()
    {
        float rad50 = 50f * MathF.PI / 180f;
        float rad60 = 60f * MathF.PI / 180f;

        var tri50 = new CollisionTriangle(
            Vector3.Zero,
            new Vector3(-1f, 0f, 0f),
            new Vector3(0f, MathF.Sin(rad50), MathF.Cos(rad50)),
            ColliderMaterialFlags.None);
        var tri60 = new CollisionTriangle(
            Vector3.Zero,
            new Vector3(-1f, 0f, 0f),
            new Vector3(0f, MathF.Sin(rad60), MathF.Cos(rad60)),
            ColliderMaterialFlags.None);

        Assert.True(tri50.IsWalkable);
        Assert.False(tri60.IsWalkable);
    }

    [Fact]
    public void OverhangSteepFace_StandingBelow_DoesNotBounceFallLand()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-3f, -1f, -3f), new(3f, 0f, 3f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "Floor",
            tris);

        // Steep ~70-degree non-walkable overhang sloping directly over (0, 0, 0) within probeStart (+1.25y)
        float rad70 = 70f * MathF.PI / 180f;
        var overhang = new CollisionTriangle(
            new Vector3(-1f, 0.45f, -0.35f),
            new Vector3(1f, 0.45f, -0.35f),
            new Vector3(0f, 0.45f + MathF.Sin(rad70), -0.35f + MathF.Cos(rad70)),
            ColliderMaterialFlags.None);
        Assert.False(overhang.IsWalkable);
        tris.Add(overhang);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, 0f));
        s.State = JumpState.Landing;

        for (int i = 0; i < 60; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.Zero, SpeedMode.Stand, PressJump: false), 1f / 60f, mesh);
            Assert.NotEqual(JumpState.Falling, s.State);
        }

        Assert.Equal(JumpState.Grounded, s.State);
        Assert.InRange(s.Position.Y, -0.01f, 0.01f);
    }

    [Fact]
    public void JogAndSprintSpeeds_MatchFfxivPatch72Multipliers()
    {
        Assert.Equal(7.2f, FfxivPhysicsConstants.JogSpeed);
        Assert.Equal(7.8f, FfxivPhysicsConstants.SprintSpeed);
        Assert.Equal(7.2f, CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Jog));
        Assert.Equal(7.8f, CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Sprint));

        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator();
        const float dt = 1.0f / 60.0f;

        float SimulateJumpLandingZ(SpeedMode mode)
        {
            var st = CharacterState.CreateGrounded(Vector3.Zero);
            bool pressed = false;
            bool left = false;
            for (int i = 0; i < 120; i++)
            {
                bool pj = !pressed && st.State == JumpState.Grounded;
                if (pj) pressed = true;
                sim.Step(ref st, new MoveCommand(Vector2.UnitY, mode, pj), dt, mesh);
                if (st.State is JumpState.Ascending or JumpState.Falling) left = true;
                if (left && st.State == JumpState.Grounded) break;
            }
            return st.Position.Z;
        }

        float runZ = SimulateJumpLandingZ(SpeedMode.Run);
        float jogZ = SimulateJumpLandingZ(SpeedMode.Jog);
        float sprintZ = SimulateJumpLandingZ(SpeedMode.Sprint);

        Assert.True(runZ < jogZ && jogZ < sprintZ, $"Expected runZ < jogZ < sprintZ, got {runZ:F2}, {jogZ:F2}, {sprintZ:F2}");
        Assert.True(jogZ > 4.7f, $"Expected jogZ > 4.7f, got {jogZ:F2}");
        Assert.True(sprintZ > 5.1f, $"Expected sprintZ > 5.1f, got {sprintZ:F2}");
    }

    [Fact]
    public void EdgePressJump_DoesNotSwallowJumpWhenSteppingOffTinyLedge()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.5f, -1f, -0.5f), new(0.5f, 0f, 0.0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "TinyLedge",
            tris);
        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.02f));

        float maxY = s.Position.Y;
        for (int i = 0; i < 60; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: i == 0), 1f / 60f, mesh);
            maxY = MathF.Max(maxY, s.Position.Y);
        }

        Assert.True(maxY > 1.70f, $"Expected clean edge jump apex > 1.70y, got {maxY:F2}");
    }

    [Fact]
    public void StandDuringStartupJump_ReducesTotalTravelWhileKeepingFullAirVelocity()
    {
        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator();
        const float dt = 1.0f / 60.0f;

        (float z, float maxY) SimRunJump(bool standStartup)
        {
            var s = CharacterState.CreateGrounded(Vector3.Zero);
            float peakY = s.Position.Y;
            bool left = false;
            for (int i = 0; i < 90; i++)
            {
                bool pj = i == 0;
                MoveCommand cmd;
                if (standStartup)
                {
                    if (pj || (s.State == JumpState.Startup && s.StateTimer < FfxivPhysicsConstants.JumpStartupDelay - dt * 1.1f))
                        cmd = new MoveCommand(Vector2.Zero, SpeedMode.Stand, pj);
                    else if (s.State == JumpState.Startup)
                        cmd = new MoveCommand(Vector2.UnitY, SpeedMode.Run, false);
                    else
                        cmd = new MoveCommand(Vector2.Zero, SpeedMode.Stand, false);
                }
                else
                {
                    cmd = new MoveCommand(s.State is JumpState.Grounded or JumpState.Startup ? Vector2.UnitY : Vector2.Zero, SpeedMode.Run, pj);
                }

                sim.Step(ref s, cmd, dt, mesh);
                peakY = MathF.Max(peakY, s.Position.Y);
                if (s.State is JumpState.Ascending or JumpState.Falling) left = true;
                if (left && s.State == JumpState.Grounded) break;
            }
            return (s.Position.Z, peakY);
        }

        var (runZ, runMaxY) = SimRunJump(standStartup: false);
        var (standZ, standMaxY) = SimRunJump(standStartup: true);

        Assert.True(runMaxY > 1.75f && standMaxY > 1.75f);
        Assert.True(standZ < runZ - 0.20f, $"Expected standZ < runZ - 0.20, got standZ={standZ:F2}, runZ={runZ:F2}");
        Assert.True(standZ > 3.9f, $"Expected standZ > 3.9f (full air velocity latched), got {standZ:F2}");
    }

    [Fact]
    public void WalkIntoSolidWall_DoesNotBounceOrOscillateBackward()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-3f, -1f, -3f), new(3f, 0f, 3f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "Floor",
            tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-3f, 0f, 1.0f), new(3f, 2.5f, 2.0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "Wall",
            tris);
        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, 0f));

        Vector2 pushDir = Vector2.UnitY;
        float prevZ = s.Position.Z;
        int backwardTicks = 0;

        for (int i = 0; i < 60; i++)
        {
            sim.Step(ref s, new MoveCommand(pushDir, SpeedMode.Walk, PressJump: false), 1f / 60f, mesh);
            if (s.Position.Z - prevZ < -1e-4f)
                backwardTicks++;
            prevZ = s.Position.Z;
        }

        Assert.Equal(0, backwardTicks);
        Assert.InRange(s.Position.Z, 0.70f, 0.80f);
    }

    [Fact]
    public void JogUpSmallBeveledStep_ClimbsCleanlyWithoutFreeze()
    {
        var tris = new List<CollisionTriangle>();
        // Lower flat pad: z in [-2, 0], y = 0
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(2f, 0f, 0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "Lower",
            tris);
        // Upper flat tread: z in [0.10, 3.0], y = 0.18 (within MaxStepHeight = 0.51)
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 0.10f), new(2f, 0.18f, 3f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "Upper",
            tris);
        // Steep (~61 deg) unwalkable bevel ramp connecting z=0..0.10 from y=0 to y=0.18 (upward-facing toward -Z)
        var bevelA = new CollisionTriangle(
            new Vector3(-2f, 0f, 0f),
            new Vector3(2f, 0.18f, 0.10f),
            new Vector3(2f, 0f, 0f),
            ColliderMaterialFlags.None);
        var bevelB = new CollisionTriangle(
            new Vector3(-2f, 0f, 0f),
            new Vector3(-2f, 0.18f, 0.10f),
            new Vector3(2f, 0.18f, 0.10f),
            ColliderMaterialFlags.None);
        Assert.False(bevelA.IsWalkable);
        tris.Add(bevelA);
        tris.Add(bevelB);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.35f));

        // 0.3s = 18 ticks at Jog (7.2 y/s) -> should travel cleanly onto the upper 0.18y tread without stalling
        for (int i = 0; i < 18; i++)
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), 1f / 60f, mesh);

        Assert.InRange(s.Position.Y, 0.17f, 0.19f);
        Assert.True(s.Position.Z > 0.5f, $"Expected smooth climb onto upper tread, got Z={s.Position.Z:F2}");
    }

    [Fact]
    public void WalkAcrossHairlineTileSeam_DoesNotFallThroughCrack()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(2f, 0f, 0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "TileA",
            tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 0.06f), new(2f, 0f, 2f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "TileB",
            tris);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();

        // Walk/Jog straight across 0.06y seam at z in [0.00, 0.06] -> should stay grounded at y=0
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.50f));
        for (int i = 0; i < 45; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Walk, PressJump: false), 1f / 60f, mesh);
            Assert.NotEqual(JumpState.Falling, s.State);
            Assert.InRange(s.Position.Y, -0.01f, 0.01f);
        }
        Assert.True(s.Position.Z > 0.50f);

        // Continue walking past real cliff at z = 2.0 -> must enter Falling cleanly
        bool enteredFallingAtCliff = false;
        for (int i = 0; i < 60; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), 1f / 60f, mesh);
            if (s.State == JumpState.Falling)
            {
                enteredFallingAtCliff = true;
                break;
            }
        }
        Assert.True(enteredFallingAtCliff);
    }

    [Fact]
    public void AirborneLanding_FootRimCatchesEdgeWithin018_AndDoesNotCatchThroughWall()
    {
        // Part 1: Falling character centered at z=0.12 (0.12y past flat platform edge z=0.0, y=0) catches edge
        var edgeTris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(2f, 0f, 0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "Platform",
            edgeTris);
        var edgeMesh = new CollisionMesh(edgeTris);
        var sim = new CharacterPhysicsSimulator();

        var sEdge = CharacterState.CreateGrounded(new Vector3(0f, 0.30f, 0.12f));
        sEdge.State = JumpState.Falling;
        sEdge.TakeoffY = 0.30f;
        sEdge.InitialVerticalVelocity = -2.0f;

        bool landedOnRim = false;
        for (int i = 0; i < 20; i++)
        {
            sim.Step(ref sEdge, new MoveCommand(Vector2.Zero, SpeedMode.Stand, PressJump: false), 1f / 60f, edgeMesh);
            if (sEdge.State == JumpState.Landing)
            {
                landedOnRim = true;
                break;
            }
        }
        Assert.True(landedOnRim, $"Expected foot-rim catch on edge, got state={sEdge.State}, pos={sEdge.Position}");
        Assert.InRange(sEdge.Position.Y, -0.01f, 0.01f);

        // Part 2: Falling character at z=0.12 behind a vertical divider wall z in [0.00, 0.04] must NOT catch through wall
        var wallTris = new List<CollisionTriangle>(edgeTris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 0.00f), new(2f, 2.0f, 0.04f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "DividerWall",
            wallTris);
        var wallMesh = new CollisionMesh(wallTris);

        var sWall = CharacterState.CreateGrounded(new Vector3(0f, 0.30f, 0.12f));
        sWall.State = JumpState.Falling;
        sWall.TakeoffY = 0.30f;
        sWall.InitialVerticalVelocity = -2.0f;

        for (int i = 0; i < 20; i++)
        {
            sim.Step(ref sWall, new MoveCommand(Vector2.Zero, SpeedMode.Stand, PressJump: false), 1f / 60f, wallMesh);
            Assert.NotEqual(JumpState.Landing, sWall.State);
            Assert.NotEqual(JumpState.Grounded, sWall.State);
        }
        Assert.True(sWall.Position.Y < -0.5f);
    }

    [Fact]
    public void WalkAcrossDownwardBevelSliver_DoesNotRubberBandFallingLanding()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(2f, 0f, 0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "TileA",
            tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 0.06f), new(2f, 0f, 2f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "TileB",
            tris);

        // Steep downward bevel sliver in z in [0.00, 0.06] sloping from y=0 down to y=-0.12 (vn >= 0 walking +Z)
        var sliverA = new CollisionTriangle(
            new Vector3(-2f, 0f, 0f),
            new Vector3(2f, -0.12f, 0.06f),
            new Vector3(-2f, -0.12f, 0.06f),
            ColliderMaterialFlags.None);
        var sliverB = new CollisionTriangle(
            new Vector3(-2f, 0f, 0f),
            new Vector3(2f, 0f, 0f),
            new Vector3(2f, -0.12f, 0.06f),
            ColliderMaterialFlags.None);
        Assert.False(sliverA.IsWalkable);
        tris.Add(sliverA);
        tris.Add(sliverB);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.30f));

        float prevZ = s.Position.Z;
        for (int i = 0; i < 45; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Walk, PressJump: false), 1f / 60f, mesh);
            Assert.Equal(JumpState.Grounded, s.State);
            Assert.True(s.Position.Z >= prevZ - 1e-4f, $"Expected monotonic forward Z, prev={prevZ:F4}, cur={s.Position.Z:F4}");
            prevZ = s.Position.Z;
        }

        Assert.True(s.Position.Z > 0.50f, $"Expected clean traversal past downward bevel sliver, got Z={s.Position.Z:F2}");
    }

    [Fact]
    public void JogUpBeveledStepWithDipLip_ClimbsCleanlyWithoutFallingThroughBridge()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(2f, 0f, 0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "LowerTile",
            tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 0.06f), new(2f, 0.26f, 2f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "UpperTile",
            tris);

        // 0.06y dip bevel at z in [0.00, 0.06] sloping downward to y=-0.10 before +0.26y tread (upward normal, >55.1 deg)
        var dipA = new CollisionTriangle(
            new Vector3(-2f, 0f, 0f),
            new Vector3(-2f, -0.10f, 0.06f),
            new Vector3(2f, -0.10f, 0.06f),
            ColliderMaterialFlags.None);
        var dipB = new CollisionTriangle(
            new Vector3(-2f, 0f, 0f),
            new Vector3(2f, -0.10f, 0.06f),
            new Vector3(2f, 0f, 0f),
            ColliderMaterialFlags.None);
        Assert.True(dipA.Normal.Y > 0f && !dipA.IsWalkable);
        tris.Add(dipA);
        tris.Add(dipB);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.35f));

        for (int i = 0; i < 18; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), 1f / 60f, mesh);
            Assert.Equal(JumpState.Grounded, s.State);
        }

        Assert.InRange(s.Position.Y, 0.25f, 0.27f);
        Assert.True(s.Position.Z > 0.50f, $"Expected smooth climb across dip-lip step, got Z={s.Position.Z:F2}");
    }

    [Fact]
    public void JogDownBeveledStep_StaysGroundedWithoutSkiJumping()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(2f, 0f, 0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "UpperTile",
            tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 0.12f), new(2f, -0.31f, 2f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "LowerTile",
            tris);

        // 0.12y steep downward bevel from y=0 down to y=-0.30 (upward normal, >55.1 deg)
        var downA = new CollisionTriangle(
            new Vector3(-2f, 0f, 0f),
            new Vector3(-2f, -0.30f, 0.12f),
            new Vector3(2f, -0.30f, 0.12f),
            ColliderMaterialFlags.None);
        var downB = new CollisionTriangle(
            new Vector3(-2f, 0f, 0f),
            new Vector3(2f, -0.30f, 0.12f),
            new Vector3(2f, 0f, 0f),
            ColliderMaterialFlags.None);
        Assert.True(downA.Normal.Y > 0f && !downA.IsWalkable);
        tris.Add(downA);
        tris.Add(downB);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.35f));

        for (int i = 0; i < 18; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), 1f / 60f, mesh);
            Assert.Equal(JumpState.Grounded, s.State);
        }

        Assert.InRange(s.Position.Y, -0.32f, -0.30f);
        Assert.True(s.Position.Z > 0.50f, $"Expected grounded Jog down -0.31y beveled step, got Z={s.Position.Z:F2}");
    }

    [Fact]
    public void UphillWalkableRamp_DoesNotDeflectSidewaysInWaistSweep()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.5f, -1f, -1f), new(0.5f, 0f, 0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "FlatStart",
            tris);

        // 45-degree narrow walkable ramp (+X side edge, slight diagonal tilt) rising +0.8y
        var rampA = new CollisionTriangle(
            new Vector3(-0.35f, 0f, 0f),
            new Vector3(-0.35f, 0.8f, 0.8f),
            new Vector3(0.35f, 0.8f, 0.8f),
            ColliderMaterialFlags.None);
        var rampB = new CollisionTriangle(
            new Vector3(-0.35f, 0f, 0f),
            new Vector3(0.35f, 0.8f, 0.8f),
            new Vector3(0.35f, 0f, 0f),
            ColliderMaterialFlags.None);
        Assert.True(rampA.IsWalkable && rampA.Normal.Y > 0.65f);
        tris.Add(rampA);
        tris.Add(rampB);

        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.5f, 0.5f, 0.8f), new(0.5f, 0.8f, 3.0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "TopDeck",
            tris);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.4f));

        for (int i = 0; i < 20; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), 1f / 60f, mesh);
            Assert.Equal(JumpState.Grounded, s.State);
        }

        Assert.InRange(MathF.Abs(s.Position.X), 0f, 0.02f);
        Assert.InRange(s.Position.Y, 0.78f, 0.82f);
        Assert.True(s.Position.Z > 0.8f, $"Expected straight climb up walkable 45deg ramp, got Z={s.Position.Z:F2}");
    }

    [Fact]
    public void HairlineMeshCrack_BridgesStepUpWithinMaxStepHeight()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(2f, 0f, 0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "LowerTile",
            tris);
        // 0.03y empty crack between Z=0.00 and Z=0.03, followed by +0.44y walkable pad
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 0.03f), new(2f, 0.44f, 2f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "UpperTile",
            tris);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.35f));

        for (int i = 0; i < 18; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), 1f / 60f, mesh);
            Assert.Equal(JumpState.Grounded, s.State);
        }

        Assert.InRange(s.Position.Y, 0.43f, 0.45f);
        Assert.True(s.Position.Z > 0.50f, $"Expected clean step-up across hairline crack, got Z={s.Position.Z:F2}");
    }

    [Fact]
    public void Realistic758_LinearAccelerationRamp_30Yps2_AndInstantStopOrWalkDrop()
    {
        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var s = CharacterState.CreateGrounded(Vector3.Zero);
        const float dt = 1.0f / 60.0f;

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
        Assert.InRange(s.Velocity.Length(), 0.48f, 0.52f);

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
        Assert.InRange(s.Velocity.Length(), 0.98f, 1.02f);

        for (int i = 0; i < 16; i++)
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
        Assert.InRange(s.Velocity.Length(), 7.19f, 7.21f);

        // 1-frame instant stop when releasing input
        sim.Step(ref s, new MoveCommand(Vector2.Zero, SpeedMode.Stand, PressJump: false), dt, mesh);
        Assert.InRange(s.Velocity.Length(), 0f, 0.01f);

        // Accelerate up, then 1-frame drop to Jog Walk speed (2.88 y/s)
        for (int i = 0; i < 15; i++)
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
        Assert.True(s.Velocity.Length() > 5.0f);

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Walk, PressJump: false), dt, mesh);
        Assert.InRange(s.Velocity.Length(), 2.86f, 2.90f);
    }

    [Fact]
    public void Realistic758_WalkSpeedScalesWithJogAndSprint()
    {
        Assert.Equal(FfxivPhysicsConstants.JogWalkSpeed, CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Walk, MovementProfile.Jog), precision: 3);
        Assert.Equal(FfxivPhysicsConstants.WalkSpeed, CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Walk, MovementProfile.Run), precision: 3);
        Assert.Equal(FfxivPhysicsConstants.SprintWalkSpeed, CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Walk, MovementProfile.Jog, hasSprint: true), precision: 3);
    }

    [Fact]
    public void Realistic758_JumpStartupLocksRampedVelocity_NoInstantSnap()
    {
        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var s = CharacterState.CreateGrounded(Vector3.Zero);
        const float dt = 1.0f / 60.0f;

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: true), dt, mesh);
        Assert.Equal(JumpState.Startup, s.State);

        for (int i = 0; i < 6 && s.State == JumpState.Startup; i++)
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);

        Assert.Equal(JumpState.Ascending, s.State);
        Assert.InRange(s.LockedAirVelocityXZ.Length(), 1.80f, 2.65f);
    }

    [Fact]
    public void Realistic758_ContactNormalWallSweep_BlocksSteepSlabLip()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-3f, -1f, -3f), new(3f, 0f, 2f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "Floor",
            tris);

        // 74 deg steep non-walkable slab starting at Z=0.50 (dZ=0.46, dY=1.60)
        Vector3 a = new(-2f, -0.05f, 0.50f);
        Vector3 b = new(2f, -0.05f, 0.50f);
        Vector3 c = new(2f, 1.55f, 0.96f);
        Vector3 d = new(-2f, 1.55f, 0.96f);
        var slabA = new CollisionTriangle(a, d, c, ColliderMaterialFlags.None, "SteepSlab");
        var slabB = new CollisionTriangle(a, c, b, ColliderMaterialFlags.None, "SteepSlab");
        Assert.False(slabA.IsWalkable);
        tris.Add(slabA);
        tris.Add(slabB);

        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.50f));
        const float dt = 1.0f / 60.0f;

        for (int i = 0; i < 45; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
            Assert.Equal(JumpState.Grounded, s.State);
        }

        Assert.True(s.Position.Z < 0.50f, $"Expected 74 deg slab lip to block player before Z=0.50, got Z={s.Position.Z:F2}");
        Assert.InRange(s.Position.Y, -0.01f, 0.01f);
    }

    [Fact]
    public void Realistic758_WalkAccelerationRamp_12Yps2()
    {
        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var s = CharacterState.CreateGrounded(Vector3.Zero);
        const float dt = 1.0f / 60.0f;

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Walk, PressJump: false), dt, mesh);
        Assert.InRange(s.Velocity.Length(), 0.18f, 0.22f);

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Walk, PressJump: false), dt, mesh);
        Assert.InRange(s.Velocity.Length(), 0.38f, 0.42f);

        for (int i = 0; i < 16; i++)
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Walk, PressJump: false), dt, mesh);
        Assert.InRange(s.Velocity.Length(), 2.86f, 2.90f);
    }

    [Fact]
    public void Realistic758_JumpStartup_PreservesFullDelayAcrossLedgeEdge()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -4f), new(2f, 0f, 0.05f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "Ledge",
            tris);
        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var s = CharacterState.CreateGrounded(Vector3.Zero);
        s.Velocity = new Vector3(0f, 0f, 5.0f);
        const float dt = 1.0f / 60.0f;

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: true), dt, mesh);
        Assert.Equal(JumpState.Startup, s.State);
        Assert.True(s.Position.Z > 0.05f, $"Expected player past ledge edge during Startup, got Z={s.Position.Z:F3}");
        Assert.InRange(s.Position.Y, -0.001f, 0.001f);

        for (int i = 0; i < 3; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
            Assert.Equal(JumpState.Startup, s.State);
            Assert.InRange(s.Position.Y, -0.001f, 0.001f);
        }

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
        Assert.Equal(JumpState.Ascending, s.State);
        Assert.InRange(s.LockedAirVelocityXZ.Length(), 6.8f, 7.25f);
    }

    [Fact]
    public void Realistic758_UpperBodyWallSphere_BlocksMidAirPassWithin050y_AllowsCurbAnd056yPass()
    {
        bool RunJumpPastBox(float boxMinX, float boxMaxY)
        {
            var tris = new List<CollisionTriangle>();
            PrimitiveMeshes.AppendTransformed(
                PrimitiveMeshes.CreateBoxFromBounds(new(-5f, -1f, -5f), new(5f, 0f, 10f)),
                Matrix4x4.Identity,
                ColliderMaterialFlags.None,
                "Floor",
                tris);
            PrimitiveMeshes.AppendTransformed(
                PrimitiveMeshes.CreateBoxFromBounds(new(boxMinX, 0f, 1.0f), new(2.5f, boxMaxY, 3.5f)),
                Matrix4x4.Identity,
                ColliderMaterialFlags.None,
                "Obstacle",
                tris);
            var mesh = new CollisionMesh(tris);
            var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
            var s = CharacterState.CreateGrounded(Vector3.Zero);
            s.Velocity = new Vector3(0f, 0f, 7.2f);
            const float dt = 1.0f / 60.0f;

            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: true), dt, mesh);
            for (int i = 0; i < 60; i++)
            {
                sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
                if (s.HitObstacleInAir)
                    return true;
            }
            return false;
        }

        Assert.True(RunJumpPastBox(boxMinX: 0.35f, boxMaxY: 3.0f), "Tall wall at 0.35y lateral offset must block upper-body R=0.50 sphere.");
        Assert.False(RunJumpPastBox(boxMinX: 0.56f, boxMaxY: 3.0f), "Tall wall at 0.56y lateral offset must clear upper-body R=0.50 sphere.");
        Assert.False(RunJumpPastBox(boxMinX: 0.35f, boxMaxY: 0.48f), "Low curb (0.48y <= MaxStepHeight) must not block upper-body sphere.");
    }

    [Theory]
    [InlineData(SpeedMode.Walk, MovementProfile.Run, 2.40f, 1f / 60f)]
    [InlineData(SpeedMode.Run, MovementProfile.Run, 6.00f, 1f / 60f)]
    [InlineData(SpeedMode.Jog, MovementProfile.Jog, 7.20f, 1f / 72f)]
    [InlineData(SpeedMode.Sprint, MovementProfile.Jog, 7.80f, 1f / 180f)]
    public void WalkOffDropOff_RetainsExact075HorizontalSpeedRatio_AcrossSpeedsAndFps(
        SpeedMode mode,
        MovementProfile profile,
        float groundSpeed,
        float dt)
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-3f, -1f, -3f), new(3f, 0f, 1.0f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "HighLedge",
            tris);
        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, 0.2f));
        s.Velocity = new Vector3(0f, 0f, groundSpeed);

        bool fell = false;
        for (int i = 0; i < 200; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, mode, PressJump: false), dt, mesh);
            if (s.State == JumpState.Falling)
            {
                fell = true;
                break;
            }
        }

        Assert.True(fell, $"Expected walk-off Falling transition for {mode} at dt={dt:F4}");
        Assert.Equal(0f, s.InitialVerticalVelocity);
        float expectedAir = groundSpeed * FfxivPhysicsConstants.WalkOffHorizontalSpeedRatio;
        Assert.InRange(s.LockedAirVelocityXZ.Length(), expectedAir - 0.02f, expectedAir + 0.02f);
    }

    [Fact]
    public void NormalJump_RetainsFull100PercentHorizontalSpeedRatio()
    {
        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var s = CharacterState.CreateGrounded(Vector3.Zero);
        s.Velocity = new Vector3(0f, 0f, FfxivPhysicsConstants.JogSpeed);
        const float dt = 1f / 60f;

        sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: true), dt, mesh);
        for (int i = 0; i < 10; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
            if (s.State == JumpState.Ascending)
                break;
        }

        Assert.Equal(JumpState.Ascending, s.State);
        Assert.InRange(s.LockedAirVelocityXZ.Length(), FfxivPhysicsConstants.JogSpeed - 0.02f, FfxivPhysicsConstants.JogSpeed + 0.02f);
    }

    [Fact]
    public void LiftoffTick_ExcessTime_DoesNotDoubleIntegrateHorizontalDisplacement()
    {
        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));

        (float z, JumpState st) RunAtFps(float fps)
        {
            const float targetT = 0.50f;
            float dt = 1.0f / fps;
            var s = CharacterState.CreateGrounded(Vector3.Zero);
            s.Velocity = new Vector3(0f, 0f, FfxivPhysicsConstants.JogSpeed);
            float elapsed = 0f;
            int i = 0;
            while (elapsed < targetT - 1e-6f)
            {
                float stepDt = MathF.Min(dt, targetT - elapsed);
                sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: i == 0), stepDt, mesh);
                elapsed += stepDt;
                i++;
            }
            return (s.Position.Z, s.State);
        }

        var (z59, st59) = RunAtFps(59f);
        var (z61, st61) = RunAtFps(61f);
        var (z298, st298) = RunAtFps(29.8f);
        var (z302, st302) = RunAtFps(30.2f);

        Assert.True(st59 is JumpState.Ascending or JumpState.Falling);
        Assert.True(st61 is JumpState.Ascending or JumpState.Falling);
        Assert.True(st298 is JumpState.Ascending or JumpState.Falling);
        Assert.True(st302 is JumpState.Ascending or JumpState.Falling);

        Assert.True(MathF.Abs(z61 - z59) < 0.02f, $"Expected 59Hz vs 61Hz Z diff < 0.02y, got z59={z59:F4}, z61={z61:F4}");
        Assert.True(MathF.Abs(z302 - z298) < 0.02f, $"Expected 29.8Hz vs 30.2Hz Z diff < 0.02y, got z298={z298:F4}, z302={z302:F4}");
    }

    [Fact]
    public void LandingWithHeldMovement_PreservesHorizontalMomentum_WhileStandStopsImmediately()
    {
        var mesh = MakeFlatFloor();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        const float dt = 1.0f / 60.0f;

        CharacterState RunUntilTouchdown()
        {
            var s = CharacterState.CreateGrounded(Vector3.Zero);
            s.Velocity = new Vector3(0f, 0f, FfxivPhysicsConstants.JogSpeed);
            bool left = false;
            for (int i = 0; i < 120; i++)
            {
                sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: i == 0), dt, mesh);
                if (s.State is JumpState.Ascending or JumpState.Falling)
                    left = true;
                if (left && s.State == JumpState.Landing)
                    return s;
            }
            return s;
        }

        // Case A: Holding movement preserves horizontal velocity at touchdown and across Landing tick
        var sHold = RunUntilTouchdown();
        Assert.Equal(JumpState.Landing, sHold.State);
        Assert.True(new Vector2(sHold.Velocity.X, sHold.Velocity.Z).Length() >= 7.15f,
            $"Expected preserved touchdown speed >= 7.15 y/s, got {sHold.Velocity.Length():F3}");
        sim.Step(ref sHold, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), dt, mesh);
        Assert.True(new Vector2(sHold.Velocity.X, sHold.Velocity.Z).Length() >= 7.15f,
            $"Expected preserved Landing-tick speed >= 7.15 y/s, got {sHold.Velocity.Length():F3}");

        // Case B: Commanding Stand on the first tick after touchdown stops immediately
        var sStop = RunUntilTouchdown();
        Assert.Equal(JumpState.Landing, sStop.State);
        sim.Step(ref sStop, new MoveCommand(Vector2.Zero, SpeedMode.Stand, PressJump: false), dt, mesh);
        Assert.True(sStop.Velocity.Length() < 0.01f,
            $"Expected immediate stop on Stand command, got {sStop.Velocity.Length():F3}");
    }
}
