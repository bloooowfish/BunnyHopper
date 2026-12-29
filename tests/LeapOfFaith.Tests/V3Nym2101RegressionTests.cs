using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class V3Nym2101RegressionTests
{
    private static void AddSlab(List<CollisionTriangle> tris, float minX, float maxX, float minZ, float maxZ, float topY, string tag)
    {
        var box = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(minX, topY - 0.8f, minZ), new Vector3(maxX, topY, maxZ));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, tris);
    }

    private static LivePlayerSnapshot MakeSnapshot(in CharacterState s, float timeSec, bool hasJog = true, bool hasSprint = false) =>
        new(timeSec, s.Position, s.YawRad, s.Velocity, MathF.Sqrt(s.Velocity.X * s.Velocity.X + s.Velocity.Z * s.Velocity.Z),
            s.State != JumpState.Grounded, false, hasJog, hasSprint, false, hasSprint ? 10.0f : 0f, false, false, s.State);

    [Fact]
    public void CurvingStaircaseRiserSnag_DoesNotHopSidewaysOffCliff()
    {
        // Build a narrow 2.2y-wide ascending ramp/staircase matching Nym 1-2 (Z=97.5..102.5, Y=133.5..138.0)
        // with a -18y abyss floor on +X and an unwalkable inner-left riser block at (X <= 17.42).
        var tris = new List<CollisionTriangle>();
        const int steps = 14;
        for (int i = 0; i < steps; i++)
        {
            float z0 = 97.5f + i * 0.38f;
            float z1 = z0 + 0.44f;
            float y = 133.5f + i * 0.34f;
            float xCenter = 17.75f + i * 0.12f;
            AddSlab(tris, xCenter - 1.05f, xCenter + 1.05f, z0, z1, y, $"Stair{i}");
        }
        // Flat upper landing
        AddSlab(tris, 17.2f, 21.0f, 102.6f, 106.0f, 138.26f, "UpperLanding");
        // Unwalkable inner-left banister/riser snagging (17.21, 134.55, 99.13) -> (17.59, 135.22, 99.30)
        var wallBox = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(16.70f, 134.20f, 99.16f), new Vector3(17.48f, 136.50f, 99.72f));
        PrimitiveMeshes.AppendTransformed(wallBox, Matrix4x4.Identity, ColliderMaterialFlags.None, "InnerRiserWall", tris);
        // -18y abyss floor to the right (+X)
        AddSlab(tris, 21.5f, 35.0f, 95.0f, 110.0f, 116.17f, "AbyssFloor");

        var mesh = new CollisionMesh(tris);
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints =
                    [
                        new Vector3(17.10f, 134.28f, 98.70f),
                        new Vector3(17.59f, 135.22f, 99.30f),
                        new Vector3(18.00f, 136.00f, 100.20f),
                        new Vector3(18.60f, 137.08f, 101.10f),
                        new Vector3(19.20f, 138.26f, 103.50f)
                    ],
                    EstimatedSeconds = 2.0f
                }
            ],
            TotalEstimatedSeconds = 2.0f
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, LeapOfFaithProtocolConstants.NymTerritoryId, "Nym", "1-2",
            true, 0f, MovementProfile.Jog, true, false, 19.0f, 10, 0, 0, 1, 50, 50, 1.0f, 0, 0,
            new Vector3(31.5f, 122.4f, 41.7f), new Vector3(114.3f, 151.1f, 208.5f), true, false, 0f,
            route, [], [], [], null, "Test");

        var ap = new LiveAutoPilotController { LiveCollisionMesh = mesh };
        ap.StartContinuous();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var state = CharacterState.CreateGrounded(new Vector3(17.21f, 134.55f, 99.13f));
        const float dt = 1f / 60f;
        bool reachedUpper = false;

        for (int tick = 0; tick < 240; tick++)
        {
            var snap = MakeSnapshot(in state, 19.0f + tick * dt, hasJog: true, hasSprint: true);
            var cmd = ap.Tick(course, snap, dt);

            if (cmd.TriggerJump)
            {
                Assert.True(cmd.DesiredSpeed is SpeedMode.Walk or SpeedMode.Run,
                    $"Walk hop must never fire at {cmd.DesiredSpeed} (tick={tick})");
                Assert.True(cmd.DesiredDirXZ.X <= 0.80f,
                    $"Must never hop sideways toward +X cliff: dir={cmd.DesiredDirXZ} (tick={tick})");
            }

            if (cmd.WantsControl && !cmd.RequestReplan)
                sim.Step(ref state, new MoveCommand(cmd.DesiredDirXZ, cmd.DesiredSpeed, cmd.TriggerJump), dt, mesh);

            Assert.True(state.Position.Y >= 134.0f,
                $"Player fell off staircase at tick={tick}, pos={state.Position}");

            if (state.Position.Z >= 100.8f && state.Position.Y >= 136.5f)
            {
                reachedUpper = true;
                break;
            }
        }

        Assert.True(reachedUpper, $"Expected AutoPilot to climb past Z=100.8, Y>=136.5; ended at {state.Position}");
    }

    [Fact]
    public void WideClimbableLedge_SafeWalkHop_UsesControlledSpeedAndClearsStep()
    {
        var tris = new List<CollisionTriangle>();
        // Wide 6y lower deck ending at X=2.0, upper deck starting at X=2.0 raised +0.58y (> MaxStepHeight=0.51y)
        AddSlab(tris, -3.0f, 2.0f, -3.0f, 3.0f, 10.00f, "LowerDeck");
        AddSlab(tris, 2.0f, 8.0f, -3.0f, 3.0f, 10.58f, "UpperDeck");
        var mesh = new CollisionMesh(tris);

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(1.85f, 10.00f, 0f), new Vector3(3.60f, 10.58f, 0f)],
                    EstimatedSeconds = 1.0f
                }
            ],
            TotalEstimatedSeconds = 1.0f
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, LeapOfFaithProtocolConstants.NymTerritoryId, "Nym", "1-2",
            true, 0f, MovementProfile.Jog, true, false, 1.0f, 10, 0, 0, 1, 50, 50, 1.0f, 0, 0,
            new Vector3(0f, 10.0f, 0f), new Vector3(6.0f, 10.58f, 0f), true, false, 0f,
            route, [], [], [], null, "Test");

        var ap = new LiveAutoPilotController { LiveCollisionMesh = mesh };
        ap.StartContinuous();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var state = CharacterState.CreateGrounded(new Vector3(1.60f, 10.00f, 0f));
        const float dt = 1f / 60f;
        bool hopped = false;
        bool climbed = false;

        for (int tick = 0; tick < 180; tick++)
        {
            var snap = MakeSnapshot(in state, 1.0f + tick * dt, hasJog: true, hasSprint: true);
            var cmd = ap.Tick(course, snap, dt);
            if (cmd.TriggerJump)
            {
                hopped = true;
                Assert.True(cmd.DesiredSpeed is SpeedMode.Walk or SpeedMode.Run,
                    $"Walk hop must use Walk or Run speed, got {cmd.DesiredSpeed}");
            }
            if (cmd.WantsControl && !cmd.RequestReplan)
                sim.Step(ref state, new MoveCommand(cmd.DesiredDirXZ, cmd.DesiredSpeed, cmd.TriggerJump), dt, mesh);
            if (state.Position.X >= 3.0f && state.Position.Y >= 10.50f)
            {
                climbed = true;
                break;
            }
        }

        Assert.True(hopped, "Expected a controlled uphill ledge hop to clear the +0.58y step.");
        Assert.True(climbed, $"Expected AutoPilot to climb onto upper deck; ended at {state.Position}");
    }
}
