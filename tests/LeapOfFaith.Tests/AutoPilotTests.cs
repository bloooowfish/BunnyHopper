using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using LeapOfFaith.Extractor;

namespace LeapOfFaith.Tests;

public class AutoPilotTests
{
    private static (CourseScene Scene, ZeroBakeCourseContext Ctx) BuildSyntheticRuntimeCourse()
    {
        var baseScene = SyntheticCourseFactory.CreateShowcaseCourse();
        var scene = new CourseScene
        {
            Name = baseScene.Name,
            TerritoryId = LeapOfFaithProtocolConstants.BelahdiaTerritoryId,
            VariantCode = "synth-1",
            StartPosition = baseScene.StartPosition,
            Goal = baseScene.Goal,
            Trophies = baseScene.Trophies,
            Updrafts = baseScene.Updrafts,
            SpeedBoosts = baseScene.SpeedBoosts,
            ActiveBoundsMin = baseScene.ActiveBoundsMin,
            ActiveBoundsMax = baseScene.ActiveBoundsMax,
            Collision = baseScene.Collision
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        return (scene, ctx);
    }

    private static ParsedRxSelfEvent MakeTrophyAckEvent(int slotIndex) => new(
        RxSelfEventKind.ServerTrophyAck,
        new ServerTrophyAckEvent(LeapOfFaithProtocolConstants.BelahdiaDirectorId, slotIndex),
        default,
        default,
        default);

    private static ParsedRxSelfEvent MakeGoalEvent() => new(
        RxSelfEventKind.GoalOrExit,
        default,
        new GoalOrExitEvent(GoalOrExitEventKind.GoalReached, LeapOfFaithProtocolConstants.BelahdiaDirectorId, 1, 0),
        default,
        default);

    private static void FeedAllSyntheticTrophies(LiveCourseController courseCtrl, CourseScene scene)
    {
        uint[] baseIds =
        [
            LeapOfFaithProtocolConstants.BronzeTrophyBaseId,
            LeapOfFaithProtocolConstants.SilverTrophyBaseId,
            LeapOfFaithProtocolConstants.GoldTrophyBaseId
        ];

        for (int i = 0; i < scene.Trophies.Count; i++)
        {
            courseCtrl.OnObjectSpawnOrUpdate(
                new LiveObjectSnapshot((uint)(0x40001000 + i), baseIds[i % baseIds.Length], scene.Trophies[i].Position),
                0f);
        }
        courseCtrl.OnObjectSpawnOrUpdate(
            new LiveObjectSnapshot(0x400010FF, LeapOfFaithProtocolConstants.GoalBaseId, scene.Goal.Position),
            0f);
    }

    [Fact]
    public void AutoPilot_StepSingleManeuver_ExecutesJumpAndPausesOnLanding()
    {
        var (scene, ctx) = BuildSyntheticRuntimeCourse();
        var courseCtrl = new LiveCourseController(repository: null);
        courseCtrl.EnterTerritory(scene.TerritoryId, 0f);
        courseCtrl.MarkPacketTrackingActive();
        FeedAllSyntheticTrophies(courseCtrl, scene);
        courseCtrl.AttachZeroBakeContext(ctx, scene.VariantCode, confident: true);

        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartStepSingleManeuver();

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var charState = CharacterState.CreateGrounded(scene.StartPosition);
        const float dt = 1.0f / 60.0f;
        bool jumped = false;

        for (int tick = 0; tick < 60 * 15; tick++)
        {
            float t = tick * dt;
            var playerSnap = new LivePlayerSnapshot(
                t,
                charState.Position,
                charState.YawRad,
                charState.Velocity,
                new Vector2(charState.Velocity.X, charState.Velocity.Z).Length(),
                charState.State != JumpState.Grounded,
                false,
                HasJog: true,
                HasSprint: false,
                HasMoonspore: false,
                0f,
                false,
                false,
                charState.State);

            courseCtrl.UpdatePlayer(playerSnap);
            var courseSnap = courseCtrl.GetSnapshot();
            var output = autoPilot.Tick(courseSnap, playerSnap, dt);

            if (output.TriggerJump)
                jumped = true;
            if (output.WantsControl)
                courseCtrl.SyncProgressFromAutoPilot(output.ActiveSegmentIndex, output.ActiveWaypointIndex);

            if (autoPilot.Mode == AutoPilotMode.Off)
                break;

            var cmd = new MoveCommand(output.DesiredDirXZ, output.DesiredSpeed, output.TriggerJump);
            sim.Step(ref charState, cmd, dt, scene.Collision);
        }

        Assert.True(jumped, "Expected StepSingleManeuver to trigger a jump.");
        Assert.Equal(AutoPilotMode.Off, autoPilot.Mode);
        Assert.Equal(AutoPilotSubState.PausedOnStepComplete, autoPilot.SubState);
        Assert.True(autoPilot.LastLandingErrorXZ <= 0.65f, $"Expected landing errXZ <= 0.65y, got {autoPilot.LastLandingErrorXZ:F3}y");
        Assert.True(autoPilot.LastLandingErrorY <= 0.45f, $"Expected landing errY <= 0.45y, got {autoPilot.LastLandingErrorY:F3}y");
    }

    [Fact]
    public void AutoPilot_Continuous_CompletesSyntheticCourseAllTrophiesAndGoal()
    {
        var (scene, ctx) = BuildSyntheticRuntimeCourse();
        var courseCtrl = new LiveCourseController(repository: null);
        courseCtrl.EnterTerritory(scene.TerritoryId, 0f);
        courseCtrl.MarkPacketTrackingActive();
        FeedAllSyntheticTrophies(courseCtrl, scene);
        courseCtrl.AttachZeroBakeContext(ctx, scene.VariantCode, confident: true);

        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var charState = CharacterState.CreateGrounded(scene.StartPosition);
        const float dt = 1.0f / 60.0f;

        var ackPendingSince = new Dictionary<int, float>();
        var ackSent = new HashSet<int>();
        bool sawTrophyDwell = false;

        for (int tick = 0; tick < 60 * 45; tick++)
        {
            float t = tick * dt;

            // Simulate realistic 0.50s server ACK latency after entering trophy pickup zone
            for (int i = 0; i < scene.Trophies.Count; i++)
            {
                if (ackSent.Contains(i))
                    continue;

                if (!ackPendingSince.ContainsKey(i) && scene.Trophies[i].ContainsPoint(charState.Position, extraRadius: 0.25f))
                {
                    ackPendingSince[i] = t;
                }
                else if (ackPendingSince.TryGetValue(i, out float enteredT) && t - enteredT >= 0.50f)
                {
                    ackSent.Add(i);
                    courseCtrl.OnParsedRxEvent(MakeTrophyAckEvent(i), t);
                }
            }

            if (scene.Goal.ContainsPoint(charState.Position, extraRadius: 0.15f))
                courseCtrl.OnParsedRxEvent(MakeGoalEvent(), t);

            var playerSnap = new LivePlayerSnapshot(
                t,
                charState.Position,
                charState.YawRad,
                charState.Velocity,
                new Vector2(charState.Velocity.X, charState.Velocity.Z).Length(),
                charState.State != JumpState.Grounded,
                false,
                HasJog: true,
                HasSprint: false,
                HasMoonspore: false,
                0f,
                false,
                false,
                charState.State);

            courseCtrl.UpdatePlayer(playerSnap);
            var courseSnap = courseCtrl.GetSnapshot();
            var output = autoPilot.Tick(courseSnap, playerSnap, dt);

            if (output.SubState == AutoPilotSubState.TrophyDwell)
                sawTrophyDwell = true;

            if (output.RequestReplan)
                courseCtrl.ForceReplan();
            else if (output.WantsControl)
                courseCtrl.SyncProgressFromAutoPilot(output.ActiveSegmentIndex, output.ActiveWaypointIndex);

            if (autoPilot.Mode == AutoPilotMode.Off)
                break;

            var cmd = new MoveCommand(output.DesiredDirXZ, output.DesiredSpeed, output.TriggerJump);
            sim.Step(ref charState, cmd, dt, scene.Collision);
        }

        var finalSnap = courseCtrl.GetSnapshot();
        Assert.True(sawTrophyDwell, "Expected AutoPilot to dwell while awaiting simulated 0.5s ACK.");
        Assert.Equal(3, finalSnap.CollectedTrophyCount);
        Assert.Equal(3, finalSnap.PacketConfirmedCount);
        Assert.Equal(LiveCoursePhase.GoalReached, finalSnap.Phase);
        Assert.Equal(AutoPilotMode.Off, autoPilot.Mode);
        Assert.Equal(AutoPilotSubState.PausedOnGoal, autoPilot.SubState);
    }

    [Fact]
    public void AutoPilot_ManualInput_TriggersImmediateEStop()
    {
        var (scene, ctx) = BuildSyntheticRuntimeCourse();
        var courseCtrl = new LiveCourseController(repository: null);
        courseCtrl.EnterTerritory(scene.TerritoryId, 0f);
        FeedAllSyntheticTrophies(courseCtrl, scene);
        courseCtrl.AttachZeroBakeContext(ctx, scene.VariantCode, confident: true);

        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();
        Assert.Equal(AutoPilotMode.Continuous, autoPilot.Mode);

        autoPilot.NotifyManualInput();
        Assert.Equal(AutoPilotMode.Off, autoPilot.Mode);
        Assert.Equal(AutoPilotSubState.PausedOnManualInput, autoPilot.SubState);

        var snap = courseCtrl.GetSnapshot();
        var player = new LivePlayerSnapshot(1f, scene.StartPosition, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);
        var outIdle = autoPilot.Tick(snap, player, 1f / 60f);
        Assert.False(outIdle.WantsControl);
        Assert.False(outIdle.TriggerJump);
    }

    [Fact]
    public void AutoPilot_StandDuringStartup_HoldsStandThenAcceleratesBeforeLiftoff()
    {
        var edge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Run,
            RunwayStart = new Vector3(0f, 0f, 0f),
            TakeoffPoint = new Vector3(0f, 0f, 0.25f),
            LandingPoint = new Vector3(0f, 0f, 3.0f),
            HeadingRad = 0f,
            Cost = 0.8f,
            StandDuringStartup = true
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Jump,
                    Maneuver = edge,
                    EstimatedSeconds = 0.8f
                }
            ],
            TotalEstimatedSeconds = 0.8f
        };

        var courseSnap = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active,
            792,
            "Belahdia (792)",
            "1-1",
            true,
            0f,
            MovementProfile.Jog,
            true,
            false,
            1.0f,
            0,
            0,
            0,
            1,
            100.0,
            100.0,
            0.8f,
            0,
            0,
            Vector3.Zero,
            new Vector3(0f, 0f, 5f),
            true,
            false,
            0f,
            route,
            [],
            [],
            [],
            null,
            "Test");

        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        const float dt = 1f / 60f;
        // Start at TakeoffPoint aligned with RunwayStart
        var p0 = new LivePlayerSnapshot(1.0f, new Vector3(0f, 0f, 0.25f), 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);
        // First tick aligns runway (0.25y away), walk to 0,0,0
        var outAlign = autoPilot.Tick(courseSnap, p0, dt);
        Assert.Equal(AutoPilotSubState.AlignRunway, outAlign.SubState);

        // Now place player at RunwayStart (0,0,0), heading toward Takeoff (0,0,0.25)
        var pRunway = p0 with { TimeSec = 1.1f, Position = new Vector3(0f, 0f, 0f) };
        var outAccel = autoPilot.Tick(courseSnap, pRunway, dt);
        Assert.Equal(AutoPilotSubState.AccelerateAndJump, outAccel.SubState);
        Assert.False(outAccel.TriggerJump);
        Assert.Equal(SpeedMode.Run, outAccel.DesiredSpeed);

        // Arrive at TakeoffPoint -> triggers jump with StandDuringStartup
        var pTakeoff = p0 with { TimeSec = 1.2f, Position = new Vector3(0f, 0f, 0.25f) };
        var outJump = autoPilot.Tick(courseSnap, pTakeoff, dt);
        Assert.True(outJump.TriggerJump);
        Assert.Equal(SpeedMode.Stand, outJump.DesiredSpeed);
        Assert.Equal(AutoPilotSubState.StandStartup, outJump.SubState);

        // During early Startup (ticks 1..3 = 16.7ms..50.0ms), holds Stand
        var pStartup1 = pTakeoff with { TimeSec = 1.2f + dt, State = JumpState.Startup };
        var outStartup1 = autoPilot.Tick(courseSnap, pStartup1, dt);
        Assert.Equal(SpeedMode.Stand, outStartup1.DesiredSpeed);
        Assert.Equal(AutoPilotSubState.StandStartup, outStartup1.SubState);

        var pStartup2 = pTakeoff with { TimeSec = 1.2f + 2f * dt, State = JumpState.Startup };
        Assert.Equal(SpeedMode.Stand, autoPilot.Tick(courseSnap, pStartup2, dt).DesiredSpeed);

        var pStartup3 = pTakeoff with { TimeSec = 1.2f + 3f * dt, State = JumpState.Startup };
        Assert.Equal(SpeedMode.Stand, autoPilot.Tick(courseSnap, pStartup3, dt).DesiredSpeed);

        // Tick 4 (~66.7ms, right before liftoff) accelerates in jumpDir at Run speed
        var pStartup4 = pTakeoff with { TimeSec = 1.2f + 4f * dt, State = JumpState.Startup };
        var outLiftoff = autoPilot.Tick(courseSnap, pStartup4, dt);
        Assert.Equal(SpeedMode.Run, outLiftoff.DesiredSpeed);
        Assert.True(outLiftoff.DesiredDirXZ.Y > 0.9f);
    }

    [Fact]
    public void AutoPilot_AfterUpdraftLanding_DoesNotBindBackwardToCompletedUpdraft()
    {
        var updraft = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Updraft,
            Speed = SpeedMode.Stand,
            RunwayStart = new Vector3(0f, 28.5f, 6f),
            TakeoffPoint = new Vector3(0f, 28.5f, 6f),
            LandingPoint = new Vector3(1.0f, 17.18f, -28.0f),
            HeadingRad = MathF.PI,
            Cost = 4.0f
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Updraft,
                    Maneuver = updraft,
                    EstimatedSeconds = 4.0f
                },
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(1.0f, 17.18f, -28.0f), new Vector3(7.5f, 17.22f, -31.2f)],
                    EstimatedSeconds = 1.2f
                }
            ],
            TotalEstimatedSeconds = 5.2f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, new Vector3(1.0f, 17.18f, -28.0f), new Vector3(7.5f, 17.22f, -31.2f));
        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        var playerAtLanding = MakeGroundedPlayer(1.0f, new Vector3(1.0f, 17.18f, -28.0f));
        var output = autoPilot.Tick(courseSnap, playerAtLanding, 1f / 60f);

        Assert.Equal(1, output.ActiveSegmentIndex);
        Assert.Equal(AutoPilotSubState.Walking, output.SubState);
        Assert.True(output.DesiredDirXZ.X > 0.7f, $"Expected forward +X direction after Updraft landing, got ({output.DesiredDirXZ.X:F2}, {output.DesiredDirXZ.Y:F2})");
    }

    [Fact]
    public void AutoPilot_Walk_ForwardSkipsPassedWaypointAndHopsStuckUphillLedge()
    {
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
                        new Vector3(62.0f, 15.5f, -45.6f),
                        new Vector3(63.30f, 16.19f, -45.60f),
                        new Vector3(67.0f, 16.70f, -45.50f)
                    ],
                    EstimatedSeconds = 1.0f
                }
            ],
            TotalEstimatedSeconds = 1.0f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, new Vector3(62.0f, 15.5f, -45.6f), new Vector3(67.0f, 16.70f, -45.50f));

        // 1) Forward polyline skip: player landed at (65.65, 16.67, -45.52), past wp[1].
        var skipPilot = new LiveAutoPilotController();
        skipPilot.StartContinuous();
        var outSkip = skipPilot.Tick(courseSnap, MakeGroundedPlayer(1.0f, new Vector3(65.65f, 16.67f, -45.52f)), 1f / 60f);
        Assert.Equal(2, outSkip.ActiveWaypointIndex);
        Assert.True(outSkip.DesiredDirXZ.X > 0.8f);

        // 2) Uphill ledge hop: player blocked with SpeedXZ=0 at (62.80, 15.71, -45.60) below wp[1]=(63.30, 16.19, -45.60).
        var hopPilot = new LiveAutoPilotController();
        hopPilot.StartContinuous();
        const float dt = 1f / 60f;
        bool triggeredHop = false;
        Vector2 hopDir = Vector2.Zero;
        for (int i = 0; i < 20; i++)
        {
            var outTick = hopPilot.Tick(courseSnap, MakeGroundedPlayer(1.0f + i * dt, new Vector3(62.80f, 15.71f, -45.60f)), dt);
            if (outTick.TriggerJump)
            {
                triggeredHop = true;
                hopDir = outTick.DesiredDirXZ;
                break;
            }
        }
        Assert.True(triggeredHop, "Expected stuck uphill ledge walk to trigger an automatic hop.");
        Assert.True(hopDir.X > 0.5f);
    }

    [Fact]
    public void AutoPilot_AlignRunway_SmallStallNearTakeoffAxis_AdvancesWithoutFreezing()
    {
        var edge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Walk,
            RunwayStart = new Vector3(87.57f, 22.76f, -50.45f),
            TakeoffPoint = new Vector3(87.57f, 22.76f, -50.45f),
            LandingPoint = new Vector3(87.57f, 24.0f, -54.0f),
            HeadingRad = MathF.PI,
            Cost = 0.8f,
            StandDuringStartup = false
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = edge, EstimatedSeconds = 0.8f }],
            TotalEstimatedSeconds = 0.8f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, edge.RunwayStart, edge.LandingPoint);
        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        const float dt = 1f / 60f;
        bool leftAlignOrJumped = false;
        for (int i = 0; i < 40; i++)
        {
            var outTick = autoPilot.Tick(
                courseSnap,
                MakeGroundedPlayer(1.0f + i * dt, new Vector3(87.70f, 22.59f, -50.18f), yawRad: MathF.PI),
                dt);
            if (outTick.SubState != AutoPilotSubState.AlignRunway || outTick.TriggerJump)
            {
                leftAlignOrJumped = true;
                break;
            }
        }

        Assert.True(leftAlignOrJumped, "Expected stalled AlignRunway near takeoff axis to advance instead of freezing.");
    }

    [Fact]
    public void AutoPilot_ZeroRunwayHighSpeedJump_BacksOffThenRampsSpeedBeforeJump()
    {
        var walkSeg = new RouteSegment
        {
            Kind = RouteSegmentKind.Walk,
            Waypoints = [new Vector3(93.0f, 27.12f, -63.82f), new Vector3(95.79f, 27.12f, -63.82f)],
            EstimatedSeconds = 0.5f
        };
        var jumpSeg = new RouteSegment
        {
            Kind = RouteSegmentKind.Jump,
            Maneuver = new JumpEdge
            {
                FromNodeId = 0,
                ToNodeId = 1,
                Kind = JumpEdgeKind.Jump,
                Speed = SpeedMode.Jog,
                RunwayStart = new Vector3(95.79f, 27.12f, -63.82f),
                TakeoffPoint = new Vector3(95.79f, 27.12f, -63.82f),
                LandingPoint = new Vector3(102.0f, 27.12f, -63.82f),
                HeadingRad = MathF.PI * 0.5f,
                Cost = 1.0f,
                StandDuringStartup = false
            },
            EstimatedSeconds = 1.0f
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [walkSeg, jumpSeg],
            TotalEstimatedSeconds = 1.5f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, new Vector3(93.0f, 27.12f, -63.82f), new Vector3(102.0f, 27.12f, -63.82f));
        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        const float dt = 1f / 60f;
        Vector3 pos = new(95.79f, 27.12f, -63.82f);
        Vector2 velXZ = Vector2.Zero;
        bool sawBackOff = false;
        bool sawJump = false;
        float speedAtJump = 0f;

        for (int i = 0; i < 90; i++)
        {
            float speedXZ = velXZ.Length();
            var snap = MakeGroundedPlayer(1.0f + i * dt, pos, yawRad: MathF.PI * 0.5f, speedXZ: speedXZ);
            var outTick = autoPilot.Tick(courseSnap, snap, dt);

            if (outTick.SubState == AutoPilotSubState.AlignRunway && outTick.DesiredDirXZ.X < -0.5f)
                sawBackOff = true;

            if (outTick.TriggerJump)
            {
                sawJump = true;
                speedAtJump = speedXZ;
                break;
            }

            float targetSpd = CharacterPhysicsSimulator.GetSpeedValue(outTick.DesiredSpeed);
            Vector2 targetVel = outTick.DesiredDirXZ * targetSpd;
            float alpha = dt / (0.08f + dt);
            velXZ = Vector2.Lerp(velXZ, targetVel, alpha);
            pos += new Vector3(velXZ.X * dt, 0f, velXZ.Y * dt);
        }

        Assert.True(sawBackOff, "Expected stationary high-speed RS==TO jump to back off before takeoff.");
        Assert.True(sawJump, "Expected jump to fire after runway acceleration.");
        Assert.True(speedAtJump >= 4.8f, $"Expected speed at jump >= 4.8 y/s after backoff ramp, got {speedAtJump:F2} y/s.");
    }

    private static LiveCourseStateSnapshot MakeSyntheticActiveSnapshot(PlannedRoute route, Vector3 startPos, Vector3 goalPos) => new(
        LiveCoursePhase.Active,
        1098,
        "Sylphstep (1098)",
        "2-2",
        true,
        0f,
        MovementProfile.Jog,
        true,
        false,
        1.0f,
        0,
        0,
        0,
        1,
        100.0,
        100.0,
        route.TotalEstimatedSeconds,
        0,
        0,
        startPos,
        goalPos,
        true,
        false,
        0f,
        route,
        [],
        [],
        [],
        null,
        "Test");

    private static LivePlayerSnapshot MakeGroundedPlayer(float timeSec, Vector3 pos, float yawRad = 0f, float speedXZ = 0f) => new(
        timeSec,
        pos,
        yawRad,
        new Vector3(MathF.Sin(yawRad) * speedXZ, 0f, MathF.Cos(yawRad) * speedXZ),
        speedXZ,
        false,
        false,
        HasJog: true,
        HasSprint: false,
        HasMoonspore: false,
        0f,
        false,
        false,
        JumpState.Grounded);

    [Fact]
    public void AutoPilot_Virtual758Client_CompletesRealCoursesZeroFalls()
    {
        const string sqpackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";
        if (!Directory.Exists(sqpackPath))
            return;

        string? cacheBinPath = FindRepoRelativeFile(Path.Combine("output", "cache", "leap_runtime_cache.bin"));
        if (cacheBinPath == null)
            return;

        var extractor = new SqPackCourseExtractor(sqpackPath);

        (LeapMapKind Kind, uint TerritoryId, string Variant, uint DirectorId)[] courses =
        [
            (LeapMapKind.Belahdia, LeapOfFaithProtocolConstants.BelahdiaTerritoryId, "1-2", LeapOfFaithProtocolConstants.BelahdiaDirectorId),
            (LeapMapKind.Nym, LeapOfFaithProtocolConstants.NymTerritoryId, "3-2", LeapOfFaithProtocolConstants.NymDirectorId),
            (LeapMapKind.Sylphstep, LeapOfFaithProtocolConstants.SylphstepTerritoryId, "2-2", LeapOfFaithProtocolConstants.SylphstepDirectorId)
        ];

        const float dt = 1.0f / 60.0f;

        foreach (var (kind, territoryId, variant, directorId) in courses)
        {
            var scene = extractor.Extract(kind, variant);
            var activeTrophies = scene.Trophies.Take(10).ToList();
            scene.Trophies.Clear();
            scene.Trophies.AddRange(activeTrophies);
            var ctx = ZeroBakeCourseContext.Build(scene);
            var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));

            Vector3 spawnPos = scene.StartPosition;
            if (scene.Collision.RaycastDown(spawnPos.X, spawnPos.Y + 1.5f, spawnPos.Z, 4.0f, out RaycastHit floorHit, walkableOnly: true))
                spawnPos = floorHit.Point;

            var charState = CharacterState.CreateGrounded(spawnPos);
            var courseCtrl = new LiveCourseController();
            courseCtrl.EnterTerritory(territoryId, 0f);
            courseCtrl.MarkPacketTrackingActive();
            FeedAllSyntheticTrophies(courseCtrl, scene);
            courseCtrl.AttachZeroBakeContext(ctx, variant, confident: true);

            var autoPilot = new LiveAutoPilotController
            {
                Options = new AutoPilotOptions(UseClosedLoopDriver: true, CompensateJumpDispatchFrame: true),
                LiveCollisionMesh = scene.Collision,
                LiveGoalMarker = scene.Goal
            };
            autoPilot.StartContinuous();

            var ackPendingSince = new Dictionary<int, float>();
            var ackSent = new HashSet<int>();
            bool goalSent = false;

            float sprintRemaining = 0f;
            float sprintCooldown = 0f;
            float moonsporeRemaining = 0f;
            bool inUpdraftFlight = false;
            Vector3 updraftStart = default;
            Vector3 updraftDest = default;
            int updraftTick = 0;
            int updraftTotalTicks = 0;
            float updraftCooldown = 0f;

            float prevGroundY = charState.Position.Y;
            JumpEdge? lastAirborneManeuver = null;
            int unexpectedFalls = 0;
            float t = 0f;

            for (int tick = 0; tick < 60 * 180; tick++)
            {
                t = tick * dt;

                // Simulate updraft launcher gimmick active in real courses (e.g. Nym / Sylphstep)
                if (!inUpdraftFlight && updraftCooldown <= 0f && charState.State == JumpState.Grounded)
                {
                    for (int ui = 0; ui < scene.Updrafts.Count; ui++)
                    {
                        var pad = scene.Updrafts[ui];
                        float dxU = charState.Position.X - pad.TriggerPosition.X;
                        float dzU = charState.Position.Z - pad.TriggerPosition.Z;
                        if (dxU * dxU + dzU * dzU <= pad.TriggerRadius * pad.TriggerRadius &&
                            MathF.Abs(charState.Position.Y - pad.TriggerPosition.Y) <= 1.25f)
                        {
                            inUpdraftFlight = true;
                            updraftStart = charState.Position;
                            updraftDest = pad.DestinationPosition;
                            updraftTick = 0;
                            float secs = pad.FlightSeconds > 0f
                                ? pad.FlightSeconds
                                : FfxivPhysicsConstants.EstimateRedMushroomFlightSeconds(updraftStart, updraftDest);
                            updraftTotalTicks = Math.Max(1, (int)MathF.Round(secs / dt));
                            courseCtrl.OnParsedRxEvent(new ParsedRxSelfEvent(
                                RxSelfEventKind.LaunchPadState,
                                default,
                                default,
                                new LaunchPadStateEvent(LaunchPadSyncKind.LaunchArcStarted, directorId, 0, 0),
                                default), t);
                            break;
                        }
                    }
                }

                if (!inUpdraftFlight && charState.State == JumpState.Grounded)
                {
                    for (int si = 0; si < scene.SpeedBoosts.Count; si++)
                    {
                        var pad = scene.SpeedBoosts[si];
                        float dxS = charState.Position.X - pad.TriggerPosition.X;
                        float dzS = charState.Position.Z - pad.TriggerPosition.Z;
                        if (dxS * dxS + dzS * dzS <= pad.TriggerRadius * pad.TriggerRadius &&
                            MathF.Abs(charState.Position.Y - pad.TriggerPosition.Y) <= 0.90f)
                        {
                            moonsporeRemaining = pad.DurationSeconds;
                        }
                    }
                }

                for (int i = 0; i < scene.Trophies.Count; i++)
                {
                    if (ackSent.Contains(i))
                        continue;
                    if (!ackPendingSince.ContainsKey(i) && scene.Trophies[i].ContainsPoint(charState.Position, extraRadius: 0.15f))
                        ackPendingSince[i] = t;
                    else if (ackPendingSince.TryGetValue(i, out float enteredT) && t - enteredT >= 0.40f)
                    {
                        ackSent.Add(i);
                        courseCtrl.OnParsedRxEvent(new ParsedRxSelfEvent(
                            RxSelfEventKind.ServerTrophyAck,
                            new ServerTrophyAckEvent(directorId, i),
                            default, default, default), t);
                    }
                }

                if (!goalSent && ackSent.Count == scene.Trophies.Count && scene.Goal.ContainsPoint(charState.Position, extraRadius: 0.15f))
                {
                    goalSent = true;
                    courseCtrl.OnParsedRxEvent(new ParsedRxSelfEvent(
                        RxSelfEventKind.GoalOrExit,
                        default,
                        new GoalOrExitEvent(GoalOrExitEventKind.GoalReached, directorId, 1, 0),
                        default, default), t);
                }

                var playerSnap = new LivePlayerSnapshot(
                    t,
                    charState.Position,
                    charState.YawRad,
                    charState.Velocity,
                    new Vector2(charState.Velocity.X, charState.Velocity.Z).Length(),
                    charState.State != JumpState.Grounded,
                    false,
                    HasJog: true,
                    HasSprint: sprintRemaining > 0f,
                    HasMoonspore: moonsporeRemaining > 0f,
                    moonsporeRemaining,
                    false,
                    inUpdraftFlight,
                    charState.State,
                    SprintRemainingSec: sprintRemaining,
                    CanUseSprint: sprintCooldown <= 0f && sprintRemaining <= 0f,
                    SprintCooldownRemainingSec: sprintCooldown);

                courseCtrl.UpdatePlayer(playerSnap);
                var courseSnap = courseCtrl.GetSnapshot();
                var output = autoPilot.Tick(courseSnap, playerSnap, dt);

                JumpEdge? activeManeuverBeforeStep =
                    courseSnap.CurrentRoute != null &&
                    output.ActiveSegmentIndex >= 0 &&
                    output.ActiveSegmentIndex < courseSnap.CurrentRoute.Segments.Count
                        ? courseSnap.CurrentRoute.Segments[output.ActiveSegmentIndex].Maneuver
                        : null;
                if (activeManeuverBeforeStep != null)
                    lastAirborneManeuver = activeManeuverBeforeStep;

                if (output.RequestReplan)
                    courseCtrl.ForceReplan();
                else if (output.WantsControl)
                    courseCtrl.SyncProgressFromAutoPilot(output.ActiveSegmentIndex, output.ActiveWaypointIndex);

                if (autoPilot.Mode == AutoPilotMode.Off)
                    break;

                if (output.TriggerSprint && sprintCooldown <= 0f)
                {
                    sprintRemaining = FfxivPhysicsConstants.SprintDurationSec;
                    sprintCooldown = FfxivPhysicsConstants.SprintCooldownSec;
                }

                bool prevAir = charState.State != JumpState.Grounded;
                bool landedFromUpdraft = false;
                if (inUpdraftFlight)
                {
                    updraftTick++;
                    float u = Math.Clamp((float)updraftTick / updraftTotalTicks, 0f, 1f);
                    Vector3 prevFlightPos = charState.Position;
                    Vector3 nextFlightPos = BallisticJumpPlanner.SampleUpdraftArc(updraftStart, updraftDest, u);
                    charState.Position = nextFlightPos;
                    charState.Velocity = (nextFlightPos - prevFlightPos) / dt;
                    charState.State = updraftTick >= updraftTotalTicks ? JumpState.Grounded : JumpState.Ascending;
                    if (updraftTick >= updraftTotalTicks)
                    {
                        inUpdraftFlight = false;
                        landedFromUpdraft = true;
                        updraftCooldown = 1.50f;
                        charState.Velocity = Vector3.Zero;
                        courseCtrl.OnParsedRxEvent(new ParsedRxSelfEvent(
                            RxSelfEventKind.LaunchPadState,
                            default,
                            default,
                            new LaunchPadStateEvent(LaunchPadSyncKind.ControlRestored, directorId, 0, 0),
                            default), t);
                    }
                }
                else
                {
                    updraftCooldown = MathF.Max(0f, updraftCooldown - dt);
                    var effectiveSpeed = output.DesiredSpeed switch
                    {
                        SpeedMode.Stand => SpeedMode.Stand,
                        SpeedMode.Walk => SpeedMode.Walk,
                        _ => moonsporeRemaining > 0f
                            ? SpeedMode.Moonspore
                            : (sprintRemaining > 0f ? SpeedMode.Sprint : SpeedMode.Jog)
                    };
                    var cmd = new MoveCommand(output.DesiredDirXZ, effectiveSpeed, output.TriggerJump);
                    sim.Step(ref charState, cmd, dt, scene.Collision);
                }

                if (charState.Position.Y < scene.ActiveBoundsMin.Y - 6.0f)
                {
                    unexpectedFalls++;
                    break;
                }

                if (landedFromUpdraft)
                {
                    prevGroundY = charState.Position.Y;
                }
                else if (prevAir && charState.State == JumpState.Grounded && (prevGroundY - charState.Position.Y) > 6.0f)
                {
                    var refManeuver = activeManeuverBeforeStep ?? lastAirborneManeuver;
                    bool matchedPlannedDrop = refManeuver != null &&
                        MathF.Sqrt(
                            (charState.Position.X - refManeuver.LandingPoint.X) * (charState.Position.X - refManeuver.LandingPoint.X) +
                            (charState.Position.Z - refManeuver.LandingPoint.Z) * (charState.Position.Z - refManeuver.LandingPoint.Z)) <= 2.0f &&
                        MathF.Abs(charState.Position.Y - refManeuver.LandingPoint.Y) <= 1.25f;
                    if (!matchedPlannedDrop)
                        unexpectedFalls++;
                }
                if (charState.State == JumpState.Grounded)
                {
                    prevGroundY = charState.Position.Y;
                    lastAirborneManeuver = null;
                }

                sprintRemaining = MathF.Max(0f, sprintRemaining - dt);
                sprintCooldown = MathF.Max(0f, sprintCooldown - dt);
                moonsporeRemaining = MathF.Max(0f, moonsporeRemaining - dt);
            }

            var finalSnap = courseCtrl.GetSnapshot();
            Assert.Equal(LiveCoursePhase.GoalReached, finalSnap.Phase);
            Assert.Equal(scene.Trophies.Count, finalSnap.CollectedTrophyCount);
            Assert.Equal(0, unexpectedFalls);
            Assert.True(t < 180f, $"Course {kind} {variant} exceeded 180s ({t:F1}s)");
        }
    }

    [Fact]
    public void AutoPilot_UpdraftEarlyTrigger_OccupiedInEventWithoutPacket_AdvancesPastUpdraft()
    {
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(0f, 10f, 0f), new Vector3(0f, 10f, 4f)],
                    EstimatedSeconds = 0.6f
                },
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Updraft,
                    Maneuver = new JumpEdge
                    {
                        FromNodeId = 0,
                        ToNodeId = 1,
                        Kind = JumpEdgeKind.Updraft,
                        Speed = SpeedMode.Stand,
                        RunwayStart = new Vector3(0f, 10f, 4f),
                        TakeoffPoint = new Vector3(0f, 10f, 4f),
                        LandingPoint = new Vector3(25f, 14f, 4f),
                        HeadingRad = MathF.PI * 0.5f,
                        Cost = 1.8f,
                        StandDuringStartup = false
                    },
                    EstimatedSeconds = 1.8f
                },
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(25f, 14f, 4f), new Vector3(30f, 14f, 4f)],
                    EstimatedSeconds = 0.8f
                }
            ],
            TotalEstimatedSeconds = 3.2f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, new Vector3(0f, 10f, 0f), new Vector3(30f, 14f, 4f));
        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        const float dt = 1f / 60f;
        // Tick while still on Walk seg=0
        var outWalk = autoPilot.Tick(courseSnap, MakeGroundedPlayer(1.0f, new Vector3(0f, 10f, 2.5f)), dt);
        Assert.Equal(0, outWalk.ActiveSegmentIndex);

        // Player steps onto updraft early (seg still 0) and OccupiedInEvent triggers without a LaunchPadState packet
        var inEventPlayer = new LivePlayerSnapshot(
            1.1f,
            new Vector3(0f, 10f, 3.6f),
            0f,
            Vector3.Zero,
            0f,
            true,
            false,
            true,
            false,
            false,
            0f,
            false,
            true,
            JumpState.Ascending);
        var outFlight = autoPilot.Tick(courseSnap, inEventPlayer, dt);
        Assert.Equal(AutoPilotSubState.InLaunchFlight, outFlight.SubState);

        // Land at destination island and immediately check next control tick: must be on seg=2, walking toward X=30 (NOT turning back to X=0)
        var landedPlayer = MakeGroundedPlayer(2.9f, new Vector3(25f, 14f, 4f));
        var outAfter = autoPilot.Tick(courseSnap, landedPlayer, dt);
        Assert.Equal(2, outAfter.ActiveSegmentIndex);
        Assert.Equal(AutoPilotSubState.Walking, outAfter.SubState);
        Assert.True(outAfter.DesiredDirXZ.X > 0.8f, $"Expected forward walk toward +X, got dir=({outAfter.DesiredDirXZ.X:F2}, {outAfter.DesiredDirXZ.Y:F2})");
        Assert.False(outAfter.RequestReplan);
    }

    [Fact]
    public void AutoPilot_RollingTakeoff_ColinearFullSpeedJump_SkipsStopAndKeepsCruiseSpeed()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -1f), new(2f, 0f, 6f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "StartPlat", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 10f), new(2f, 0f, 16f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "GoalPlat", tris);

        var scene = new CourseScene
        {
            Name = "RollingTakeoffTest",
            TerritoryId = 0,
            VariantCode = "rolling",
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 0f, 13f), new Vector3(1.2f, 1.5f, 1.2f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -3f, -3f),
            ActiveBoundsMax = new Vector3(4f, 4f, 18f),
            Collision = new CollisionMesh(tris)
        };

        var walkSeg = new RouteSegment
        {
            Kind = RouteSegmentKind.Walk,
            Waypoints = [new Vector3(0f, 0f, 0f), new Vector3(0f, 0f, 4.90f)],
            EstimatedSeconds = 0.7f
        };
        var jumpSeg = new RouteSegment
        {
            Kind = RouteSegmentKind.Jump,
            Maneuver = new JumpEdge
            {
                FromNodeId = 0,
                ToNodeId = 1,
                Kind = JumpEdgeKind.Jump,
                Speed = SpeedMode.Jog,
                RunwayStart = new Vector3(0f, 0f, 4.90f),
                TakeoffPoint = new Vector3(0f, 0f, 5.70f),
                LandingPoint = new Vector3(0f, 0f, 11.20f),
                HeadingRad = 0f,
                Cost = 1.0f,
                StandDuringStartup = false,
                SupportsRolling = true
            },
            EstimatedSeconds = 1.0f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [walkSeg, jumpSeg],
            TotalEstimatedSeconds = 1.7f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, scene.StartPosition, scene.Goal.Position);
        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var st = CharacterState.CreateGrounded(scene.StartPosition);
        const float dt = 1f / 60f;

        bool sawStopDuringTransition = false;
        bool sawWalkDuringTransition = false;
        bool jumped = false;
        float speedAtJump = 0f;

        for (int i = 0; i < 180; i++)
        {
            float t = i * dt;
            float spdXZ = new Vector2(st.Velocity.X, st.Velocity.Z).Length();
            var pSnap = new LivePlayerSnapshot(
                t, st.Position, st.YawRad, st.Velocity, spdXZ,
                st.State != JumpState.Grounded, false,
                HasJog: true, HasSprint: false, HasMoonspore: false, 0f,
                false, false, st.State);
            var o = autoPilot.Tick(courseSnap, pSnap, dt);

            if (!jumped && st.Position.Z >= 3.5f)
            {
                if (o.DesiredSpeed == SpeedMode.Stand)
                    sawStopDuringTransition = true;
                if (o.DesiredSpeed == SpeedMode.Walk)
                    sawWalkDuringTransition = true;
            }
            if (o.TriggerJump)
            {
                jumped = true;
                speedAtJump = spdXZ;
            }

            if (autoPilot.Mode == AutoPilotMode.Off)
                break;

            sim.Step(ref st, new MoveCommand(o.DesiredDirXZ, o.DesiredSpeed, o.TriggerJump), dt, scene.Collision);
            if (jumped && st.State == JumpState.Grounded && st.Position.Z >= 9.5f)
                break;
        }

        Assert.True(jumped, "Expected colinear full-runway jump to fire.");
        Assert.False(sawStopDuringTransition, "Expected Rolling Takeoff to skip Stand brake during transition.");
        Assert.False(sawWalkDuringTransition, "Expected Rolling Takeoff to keep Jog speed instead of slowing to Walk.");
        Assert.True(speedAtJump >= 6.8f, $"Expected speed >= 6.8 y/s at jump trigger, got {speedAtJump:F2} y/s.");
        Assert.True(st.Position.Z >= 10.0f && st.Position.Z <= 12.2f, $"Expected clean landing on GoalPlat, got Z={st.Position.Z:F2}");
    }

    [Fact]
    public void AutoPilot_Walk_FlatWallSnag_AutoSkipsIntermediateWaypointAndProtectsJumpTail()
    {
        // 1) Reproduce nym 2-2 SEG 4 wp[18] wall snag: stalled at (25.08, 126.80, 72.97)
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
                        new Vector3(25.50f, 126.727f, 72.90f),
                        new Vector3(25.20f, 126.793f, 73.20f),
                        new Vector3(24.90f, 126.858f, 73.50f),
                        new Vector3(24.60f, 126.960f, 74.70f)
                    ],
                    EstimatedSeconds = 1.0f
                }
            ],
            TotalEstimatedSeconds = 1.0f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, new Vector3(25.50f, 126.727f, 72.90f), new Vector3(24.60f, 126.960f, 74.70f));
        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        const float dt = 1f / 60f;
        Vector3 stalledPos = new(25.08f, 126.80f, 72.97f);
        // First tick binds to wp[1] = (25.20, 126.793, 73.20) (closest / first ahead)
        var firstOut = autoPilot.Tick(courseSnap, MakeGroundedPlayer(1.0f, stalledPos), dt);
        Assert.Equal(1, firstOut.ActiveWaypointIndex);

        bool skipped = false;
        AutoPilotOutput skipOut = default;
        for (int i = 1; i <= 20; i++)
        {
            var o = autoPilot.Tick(courseSnap, MakeGroundedPlayer(1.0f + i * dt, stalledPos), dt);
            Assert.False(o.RequestReplan);
            Assert.False(o.TriggerJump);
            if (o.ActiveWaypointIndex == 2)
            {
                skipped = true;
                skipOut = o;
                break;
            }
        }

        Assert.True(skipped, "Expected stalled intermediate walk waypoint to auto-skip within 0.35s.");
        Assert.Contains("Wall-snag skip", skipOut.StatusText);
        Assert.True(skipOut.DesiredDirXZ.X < 0f && skipOut.DesiredDirXZ.Y > 0.5f,
            $"Expected steering toward wp[2]=(24.90, 73.50), got ({skipOut.DesiredDirXZ.X:F2}, {skipOut.DesiredDirXZ.Y:F2})");

        // 2) Protect isJumpTail waypoint from wall-snag skipping into the next segment
        var tailJump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Run,
            RunwayStart = new Vector3(25.20f, 126.793f, 73.20f),
            TakeoffPoint = new Vector3(25.20f, 126.793f, 73.60f),
            LandingPoint = new Vector3(25.20f, 127.20f, 77.50f),
            HeadingRad = 0f,
            Cost = 1.0f,
            StandDuringStartup = false
        };
        var tailRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(25.50f, 126.727f, 72.90f), tailJump.RunwayStart],
                    EstimatedSeconds = 0.5f
                },
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = tailJump, EstimatedSeconds = 1.0f }
            ],
            TotalEstimatedSeconds = 1.5f
        };
        var tailCourse = MakeSyntheticActiveSnapshot(tailRoute, new Vector3(25.50f, 126.727f, 72.90f), tailJump.LandingPoint);
        var tailPilot = new LiveAutoPilotController();
        tailPilot.StartContinuous();
        for (int i = 0; i < 30; i++)
        {
            var o = tailPilot.Tick(tailCourse, MakeGroundedPlayer(1.0f + i * dt, stalledPos), dt);
            Assert.Equal(0, o.ActiveSegmentIndex);
            Assert.Equal(1, o.ActiveWaypointIndex);
        }

        // 3) Lobby status clarity when triggered far above/away from seg=0, wp=0
        var lobbyRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(31.56f, 122.40f, 41.74f), new Vector3(35.70f, 122.00f, 50.70f)],
                    EstimatedSeconds = 2.0f
                }
            ],
            TotalEstimatedSeconds = 2.0f
        };
        var lobbyCourse = MakeSyntheticActiveSnapshot(lobbyRoute, new Vector3(31.56f, 122.40f, 41.74f), new Vector3(35.70f, 122.00f, 50.70f));
        var lobbyPilot = new LiveAutoPilotController();
        lobbyPilot.StartStepSingleManeuver();
        var lobbyOut = lobbyPilot.Tick(lobbyCourse, MakeGroundedPlayer(1.0f, new Vector3(-1.31f, 141.00f, -2.56f)), dt);
        Assert.Equal(AutoPilotMode.Off, lobbyPilot.Mode);
        Assert.Equal(AutoPilotSubState.PausedOnStuck, lobbyPilot.SubState);
        Assert.False(lobbyOut.WantsControl);
        Assert.Contains("In lobby / off-course", lobbyPilot.LastStatusText);
    }

    [Fact]
    public void AutoPilot_MandatoryLandingWp0_DoesNotBlindlySkipInlandStep()
    {
        var landingJump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Run,
            RunwayStart = new Vector3(114.935f, 147.547f, 187.524f),
            TakeoffPoint = new Vector3(115.281f, 147.843f, 187.309f),
            LandingPoint = new Vector3(118.206f, 149.406f, 185.493f),
            HeadingRad = 2.13f,
            Cost = 1.2f,
            StandDuringStartup = false
        };

        var walkAfterLand = new RouteSegment
        {
            Kind = RouteSegmentKind.Walk,
            Waypoints =
            [
                new Vector3(118.200f, 149.404f, 185.401f),
                new Vector3(118.500f, 149.679f, 185.101f),
                new Vector3(119.100f, 149.972f, 184.501f)
            ],
            EstimatedSeconds = 0.5f
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = landingJump, EstimatedSeconds = 1.2f },
                walkAfterLand
            ],
            TotalEstimatedSeconds = 1.7f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, landingJump.RunwayStart, walkAfterLand.Waypoints[^1]);
        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        const float dt = 1f / 60f;
        // Landing at (118.206, 149.406, 185.493): binds directly to seg=1 (0.09y from wp[0], 0.49y from wp[1])
        var landPos = new Vector3(118.206f, 149.406f, 185.493f);
        var o1 = autoPilot.Tick(courseSnap, MakeGroundedPlayer(1.0f, landPos), dt);
        Assert.Equal(1, o1.ActiveSegmentIndex);
        Assert.Equal(0, o1.ActiveWaypointIndex);
        Assert.Equal(SpeedMode.Walk, o1.DesiredSpeed);
        // Must steer inland (-Z) toward wp[0] rather than diagonally (+X, -Z) toward wp[1]
        Assert.True(o1.DesiredDirXZ.Y < -0.90f, $"Expected -Z inland step toward wp[0], got ({o1.DesiredDirXZ.X:F2}, {o1.DesiredDirXZ.Y:F2})");

        // Second tick slightly past halfway (dXZ = 0.067y > 0.06y tol) still holds wp[0]
        var midPos = new Vector3(118.204f, 149.405f, 185.468f);
        var o2 = autoPilot.Tick(courseSnap, MakeGroundedPlayer(1.0f + dt, midPos), dt);
        Assert.Equal(0, o2.ActiveWaypointIndex);

        // Verify once within <= 0.06y of wp[0], advances to wp[1]
        var atWp0 = new Vector3(118.201f, 149.404f, 185.425f);
        var o3 = autoPilot.Tick(courseSnap, MakeGroundedPlayer(1.0f + 2f * dt, atWp0), dt);
        Assert.Equal(1, o3.ActiveWaypointIndex);
        Assert.True(o3.DesiredDirXZ.X > 0.5f && o3.DesiredDirXZ.Y < -0.5f);
    }

    [Fact]
    public void AutoPilot_VoidOutGroundedAtNegativeVy_DoesNotTriggerFalseLandingOrStuckCascade()
    {
        var jump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Stand,
            RunwayStart = new Vector3(0f, 146f, 0f),
            TakeoffPoint = new Vector3(0f, 146f, 0f),
            LandingPoint = new Vector3(0f, 147f, 3f),
            HeadingRad = 0f,
            Cost = 1.0f,
            StandDuringStartup = false
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 1.0f }
            ],
            TotalEstimatedSeconds = 1.0f
        };

        const float dt = 1f / 60f;
        var courseSnap = MakeSyntheticActiveSnapshot(route, jump.RunwayStart, jump.LandingPoint);

        // Case 1: Void-out clears IsJumping while falling at Vy = -25 y/s -> must NOT trigger false landing / replan / PausedOnStuck
        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        var oTrig = ap.Tick(courseSnap, MakeGroundedPlayer(1.0f, jump.RunwayStart), dt);
        Assert.True(oTrig.TriggerJump);

        var airPlayer = new LivePlayerSnapshot(1.1f, new Vector3(0f, 147.2f, 1.5f), 0f, new Vector3(0f, 5f, 7f), 7f, true, false, true, false, false, 0f, false, false, JumpState.Ascending);
        ap.Tick(courseSnap, airPlayer, dt);

        var voidOutPlayer = new LivePlayerSnapshot(2.5f, new Vector3(0f, 120.0f, 4.0f), 0f, new Vector3(0f, -25.0f, 0f), 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);
        var oVoid = ap.Tick(courseSnap, voidOutPlayer, dt);
        Assert.False(oVoid.RequestReplan);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.Equal(AutoPilotSubState.WaitAirborne, oVoid.SubState);

        // Case 2: repeated landing-drift failures on the exact same jump escalate:
        //   1x -> plain replan, 2x -> blacklist the jump + replan (still Continuous), 3x -> PausedOnStuck.
        var ap2 = new LiveAutoPilotController();
        ap2.StartContinuous();
        var driftLand = new LivePlayerSnapshot(2.0f, new Vector3(0f, 136.0f, 1.8f), 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);

        Assert.True(ap2.Tick(courseSnap, MakeGroundedPlayer(1.0f, jump.RunwayStart), dt).TriggerJump);
        ap2.Tick(courseSnap, airPlayer, dt);
        var oFail1 = ap2.Tick(courseSnap, driftLand, dt);
        Assert.True(oFail1.RequestReplan);
        Assert.Equal(AutoPilotMode.Continuous, ap2.Mode);
        Assert.False(ap2.TryConsumeFailedManeuverForBlacklist(out _, out _, out _));

        var replannedSnap = courseSnap with { ReplanCount = courseSnap.ReplanCount + 1 };
        Assert.True(ap2.Tick(replannedSnap, MakeGroundedPlayer(3.0f, jump.RunwayStart), dt).TriggerJump);
        ap2.Tick(replannedSnap, airPlayer with { TimeSec = 3.1f }, dt);
        var oFail2 = ap2.Tick(replannedSnap, driftLand with { TimeSec = 4.0f }, dt);
        Assert.True(oFail2.WantsControl);
        Assert.True(oFail2.RequestReplan);
        Assert.Equal(AutoPilotMode.Continuous, ap2.Mode);
        Assert.True(ap2.TryConsumeFailedManeuverForBlacklist(out var blTakeoff, out var blLanding, out var blReason));
        Assert.Equal(jump.TakeoffPoint, blTakeoff);
        Assert.Equal(jump.LandingPoint, blLanding);
        Assert.Equal("RepeatedLandingDrift2x", blReason);

        var replannedSnap2 = courseSnap with { ReplanCount = courseSnap.ReplanCount + 2 };
        Assert.True(ap2.Tick(replannedSnap2, MakeGroundedPlayer(5.0f, jump.RunwayStart), dt).TriggerJump);
        ap2.Tick(replannedSnap2, airPlayer with { TimeSec = 5.1f }, dt);
        var oFail3 = ap2.Tick(replannedSnap2, driftLand with { TimeSec = 6.0f }, dt);
        Assert.False(oFail3.WantsControl);
        Assert.Equal(AutoPilotMode.Off, ap2.Mode);
        Assert.Equal(AutoPilotSubState.PausedOnStuck, ap2.SubState);
    }

    [Fact]
    public void RC02_VerticalPoiSnapBlocked_And_PartialRampVelocityGatedAt72Hz()
    {
        // Partial-accel ramp (0.21y) at 72Hz with CompensateJumpDispatchFrame = true must wait for velocity gate
        var pTris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1f, -0.5f), new(1.5f, 0f, 0.70f)), Matrix4x4.Identity, ColliderMaterialFlags.None, "Src", pTris);
        PrimitiveMeshes.AppendTransformed(PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1.6f, 4.40f), new(1.5f, -0.60f, 6.20f)), Matrix4x4.Identity, ColliderMaterialFlags.None, "Tgt", pTris);
        var pMesh = new CollisionMesh(pTris);

        var partialJump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0.00f),
            TakeoffPoint = new Vector3(0f, 0f, 0.21f),
            LipOrigin = new Vector3(0f, 0f, 0.65f),
            LandingPoint = new Vector3(0f, -0.60f, 5.15f),
            HeadingRad = 0f,
            Cost = 1.26f,
            TargetLiftoffSpeed = 6.00f,
            MinLiftoffSpeed = 5.67f,
            MaxLiftoffSpeed = 6.78f,
            FlightTimeNom = 0.746f,
            RequiresPrecisionAlign = true
        };
        var pRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = partialJump, EstimatedSeconds = 1.26f }],
            TotalEstimatedSeconds = 1.26f
        };
        var ap = new LiveAutoPilotController
        {
            Options = new AutoPilotOptions(CompensateJumpDispatchFrame: true)
        };
        ap.StartContinuous();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var st = CharacterState.CreateGrounded(partialJump.RunwayStart, 0f);
        const float dt72 = 1f / 72f;
        float liftoffSpeed = 0f;
        bool leftGround = false;
        bool jumpFired = false;
        for (int tick = 0; tick < 180; tick++)
        {
            float t = tick * dt72;
            var pSnap = new LivePlayerSnapshot(
                t, st.Position, st.YawRad, st.Velocity,
                new Vector2(st.Velocity.X, st.Velocity.Z).Length(),
                st.State != JumpState.Grounded, false, true, false, false, 0f, false, false, st.State);
            var cSnap = MakeSyntheticActiveSnapshot(pRoute, partialJump.RunwayStart, partialJump.LandingPoint);
            var o = ap.Tick(cSnap, pSnap, dt72);
            if (o.TriggerJump) jumpFired = true;
            sim.Step(ref st, new MoveCommand(o.DesiredDirXZ, o.DesiredSpeed, o.TriggerJump), dt72, pMesh);
            if (!leftGround && st.State is JumpState.Ascending or JumpState.Falling)
            {
                leftGround = true;
                liftoffSpeed = new Vector2(st.Velocity.X, st.Velocity.Z).Length();
            }
            if (leftGround && st.State == JumpState.Grounded)
                break;
        }
        Assert.True(jumpFired, "Expected jump to fire.");
        Assert.True(liftoffSpeed >= 5.65f, $"Expected liftoffSpeed >= 5.65 y/s on 72Hz partial ramp, got {liftoffSpeed:F2} y/s");
        Assert.True(st.Position.Y >= -0.75f && st.Position.Z >= 4.40f && st.Position.Z <= 6.20f,
            $"Expected clean landing on target platform, got {st.Position}");
    }

    [Fact]
    public void AutoPilot_FrameHitchGate_HoldsPreTakeoffDuringSpikeAndReleasesWhenStable()
    {
        var edge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0f),
            TakeoffPoint = new Vector3(0f, 0f, 1.5f),
            LandingPoint = new Vector3(0f, 0f, 6.0f),
            LipOrigin = new Vector3(0f, 0f, 1.5f),
            HeadingRad = 0f,
            FlightTimeNom = 0.65f,
            TargetLiftoffSpeed = 6.5f,
            MinLiftoffSpeed = 5.5f,
            MaxLiftoffSpeed = 7.5f,
            Cost = 0.9f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = edge, EstimatedSeconds = 0.9f }],
            TotalEstimatedSeconds = 0.9f
        };
        var courseSnap = MakeSyntheticActiveSnapshot(route, edge.RunwayStart, edge.LandingPoint);
        var ap = new LiveAutoPilotController
        {
            Options = new AutoPilotOptions(UseClosedLoopDriver: true, EnableFrameHitchGate: true, AllowLowFps30Mode: false)
        };
        ap.StartContinuous();

        // Warm up 1 normal frame, then inject a 55ms frame spike (> 35ms limit)
        ap.Tick(courseSnap, MakeGroundedPlayer(0.016f, edge.RunwayStart), 1f / 60f);
        var oSpike = ap.Tick(courseSnap, MakeGroundedPlayer(0.071f, edge.RunwayStart), 0.055f);
        Assert.Equal(SpeedMode.Stand, oSpike.DesiredSpeed);
        Assert.False(oSpike.TriggerJump);
        Assert.Contains("frame hitch", oSpike.StatusText);

        // Flush 8 normal 1/60s frames -> gate releases and acceleration begins
        AutoPilotOutput oRecovered = default;
        for (int i = 0; i < 8; i++)
            oRecovered = ap.Tick(courseSnap, MakeGroundedPlayer(0.10f + i * (1f / 60f), edge.RunwayStart), 1f / 60f);
        Assert.DoesNotContain("frame hitch", oRecovered.StatusText);
    }

    [Fact]
    public void LiveCourseController_UpdatesActiveProfileFromRunToJogWhenJogActivates()
    {
        var (scene, ctx) = BuildSyntheticRuntimeCourse();
        var courseCtrl = new LiveCourseController(repository: null);
        courseCtrl.EnterTerritory(scene.TerritoryId, 0f);
        courseCtrl.MarkPacketTrackingActive();

        var runPlayer = new LivePlayerSnapshot(
            0f,
            scene.StartPosition,
            0f,
            Vector3.Zero,
            0f,
            false,
            false,
            HasJog: false,
            HasSprint: false,
            HasMoonspore: false,
            0f,
            false,
            false,
            JumpState.Grounded,
            SprintRemainingSec: 0f,
            CanUseSprint: false,
            SprintCooldownRemainingSec: 25f,
            IsLegacyMoveMode: true);
        courseCtrl.UpdatePlayer(runPlayer);
        FeedAllSyntheticTrophies(courseCtrl, scene);
        courseCtrl.AttachZeroBakeContext(ctx, scene.VariantCode, confident: true);
        Assert.Equal(MovementProfile.Run, courseCtrl.GetSnapshot().ActiveProfile);

        var jogPlayer = runPlayer with { TimeSec = 1.0f, HasJog = true, CanUseSprint = true, SprintCooldownRemainingSec = 0f };
        courseCtrl.UpdatePlayer(jogPlayer);
        var jogSnap = courseCtrl.GetSnapshot();
        Assert.Equal(MovementProfile.Jog, jogSnap.ActiveProfile);

        // Verify LiveAutoPilotController executes a Jog jump at v=7.20 rather than clamping to Run v=6.00
        var jogEdge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0f),
            TakeoffPoint = new Vector3(0f, 0f, 1.5f),
            LandingPoint = new Vector3(0f, 0f, 6.2f),
            LipOrigin = new Vector3(0f, 0f, 1.5f),
            HeadingRad = 0f,
            FlightTimeNom = 0.65f,
            TargetLiftoffSpeed = 7.20f,
            MinLiftoffSpeed = 6.20f,
            MaxLiftoffSpeed = 7.20f,
            SafeLateralHalfWidth = 0.60f,
            LandMarginFront = 0.60f,
            LandMarginBack = 0.60f,
            Cost = 0.9f
        };
        var jogRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jogEdge, EstimatedSeconds = 0.9f }],
            TotalEstimatedSeconds = 0.9f
        };
        var staleRunSnapshot = MakeSyntheticActiveSnapshot(jogRoute, jogEdge.RunwayStart, jogEdge.LandingPoint) with
        {
            ActiveProfile = MovementProfile.Run
        };
        var ap = new LiveAutoPilotController
        {
            Options = new AutoPilotOptions(UseClosedLoopDriver: true, EnableDynamicSpeedAdaptation: true)
        };
        ap.StartContinuous();
        var outCmd = ap.Tick(staleRunSnapshot, new LivePlayerSnapshot(
            1.1f, jogEdge.RunwayStart, 0f, new Vector3(0f, 0f, 6.5f), 6.5f,
            false, false, HasJog: true, HasSprint: false, HasMoonspore: false,
            0f, false, false, JumpState.Grounded, IsLegacyMoveMode: true), 1f / 60f);
        Assert.Contains("CL Jump (Jog)", outCmd.StatusText);
        Assert.DoesNotContain("CL Jump (Run)", outCmd.StatusText);
    }

    [Fact]
    public void LiveCourseController_AsyncBackgroundReplan_AdoptsDiscoveredTrophiesWithoutBlocking()
    {
        var (scene, ctx) = BuildSyntheticRuntimeCourse();
        Assert.True(scene.Trophies.Count >= 2);

        var courseCtrl = new LiveCourseController(repository: null)
        {
            UseAsyncBackgroundReplan = true
        };
        courseCtrl.EnterTerritory(scene.TerritoryId, 0f);
        courseCtrl.MarkPacketTrackingActive();

        var player = new LivePlayerSnapshot(
            0f,
            scene.StartPosition,
            0f,
            Vector3.Zero,
            0f,
            false,
            false,
            HasJog: true,
            HasSprint: false,
            HasMoonspore: false,
            0f,
            false,
            false,
            JumpState.Grounded,
            IsLegacyMoveMode: true);
        courseCtrl.UpdatePlayer(player);

        // Seed only the first trophy and attach precomputed initial context (non-blocking)
        courseCtrl.OnObjectSpawnOrUpdate(
            new LiveObjectSnapshot(0x40001000, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, scene.Trophies[0].Position),
            0f);
        courseCtrl.OnObjectSpawnOrUpdate(
            new LiveObjectSnapshot(0x400010FF, LeapOfFaithProtocolConstants.GoalBaseId, scene.Goal.Position),
            0f);
        var initialTimeline = courseCtrl.BuildActiveSpeedTimeline();
        var precomputed = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0], in initialTimeline);
        courseCtrl.AttachZeroBakeContext(ctx, scene.VariantCode, confident: true, precomputed);
        int replansBefore = courseCtrl.GetSnapshot().ReplanCount;
        Assert.Equal(1, courseCtrl.GetSnapshot().CurrentRoute?.TrophyOrder.Count ?? 0);

        // Discover remaining trophies via SyncVisibleObjects -> must queue async without blocking synchronously
        var allVisible = new List<LiveObjectSnapshot>();
        for (int i = 0; i < scene.Trophies.Count; i++)
        {
            allVisible.Add(new LiveObjectSnapshot(
                (uint)(0x40001000 + i),
                LeapOfFaithProtocolConstants.GoldTrophyBaseId,
                scene.Trophies[i].Position));
        }
        allVisible.Add(new LiveObjectSnapshot(0x400010FF, LeapOfFaithProtocolConstants.GoalBaseId, scene.Goal.Position));
        courseCtrl.SyncVisibleObjects(allVisible, 0.1f);
        Assert.Equal(replansBefore, courseCtrl.GetSnapshot().ReplanCount);

        // Poll UpdatePlayer until background replan finishes and is adopted cleanly
        bool adopted = false;
        for (int attempt = 0; attempt < 200; attempt++)
        {
            System.Threading.Thread.Sleep(15);
            courseCtrl.UpdatePlayer(player with { TimeSec = 0.15f + attempt * 0.016f });
            var snap = courseCtrl.GetSnapshot();
            if (snap.ReplanCount > replansBefore &&
                snap.CurrentRoute is { GoalReachable: true } r &&
                r.TrophyOrder.Count == scene.Trophies.Count)
            {
                adopted = true;
                Assert.Contains("[async]", snap.StatusNote);
                break;
            }
        }
        Assert.True(adopted, $"Expected async background replan to adopt all {scene.Trophies.Count} trophies.");
    }

    [Fact]
    public void AutoPilot_AsyncRouteSwap_ForwardPastSolvedOrigin_DoesNotBacktrack180()
    {
        var initialRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints =
                    [
                        new Vector3(1.00f, 17.18f, -28.00f),
                        new Vector3(9.00f, 17.21f, -28.30f)
                    ],
                    EstimatedSeconds = 1.2f
                }
            ],
            TotalEstimatedSeconds = 1.2f
        };

        var swappedRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints =
                    [
                        new Vector3(1.00f, 17.18f, -28.00f),
                        new Vector3(8.90f, 17.22f, -27.60f)
                    ],
                    EstimatedSeconds = 1.2f
                }
            ],
            TotalEstimatedSeconds = 1.2f
        };

        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        const float dt = 1f / 60f;
        var initialSnap = MakeSyntheticActiveSnapshot(initialRoute, new Vector3(1.00f, 17.18f, -28.00f), new Vector3(9.00f, 17.21f, -28.30f)) with
        {
            ReplanCount = 1,
            CurrentLegSpans = []
        };
        autoPilot.Tick(initialSnap, MakeGroundedPlayer(10.0f, new Vector3(1.50f, 17.19f, -28.02f), yawRad: MathF.PI * 0.5f, speedXZ: 7.20f), dt);

        var swappedSnap = initialSnap with
        {
            CurrentRoute = swappedRoute,
            ReplanCount = 2,
            CurrentLegSpans = []
        };
        var outSwap = autoPilot.Tick(swappedSnap, MakeGroundedPlayer(10.234f, new Vector3(4.30f, 17.21f, -28.13f), yawRad: MathF.PI * 0.5f, speedXZ: 7.92f), dt);

        Assert.Equal(0, outSwap.ActiveSegmentIndex);
        Assert.Equal(1, outSwap.ActiveWaypointIndex);
        Assert.True(outSwap.DesiredDirXZ.X > 0.90f, $"Expected forward +X toward wp[1], got ({outSwap.DesiredDirXZ.X:F2}, {outSwap.DesiredDirXZ.Y:F2})");
        Assert.NotEqual(SpeedMode.Walk, outSwap.DesiredSpeed);
    }

    [Fact]
    public void AutoPilot_PostLandingDownstreamOnFlatChord_DoesNotStepBackwardToWp0()
    {
        var landingJump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(10.00f, 41.80f, -153.40f),
            TakeoffPoint = new Vector3(9.50f, 41.80f, -153.18f),
            LandingPoint = new Vector3(5.80f, 41.80f, -151.62f),
            HeadingRad = -1.16f,
            Cost = 1.0f,
            StandDuringStartup = false
        };

        var walkAfterLand = new RouteSegment
        {
            Kind = RouteSegmentKind.Walk,
            Waypoints =
            [
                new Vector3(5.99f, 41.78f, -151.70f),
                new Vector3(-0.50f, 41.75f, -148.90f)
            ],
            EstimatedSeconds = 1.0f
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = landingJump, EstimatedSeconds = 1.0f },
                walkAfterLand
            ],
            TotalEstimatedSeconds = 2.0f
        };

        var courseSnap = MakeSyntheticActiveSnapshot(route, landingJump.RunwayStart, walkAfterLand.Waypoints[^1]);
        var autoPilot = new LiveAutoPilotController();
        autoPilot.StartContinuous();

        const float dt = 1f / 60f;
        var landPos = new Vector3(5.64f, 41.82f, -151.56f);
        var o1 = autoPilot.Tick(courseSnap, MakeGroundedPlayer(64.87f, landPos, yawRad: -1.16f, speedXZ: 7.25f), dt);

        Assert.Equal(1, o1.ActiveSegmentIndex);
        Assert.Equal(1, o1.ActiveWaypointIndex);
        Assert.True(o1.DesiredDirXZ.X < -0.80f, $"Expected forward -X toward wp[1], got ({o1.DesiredDirXZ.X:F2}, {o1.DesiredDirXZ.Y:F2})");
    }

    private static string? FindRepoRelativeFile(string relativePath)
    {
        string? dir = AppContext.BaseDirectory;
        for (int i = 0; i < 8 && !string.IsNullOrEmpty(dir); i++)
        {
            string candidate = Path.Combine(dir, relativePath);
            if (File.Exists(candidate))
                return candidate;
            dir = Directory.GetParent(dir)?.FullName;
        }
        return null;
    }
}
