using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using LeapOfFaith.Extractor;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class V3Nym1701AndTestbedFixesTests
{
    private static void AddSlab(List<CollisionTriangle> tris, float minX, float maxX, float minZ, float maxZ, float y, string tag)
    {
        var box = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(minX, y - 0.8f, minZ), new Vector3(maxX, y, maxZ));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, tris);
    }

    private static LivePlayerSnapshot MakePlayer(
        Vector3 pos,
        float timeSec,
        JumpState state = JumpState.Grounded,
        bool hasJog = true,
        bool hasSprint = false,
        bool canUseSprint = true,
        float speedXZ = 0f,
        Vector3 velocity = default) =>
        new(
            timeSec,
            pos,
            0f,
            velocity,
            speedXZ,
            state != JumpState.Grounded,
            false,
            hasJog,
            hasSprint,
            false,
            0f,
            false,
            false,
            state,
            hasSprint ? 15.0f : 0f,
            canUseSprint,
            0f,
            true);

    private static LiveCourseStateSnapshot MakeCourse(
        PlannedRoute route,
        List<TrackedTrophySlot> trophies,
        Vector3 goalPos,
        uint territoryId = 899u,
        int collectedCount = 0) =>
        new(
            LiveCoursePhase.Active,
            territoryId,
            "Nym",
            "2-1",
            true,
            31.0f,
            MovementProfile.Jog,
            true,
            false,
            31.0f,
            trophies.Count,
            trophies.Count,
            collectedCount,
            1,
            50,
            50,
            10.0f,
            0,
            0,
            new Vector3(74.57f, 134.68f, 105.46f),
            goalPos,
            true,
            false,
            0f,
            route,
            [],
            trophies,
            [],
            null,
            "Test");

    [Fact]
    public void Nym21_LandingDirectlyOnTrophy_BlocksWideRollThrough_AndHoldsUntilConfirmedAck()
    {
        // Reproduces 20261225_170107_T899 (Nym 2-1 t=31.409s):
        // Jump lands directly on Silver trophy (72.473, 134.600, 110.481) at (72.584, 134.600, 110.331) (dXZ=0.187y)
        // with wideLanding margins followed by a 19-waypoint Walk segment (remWalkDist > 8y).
        var trophyPos = new Vector3(72.473f, 134.600f, 110.481f);
        var landingPos = new Vector3(72.584f, 134.600f, 110.331f);
        var walkWaypoints = new List<Vector3>(19);
        for (int i = 0; i < 19; i++)
            walkWaypoints.Add(new Vector3(72.58f + i * 0.45f, 134.60f, 110.33f + i * 0.15f));

        var jumpEdge = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(74.57f, 134.68f, 105.46f),
            TakeoffPoint = new Vector3(74.36f, 134.86f, 106.21f),
            LipOrigin = new Vector3(74.36f, 134.86f, 106.21f),
            LandingPoint = new Vector3(72.55f, 134.60f, 110.40f),
            HeadingRad = MathF.Atan2(landingPos.X - 74.57f, landingPos.Z - 105.46f),
            TargetLiftoffSpeed = 6.5f,
            MinLiftoffSpeed = 5.0f,
            MaxLiftoffSpeed = 7.2f,
            FlightTimeNom = 0.72f,
            LandMarginFront = 0.80f,
            LandMarginBack = 0.45f,
            SafeLateralHalfWidth = 0.45f
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jumpEdge, EstimatedSeconds = 0.85f },
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = walkWaypoints, EstimatedSeconds = 1.40f }
            ]
        };

        var uncollected = new List<TrackedTrophySlot>
        {
            new(0x40008F7Fu, 2009589u, "Silver", 3, trophyPos, 1, true, false, false, 3, 6.42f, null, 0f)
        };
        var course = MakeCourse(route, uncollected, new Vector3(114.3f, 151.1f, 208.65f));

        // Default AutoPilotOptions MUST have UseAsyncTrophyAck == false
        var ap = new LiveAutoPilotController();
        Assert.False(ap.Options.UseAsyncTrophyAck);
        ap.Options = ap.Options with { UseClosedLoopDriver = true, WaitForTrophyAck = true };
        ap.StartContinuous();

        const float dt = 1f / 60f;
        float t = 30.70f;

        // First put driver into airborne state
        var airOut = ap.Tick(course, MakePlayer(new Vector3(73.8f, 135.2f, 108.0f), t, JumpState.Falling, speedXZ: 6.4f, velocity: new Vector3(-2.4f, -3.0f, 5.8f)), dt);
        Assert.Equal(AutoPilotSubState.WaitAirborne, airOut.SubState);

        // 5 frames of JumpState.Landing directly on top of the trophy: MUST NOT roll through at Jog or momentum-carry!
        for (int f = 0; f < 5; f++)
        {
            t += dt;
            var landOut = ap.Tick(course, MakePlayer(landingPos, t, JumpState.Landing, speedXZ: 6.4f), dt);
            Assert.Equal(SpeedMode.Stand, landOut.DesiredSpeed);
            Assert.Equal(0, landOut.ActiveSegmentIndex);
        }

        // First JumpState.Grounded frame must immediately complete Jump -> enter TrophyDwell (Stand)
        t += dt;
        var g0 = ap.Tick(course, MakePlayer(landingPos, t, JumpState.Grounded, speedXZ: 0f), dt);
        Assert.Equal(AutoPilotSubState.TrophyDwell, g0.SubState);
        Assert.Equal(SpeedMode.Stand, g0.DesiredSpeed);

        // Hold for 0.35s (> old 0.055s async flush) while trophy is STILL uncollected: MUST remain in TrophyDwell (Stand)
        for (int f = 0; f < 21; f++)
        {
            t += dt;
            var hold = ap.Tick(course, MakePlayer(landingPos, t, JumpState.Grounded, speedXZ: 0f), dt);
            Assert.Equal(AutoPilotSubState.TrophyDwell, hold.SubState);
            Assert.Equal(SpeedMode.Stand, hold.DesiredSpeed);
        }

        // Once ServerTrophyAck marks Collected = true, resume Walking on seg=1 immediately
        var collected = new List<TrackedTrophySlot>
        {
            uncollected[0] with { Collected = true, ConfirmedByPacket = true, CollectedTimeSec = t }
        };
        var courseAcked = MakeCourse(route, collected, new Vector3(114.3f, 151.1f, 208.65f), collectedCount: 1);
        t += dt;
        var resume = ap.Tick(courseAcked, MakePlayer(landingPos, t, JumpState.Grounded, speedXZ: 0f), dt);
        Assert.Equal(AutoPilotSubState.Walking, resume.SubState);
        Assert.Equal(1, resume.ActiveSegmentIndex);
    }

    [Fact]
    public void WalkSegment_CannotAdvancePastUncollectedWaypointTrophy_UntilConfirmed()
    {
        var trophyPos = new Vector3(0.0f, 0.0f, 2.0f);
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
                        new Vector3(0f, 0f, 0f),
                        new Vector3(0.05f, 0f, 2.05f),
                        new Vector3(0f, 0f, 4.0f),
                        new Vector3(0f, 0f, 6.0f)
                    ],
                    EstimatedSeconds = 1.0f
                }
            ]
        };
        var uncollected = new List<TrackedTrophySlot>
        {
            new(0x40009001u, 2009589u, "Silver", 0, trophyPos, 1, true, false, false, 0, 1.0f, null, 0f)
        };
        var course = MakeCourse(route, uncollected, new Vector3(0f, 0f, 10f));

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();

        const float dt = 1f / 60f;
        float t = 1.0f;

        // Player arrives near wp1 slightly off-center (0.48y from T0, outside 0.42y dwell entry, inside 0.95y waypoint trophy gate):
        // must NOT advance to wp2/wp3, must steer toward T0 in TrophyDwell!
        var posOffCenter = new Vector3(0.05f, 0f, 2.48f);
        var o1 = ap.Tick(course, MakePlayer(posOffCenter, t, JumpState.Grounded), dt);
        Assert.Equal(AutoPilotSubState.TrophyDwell, o1.SubState);
        Assert.Equal(SpeedMode.Walk, o1.DesiredSpeed);
        Assert.True(o1.DesiredDirXZ.Y < -0.5f, "Expected steering back toward T0.");

        // Inside 0.24y: must hold Stand for 0.40s (> old async flush window) while uncollected
        for (int f = 0; f < 24; f++)
        {
            t += dt;
            var hold = ap.Tick(course, MakePlayer(new Vector3(0f, 0f, 2.15f), t, JumpState.Grounded), dt);
            Assert.Equal(AutoPilotSubState.TrophyDwell, hold.SubState);
            Assert.Equal(SpeedMode.Stand, hold.DesiredSpeed);
        }

        // Also verify starting slightly past wp1 (0.65y from T0) still collects T0 instead of abandoning it
        var apPast = new LiveAutoPilotController();
        apPast.StartContinuous();
        var oPast = apPast.Tick(course, MakePlayer(new Vector3(0f, 0f, 2.65f), 1.0f, JumpState.Grounded), dt);
        Assert.Equal(AutoPilotSubState.TrophyDwell, oPast.SubState);
        Assert.True(oPast.DesiredDirXZ.Y < -0.5f, "Expected backtracking toward uncollected T0.");

        // Once confirmed collected, advances cleanly to wp2/wp3
        var collected = new List<TrackedTrophySlot>
        {
            uncollected[0] with { Collected = true, ConfirmedByPacket = true, CollectedTimeSec = t }
        };
        var courseAcked = MakeCourse(route, collected, new Vector3(0f, 0f, 10f), collectedCount: 1);
        t += dt;
        var resume = ap.Tick(courseAcked, MakePlayer(new Vector3(0f, 0f, 2.15f), t, JumpState.Grounded), dt);
        Assert.Equal(AutoPilotSubState.Walking, resume.SubState);
        Assert.True(resume.DesiredDirXZ.Y > 0.5f, "Expected resuming forward along Walk segment after confirmation.");
    }

    [Fact]
    public void ClientDirectorMemoryConfirmation_MarksNearbyTrophyCollected_WhenPacketMissed()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -3.0f, 3.0f, 0.0f, 18.0f, 0.0f, "Deck");
        var scene = new CourseScene
        {
            Name = "DirMemTest",
            TerritoryId = 899,
            VariantCode = "2-1-dm",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 16.0f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", new Vector3(0f, 0f, 4.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1", new Vector3(0f, 0f, 12.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(5f, 5f, 20f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = false };
        ctrl.EnterTerritory(899u, 0f);
        ctrl.MarkPacketTrackingActive();
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x4001u, 2009589u, scene.Trophies[0].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x4002u, 2009590u, scene.Trophies[1].Position, 0, 0, 0)
        ], 0.1f);
        ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, 0.1f));
        ctrl.AttachZeroBakeContext(ctx, "2-1-dm", confident: true);

        // Far from any trophy (> 1.5y): MUST reject
        Assert.False(ctrl.TryConfirmTrophyFromClientMemory(1, 0.5f));
        Assert.Equal(0, ctrl.GetSnapshot().CollectedTrophyCount);

        // Near Goal (<= 2.25y): MUST reject
        ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, 0f, 15.0f), 1.0f));
        Assert.False(ctrl.TryConfirmTrophyFromClientMemory(1, 1.0f));
        Assert.Equal(0, ctrl.GetSnapshot().CollectedTrophyCount);

        // Grounded within 1.10y of T0: confirms T0 cleanly without emergency replan
        ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, 0f, 4.15f), 2.0f));
        int replansBefore = ctrl.GetSnapshot().ReplanCount;
        Assert.True(ctrl.TryConfirmTrophyFromClientMemory(1, 2.05f));
        var snap = ctrl.GetSnapshot();
        Assert.Equal(1, snap.CollectedTrophyCount);
        Assert.Equal(replansBefore, snap.ReplanCount);
    }

    [Fact]
    public void BugA_SecondSessionAfterLateSprint_ResetsSprintTriggerTime_AndDoesNotFreezeInWaitSprint()
    {
        var sprintEdge = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Sprint,
            RunwayStart = new Vector3(0f, 0f, 0f),
            TakeoffPoint = new Vector3(0f, 0f, 1.5f),
            LipOrigin = new Vector3(0f, 0f, 1.5f),
            LandingPoint = new Vector3(0f, 0f, 8.0f),
            HeadingRad = 0f,
            TargetLiftoffSpeed = 8.4f,
            MinLiftoffSpeed = 7.8f,
            MaxLiftoffSpeed = 9.0f,
            FlightTimeNom = 0.72f,
            LandMarginFront = 0.6f,
            LandMarginBack = 0.5f,
            SafeLateralHalfWidth = 0.5f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = sprintEdge, EstimatedSeconds = 1.0f }
            ]
        };
        var course = MakeCourse(route, [], new Vector3(0f, 0f, 12f));

        var ap = new LiveAutoPilotController { Options = new AutoPilotOptions(UseClosedLoopDriver: true, EnableAutonomousSprint: true) };
        ap.StartContinuous();

        // Run 1 triggers Sprint late at t = 95.0s
        var run1Out = ap.Tick(course, MakePlayer(new Vector3(0f, 0f, 0f), 95.0f, JumpState.Grounded, hasJog: true, hasSprint: false, canUseSprint: true), 1f / 60f);
        Assert.True(run1Out.TriggerSprint);

        // Run 2 starts fresh in same client process with player.TimeSec reset to 0.5s
        ap.Reset();
        ap.StartContinuous();
        var run2Out = ap.Tick(course, MakePlayer(new Vector3(0f, 0f, 0f), 0.5f, JumpState.Grounded, hasJog: true, hasSprint: false, canUseSprint: true), 1f / 60f);
        Assert.True(run2Out.TriggerSprint, "Run 2 must fire Sprint immediately instead of freezing in WaitSprint until t=95.25s.");
    }

    [Fact]
    public void BugB_SingleBottleneckFallBlacklist_AbortsWithinBudget_AndSkipsRedundantSoftClearSolve()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.5f, 2.5f, 0.0f, 4.0f, 0.0f, "Start");
        AddSlab(tris, -2.5f, 2.5f, 7.2f, 13.0f, 0.0f, "GoalIsland");
        var scene = new CourseScene
        {
            Name = "BugBBottleneck",
            TerritoryId = 792,
            VariantCode = "1-1-bb",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 11.5f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", new Vector3(0f, 0f, 9.5f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(5f, 5f, 15f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var tl = PlayerSpeedTimeline.DefaultJog;
        var initial = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0], in tl, solveBudgetMs: 2500.0);
        Assert.True(initial.Route.GoalReachable);

        var jumpSeg = initial.Route.Segments.Find(s => s.Kind == RouteSegmentKind.Jump && s.Maneuver != null);
        Assert.NotNull(jumpSeg);

        var bl = new FailedManeuverBlacklist();
        foreach (var p in ctx.Portals)
            bl.RegisterFailure(p.FromPos, p.ToPos, FailedManeuverBlacklist.FallReason);

        var sw = Stopwatch.StartNew();
        var blocked = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0], in tl, externalBlacklist: bl, solveBudgetMs: 600.0);
        sw.Stop();

        Assert.False(blocked.Route.GoalReachable);
        Assert.True(sw.Elapsed.TotalMilliseconds < 2000.0, $"Blacklisted dead-end solve took {sw.Elapsed.TotalMilliseconds:F0}ms (expected < 2000ms).");

        // LiveCourseController.ForceReplan() must recover cleanly via externalBlacklist: null fallback within budget
        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = false };
        ctrl.EnterTerritory(792u, 0f);
        ctrl.SyncVisibleObjects([new LiveObjectSnapshot(0x4001u, 2009590u, scene.Trophies[0].Position, 0, 0, 0)], 0.1f);
        ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, 0.1f));
        ctrl.AttachZeroBakeContext(ctx, "1-1-bb", confident: true, initial);
        foreach (var p in ctx.Portals)
            ctrl.RegisterFailedManeuver(p.FromPos, p.ToPos, FailedManeuverBlacklist.FallReason);

        sw.Restart();
        ctrl.ForceReplan();
        sw.Stop();

        Assert.True(ctrl.GetSnapshot().CurrentRoute!.GoalReachable);
        Assert.True(sw.Elapsed.TotalMilliseconds < 3500.0, $"ForceReplan fallback took {sw.Elapsed.TotalMilliseconds:F0}ms (expected < 3500ms).");
    }

    [Fact]
    public void UpdraftPad_WaitingFull10SecMushroomCycle_DoesNotTriggerStuckReplanOrPause()
    {
        var padPos = new Vector3(-6.94f, 12.37f, -107.97f);
        var landPos = new Vector3(24.83f, 45.61f, -103.17f);
        var updraftEdge = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Updraft,
            Speed = SpeedMode.Stand,
            RunwayStart = padPos,
            TakeoffPoint = padPos,
            LipOrigin = padPos,
            LandingPoint = landPos,
            HeadingRad = 0f,
            PhysicalSeconds = 2.0f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Updraft, Maneuver = updraftEdge, EstimatedSeconds = 2.0f },
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [landPos, landPos + new Vector3(2f, 0f, 0f)], EstimatedSeconds = 0.5f }
            ]
        };
        var course = MakeCourse(route, [], landPos + new Vector3(10f, 0f, 0f), territoryId: 1098u);

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();

        const float dt = 1f / 60f;
        float t = 34.0f;
        var standingPos = padPos + new Vector3(0.07f, 0f, 0f);

        // Stand on mushroom pad for 10.5s (> 10.067s full Sylphstep cycle): MUST NOT trigger Stuck replan or PausedOnStuck
        for (int f = 0; f < 630; f++)
        {
            t += dt;
            var outp = ap.Tick(course, MakePlayer(standingPos, t, JumpState.Grounded), dt);
            Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
            Assert.Equal(AutoPilotSubState.ApproachUpdraft, outp.SubState);
            Assert.Equal(SpeedMode.Stand, outp.DesiredSpeed);
            Assert.False(outp.RequestReplan, $"Unexpected replan at t={t:F2}s while waiting on updraft pad.");
        }

        // Wait past 13.5s safety timeout without launch -> MUST trigger RequestReplan
        bool sawTimeoutReplan = false;
        for (int f = 0; f < 240; f++)
        {
            t += dt;
            var outp = ap.Tick(course, MakePlayer(standingPos, t, JumpState.Grounded), dt);
            if (outp.RequestReplan)
            {
                sawTimeoutReplan = true;
                break;
            }
        }
        Assert.True(sawTimeoutReplan, "Expected updraft launch timeout replan after 13.5s without launch.");
    }

    [Fact]
    public void OnlineJumpSynthesizer_RejectsMidAscentWallScrapeOnUphillStep()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.5f, 2.5f, 0.0f, 4.0f, 0.0f, "Start");
        AddSlab(tris, -2.5f, 2.5f, 4.65f, 8.0f, 1.18f, "Upper");
        var scene = new CourseScene
        {
            Name = "UphillWallScrape",
            TerritoryId = 899,
            VariantCode = "1-1-wall",
            StartPosition = new Vector3(0f, 0f, 1.5f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 1.18f, 7.0f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -2f, -1f),
            ActiveBoundsMax = new Vector3(4f, 5f, 10f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var tl = PlayerSpeedTimeline.DefaultJog;
        var report = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [], in tl, solveBudgetMs: 3000.0);
        Assert.True(report.Route.GoalReachable);

        var rollout = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(
            ctx,
            report.Route,
            scene.StartPosition,
            [],
            in tl,
            simDt: 1f / 60f,
            simulatedTrophyAckDelaySec: 0f);
        Assert.True(rollout.Passed, $"Expected clean uphill rollout without mid-ascent wall stall, got {rollout.FaultKind}: {rollout.Note}");
    }

    [Fact]
    public void PostFallRespawn_After2xAbyssFailure_ResetsFailCountAndNeverHits3xPausedOnStuck()
    {
        var jumpEdge = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Walk,
            RunwayStart = new Vector3(116.80f, 152.38f, 186.70f),
            TakeoffPoint = new Vector3(116.95f, 152.28f, 186.91f),
            LipOrigin = new Vector3(116.95f, 152.28f, 186.91f),
            LandingPoint = new Vector3(115.92f, 154.10f, 188.51f),
            HeadingRad = -0.57f,
            TargetLiftoffSpeed = 4.28f,
            MinLiftoffSpeed = 3.5f,
            MaxLiftoffSpeed = 5.0f,
            FlightTimeNom = 0.65f,
            LandMarginFront = 0.35f,
            LandMarginBack = 0.35f,
            SafeLateralHalfWidth = 0.35f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jumpEdge, EstimatedSeconds = 0.85f },
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(115.92f, 154.10f, 188.51f), new Vector3(115.50f, 154.10f, 190.50f)],
                    EstimatedSeconds = 0.40f
                }
            ]
        };
        var course = MakeCourse(route, [], new Vector3(114.3f, 151.1f, 208.65f));
        var ap = new LiveAutoPilotController { Options = new AutoPilotOptions(UseClosedLoopDriver: true, WaitForTrophyAck: true) };
        ap.StartContinuous();

        const float dt = 1f / 60f;
        float t = 66.20f;

        // 1. Put driver into airborne flight from seg=0
        var air = ap.Tick(course, MakePlayer(new Vector3(116.5f, 153.2f, 187.4f), t, JumpState.Falling), dt);
        Assert.Equal(AutoPilotSubState.WaitAirborne, air.SubState);

        // 2. Catastrophic abyss touchdown (dY=-34.10y) -> escalates immediately to 2x blacklist
        t += dt;
        var abyss = ap.Tick(course, MakePlayer(new Vector3(115.65f, 120.00f, 188.45f), t, JumpState.Grounded), dt);
        Assert.True(abyss.RequestReplan);
        Assert.True(ap.TryConsumeFailedManeuverForBlacklist(out _, out _, out _));

        // 3. Server fade (BetweenAreas = true) teleports player back to Start (31.56, 122.40, 41.74)
        var startPos = new Vector3(31.56f, 122.40f, 41.74f);
        t += dt;
        ap.Tick(course, MakePlayer(new Vector3(115.64f, 119.65f, 188.45f), t, JumpState.Grounded) with { BetweenAreas = true }, dt);
        t += dt;
        ap.Tick(course, MakePlayer(startPos, t, JumpState.Grounded) with { BetweenAreas = true }, dt);

        // 4. BetweenAreas clears at Start while stale seg=0 (168y away) is still in CurrentRoute:
        // must request off-runway replan, NEVER PausedOnStuck ("Closed-loop driver abort (3x)") or "Updraft landing drift".
        for (int f = 0; f < 2; f++)
        {
            t += dt;
            var outp = ap.Tick(course, MakePlayer(startPos, t, JumpState.Grounded), dt);
            Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
            Assert.NotEqual(AutoPilotSubState.PausedOnStuck, outp.SubState);
            Assert.DoesNotContain("Updraft landing drift", outp.StatusText, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("abort (3x)", outp.StatusText, StringComparison.OrdinalIgnoreCase);
            Assert.True(outp.RequestReplan, $"Expected off-runway replan at Start frame {f}, got: {outp.StatusText}");
        }

        // Also while async Start replan is in progress, AutoPilot holds safely in Stand without tripping off-route cap.
        var courseReplanning = course with { IsEmergencyReplanInProgress = true };
        for (int f = 0; f < 5; f++)
        {
            t += dt;
            var hold = ap.Tick(courseReplanning, MakePlayer(startPos, t, JumpState.Grounded), dt);
            Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
            Assert.Equal(SpeedMode.Stand, hold.DesiredSpeed);
            Assert.False(hold.RequestReplan);
        }
    }

    [Fact]
    public void LiveCourseController_PostFallRespawnAcrossBetweenAreas_TriggersStartReplanIgnoringCooldown()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -3.0f, 3.0f, -2.0f, 35.0f, 0.0f, "Deck");
        var scene = new CourseScene
        {
            Name = "RespawnDetectTest",
            TerritoryId = 899,
            VariantCode = "1-1-rs",
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 32.0f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-5f, -3f, -4f),
            ActiveBoundsMax = new Vector3(5f, 5f, 38f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = false };
        ctrl.EnterTerritory(899u, 0f);
        ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, 0.1f));
        ctrl.AttachZeroBakeContext(ctx, "1-1-rs", confident: true);

        int replansBeforeAbyss = ctrl.GetSnapshot().ReplanCount;

        // Player is actively on the far mid-platform (distance > 15y from Start)
        ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, 0f, 28.0f), 10.0f));

        // Player falls into abyss (below floorRefY - 6.0f) -> triggers recovery and starts 1.5s RecoveryCooldownSec
        ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, -15.0f, 28.0f), 11.0f));
        int replansAfterAbyss = ctrl.GetSnapshot().ReplanCount;
        Assert.True(replansAfterAbyss >= replansBeforeAbyss);

        // Multi-frame BetweenAreas fade teleports player back to Start within 0.5s (< 1.5s RecoveryCooldownSec)
        ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, -15.0f, 28.0f), 11.1f) with { BetweenAreas = true });
        ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, 11.3f) with { BetweenAreas = true });
        ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, 11.5f) with { BetweenAreas = false });

        var snap = ctrl.GetSnapshot();
        Assert.True(snap.ReplanCount > replansAfterAbyss, "Expected immediate respawn replan bypassing RecoveryCooldownSec.");
        Assert.Contains("Respawn detected", snap.StatusNote, StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void Nym11_TrophyPastWalkSegmentBoundary_NeverOscillatesBetweenWaypointAndTrophyDwell()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, 5.0f, 12.0f, 116.0f, 123.0f, 148.19f, "Deck");
        var mesh = new CollisionMesh(tris);

        var trophyPos = new Vector3(8.385f, 148.192f, 119.494f);
        var seg0End = new Vector3(9.00f, 148.19f, 120.00f);
        var seg1End = new Vector3(6.50f, 148.19f, 118.00f);

        var route = new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = [0],
            ReachableTrophyIndices = [0],
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(10.00f, 148.19f, 120.80f), seg0End],
                    EstimatedSeconds = 0.25f
                },
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [seg0End, trophyPos, seg1End],
                    EstimatedSeconds = 0.55f
                }
            ],
            TotalEstimatedSeconds = 0.80f
        };

        var trophies = new List<TrackedTrophySlot>
        {
            new(0x40010004u, 2009590u, "Bronze", 0, trophyPos, 0, true, false, false, 0, 26.0f, null, 0f)
        };

        var ap = new LiveAutoPilotController { LiveCollisionMesh = mesh };
        ap.Options = ap.Options with { WaitForTrophyAck = true, UseAsyncTrophyAck = false };
        ap.StartContinuous();

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var state = CharacterState.CreateGrounded(new Vector3(9.094f, 148.19f, 120.092f));
        const float dt = 1f / 60f;
        float t = 27.0f;
        float standInsideSec = 0f;
        bool collected = false;
        Vector2 prevDir = Vector2.Zero;
        int reversals = 0;

        for (int f = 0; f < 120; f++)
        {
            t += dt;
            var course = MakeCourse(route, trophies, new Vector3(4.0f, 148.19f, 116.0f), territoryId: 899u, collectedCount: collected ? 1 : 0);
            var player = MakePlayer(state.Position, t, state.State, speedXZ: new Vector2(state.Velocity.X, state.Velocity.Z).Length(), velocity: state.Velocity);
            var outp = ap.Tick(course, player, dt);

            Assert.NotEqual(AutoPilotSubState.PausedOnStuck, outp.SubState);
            if (outp.DesiredSpeed != SpeedMode.Stand && outp.DesiredDirXZ.LengthSquared() > 1e-4f)
            {
                var dir = Vector2.Normalize(outp.DesiredDirXZ);
                if (prevDir.LengthSquared() > 1e-4f && Vector2.Dot(prevDir, dir) < -0.2f)
                    reversals++;
                prevDir = dir;
            }

            sim.Step(ref state, new MoveCommand(outp.DesiredDirXZ, outp.DesiredSpeed, outp.TriggerJump), dt, mesh);
            if (!collected)
            {
                float dToT = Vector2.Distance(new Vector2(state.Position.X, state.Position.Z), new Vector2(trophyPos.X, trophyPos.Z));
                if (dToT <= 0.25f)
                {
                    standInsideSec += dt;
                    if (standInsideSec >= 0.35f)
                    {
                        collected = true;
                        trophies[0] = trophies[0] with { Collected = true, ConfirmedByPacket = true };
                    }
                }
            }

            if (collected && Vector2.Distance(new Vector2(state.Position.X, state.Position.Z), new Vector2(seg1End.X, seg1End.Z)) <= 0.30f)
                break;
        }

        Assert.Equal(0, reversals);
        Assert.True(collected, "Expected trophy 0x40010004 to be collected cleanly.");
        Assert.True(state.Position.X < 7.5f && state.Position.Z < 118.8f, $"Expected player to advance past (7.5, 118.8), got {state.Position}");
    }

    [Fact]
    public void Nym11_SingleWalkSegmentEnding080yFromTrophy_LatchesDwellWithoutOscillation()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, 5.0f, 12.0f, 116.0f, 126.0f, 148.19f, "Deck");
        var mesh = new CollisionMesh(tris);

        var trophyPos = new Vector3(8.385f, 148.192f, 119.494f);
        var seg0End = new Vector3(9.00f, 148.19f, 120.00f);
        var jumpEdge = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = seg0End,
            TakeoffPoint = new Vector3(9.00f, 148.19f, 120.40f),
            LipOrigin = new Vector3(9.00f, 148.19f, 120.40f),
            LandingPoint = new Vector3(9.00f, 148.19f, 124.00f),
            HeadingRad = 0f,
            TargetLiftoffSpeed = 6.0f,
            MinLiftoffSpeed = 4.0f,
            MaxLiftoffSpeed = 7.2f,
            FlightTimeNom = 0.65f,
            LandMarginFront = 0.80f,
            LandMarginBack = 0.50f,
            SafeLateralHalfWidth = 0.50f
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = [0],
            ReachableTrophyIndices = [0],
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(10.00f, 148.19f, 120.80f), seg0End],
                    EstimatedSeconds = 0.25f
                },
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Jump,
                    Waypoints = [seg0End, jumpEdge.LandingPoint],
                    Maneuver = jumpEdge,
                    EstimatedSeconds = 0.65f
                }
            ],
            TotalEstimatedSeconds = 0.90f
        };

        var trophies = new List<TrackedTrophySlot>
        {
            new(0x40010004u, 2009590u, "Bronze", 0, trophyPos, 0, true, false, false, 0, 26.0f, null, 0f)
        };

        var ap = new LiveAutoPilotController { LiveCollisionMesh = mesh };
        ap.Options = ap.Options with { WaitForTrophyAck = true, UseAsyncTrophyAck = false };
        ap.StartContinuous();

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var state = CharacterState.CreateGrounded(new Vector3(9.094f, 148.19f, 120.092f));
        const float dt = 1f / 60f;
        float t = 27.0f;
        Vector2 prevDir = Vector2.Zero;
        int reversals = 0;
        bool reachedStand = false;
        float minDist = float.MaxValue;

        for (int f = 0; f < 90; f++)
        {
            t += dt;
            var course = MakeCourse(route, trophies, new Vector3(9.00f, 148.19f, 125.0f), territoryId: 899u, collectedCount: 0);
            var player = MakePlayer(state.Position, t, state.State, speedXZ: new Vector2(state.Velocity.X, state.Velocity.Z).Length(), velocity: state.Velocity);
            var outp = ap.Tick(course, player, dt);

            Assert.NotEqual(AutoPilotSubState.PausedOnStuck, outp.SubState);
            if (outp.DesiredSpeed != SpeedMode.Stand && outp.DesiredDirXZ.LengthSquared() > 1e-4f)
            {
                var dir = Vector2.Normalize(outp.DesiredDirXZ);
                if (prevDir.LengthSquared() > 1e-4f && Vector2.Dot(prevDir, dir) < -0.2f)
                    reversals++;
                prevDir = dir;
            }

            sim.Step(ref state, new MoveCommand(outp.DesiredDirXZ, outp.DesiredSpeed, outp.TriggerJump), dt, mesh);
            float dToT = Vector2.Distance(new Vector2(state.Position.X, state.Position.Z), new Vector2(trophyPos.X, trophyPos.Z));
            if (dToT < minDist)
                minDist = dToT;
            if (outp.SubState == AutoPilotSubState.TrophyDwell && outp.DesiredSpeed == SpeedMode.Stand && dToT <= 0.25f)
            {
                reachedStand = true;
                break;
            }
        }

        Assert.Equal(0, reversals);
        Assert.True(reachedStand, $"Expected smooth latch into Stand within 0.24y of trophy, minDist={minDist:F3}y.");
    }

    [Fact]
    public void Sylphstep23_CaptureTrophySet_VisitsT0BeforeT2AndStraightensInitialWalk()
    {
        const string sqpackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";
        if (!Directory.Exists(sqpackPath))
            return;

        var extractor = new SqPackCourseExtractor(sqpackPath);
        var scene = extractor.Extract(LeapMapKind.Sylphstep, "2-3");
        var ctx = ZeroBakeCourseContext.Build(scene);

        var slots = new List<int> { 0, 1, 2, 3, 4, 5, 8, 12, 13, 15 };
        var tl = new PlayerSpeedTimeline(
            HasJog: true,
            HasSprint: false,
            SprintRemainingSec: 0f,
            CanUseSprint: true,
            SprintCooldownRemainingSec: 0f,
            AllowAutonomousSprint: true);

        var report = ZeroBakeTourSolver.Solve(ctx, new Vector3(0.99f, 17.17f, -28.00f), slots, in tl);
        var route = report.Route;

        Assert.True(route.GoalReachable, "Expected Sylphstep 2-3 capture trophy set to be GoalReachable.");
        int idxT0 = route.TrophyOrder.IndexOf(1);
        int idxT2 = route.TrophyOrder.IndexOf(8);
        Assert.True(idxT0 >= 0 && idxT2 >= 0, $"Expected both T0(1) and T2(8) in TrophyOrder: [{string.Join(",", route.TrophyOrder)}]");
        Assert.True(idxT0 < idxT2, $"Expected T0(1) before T2(8), got TrophyOrder=[{string.Join(",", route.TrophyOrder)}]");

        Assert.NotEmpty(route.Segments);
        var seg0 = route.Segments[0];
        Assert.Equal(RouteSegmentKind.Walk, seg0.Kind);
        float seg0Len = 0f;
        for (int i = 1; i < seg0.Waypoints.Count; i++)
        {
            var a = seg0.Waypoints[i - 1];
            var b = seg0.Waypoints[i];
            seg0Len += MathF.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Z - a.Z) * (b.Z - a.Z));
        }
        var wStart = seg0.Waypoints[0];
        var wEnd = seg0.Waypoints[^1];
        float chordLen = MathF.Sqrt((wEnd.X - wStart.X) * (wEnd.X - wStart.X) + (wEnd.Z - wStart.Z) * (wEnd.Z - wStart.Z));
        Assert.True(seg0.Waypoints.Count <= 21, $"Expected simplified seg[0] waypoints <= 21 (was 23), got {seg0.Waypoints.Count}.");
        Assert.True(seg0Len <= chordLen * 1.20f, $"Expected seg[0] XZ length ({seg0Len:F2}y) <= 1.20x chord ({chordLen * 1.20f:F2}y, chord={chordLen:F2}y).");
    }
}
