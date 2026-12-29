using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class V3HorizonLockAndCarryTests
{
    private static void AddSlab(List<CollisionTriangle> tris, float minX, float maxX, float minZ, float maxZ, float y, string tag = "Slab")
    {
        var box = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(minX, y - 0.8f, minZ), new Vector3(maxX, y, maxZ));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, tris);
    }

    private static LivePlayerSnapshot MakeGroundedPlayer(Vector3 pos, float timeSec = 0f, bool hasJog = true) =>
        new(timeSec, pos, 0f, Vector3.Zero, 0f, false, false, hasJog, false, false, 0f, false, false, JumpState.Grounded);

    private static CourseScene BuildFlatHorizonScene(Vector3 start, Vector3 t0, Vector3 t1, Vector3 goal)
    {
        var tris = new List<CollisionTriangle>();
        // T-shaped flat walkable floor keeping surface cell count small and fast to build
        float mainMinX = MathF.Min(start.X, MathF.Min(t0.X, goal.X)) - 2.0f;
        float mainMaxX = MathF.Max(start.X, MathF.Max(t0.X, goal.X)) + 2.0f;
        float mainMinZ = MathF.Min(start.Z, MathF.Min(t0.Z, goal.Z)) - 2.0f;
        float mainMaxZ = MathF.Max(start.Z, MathF.Max(t0.Z, goal.Z)) + 2.0f;
        AddSlab(tris, mainMinX, mainMaxX, mainMinZ, mainMaxZ, 0.0f, "MainWalkway");

        float branchMinX = MathF.Min(t1.X, mainMinX) - 2.0f;
        float branchMaxX = MathF.Max(t1.X, mainMaxX);
        float branchMinZ = t1.Z - 2.0f;
        float branchMaxZ = t1.Z + 2.0f;
        AddSlab(tris, branchMinX, branchMaxX, branchMinZ, branchMaxZ, 0.0f, "SideBranch");

        // Diagonal walkway from T1 back toward Goal so global route is direct
        float midMinX = MathF.Min(t1.X, goal.X) - 2.0f;
        float midMaxX = MathF.Max(t1.X, goal.X) + 2.0f;
        float midMinZ = MathF.Min(t1.Z, goal.Z) - 2.0f;
        float midMaxZ = MathF.Max(t1.Z, goal.Z) + 2.0f;
        AddSlab(tris, midMinX, midMaxX, midMinZ, midMaxZ, 0.0f, "OpenFloor");

        return new CourseScene
        {
            Name = "HorizonLock Test",
            TerritoryId = 792,
            VariantCode = "hl-test",
            StartPosition = start,
            Goal = new CourseMarker(1, "G", goal, new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", t0, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1", t1, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(MathF.Min(mainMinX, branchMinX) - 2f, -3f, MathF.Min(mainMinZ, branchMinZ) - 2f),
            ActiveBoundsMax = new Vector3(MathF.Max(mainMaxX, branchMaxX) + 2f, 5f, MathF.Max(mainMaxZ, branchMaxZ) + 2f),
            Collision = new CollisionMesh(tris)
        };
    }

    private static bool WaitUntil(Func<bool> condition, int timeoutMs = 6000)
    {
        var deadline = Environment.TickCount64 + timeoutMs;
        while (Environment.TickCount64 < deadline)
        {
            if (condition())
                return true;
            Thread.Sleep(20);
        }
        return condition();
    }

    [Fact]
    public void Phase2C_Defaults_And_TrySnapTouchdownDiagnostics()
    {
        var ctrl = new LiveCourseController();
        Assert.Equal(2500.0, ctrl.LiveAsyncReplanBudgetMs);
        Assert.True(ctrl.EnableHorizonLock);
        Assert.Equal(3.0f, ctrl.HorizonLockOverrideSavingSec);

        static JumpEdge MakeJump(Vector3 runway, Vector3 takeoff, Vector3 landing) => new()
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            StandDuringStartup = false,
            HeadingRad = 0f,
            RunwayStart = runway,
            TakeoffPoint = takeoff,
            LandingPoint = landing,
            FlightTimeNom = 0.5f,
            PhysicalSeconds = 0.6f,
            RequiresPrecisionAlign = false
        };

        var landed = MakeJump(new Vector3(0f, 0f, 0f), new Vector3(0f, 0f, 1f), new Vector3(0f, 0f, 5f));

        // 1) noNextSeg
        var emptyRoute = new PlannedRoute { GoalReachable = true, Segments = [] };
        Assert.False(LiveAutoPilotController.TrySnapTouchdownToNextSegment(emptyRoute, 0, landed, new Vector3(0f, 0f, 5f), out _, out string rNoNext));
        Assert.StartsWith("noNextSeg(", rNoNext);

        // 2) walkDist
        var walkRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(0f, 0f, 5f), new Vector3(0f, 0f, 8f)] }
            ]
        };
        Assert.False(LiveAutoPilotController.TrySnapTouchdownToNextSegment(walkRoute, 0, landed, new Vector3(4.0f, 0f, 5f), out _, out string rWalkDist));
        Assert.StartsWith("walkDist=", rWalkDist);

        // 3) rimHang
        Assert.False(LiveAutoPilotController.TrySnapTouchdownToNextSegment(walkRoute, 0, landed, new Vector3(0f, -0.60f, 5f), out _, out string rRimHang));
        Assert.StartsWith("rimHang(", rRimHang);

        // 4) walkStep
        var elevatedWalkRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(0f, 0.65f, 5f), new Vector3(0f, 0.65f, 8f)] }
            ]
        };
        var landedLow = MakeJump(new Vector3(0f, 0f, 0f), new Vector3(0f, 0f, 1f), new Vector3(0f, 0.1f, 5f));
        Assert.False(LiveAutoPilotController.TrySnapTouchdownToNextSegment(elevatedWalkRoute, 0, landedLow, new Vector3(0f, 0.0f, 5f), out _, out string rStep));
        Assert.StartsWith("walkStep=", rStep);

        // 5) manSnap
        var manNext = MakeJump(new Vector3(0f, 0f, 9f), new Vector3(0f, 0f, 10f), new Vector3(0f, 0f, 14f));
        var manRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = manNext }]
        };
        Assert.False(LiveAutoPilotController.TrySnapTouchdownToNextSegment(manRoute, 0, landed, new Vector3(0f, 0f, 5f), out _, out string rMan));
        Assert.StartsWith("manSnap(", rMan);

        // 6) noWaypointsOrManeuver
        var emptyWalkRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [] }]
        };
        Assert.False(LiveAutoPilotController.TrySnapTouchdownToNextSegment(emptyWalkRoute, 0, landed, new Vector3(0f, 0f, 5f), out _, out string rEmpty));
        Assert.StartsWith("noWaypointsOrManeuver(", rEmpty);

        // 7) passing case clears rejectReason
        Assert.True(LiveAutoPilotController.TrySnapTouchdownToNextSegment(walkRoute, 0, landed, new Vector3(0f, 0f, 5.2f), out _, out string rOk));
        Assert.Equal(string.Empty, rOk);
    }

    [Fact]
    public void Phase4_HorizonLock_Sync_KeepsTNext_WhenSavingUnder3Sec()
    {
        // Start(0,0,0), T0(0,0,12), T1(-6,0,2), Goal(0,0,20)
        // [0, 1]: 12 + 11.66 + 18.97 = 42.63y (5.92s at 7.2 y/s)
        // [1, 0]: 6.32 + 11.66 + 8.00 = 25.98y (3.61s at 7.2 y/s)
        // Saving ~2.31s < 3.0s => Horizon Lock keeps T0 first!
        var scene = BuildFlatHorizonScene(
            start: new Vector3(0f, 0f, 0f),
            t0: new Vector3(0f, 0f, 12f),
            t1: new Vector3(-6f, 0f, 2f),
            goal: new Vector3(0f, 0f, 20f));
        var ctx = ZeroBakeCourseContext.Build(scene);

        var ctrl = new LiveCourseController(repository: null)
        {
            UseAsyncBackgroundReplan = false,
            EnableHorizonLock = true,
            HorizonLockOverrideSavingSec = 3.0f
        };
        ctrl.EnterTerritory(792u, 0f);
        ctrl.AttachZeroBakeContext(ctx, "hl-keep", confident: true);
        ctrl.UpdatePlayer(MakeGroundedPlayer(scene.StartPosition, 0.1f));

        // Discover T0 first
        ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot(0x1001u, 2009588u, scene.Trophies[0].Position, 0, 0, 0), 0.2f);
        var routeBefore = ctrl.GetSnapshot().CurrentRoute!;
        Assert.Equal([0], routeBefore.TrophyOrder);
        Vector3 firstPrefixWp = routeBefore.Segments[0].Waypoints[0];

        // Discover T1 (saves < 3.0s)
        ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot(0x1002u, 2009588u, scene.Trophies[1].Position, 0, 0, 0), 0.3f);
        var snapLocked = ctrl.GetSnapshot();
        Assert.NotNull(snapLocked.CurrentRoute);
        Assert.True(snapLocked.CurrentRoute!.GoalReachable);
        Assert.Equal([0, 1], snapLocked.CurrentRoute.TrophyOrder);
        Assert.Contains("[hlock]", snapLocked.StatusNote);
        Assert.True(Vector3.Distance(firstPrefixWp, snapLocked.CurrentRoute.Segments[0].Waypoints[0]) < 0.05f);

        // ForceReplan() immediately unlocks Horizon Lock and switches to global optimum [1, 0]
        ctrl.ForceReplan();
        var snapForced = ctrl.GetSnapshot();
        Assert.Equal([1, 0], snapForced.CurrentRoute!.TrophyOrder);
    }

    [Fact]
    public void Phase4_HorizonLock_Async_KeepsTNext_And_DefersSwapUntilUnlocked()
    {
        var scene = BuildFlatHorizonScene(
            start: new Vector3(0f, 0f, 0f),
            t0: new Vector3(0f, 0f, 12f),
            t1: new Vector3(-6f, 0f, 2f),
            goal: new Vector3(0f, 0f, 20f));
        var ctx = ZeroBakeCourseContext.Build(scene);

        var ctrl = new LiveCourseController(repository: null)
        {
            UseAsyncBackgroundReplan = true,
            EnableHorizonLock = true,
            HorizonLockOverrideSavingSec = 3.0f
        };
        ctrl.EnterTerritory(792u, 0f);
        ctrl.AttachZeroBakeContext(ctx, "hl-async", confident: true);
        ctrl.UpdatePlayer(MakeGroundedPlayer(scene.StartPosition, 0.1f));

        // Discover T0
        ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot(0x2001u, 2009588u, scene.Trophies[0].Position, 0, 0, 0), 0.2f);
        Assert.True(WaitUntil(() =>
        {
            ctrl.UpdatePlayer(MakeGroundedPlayer(scene.StartPosition, 0.25f));
            return ctrl.GetSnapshot().CurrentRoute?.TrophyOrder.SequenceEqual([0]) == true;
        }), "Expected async solve to adopt [0].");

        int replansBeforeT1 = ctrl.GetSnapshot().ReplanCount;

        // Discover T1 while committed: background solve starts immediately, but route swap MUST be deferred
        ctrl.DeferReplanForCommittedManeuver = true;
        ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot(0x2002u, 2009588u, scene.Trophies[1].Position, 0, 0, 0), 0.3f);
        Thread.Sleep(250);
        ctrl.UpdatePlayer(MakeGroundedPlayer(scene.StartPosition, 0.55f));
        Assert.Equal(replansBeforeT1, ctrl.GetSnapshot().ReplanCount);
        Assert.Equal([0], ctrl.GetSnapshot().CurrentRoute!.TrophyOrder);

        // Release committed maneuver lock: queued [hlock] result applies cleanly keeping T0 first
        ctrl.DeferReplanForCommittedManeuver = false;
        Assert.True(WaitUntil(() =>
        {
            ctrl.UpdatePlayer(MakeGroundedPlayer(scene.StartPosition, 0.65f));
            return ctrl.GetSnapshot().ReplanCount > replansBeforeT1;
        }), "Expected deferred async horizon-lock replan to apply once released.");

        var snapAfter = ctrl.GetSnapshot();
        Assert.Equal([0, 1], snapAfter.CurrentRoute!.TrophyOrder);
        Assert.Contains("[hlock]", snapAfter.StatusNote);
    }

    [Fact]
    public void Phase4_HorizonLock_Overrides_WhenSavingAtLeast3Sec()
    {
        // Start(0,0,0), T0(0,0,22), T1(-12,0,0), Goal(0,0,30)
        // [0, 1]: 22 + 25.06 + 32.31 = 79.37y (11.02s at 7.2 y/s)
        // [1, 0]: 12 + 25.06 + 8.00  = 45.06y (6.26s at 7.2 y/s)
        // Saving ~4.76s >= 3.0s => global optimum overrides Horizon Lock!
        var scene = BuildFlatHorizonScene(
            start: new Vector3(0f, 0f, 0f),
            t0: new Vector3(0f, 0f, 22f),
            t1: new Vector3(-12f, 0f, 0f),
            goal: new Vector3(0f, 0f, 30f));
        var ctx = ZeroBakeCourseContext.Build(scene);

        var ctrl = new LiveCourseController(repository: null)
        {
            UseAsyncBackgroundReplan = false,
            EnableHorizonLock = true,
            HorizonLockOverrideSavingSec = 3.0f
        };
        ctrl.EnterTerritory(792u, 0f);
        ctrl.AttachZeroBakeContext(ctx, "hl-override", confident: true);
        ctrl.UpdatePlayer(MakeGroundedPlayer(scene.StartPosition, 0.1f));

        ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot(0x3001u, 2009588u, scene.Trophies[0].Position, 0, 0, 0), 0.2f);
        Assert.Equal([0], ctrl.GetSnapshot().CurrentRoute!.TrophyOrder);

        ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot(0x3002u, 2009588u, scene.Trophies[1].Position, 0, 0, 0), 0.3f);
        var snap = ctrl.GetSnapshot();
        Assert.Equal([1, 0], snap.CurrentRoute!.TrophyOrder);
        Assert.Contains("[hlock-override", snap.StatusNote);
    }

    [Fact]
    public void Phase4_AutoPilot_IsManeuverCommitted_IncludesAlignRunway()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.5f, 2.5f, 0.0f, 4.0f, 0.0f, "Start");
        AddSlab(tris, -2.5f, 2.5f, 7.2f, 12.0f, 0.0f, "GoalPlat");
        var scene = new CourseScene
        {
            Name = "CommitState Test",
            TerritoryId = 792,
            VariantCode = "cs-test",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 10.5f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(5f, 5f, 14f),
            Collision = new CollisionMesh(tris)
        };
        var ctx = ZeroBakeCourseContext.Build(scene);

        var ctrl = new LiveCourseController(repository: null);
        ctrl.EnterTerritory(792u, 0f);
        ctrl.AttachZeroBakeContext(ctx, "cs-test", confident: true);
        var snap = ctrl.GetSnapshot();
        var jumpSeg = snap.CurrentRoute!.Segments.First(s => s.Kind == RouteSegmentKind.Jump && s.Maneuver != null);
        var m = jumpSeg.Maneuver!;
        Vector3 lip = m.LipOrigin != default ? m.LipOrigin : m.TakeoffPoint;
        Vector2 perp = new(MathF.Cos(m.HeadingRad), -MathF.Sin(m.HeadingRad));
        Vector3 farOnStart = new(m.RunwayStart.X + perp.X * 2.2f, m.RunwayStart.Y, m.RunwayStart.Z + perp.Y * 2.2f);
        Assert.True(Vector2.Distance(new Vector2(farOnStart.X, farOnStart.Z), new Vector2(lip.X, lip.Z)) > 2.0f);

        var ap = new LiveAutoPilotController
        {
            Options = new AutoPilotOptions(UseClosedLoopDriver: true, RequireLegacyMoveMode: false)
        };
        ap.StartContinuous();
        var singleJumpCourse = snap with
        {
            CurrentRoute = new PlannedRoute { GoalReachable = true, Segments = [jumpSeg] }
        };
        var outTick = ap.Tick(singleJumpCourse, MakeGroundedPlayer(farOnStart, 0.1f), 1f / 60f);
        Assert.Equal(AutoPilotSubState.AlignRunway, outTick.SubState);
        Assert.True(ap.IsManeuverCommitted, "Expected AlignRunway to mark IsManeuverCommitted = true.");
    }

    private static (LiveCourseStateSnapshot Course, PlannedRoute Route, JumpEdge Jump, CollisionMesh Mesh) BuildLandingCarryFixture(
        List<RouteSegment> tailSegments,
        IReadOnlyList<TrackedTrophySlot>? trophies = null,
        bool includeLandingFloor = true)
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.5f, 2.5f, 0.0f, 3.0f, 0.0f, "Start");
        if (includeLandingFloor)
            AddSlab(tris, -2.5f, 2.5f, 5.5f, 12.0f, 0.0f, "Land");
        var mesh = new CollisionMesh(tris);

        var jump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            StandDuringStartup = false,
            HeadingRad = 0f,
            RunwayStart = new Vector3(0f, 0f, 0.6f),
            TakeoffPoint = new Vector3(0f, 0f, 2.4f),
            LandingPoint = new Vector3(0f, 0f, 6.2f),
            LipOrigin = new Vector3(0f, 0f, 2.4f),
            TargetLiftoffSpeed = 7.2f,
            MinLiftoffSpeed = 6.2f,
            MaxLiftoffSpeed = 7.8f,
            LandMarginFront = 0.20f,
            LandMarginBack = 0.20f,
            SafeLateralHalfWidth = 0.22f,
            FlightTimeNom = 0.50f,
            PhysicalSeconds = 0.70f
        };

        var segs = new List<RouteSegment> { new() { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 0.7f } };
        segs.AddRange(tailSegments);
        var route = new PlannedRoute { GoalReachable = true, Segments = segs };

        var course = new LiveCourseStateSnapshot(
            Phase: LiveCoursePhase.Active,
            TerritoryId: 792u,
            MapName: "Belahdia",
            VariantCode: "carry-test",
            VariantConfident: true,
            VariantMatchError: 0f,
            ActiveProfile: MovementProfile.Jog,
            PacketTrackingActive: false,
            InLaunchFlight: false,
            SessionTimeSec: 1.0f,
            DiscoveredTrophyCount: trophies?.Count ?? 0,
            CollectedTrophyCount: 0,
            PacketConfirmedCount: 0,
            ReplanCount: 1,
            LastSolveMicroseconds: 0,
            MaxSolveMicroseconds: 0,
            RemainingEstimatedSeconds: 5f,
            CurrentSegmentIndex: 0,
            CurrentWaypointIndex: 0,
            StartPosition: new Vector3(0f, 0f, 0.6f),
            GoalPosition: new Vector3(0f, 0f, 11.0f),
            GoalObserved: true,
            HasMoonspore: false,
            MoonsporeRemainingSec: 0f,
            CurrentRoute: route,
            CurrentLegSpans: [],
            TrackedTrophies: trophies?.ToList() ?? [],
            GimmickClocks: [],
            NextManeuver: null,
            StatusNote: "carry-test");

        return (course, route, jump, mesh);
    }

    [Fact]
    public void Phase5_LandingMomentumCarry_LongWalk_UsesCruise_And_KeepsWaitAirborne()
    {
        var (course, route, jump, mesh) = BuildLandingCarryFixture(
        [
            new RouteSegment
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = [new Vector3(0f, 0f, 6.2f), new Vector3(0f, 0f, 9.0f), new Vector3(0f, 0f, 11.0f)],
                EstimatedSeconds = 0.7f
            }
        ]);

        var ap = new LiveAutoPilotController
        {
            LiveCollisionMesh = mesh,
            Options = new AutoPilotOptions(UseClosedLoopDriver: true, RequireLegacyMoveMode: false, EnableLandingMomentumCarry: true)
        };
        ap.StartContinuous();

        // Drive jump through launch into airborne
        var p0 = new LivePlayerSnapshot(0.0f, jump.RunwayStart, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);
        ap.Tick(course, p0, 1f / 60f);
        var pTakeoff = new LivePlayerSnapshot(0.2f, jump.TakeoffPoint, 0f, new Vector3(0f, 0f, 7.2f), 7.2f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);
        ap.Tick(course, pTakeoff, 1f / 60f);
        var pAir = new LivePlayerSnapshot(0.4f, new Vector3(0f, 1.0f, 4.3f), 0f, new Vector3(0f, 0f, 7.2f), 7.2f, false, false, true, false, false, 0f, false, false, JumpState.Ascending);
        ap.Tick(course, pAir, 1f / 60f);

        // Touchdown Landing frame: long walk ahead -> carry outputs cruise (Jog), keeps WaitAirborne & segIdx=0
        var pLand = new LivePlayerSnapshot(0.7f, new Vector3(0f, 0f, 6.2f), 0f, new Vector3(0f, -1f, 7.2f), 7.2f, false, false, true, false, false, 0f, false, false, JumpState.Landing);
        var carryOut = ap.Tick(course, pLand, 1f / 60f);
        Assert.Equal(AutoPilotSubState.WaitAirborne, carryOut.SubState);
        Assert.Equal(0, carryOut.ActiveSegmentIndex);
        Assert.Equal(SpeedMode.Jog, carryOut.DesiredSpeed);
        Assert.True(carryOut.DesiredDirXZ.Y > 0.99f);
        Assert.Contains("landing-carry", carryOut.StatusText);

        // With EnableLandingMomentumCarry disabled, driver's Stand output is preserved
        var apDisabled = new LiveAutoPilotController
        {
            LiveCollisionMesh = mesh,
            Options = new AutoPilotOptions(UseClosedLoopDriver: true, RequireLegacyMoveMode: false, EnableLandingMomentumCarry: false)
        };
        apDisabled.StartContinuous();
        apDisabled.Tick(course, p0, 1f / 60f);
        apDisabled.Tick(course, pTakeoff, 1f / 60f);
        apDisabled.Tick(course, pAir, 1f / 60f);
        var standOut = apDisabled.Tick(course, pLand, 1f / 60f);
        Assert.Equal(AutoPilotSubState.WaitAirborne, standOut.SubState);
        Assert.Equal(SpeedMode.Stand, standOut.DesiredSpeed);
    }

    [Fact]
    public void Phase5_LandingMomentumCarry_ShortWalkAndJumpNext_UseWalk()
    {
        // Short walk (remaining <= 0.95y) -> SpeedMode.Walk
        var (shortCourse, shortRoute, jump, mesh) = BuildLandingCarryFixture(
        [
            new RouteSegment
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = [new Vector3(0f, 0f, 6.2f), new Vector3(0f, 0f, 7.0f)],
                EstimatedSeconds = 0.2f
            }
        ]);
        var ap = new LiveAutoPilotController { LiveCollisionMesh = mesh };
        var contract = jump.ToContract();
        var pLand = new LivePlayerSnapshot(0.7f, new Vector3(0f, 0f, 6.2f), 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Landing);
        Assert.True(ap.TryGetLandingMomentumCarryCommand(shortCourse, shortRoute, 1, in contract, pLand, SpeedMode.Jog, out Vector2 shortDir, out SpeedMode shortMode));
        Assert.Equal(SpeedMode.Walk, shortMode);
        Assert.True(shortDir.Y > 0.99f);

        // Upcoming Jump maneuver -> SpeedMode.Walk
        var nextJump = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 8.5f),
            TakeoffPoint = new Vector3(0f, 0f, 9.5f),
            LandingPoint = new Vector3(0f, 0f, 12.0f)
        };
        var (jumpCourse, jumpRoute, _, _) = BuildLandingCarryFixture(
        [
            new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = nextJump, EstimatedSeconds = 0.6f }
        ]);
        Assert.True(ap.TryGetLandingMomentumCarryCommand(jumpCourse, jumpRoute, 1, in contract, pLand, SpeedMode.Jog, out Vector2 jumpDir, out SpeedMode jumpMode));
        Assert.Equal(SpeedMode.Walk, jumpMode);
        Assert.True(jumpDir.Y > 0.99f);
    }

    [Fact]
    public void Phase5_LandingMomentumCarry_SuppressedOnTrophy_OutOfEnvelope_Or_MissingFloor()
    {
        var longWalk = new List<RouteSegment>
        {
            new()
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = [new Vector3(0f, 0f, 6.2f), new Vector3(0f, 0f, 10.5f)],
                EstimatedSeconds = 0.6f
            }
        };

        // 1) Uncollected trophy within 0.95y -> rejected
        var closeTrophy = new TrackedTrophySlot(
            0x9001u, 2009588u, "Copper", 0, new Vector3(0f, 0f, 6.9f), 1, true, false, false, null, 0f, null, 0f);
        var (trophyCourse, trophyRoute, jump, mesh) = BuildLandingCarryFixture(longWalk, [closeTrophy]);
        var ap = new LiveAutoPilotController { LiveCollisionMesh = mesh };
        var contract = jump.ToContract();
        var pLand = new LivePlayerSnapshot(0.7f, new Vector3(0f, 0f, 6.2f), 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Landing);
        Assert.False(ap.TryGetLandingMomentumCarryCommand(trophyCourse, trophyRoute, 1, in contract, pLand, SpeedMode.Jog, out _, out _));

        // 2) Landing error outside envelope -> rejected
        var (envCourse, envRoute, _, _) = BuildLandingCarryFixture(longWalk);
        var pFar = pLand with { Position = new Vector3(0f, 0f, 7.5f) };
        Assert.False(ap.TryGetLandingMomentumCarryCommand(envCourse, envRoute, 1, in contract, pFar, SpeedMode.Jog, out _, out _));

        // 3) Missing walkable floor ahead -> rejected
        var (voidCourse, voidRoute, _, voidMesh) = BuildLandingCarryFixture(longWalk, includeLandingFloor: false);
        var apVoid = new LiveAutoPilotController { LiveCollisionMesh = voidMesh };
        Assert.False(apVoid.TryGetLandingMomentumCarryCommand(voidCourse, voidRoute, 1, in contract, pLand, SpeedMode.Jog, out _, out _));
    }
}
