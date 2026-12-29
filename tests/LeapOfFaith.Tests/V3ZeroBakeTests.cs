using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class V3ZeroBakeTests
{
    private static void AddSlab(List<CollisionTriangle> tris, float minX, float maxX, float minZ, float maxZ, float y, string tag = "Slab")
    {
        var box = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(minX, y - 0.8f, minZ), new Vector3(maxX, y, maxZ));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, tris);
    }

    [Fact]
    public void V3_ZeroBake_DualRegime_RoutesPureRunViaSteppingStone_AndJogDirectShortcut()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.5f, 2.5f, 0.0f, 4.0f, 0.0f, "Start");
        AddSlab(tris, 3.0f, 6.0f, 4.8f, 8.2f, 0.0f, "RunStone");
        AddSlab(tris, -2.5f, 2.5f, 9.0f, 14.0f, 0.0f, "GoalPlat");

        var scene = new CourseScene
        {
            Name = "Synthetic DS29 ZeroBake",
            TerritoryId = 792,
            VariantCode = "2-2-syn",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 0f, 13.0f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", new Vector3(0f, 0f, 10.6f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(9f, 5f, 16f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);

        var pureRun = new PlayerSpeedTimeline(false, false, 0f, false, 60f, AllowAutonomousSprint: false);
        var runRes = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0], in pureRun);
        Assert.True(runRes.Route.GoalReachable, "Pure Run 6.0 must reach Goal via stepping stone.");
        Assert.True(runRes.Route.Segments.FindAll(s => s.Kind == RouteSegmentKind.Jump).Count >= 2);

        var jogReady = new PlayerSpeedTimeline(true, false, 0f, true, 0f, AllowAutonomousSprint: true);
        var jogRes = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0], in jogReady);
        Assert.True(jogRes.Route.GoalReachable, "Jog 7.2 must reach Goal via direct shortcut.");
        Assert.True(jogRes.Route.TotalEstimatedSeconds < runRes.Route.TotalEstimatedSeconds);
    }

    [Fact]
    public void V3_ZeroBake_CalibratedDropOff_Rejects100OnlyGap_Accepts075SafeGap()
    {
        // High ledge Y=10.0, Z<=1.0. Drop time to Y=0.0 is sqrt(2*10/30) = 0.8165s.
        // At Jog 7.2: 1.0x travels 5.88y (reaches Z=6.88), while real 0.75x travels 4.41y (reaches Z=5.41).
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.5f, 2.5f, -3.0f, 1.0f, 10.0f, "High");
        AddSlab(tris, -2.5f, 2.5f, 6.2f, 9.0f, 0.0f, "TooFarFor075");

        var sceneFar = new CourseScene
        {
            Name = "DropOff 075 Reject",
            TerritoryId = 1098,
            VariantCode = "drop-far",
            StartPosition = new Vector3(0f, 10f, -1.5f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 7.6f), Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -3f, -4f),
            ActiveBoundsMax = new Vector3(4f, 12f, 11f),
            Collision = new CollisionMesh(tris)
        };

        var ctxFar = ZeroBakeCourseContext.Build(sceneFar);
        var jog = new PlayerSpeedTimeline(true, false, 0f, false, 60f, AllowAutonomousSprint: false);
        var farDrops = ctxFar.Portals.FindAll(p => p.Kind == ZeroBakePortalKind.DropOff && p.RequiredGroundSpeed <= 7.4f);
        foreach (var p in farDrops)
        {
            Assert.False(OnlineJumpSynthesizerV3.TrySynthesizeVerifiedManeuver(
                ctxFar, p, MovementProfile.Jog, false, false, false, out _));
        }
        _ = jog;

        // Safe ledge starting at Z=3.8..6.2 (centered at 5.0, well inside 0.75x travel 4.41y!)
        var trisSafe = new List<CollisionTriangle>();
        AddSlab(trisSafe, -2.5f, 2.5f, -3.0f, 1.0f, 10.0f, "High");
        AddSlab(trisSafe, -2.5f, 2.5f, 3.6f, 6.8f, 0.0f, "Safe075");
        var sceneSafe = new CourseScene
        {
            Name = "DropOff 075 Accept",
            TerritoryId = 1098,
            VariantCode = "drop-safe",
            StartPosition = new Vector3(0f, 10f, -1.5f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 5.2f), Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -3f, -4f),
            ActiveBoundsMax = new Vector3(4f, 12f, 9f),
            Collision = new CollisionMesh(trisSafe)
        };
        var ctxSafe = ZeroBakeCourseContext.Build(sceneSafe);
        var safeRes = ZeroBakeTourSolver.Solve(ctxSafe, sceneSafe.StartPosition, [], in jog);
        Assert.True(safeRes.Route.GoalReachable, "Expected 0.75x-safe DropOff route to succeed.");
    }

    [Fact]
    public void V3_VariantStageProbeCatalog_DisambiguatesWithZeroVisibleTrophies()
    {
        var trisA = new List<CollisionTriangle>();
        AddSlab(trisA, -5f, 5f, -5f, 5f, 0f, "Base");
        AddSlab(trisA, 8f, 12f, -2f, 2f, 0f, "OnlyA");

        var trisB = new List<CollisionTriangle>();
        AddSlab(trisB, -5f, 5f, -5f, 5f, 0f, "Base");
        AddSlab(trisB, 8f, 12f, 6f, 10f, 0f, "OnlyB");

        CourseScene Make(string vc, List<CollisionTriangle> t) => new()
        {
            Name = vc,
            TerritoryId = 1098,
            VariantCode = vc,
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 4f), Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-8f, -2f, -8f),
            ActiveBoundsMax = new Vector3(15f, 4f, 15f),
            Collision = new CollisionMesh(t)
        };

        var scA = Make("1-1", trisA);
        var scB = Make("1-2", trisB);
        var table = VariantStageProbeCatalog.BuildTerritoryTable(1098, "sylphstep", [scA, scB], maxProbeDistXZ: 30f, maxProbes: 8);
        var catalog = new VariantStageProbeCatalog { Territories = [table] };

        var matchB = catalog.DisambiguateVariant(1098, [], origin =>
        {
            bool hit = scB.Collision.RaycastDown(origin.X, origin.Y, origin.Z, VariantStageProbeCatalog.ProbeMaxDistY, out RaycastHit rh, walkableOnly: true);
            return (hit, hit ? rh.Point.Y : 0f);
        });

        Assert.NotNull(matchB);
        Assert.Equal("1-2", matchB!.VariantCode);
        Assert.True(matchB.IsConfident);
    }

    [Fact]
    public void V3_ApproachUpdraft_Hysteresis_EliminatesOscillation()
    {
        var padPos = new Vector3(10f, 0f, 10f);
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Updraft,
                    Waypoints = [padPos, new Vector3(10f, 12f, 22f)],
                    Maneuver = new JumpEdge { Kind = JumpEdgeKind.Updraft, RunwayStart = padPos, TakeoffPoint = padPos, LandingPoint = new Vector3(10f, 12f, 22f) },
                    EstimatedSeconds = 2.0f
                }
            ]
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "1-1", true, 0f, MovementProfile.Jog,
            true, false, 1f, 0, 0, 0, 1, 50, 50, 10f, 0, 0,
            Vector3.Zero, new Vector3(10f, 12f, 22f), true, false, 0f,
            route, [], [], [], null, "Hysteresis");

        static LivePlayerSnapshot Pl(float t, Vector3 p) => new(
            t, p, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();

        // Enter Stand at <= 0.45y
        var o1 = ap.Tick(course, Pl(1.0f, new Vector3(10.42f, 0f, 10f)), 1f / 60f);
        Assert.Equal(SpeedMode.Stand, o1.DesiredSpeed);

        // Hold Stand at 0.70y (<= 0.80y hysteresis band)
        var o2 = ap.Tick(course, Pl(1.02f, new Vector3(10.70f, 0f, 10f)), 1f / 60f);
        Assert.Equal(SpeedMode.Stand, o2.DesiredSpeed);

        // Resume approach outside 0.80y
        var o3 = ap.Tick(course, Pl(1.04f, new Vector3(10.85f, 0f, 10f)), 1f / 60f);
        Assert.NotEqual(SpeedMode.Stand, o3.DesiredSpeed);
    }

    [Fact]
    public void V3_FastTrophyDwell_CruisesAt085y_StopsImmediatelyAt035y()
    {
        var trophyPos = new Vector3(0f, 0f, 0f);
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new(-2f, 0f, 0f), new(2f, 0f, 0f)], EstimatedSeconds = 0.5f }
            ]
        };
        var trophies = new List<TrackedTrophySlot>
        {
            new(0x40000100u, 2009588u, "Gold", 0, trophyPos, 1, true, false, false, 0, 1f, null, 0f)
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 792u, "Belahdia", "1-1", true, 0f, MovementProfile.Jog,
            true, false, 1f, 1, 0, 0, 1, 50, 50, 5f, 0, 0,
            Vector3.Zero, new Vector3(5f, 0f, 0f), true, false, 0f,
            route, [], trophies, [], null, "Dwell");

        static LivePlayerSnapshot Pl(float t, Vector3 p) => new(
            t, p, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);

        var ap = new LiveAutoPilotController();
        ap.Options = ap.Options with { WaitForTrophyAck = true };
        ap.StartContinuous();

        // At 0.85y away on flat ground: MUST NOT trigger premature Walk crawl
        var oFar = ap.Tick(course, Pl(1.0f, new Vector3(-0.85f, 0f, 0f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.Walking, oFar.SubState);

        // At 0.35y away (inside 0.42y dwell entry, outside 0.24y stand radius): gentle Walk step inward
        var oApproach = ap.Tick(course, Pl(1.1f, new Vector3(-0.35f, 0f, 0f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, oApproach.SubState);
        Assert.Equal(SpeedMode.Walk, oApproach.DesiredSpeed);

        // At 0.20y away (inside 0.24y calibrated retail TX466 p1 pickup radius): immediate Stand flush
        var oClose = ap.Tick(course, Pl(1.15f, new Vector3(-0.20f, 0f, 0f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, oClose.SubState);
        Assert.Equal(SpeedMode.Stand, oClose.DesiredSpeed);
    }

    [Fact]
    public void V3_LiveCourseController_CachelessZeroBake_HorizonLock_And_RespawnBlacklist()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.5f, 2.5f, 0.0f, 4.0f, 0.0f, "Start");
        AddSlab(tris, -2.5f, 2.5f, 7.2f, 12.0f, 0.0f, "Mid");
        AddSlab(tris, -2.5f, 2.5f, 14.5f, 20.0f, 0.0f, "GoalPlat");
        var scene = new CourseScene
        {
            Name = "ZeroBake LiveCtrl",
            TerritoryId = 792,
            VariantCode = "1-1-lc",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 18.0f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", new Vector3(0f, 0f, 9.5f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1", new Vector3(0.5f, 0f, 15.8f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(5f, 5f, 22f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var ctrl = new LiveCourseController(repository: null);
        ctrl.EnterTerritory(792u, 0f);
        Assert.Equal(LiveCoursePhase.WaitingForTrophies, ctrl.Phase);

        // Attach Zero-Bake context without any .bin repository
        ctrl.AttachZeroBakeContext(ctx, "1-1-lc", confident: true);
        Assert.True(ctrl.HasZeroBakeContext);
        Assert.Equal(LiveCoursePhase.Active, ctrl.Phase);
        int replansAfterAttach = ctrl.GetSnapshot().ReplanCount;
        Assert.NotNull(ctrl.GetSnapshot().CurrentRoute);
        Assert.True(ctrl.GetSnapshot().CurrentRoute!.GoalReachable);

        // Horizon Lock: discovery while committed MUST defer replan until released
        ctrl.DeferReplanForCommittedManeuver = true;
        ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot(0x4001u, 2009588u, scene.Trophies[0].Position, 0, 0, 0), 1.0f);
        Assert.Equal(replansAfterAttach, ctrl.GetSnapshot().ReplanCount);

        ctrl.DeferReplanForCommittedManeuver = false;
        ctrl.UpdatePlayer(new LivePlayerSnapshot(1.05f, scene.StartPosition, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded));
        Assert.True(ctrl.GetSnapshot().ReplanCount > replansAfterAttach);

        // Respawn failure blacklisting: simulate being on a Jump segment then respawning back to Start
        var route = ctrl.GetSnapshot().CurrentRoute!;
        int jumpSegIdx = route.Segments.FindIndex(s => s.Kind == RouteSegmentKind.Jump && s.Maneuver != null);
        Assert.True(jumpSegIdx >= 0);
        // Move to a segment index > 2 if available, otherwise test via SyncProgressFromAutoPilot + ControlRestored at Start
        ctrl.SyncProgressFromAutoPilot(jumpSegIdx, 0);
        ctrl.OnParsedRxEvent(new ParsedRxSelfEvent(
            RxSelfEventKind.LaunchPadState, default, default,
            new LaunchPadStateEvent(LaunchPadSyncKind.LaunchArcStarted, 0, 1, 0), default), 2.0f);
        ctrl.UpdatePlayer(new LivePlayerSnapshot(2.5f, scene.StartPosition, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded));
        ctrl.OnParsedRxEvent(new ParsedRxSelfEvent(
            RxSelfEventKind.LaunchPadState, default, default,
            new LaunchPadStateEvent(LaunchPadSyncKind.ControlRestored, 0, 0, 0), default), 2.6f);

        Assert.True(ctrl.FailedManeuvers.Count >= 1, "Expected respawn back to Start after a jump maneuver to blacklist that maneuver.");
    }

    [Fact]
    public void V3_SurfaceGraph_CapsuleSeamBridge_MergesAbuttingSeam_KeepsOpenVoidSeparate()
    {
        var opts = new SurfaceBuildOptions(
            GridStep: 0.30f,
            AnchorMinSpacing: 0.72f,
            HeadroomHeight: 1.55f);

        // 1) Abutting seam: two walkable slabs at Y=0 with a 0.45y gap bridged by a non-walkable sloped ridge
        //    (Normal.Y < 0.72 so initial BFS keeps them separate, while 4-sphere capsule walks across cleanly).
        var seamTris = new List<CollisionTriangle>();
        AddSlab(seamTris, -2.0f, 2.0f, 0.0f, 2.0f, 0.0f, "Left");
        AddSlab(seamTris, -2.0f, 2.0f, 2.45f, 4.45f, 0.0f, "Right");
        // Continuous solid bridge strip slightly below Y=0 with tilted normals (< 0.72) across the 0.45y seam.
        float bx0 = -2.0f, bx1 = 2.0f, bz0 = 1.95f, bz1 = 2.50f, bMidZ = 2.225f;
        float yEdge = -0.18f, yPeak = -0.02f;
        var a0 = new Vector3(bx0, yEdge, bz0);
        var a1 = new Vector3(bx1, yEdge, bz0);
        var m0 = new Vector3(bx0, yPeak, bMidZ);
        var m1 = new Vector3(bx1, yPeak, bMidZ);
        var c0 = new Vector3(bx0, yEdge, bz1);
        var c1 = new Vector3(bx1, yEdge, bz1);
        // Slightly tilted slopes: rise=0.16, run=0.275 => Normal.Y ~ 0.86 (make steeper? use rise=0.28, run=0.22 => Normal.Y ~ 0.62)
        // Better: steep underside-like ridge at peak -0.02, edge -0.30 => rise=0.28, run=0.275 => Normal.Y ~ 0.70 < 0.72!
        a0.Y = -0.30f; a1.Y = -0.30f; c0.Y = -0.30f; c1.Y = -0.30f;
        seamTris.Add(new CollisionTriangle(a0, m0, m1, ColliderMaterialFlags.None, "SeamBridge"));
        seamTris.Add(new CollisionTriangle(a0, m1, a1, ColliderMaterialFlags.None, "SeamBridge"));
        seamTris.Add(new CollisionTriangle(m0, c0, c1, ColliderMaterialFlags.None, "SeamBridge"));
        seamTris.Add(new CollisionTriangle(m0, c1, m1, ColliderMaterialFlags.None, "SeamBridge"));

        var seamScene = new CourseScene
        {
            Name = "SeamBridge Merge",
            TerritoryId = 1098,
            VariantCode = "seam-merge",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 3.5f), Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -3f, -2f),
            ActiveBoundsMax = new Vector3(4f, 4f, 6f),
            Collision = new CollisionMesh(seamTris)
        };
        var seamGraph = SurfaceGraphBuilder.Build(seamScene, opts);
        int seamLeft = seamGraph.FindNearestNode(new Vector3(0f, 0f, 1.0f), 1.0f, 1.0f);
        int seamRight = seamGraph.FindNearestNode(new Vector3(0f, 0f, 3.5f), 1.0f, 1.0f);
        Assert.True(seamLeft >= 0 && seamRight >= 0);
        Assert.Equal(seamGraph.Nodes[seamLeft].PlatformId, seamGraph.Nodes[seamRight].PlatformId);

        // 2) Open void: exact same two walkable slabs with a 0.45y open abyss gap MUST remain 2 separate platforms.
        var voidTris = new List<CollisionTriangle>();
        AddSlab(voidTris, -2.0f, 2.0f, 0.0f, 2.0f, 0.0f, "Left");
        AddSlab(voidTris, -2.0f, 2.0f, 2.45f, 4.45f, 0.0f, "Right");
        var voidScene = new CourseScene
        {
            Name = "OpenVoid Separate",
            TerritoryId = 1098,
            VariantCode = "seam-void",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 3.5f), Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -3f, -2f),
            ActiveBoundsMax = new Vector3(4f, 4f, 6f),
            Collision = new CollisionMesh(voidTris)
        };
        var voidGraph = SurfaceGraphBuilder.Build(voidScene, opts);
        int voidLeft = voidGraph.FindNearestNode(new Vector3(0f, 0f, 1.0f), 1.0f, 1.0f);
        int voidRight = voidGraph.FindNearestNode(new Vector3(0f, 0f, 3.5f), 1.0f, 1.0f);
        Assert.True(voidLeft >= 0 && voidRight >= 0);
        Assert.NotEqual(voidGraph.Nodes[voidLeft].PlatformId, voidGraph.Nodes[voidRight].PlatformId);
    }

    [Fact]
    public void V3_ZeroBakePortalGraph_IntraPlatformWalkDist_IsYardScaledAndSymmetric()
    {
        var tris = new List<CollisionTriangle>();
        // U-shaped continuous platform (> 25 nodes, enters WalkDistPlatforms)
        AddSlab(tris, -3.0f, -1.0f, 0.0f, 6.0f, 0.0f, "LeftArm");
        AddSlab(tris, -3.0f, 3.0f, 0.0f, 1.5f, 0.0f, "BaseBar");
        AddSlab(tris, 1.0f, 3.0f, 0.0f, 6.0f, 0.0f, "RightArm");

        var posA = new Vector3(-2.0f, 0f, 5.2f);
        var posB = new Vector3(2.0f, 0f, 5.2f);
        var scene = new CourseScene
        {
            Name = "U-Shape IntraDist",
            TerritoryId = 1098,
            VariantCode = "u-dist",
            StartPosition = posA,
            Goal = new CourseMarker(1, "G", posB, Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(5f, 4f, 8f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        int nodeA = ctx.Surface.FindNearestNode(posA, 1.0f, 1.0f);
        int nodeB = ctx.Surface.FindNearestNode(posB, 1.0f, 1.0f);
        Assert.True(nodeA >= 0 && nodeB >= 0);
        int pidA = ctx.Surface.Nodes[nodeA].PlatformId;
        Assert.Equal(pidA, ctx.Surface.Nodes[nodeB].PlatformId);
        Assert.Contains(pidA, ctx.WalkDistPlatforms);

        float euclid = MathF.Sqrt((posA.X - posB.X) * (posA.X - posB.X) + (posA.Z - posB.Z) * (posA.Z - posB.Z));
        float trueYardsApprox = 12.9f;
        float dAB = ctx.GetIntraPlatformWalkDist(nodeA, nodeB, posA, posB);
        float dBA = ctx.GetIntraPlatformWalkDist(nodeB, nodeA, posB, posA);

        Assert.True(MathF.Abs(dAB - dBA) <= 0.05f, $"Expected symmetric distance, got dAB={dAB:F3}, dBA={dBA:F3}");
        Assert.True(dAB > euclid * 1.4f, $"Expected yard-scaled detour > {euclid * 1.4f:F2}y (got {dAB:F3}y; old 7.2x bug returned seconds).");
        Assert.True(dAB < trueYardsApprox * 1.35f, $"Expected yard-scaled detour < {trueYardsApprox * 1.35f:F2}y, got {dAB:F3}y.");
    }

    [Fact]
    public void V3_ZeroBakePortalGraph_PreservesRunTierPortalBesideFasterJogPortal()
    {
        // Two connected landing heights in the same (ToPid, FromZone, DirSector) bucket:
        // - Lower edge at Z=5.5, Y=0.0 (dXZ=3.5, reqV <= 5.85 => PortalSpeedTier.Run)
        // - Higher step at Z=6.6, Y=0.42 (dXZ=4.6, shorter flight time => lower score, PortalSpeedTier.Jog)
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -1.5f, 1.5f, 0.0f, 2.0f, 0.0f, "Takeoff");
        AddSlab(tris, -1.5f, 1.5f, 5.5f, 6.55f, 0.0f, "LandRun");
        AddSlab(tris, -1.5f, 1.5f, 6.5f, 9.5f, 0.42f, "LandJog");

        var scene = new CourseScene
        {
            Name = "RunAndJog Bucket",
            TerritoryId = 792,
            VariantCode = "run-jog-tier",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0.42f, 8.2f), Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -3f, -2f),
            ActiveBoundsMax = new Vector3(4f, 5f, 12f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        int fromPid = ctx.Surface.Nodes[ctx.Surface.FindNearestNode(new Vector3(0f, 0f, 1.0f), 1.0f, 1.0f)].PlatformId;
        int toPid = ctx.Surface.Nodes[ctx.Surface.FindNearestNode(new Vector3(0f, 0.42f, 8.2f), 1.0f, 1.0f)].PlatformId;
        Assert.NotEqual(fromPid, toPid);

        var jumpPortals = ctx.GetOutgoing(fromPid).Where(p => p.ToPlatformId == toPid && p.Kind == ZeroBakePortalKind.Jump).ToList();
        Assert.Contains(jumpPortals, p => p.SpeedTier == PortalSpeedTier.Run);
        Assert.Contains(jumpPortals, p => p.SpeedTier == PortalSpeedTier.Jog);
    }

    [Fact]
    public void V3_LiveAutoPilot_EmptyRouteSegments_DoesNotThrowOnTick()
    {
        var emptyRoute = new PlannedRoute
        {
            GoalReachable = false,
            Segments = []
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "1-2", true, 0f, MovementProfile.Jog,
            true, false, 1f, 0, 0, 0, 1, 50, 50, 10f, 0, 0,
            Vector3.Zero, new Vector3(10f, 0f, 10f), true, false, 0f,
            emptyRoute, [], [], [], null, "EmptyRoute");
        var player = new LivePlayerSnapshot(
            1.0f, Vector3.Zero, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        var ex = Record.Exception(() => ap.Tick(course, player, 1f / 60f));
        Assert.Null(ex);
    }

    [Fact]
    public void V3_ZeroBakeTourSolver_CornerCutting_StraightensLShapeAndProtectsCliffCorner()
    {
        var jog = new PlayerSpeedTimeline(true, false, 0f, false, 60f, AllowAutonomousSprint: false);

        // 1) Wide flat slab: diagonal walk should be strictly shorter than Manhattan L-legs (16.0y) with minimal waypoints.
        var flatTris = new List<CollisionTriangle>();
        AddSlab(flatTris, 0f, 10f, 0f, 10f, 0f, "WideFlat");
        var flatScene = new CourseScene
        {
            Name = "WideFlat Diagonal",
            TerritoryId = 1098,
            VariantCode = "flat-diag",
            StartPosition = new Vector3(1f, 0f, 1f),
            Goal = new CourseMarker(1, "G", new Vector3(9f, 0f, 9f), new Vector3(0.8f, 2f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-2f, -3f, -2f),
            ActiveBoundsMax = new Vector3(12f, 4f, 12f),
            Collision = new CollisionMesh(flatTris)
        };
        var flatCtx = ZeroBakeCourseContext.Build(flatScene);
        var flatRes = ZeroBakeTourSolver.Solve(flatCtx, flatScene.StartPosition, [], in jog);
        Assert.True(flatRes.Route.GoalReachable);
        var flatWalks = flatRes.Route.Segments.FindAll(s => s.Kind == RouteSegmentKind.Walk);
        Assert.NotEmpty(flatWalks);
        float flatLen = 0f;
        int flatWps = 0;
        foreach (var w in flatWalks)
        {
            flatWps += w.Waypoints.Count;
            for (int i = 1; i < w.Waypoints.Count; i++)
            {
                float dx = w.Waypoints[i].X - w.Waypoints[i - 1].X;
                float dz = w.Waypoints[i].Z - w.Waypoints[i - 1].Z;
                flatLen += MathF.Sqrt(dx * dx + dz * dz);
            }
        }
        Assert.True(flatWps <= 3, $"Expected straightened diagonal walk (<=3 waypoints), got {flatWps}.");
        Assert.True(flatLen < 12.5f, $"Expected diagonal length < 12.5y (shorter than 16y Manhattan), got {flatLen:F2}y.");

        // 2) Sharp L-shaped slab with open abyss inside corner: NO walk chord may cut across the void.
        var lTris = new List<CollisionTriangle>();
        AddSlab(lTris, 0f, 2f, 0f, 10f, 0f, "LegZ");
        AddSlab(lTris, 0f, 10f, 8f, 10f, 0f, "LegX");
        var lScene = new CourseScene
        {
            Name = "SharpL CliffProtect",
            TerritoryId = 1098,
            VariantCode = "l-cliff",
            StartPosition = new Vector3(1f, 0f, 1f),
            Goal = new CourseMarker(1, "G", new Vector3(9f, 0f, 9f), new Vector3(0.8f, 2f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-2f, -3f, -2f),
            ActiveBoundsMax = new Vector3(12f, 4f, 12f),
            Collision = new CollisionMesh(lTris)
        };
        var lCtx = ZeroBakeCourseContext.Build(lScene);
        var lRes = ZeroBakeTourSolver.Solve(lCtx, lScene.StartPosition, [], in jog);
        Assert.True(lRes.Route.GoalReachable);
        foreach (var w in lRes.Route.Segments.FindAll(s => s.Kind == RouteSegmentKind.Walk))
        {
            for (int i = 1; i < w.Waypoints.Count; i++)
            {
                Vector3 p0 = w.Waypoints[i - 1];
                Vector3 p1 = w.Waypoints[i];
                float segLen = MathF.Sqrt((p1.X - p0.X) * (p1.X - p0.X) + (p1.Z - p0.Z) * (p1.Z - p0.Z));
                int samples = Math.Max(1, (int)MathF.Ceiling(segLen / 0.25f));
                for (int si = 0; si <= samples; si++)
                {
                    float t = si / (float)samples;
                    float px = p0.X + (p1.X - p0.X) * t;
                    float pz = p0.Z + (p1.Z - p0.Z) * t;
                    Assert.True(
                        lScene.Collision.RaycastDown(px, 1.0f, pz, 2.0f, out _, walkableOnly: true),
                        $"Walk chord cut over open void at ({px:F2}, {pz:F2}) on segment {p0:F2} -> {p1:F2}.");
                }
            }
        }
    }

    [Fact]
    public void V3_ZeroBakeTourSolver_PhysicsWalkShortcutting_StraightensSteppedRampWithoutGridSawtooth()
    {
        var jog = new PlayerSpeedTimeline(true, false, 0f, false, 60f, AllowAutonomousSprint: false);

        // Mirror Nym 3-2 Seg#41: low slab (Y=0.0) -> abutting +0.38y step (Y=0.38) across an 8.0y wide
        // diagonal plateau -> final +0.38y step (Y=0.76) to Goal.
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, 0f, 3f, 0f, 8f, 0.0f, "LowSlab");
        AddSlab(tris, 3f, 11f, 0f, 8f, 0.38f, "MidPlateau");
        AddSlab(tris, 11f, 14f, 0f, 8f, 0.76f, "TopSlab");

        var scene = new CourseScene
        {
            Name = "SteppedRamp Diagonal",
            TerritoryId = 899,
            VariantCode = "stepped-ramp",
            StartPosition = new Vector3(1.0f, 0.0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(13.0f, 0.76f, 7.0f), new Vector3(0.8f, 2f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-2f, -3f, -2f),
            ActiveBoundsMax = new Vector3(16f, 4f, 10f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var res = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [], in jog);
        Assert.True(res.Route.GoalReachable, "Expected GoalReachable=true across stepped diagonal platform.");

        var walks = res.Route.Segments.FindAll(s => s.Kind == RouteSegmentKind.Walk);
        Assert.NotEmpty(walks);

        int totalWalkWaypoints = 0;
        foreach (var w in walks)
            totalWalkWaypoints += w.Waypoints.Count;

        Assert.True(
            totalWalkWaypoints <= 6,
            $"Expected physics walk shortcutting to straighten stepped diagonal ramp (<=6 waypoints, no 0.30y grid sawtooth), got {totalWalkWaypoints}.");
    }

    [Fact]
    public void V3_ClosedLoopRouteCertifier_OneRunZeroFall_SurvivesPostDwellCliffOffset()
    {
        var jog = new PlayerSpeedTimeline(true, false, 0f, false, 60f, AllowAutonomousSprint: true);

        // Narrow stepped slab -> Trophy near turn -> gap jump -> sloped -0.60y downhill walk slab -> Goal.
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, 0.0f, 2.2f, 0.0f, 4.5f, 0.0f, "StartNarrow");
        AddSlab(tris, 0.0f, 2.2f, 4.5f, 7.5f, 0.35f, "TrophyStep");

        // Downhill slope from Y=0.35 at Z=10.5 to Y=-0.25 at Z=15.5 (-0.60y over 5.0y).
        var s00 = new Vector3(-0.5f, 0.35f, 10.5f);
        var s10 = new Vector3(3.0f, 0.35f, 10.5f);
        var s01 = new Vector3(-0.5f, -0.25f, 15.5f);
        var s11 = new Vector3(3.0f, -0.25f, 15.5f);
        tris.Add(new CollisionTriangle(s00, s01, s11, ColliderMaterialFlags.None, "DownhillSlope"));
        tris.Add(new CollisionTriangle(s00, s11, s10, ColliderMaterialFlags.None, "DownhillSlope"));

        // Flat goal landing cap abutting the bottom of the downhill slope.
        AddSlab(tris, -0.5f, 3.0f, 15.5f, 17.5f, -0.25f, "GoalCap");

        var scene = new CourseScene
        {
            Name = "ZeroFall PostDwell Downhill",
            TerritoryId = 899,
            VariantCode = "zerofall-postdwell",
            StartPosition = new Vector3(1.1f, 0.0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(1.1f, -0.25f, 16.5f), new Vector3(0.8f, 2f, 0.8f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(0, "T0", new Vector3(1.1f, 0.35f, 6.0f), new Vector3(0.8f, 2f, 0.8f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-3f, -4f, -2f),
            ActiveBoundsMax = new Vector3(5f, 5f, 20f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var res = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0], in jog);
        Assert.True(res.Route.GoalReachable, "Expected GoalReachable=true for post-dwell downhill test course.");

        Assert.True(
            ClosedLoopRouteCertifierV3.TryVerifyOneRun(ctx, res.Route, [0], MovementProfile.Jog, 1f / 60f, out var r60),
            $"Expected ClosedLoopRouteCertifierV3 pass, got Fault={r60.FaultKind} Seg={r60.FaultSegmentIndex} Note={r60.Note}.");
        Assert.Equal(1, r60.TrophiesCollected);

        var runner = new LiveRuntimeSimulationRunner();
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var (simRes, _) = runner.RunZeroBake(
            scene,
            ctx,
            [0],
            sim,
            profile: MovementProfile.Jog,
            simulatedTrophyAckDelaySec: 0.16f,
            allowAutonomousSprint: true);

        Assert.True(simRes.ReachedGoal, $"Expected ReachedGoal=true, got Status='{simRes.StopReason}'.");
        Assert.Equal(0, runner.LastRespawnCount);
        Assert.Equal(1, simRes.ReplanCount);
    }

    [Fact]
    public void V3_PinchedSteepCliffSliver_RequiresJumpInsteadOfWalk()
    {
        var opts = new SurfaceBuildOptions(
            GridStep: 0.30f,
            AnchorMinSpacing: 0.72f,
            HeadroomHeight: 1.55f,
            UseRealistic758Clearance: true);

        static void AddQuadUp(List<CollisionTriangle> tris, Vector3 p00, Vector3 p10, Vector3 p01, Vector3 p11, string tag)
        {
            tris.Add(new CollisionTriangle(p00, p01, p11, ColliderMaterialFlags.None, tag));
            tris.Add(new CollisionTriangle(p00, p11, p10, ColliderMaterialFlags.None, tag));
        }

        // Case (a): 53.47 deg (Normal.Y ~ 0.595) steep cliff sliver narrowed to 0.40y between
        // a rising non-walkable wall (+0.45y over 0.25y, below waist sphere) on -X
        // and a non-walkable drop bevel (-0.45y over 0.25y) on +X.
        var pinchedTris = new List<CollisionTriangle>();
        float z0 = 2.0f, z1 = 3.6f, yPinchedTop = 2.16f;
        AddSlab(pinchedTris, -2.0f, 2.0f, 0.0f, z0, 0.0f, "LowerTerrace");
        AddSlab(pinchedTris, -2.0f, 2.0f, z1, 5.6f, yPinchedTop, "UpperTerrace");
        AddQuadUp(
            pinchedTris,
            new Vector3(-0.20f, 0.0f, z0),
            new Vector3(0.20f, 0.0f, z0),
            new Vector3(-0.20f, yPinchedTop, z1),
            new Vector3(0.20f, yPinchedTop, z1),
            "PinchedSliver");
        // Rising non-walkable wall on -X (Normal.Y ~ 0.486 < MinWalkableNormalY ~ 0.572)
        AddQuadUp(
            pinchedTris,
            new Vector3(-0.45f, 0.45f, z0),
            new Vector3(-0.20f, 0.0f, z0),
            new Vector3(-0.45f, yPinchedTop + 0.45f, z1),
            new Vector3(-0.20f, yPinchedTop, z1),
            "RisingWall");
        // Non-walkable drop bevel on +X (Normal.Y ~ 0.486 < MinWalkableNormalY ~ 0.572)
        AddQuadUp(
            pinchedTris,
            new Vector3(0.20f, 0.0f, z0),
            new Vector3(0.45f, -0.45f, z0),
            new Vector3(0.20f, yPinchedTop, z1),
            new Vector3(0.45f, yPinchedTop - 0.45f, z1),
            "DropBevelRight");

        var pinchedScene = new CourseScene
        {
            Name = "Pinched Steep Sliver",
            TerritoryId = 899,
            VariantCode = "pinched-sliver",
            StartPosition = new Vector3(0.0f, 0.0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0.0f, yPinchedTop, 4.6f), Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-3.0f, -2.0f, -1.0f),
            ActiveBoundsMax = new Vector3(3.0f, 5.0f, 7.0f),
            Collision = new CollisionMesh(pinchedTris)
        };

        var pinchedGraph = SurfaceGraphBuilder.Build(pinchedScene, opts);
        int pinchedLow = pinchedGraph.FindNearestNode(new Vector3(0.0f, 0.0f, 1.0f), 1.0f, 1.0f);
        int pinchedHigh = pinchedGraph.FindNearestNode(new Vector3(0.0f, yPinchedTop, 4.6f), 1.0f, 1.0f);
        Assert.True(pinchedLow >= 0 && pinchedHigh >= 0);

        var pinchedSliverNodeIds = Enumerable.Range(0, pinchedGraph.Nodes.Count)
            .Where(i =>
            {
                var p = pinchedGraph.Nodes[i].Position;
                return p.X >= -0.25f && p.X <= 0.25f &&
                       p.Z >= 2.30f && p.Z <= 3.30f &&
                       p.Y >= 0.20f && p.Y <= 1.90f;
            })
            .ToList();
        Assert.All(pinchedSliverNodeIds, id =>
            Assert.True(
                pinchedGraph.WalkAdjacency[id].Count == 0,
                $"Expected pinched sliver node #{id} at {pinchedGraph.Nodes[id].Position} to have 0 walkable edges, got {pinchedGraph.WalkAdjacency[id].Count}."));
        Assert.NotEqual(pinchedGraph.Nodes[pinchedLow].PlatformId, pinchedGraph.Nodes[pinchedHigh].PlatformId);

        // Case (b): Convex narrow 51.34 deg (Normal.Y ~ 0.625) ramp with non-walkable drop-offs
        // (dY < 0) on BOTH sides (no rising wall) MUST stay walkable and connect both terraces.
        var convexTris = new List<CollisionTriangle>();
        float yConvexTop = 2.00f;
        AddSlab(convexTris, -2.0f, 2.0f, 0.0f, z0, 0.0f, "LowerTerrace");
        AddSlab(convexTris, -2.0f, 2.0f, z1, 5.6f, yConvexTop, "UpperTerrace");
        AddQuadUp(
            convexTris,
            new Vector3(-0.20f, 0.0f, z0),
            new Vector3(0.20f, 0.0f, z0),
            new Vector3(-0.20f, yConvexTop, z1),
            new Vector3(0.20f, yConvexTop, z1),
            "ConvexNarrowRamp");
        AddQuadUp(
            convexTris,
            new Vector3(-0.45f, -0.45f, z0),
            new Vector3(-0.20f, 0.0f, z0),
            new Vector3(-0.45f, yConvexTop - 0.45f, z1),
            new Vector3(-0.20f, yConvexTop, z1),
            "DropBevelLeft");
        AddQuadUp(
            convexTris,
            new Vector3(0.20f, 0.0f, z0),
            new Vector3(0.45f, -0.45f, z0),
            new Vector3(0.20f, yConvexTop, z1),
            new Vector3(0.45f, yConvexTop - 0.45f, z1),
            "DropBevelRight");

        var convexScene = new CourseScene
        {
            Name = "Convex Narrow 51deg Ramp",
            TerritoryId = 899,
            VariantCode = "convex-ramp",
            StartPosition = new Vector3(0.0f, 0.0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0.0f, yConvexTop, 4.6f), Vector3.One, MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-3.0f, -2.0f, -1.0f),
            ActiveBoundsMax = new Vector3(3.0f, 5.0f, 7.0f),
            Collision = new CollisionMesh(convexTris)
        };

        var convexGraph = SurfaceGraphBuilder.Build(convexScene, opts);
        int convexLow = convexGraph.FindNearestNode(new Vector3(0.0f, 0.0f, 1.0f), 1.0f, 1.0f);
        int convexHigh = convexGraph.FindNearestNode(new Vector3(0.0f, yConvexTop, 4.6f), 1.0f, 1.0f);
        Assert.True(convexLow >= 0 && convexHigh >= 0);

        int convexRampNodes = convexGraph.Nodes.Count(n =>
            n.Position.X >= -0.25f && n.Position.X <= 0.25f &&
            n.Position.Z >= 2.30f && n.Position.Z <= 3.30f &&
            n.Position.Y >= 0.20f && n.Position.Y <= 1.80f);
        Assert.True(convexRampNodes > 0, "Expected convex narrow 51 deg ramp to retain walkable nodes.");
        Assert.Equal(convexGraph.Nodes[convexLow].PlatformId, convexGraph.Nodes[convexHigh].PlatformId);
    }

    [Fact]
    public void V3_ClosedLoopControl_FpsInvariant_30_60_120_180_AndVariableFps()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.0f, 2.0f, 0.0f, 5.0f, 0.0f, "Start");
        AddSlab(tris, -2.0f, 2.0f, 8.6f, 13.8f, 0.35f, "MidTrophy");
        AddSlab(tris, -2.0f, 2.0f, 17.5f, 22.5f, 0.0f, "GoalPlat");

        var scene = new CourseScene
        {
            Name = "FPS Invariant 2-Jump",
            TerritoryId = 899,
            VariantCode = "fps-inv",
            StartPosition = new Vector3(0.0f, 0.0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0.0f, 0.0f, 21.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(0, "T0", new Vector3(0.0f, 0.35f, 11.2f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-4.0f, -3.0f, -2.0f),
            ActiveBoundsMax = new Vector3(4.0f, 5.0f, 25.0f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var jog = new PlayerSpeedTimeline(true, false, 0f, true, 0f, AllowAutonomousSprint: true);
        var solved = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0], in jog);
        Assert.True(solved.Route.GoalReachable, "Expected synthetic 2-jump course to solve.");

        float[] fixedHz = [15f, 30f, 60f, 120f, 180f];
        foreach (float hz in fixedHz)
        {
            bool ok = ClosedLoopRouteCertifierV3.TryVerifyOneRun(
                ctx, solved.Route, [0], MovementProfile.Jog, 1f / hz, out var r);
            Assert.True(ok, $"Expected {hz:0}Hz rollout pass, got Fault={r.FaultKind} Seg={r.FaultSegmentIndex} T={r.TrophiesCollected}/1 Note={r.Note}.");
            Assert.Equal(1, r.TrophiesCollected);
        }

        bool varOk = ClosedLoopRouteCertifierV3.TryVerifyOneRunVariableFps(
            ctx, solved.Route, [0], MovementProfile.Jog, out var rv);
        Assert.True(varOk, $"Expected VariableFPS rollout pass, got Fault={rv.FaultKind} Seg={rv.FaultSegmentIndex} T={rv.TrophiesCollected}/1 Note={rv.Note}.");
        Assert.Equal(1, rv.TrophiesCollected);
    }

    [Fact]
    public void DtScenarioSet_Profiles_AreDeterministicAndWithinBounds()
    {
        foreach (var profile in new[] { DtScenarioProfile.Standard, DtScenarioProfile.LowFps30Inclusive })
        {
            int edgeCount = DtScenarioSet.GetEdgeScenarioCount(profile);
            int routeCount = DtScenarioSet.GetRouteScenarioCount(profile);
            Assert.True(edgeCount >= 4);
            Assert.True(routeCount >= 12);

            var seqA = DtScenarioSet.CreateRouteScenario(profile, 0);
            var seqB = DtScenarioSet.CreateRouteScenario(profile, 0);
            for (int i = 0; i < 64; i++)
            {
                float dtA = seqA(i * 0.016f);
                float dtB = seqB(i * 0.016f);
                Assert.Equal(dtA, dtB);
                Assert.InRange(dtA, 0.002f, 0.083f);
            }
        }
    }

    [Fact]
    public void AsyncTrophyAck_FifoMatchesDistantPendingTrophy_AndRollsBackAfterTimeout()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -2.5f, 2.5f, 0.0f, 16.0f, 0.0f, "Deck");
        var scene = new CourseScene
        {
            Name = "AsyncAckTest",
            TerritoryId = 792,
            VariantCode = "1-1-ack",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 14.0f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", new Vector3(0f, 0f, 3.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1", new Vector3(0f, 0f, 12.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(5f, 5f, 18f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var ctrl = new LiveCourseController();
        ctrl.EnterTerritory(792u, 0f);
        ctrl.MarkPacketTrackingActive();
        ctrl.AttachZeroBakeContext(ctx, "1-1-ack", confident: true);
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x4001u, 2009588u, scene.Trophies[0].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x4002u, 2009588u, scene.Trophies[1].Position, 0, 0, 0)
        ], 0.1f);

        // Touch T0 (marks PendingAckSinceSec = 0.2s), then move 10y away while ACK is in flight
        ctrl.UpdatePlayer(new LivePlayerSnapshot(0.2f, scene.Trophies[0].Position, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded));
        ctrl.UpdatePlayer(new LivePlayerSnapshot(1.0f, new Vector3(0f, 0f, 11.5f), 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded));
        int replansBeforeAck = ctrl.GetSnapshot().ReplanCount;

        // ServerTrophyAck arrives 0.8s later when player is > 8y from T0 -> FIFO must match T0 without replanning
        ctrl.OnParsedRxEvent(new ParsedRxSelfEvent(
            RxSelfEventKind.ServerTrophyAck, new ServerTrophyAckEvent(0x8004000Cu, 0), default, default, default), 1.02f);
        var snapAfterAck = ctrl.GetSnapshot();
        Assert.Equal(1, snapAfterAck.CollectedTrophyCount);
        Assert.Equal(replansBeforeAck, snapAfterAck.ReplanCount);

        // Touch T1, let 1.55s pass with NO ACK -> rollback must trigger replan
        ctrl.UpdatePlayer(new LivePlayerSnapshot(2.0f, scene.Trophies[1].Position, 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded));
        int replansBeforeTimeout = ctrl.GetSnapshot().ReplanCount;
        ctrl.UpdatePlayer(new LivePlayerSnapshot(3.55f, new Vector3(0f, 0f, 8.0f), 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded));
        Assert.Equal(1, ctrl.GetSnapshot().CollectedTrophyCount);
        Assert.True(ctrl.GetSnapshot().ReplanCount > replansBeforeTimeout, "Expected ACK timeout rollback to trigger replan.");
    }
}
