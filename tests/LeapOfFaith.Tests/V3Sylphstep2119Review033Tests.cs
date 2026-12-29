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
using LeapOfFaith.Core.Visualization;
using LeapOfFaith.Extractor;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class V3Sylphstep2119Review033Tests
{
    private const string SqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";
    private const float Dt = 1f / 60f;

    private static CourseScene Load(string variant) =>
        new SqPackCourseExtractor(SqPackPath).Extract(LeapMapKind.Sylphstep, variant);

    private static LiveCourseStateSnapshot Course(PlannedRoute route, Vector3 start, Vector3 goal) => new(
        LiveCoursePhase.Active, LeapOfFaithProtocolConstants.SylphstepTerritoryId, "Sylphstep", "2-3",
        true, 0f, MovementProfile.Jog, true, false, 1.0f, 10, 0, 0, 1, 50, 50, 1.0f, 0, 0,
        start, goal, true, false, 0f, route, [], [], [], null, "Test");

    private static PlannedRoute WalkRoute(params Vector3[] waypoints) => new()
    {
        GoalReachable = true,
        Segments = [new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [.. waypoints], EstimatedSeconds = 1.0f }],
        TotalEstimatedSeconds = 1.0f
    };

    private static LivePlayerSnapshot Grounded(float t, Vector3 pos, Vector2 vel = default) => new(
        t, pos, 0f, new Vector3(vel.X, 0f, vel.Y), vel.Length(), false, false, true, false, false, 0f, false, false, JumpState.Grounded);

    // 210621: P#46589 promised (83.10, 22.36, -42.60) but landed on the inner branch, 23y of walking away.
    [Fact]
    public void Sylphstep23_SamePlatformForkJump_LandsWithinWalkBudgetOfItsTarget()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var ctx = ZeroBakeCourseContext.Build(Load("2-3"));
        var from = new Vector3(79.80f, 21.07f, -44.10f);
        var forks = ctx.Portals.Where(p =>
            p.FromPlatformId == p.ToPlatformId &&
            ctx.WalkDistPlatforms.Contains(p.ToPlatformId) &&
            Vector3.Distance(p.FromPos, from) < 1.5f).ToList();
        Assert.NotEmpty(forks);
        int verified = 0;
        foreach (var p in forks)
        {
            if (!OnlineJumpSynthesizerV3.TrySynthesizeVerifiedManeuver(ctx, p, MovementProfile.Jog, false, false, true, out var edge))
                continue;
            verified++;
            Assert.True(OnlineJumpSynthesizerV3.LandsNearPortalTarget(ctx, p, edge.LandingPoint),
                $"Portal {p.FromPos} -> {p.ToPos} landed at {edge.LandingPoint}");
        }
        Assert.True(verified > 0, "The check must not remove every fork jump of this branch.");
    }

    // 210818: the small floor below the cap rim cannot be landed on reliably by the live body.
    [Fact]
    public void Sylphstep12_PocketBesideCapRim_IsPricedAsUnreliableLanding()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var ctx = ZeroBakeCourseContext.Build(Load("1-2"));
        int takeoff = ctx.Surface.FindNearestNode(new Vector3(-1.26f, 43.87f, -147.02f), maxRadiusXZ: 0.60f, maxDeltaY: 0.50f);
        int pocket = ctx.Surface.FindNearestNode(new Vector3(-5.94f, 44.18f, -145.38f), maxRadiusXZ: 0.40f, maxDeltaY: 0.30f);
        int capTop = ctx.Surface.FindNearestNode(new Vector3(-5.82f, 45.24f, -147.84f), maxRadiusXZ: 0.40f, maxDeltaY: 0.30f);
        Assert.True(takeoff >= 0 && pocket >= 0 && capTop >= 0);
        List<ZeroBakePortal> JumpsInto(int node) => ctx.Portals.Where(p =>
            p.Kind == ZeroBakePortalKind.Jump &&
            p.FromPlatformId == ctx.Surface.Nodes[takeoff].PlatformId &&
            p.ToPlatformId == ctx.Surface.Nodes[node].PlatformId).ToList();
        var intoPocket = JumpsInto(pocket);
        Assert.NotEmpty(intoPocket);
        Assert.All(intoPocket, p => Assert.True(ctx.BesideHigherRim[p.ToNodeId], $"{p.FromPos} -> {p.ToPos}"));
        Assert.Contains(JumpsInto(capTop), p => !ctx.BesideHigherRim[p.ToNodeId]);
    }

    [Theory]
    [InlineData(0.86f, true)]
    [InlineData(0.60f, false)]
    public void WaypointOnAnotherLayer_ReplansAfterQuarterSecond(float layerGap, bool expectReplan)
    {
        var wp = new Vector3(0f, 10f, 0f);
        // As in the capture, the waypoint is the runway start of the next jump and cannot be skipped
        var jump = new JumpEdge
        {
            FromNodeId = 0, ToNodeId = 1, Kind = JumpEdgeKind.Jump, Speed = SpeedMode.Run,
            RunwayStart = wp, TakeoffPoint = new Vector3(0.25f, 10f, 0f), LandingPoint = new Vector3(3f, 10f, 0f),
            HeadingRad = MathF.PI / 2f, Cost = 0.8f, StandDuringStartup = true
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                WalkRoute(new Vector3(-2f, 10f, 0f), wp).Segments[0],
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, Waypoints = [wp, jump.LandingPoint], EstimatedSeconds = 0.8f }
            ],
            TotalEstimatedSeconds = 2.0f
        };
        var course = Course(route, new Vector3(-2f, 10f, 0f), new Vector3(4f, 10f, 0f));
        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        ap.Tick(course, Grounded(0.9f, new Vector3(-1.5f, 10f, 0f)), Dt);
        float replanAt = -1f;
        for (int i = 0; i < 60 && replanAt < 0f; i++)
        {
            // Oscillates on the waypoint at ~3 y/s like the capture did
            float side = i % 2 == 0 ? 0.03f : -0.03f;
            var cmd = ap.Tick(course, Grounded(1f + i * Dt, new Vector3(side, 10f + layerGap, 0f), new Vector2(3f, 0f)), Dt);
            if (cmd.RequestReplan)
                replanAt = i * Dt;
        }
        if (expectReplan)
            Assert.InRange(replanAt, 0.20f, 0.32f);
        else
            Assert.True(replanAt < 0f, $"Unexpected replan at {replanAt:F2}s");
    }

    [Fact]
    public void WaypointOnAnotherLayer_PassingAtCruiseSpeed_DoesNotReplan()
    {
        var course = Course(WalkRoute(new Vector3(-2f, 10f, 0f), new Vector3(0f, 10f, 0f), new Vector3(4f, 10f, 0f)), new Vector3(-2f, 10f, 0f), new Vector3(4f, 10f, 0f));
        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        for (int i = 0; i < 40; i++)
        {
            var cmd = ap.Tick(course, Grounded(1f + i * Dt, new Vector3(-2f + 6f * i * Dt, 10.80f, 0f), new Vector2(6f, 0f)), Dt);
            Assert.False(cmd.RequestReplan, $"Unexpected replan at tick {i}");
        }
    }

    // 211934 t=25.0..28.3: five bypasses at the same riser, because sliding 1.5y sideways reset the two-attempt limit.
    [Fact]
    public void Sylphstep23_RepeatedUphillSnagAtSamePlace_EscalatesAfterTwoBypasses()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var scene = Load("2-3");
        var snag = new Vector3(70.13f, 16.67f, -48.34f);
        var route = WalkRoute(new Vector3(68.60f, 16.67f, -49.00f), new Vector3(70.45f, 17.24f, -48.30f), new Vector3(72.00f, 17.70f, -47.60f));
        var course = Course(route, route.Segments[0].Waypoints[0], route.Segments[0].Waypoints[^1]);
        var ap = new LiveAutoPilotController { LiveCollisionMesh = scene.Collision };
        ap.StartContinuous();
        int bypasses = 0;
        bool escalated = false;
        bool wasBypass = false;
        float slide = 0f;
        for (int i = 0; i < 240 && !escalated; i++)
        {
            // While bypassing the body slides away from the riser, afterwards it is back at the same place
            Vector3 pos = snag + new Vector3(-0.4f, 0f, -0.9f) * slide;
            var cmd = ap.Tick(course, Grounded(1f + i * Dt, pos), Dt);
            bool isBypass = cmd.StatusText.Contains("nag bypass", StringComparison.Ordinal);
            if (cmd.StatusText.StartsWith("Uphill snag bypass", StringComparison.Ordinal) && !wasBypass)
                bypasses++;
            wasBypass = isBypass;
            slide = isBypass ? MathF.Min(1f, slide + 0.12f) : 0f;
            escalated = cmd.TriggerJump || cmd.RequestReplan;
        }
        Assert.InRange(bypasses, 1, 2);
        Assert.True(escalated, "Expected a hop or a replan after two failed bypasses.");
    }

    [Fact]
    public void Sylphstep23_SurfaceAStar_ReturnsCheapestWalk()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var ctx = ZeroBakeCourseContext.Build(Load("2-3"));
        var g = ctx.Surface;
        int start = g.FindNearestNode(new Vector3(1.00f, 17.19f, -28.00f), maxRadiusXZ: 1.0f, maxDeltaY: 1.0f);
        int goal = g.FindNearestNode(new Vector3(43.61f, 17.95f, -40.58f), maxRadiusXZ: 1.0f, maxDeltaY: 1.0f);
        Assert.True(start >= 0 && goal >= 0);
        int plat = g.Nodes[start].PlatformId;
        Assert.True(ZeroBakeTourSolver.TryRunSurfaceAStar(
            ctx, start, goal, g.Nodes[start].Position, g.Nodes[goal].Position, false, false, true, plat, plat, out var parent, boundaryPenalty: 0f));
        float found = 0f;
        for (int v = goal; v != start; v = parent[v])
            found += g.WalkAdjacency[parent[v]].Where(e => e.ToNodeId == v).Min(e => e.Cost);

        var dist = new Dictionary<int, float> { [start] = 0f };
        var pq = new PriorityQueue<int, float>();
        pq.Enqueue(start, 0f);
        while (pq.TryDequeue(out int u, out float du) && u != goal)
        {
            if (du > dist[u])
                continue;
            foreach (var e in g.WalkAdjacency[u])
            {
                if (g.Nodes[e.ToNodeId].PlatformId != plat)
                    continue;
                float nd = du + e.Cost;
                if (!dist.TryGetValue(e.ToNodeId, out float old) || nd < old)
                {
                    dist[e.ToNodeId] = nd;
                    pq.Enqueue(e.ToNodeId, nd);
                }
            }
        }
        Assert.InRange(found, dist[goal] - 0.01f, dist[goal] + 0.01f);
    }

    // The cheapest path hugs the inner corner at (49.8, -140.7); the body needs the wider goal-directed one.
    [Fact]
    public void Sylphstep12_SteepLedgeWalk_StillBuildsWhenCheapestPathSnags()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var ctx = ZeroBakeCourseContext.Build(Load("1-2"));
        var from = new Vector3(49.92f, 18.59f, -134.08f);
        var to = new Vector3(44.71f, 29.95f, -147.62f);
        int start = ctx.Surface.FindNearestNode(from, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f);
        int goal = ctx.Surface.FindNearestNode(to, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f);
        Assert.True(start >= 0 && goal >= 0);
        Assert.True(ZeroBakeTourSolver.TryBuildStringPulledWalkPath(ctx, start, goal, from, to, true, true, out var path));
        Assert.True(path.Count >= 2);
    }

    [Fact]
    public void Html3DExporter_RunZeroBake_PopulatesExecutedAndInitialPlanLines()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var scene = Load("2-3");
        var ctx = ZeroBakeCourseContext.Build(scene);
        var slots = new[] { 0, 1, 2, 3, 4, 5, 8, 12, 13, 15 };
        var runner = new LiveRuntimeSimulationRunner();
        var (simRes, finalRoute) = runner.RunZeroBake(scene, ctx, slots, allowAutonomousSprint: true);
        Assert.True(simRes.ReachedGoal);
        Assert.NotNull(runner.LastInitialRoute);
        Assert.NotNull(runner.LastExecutedRoute);
        Assert.NotEmpty(runner.LastExecutedRoute!.Segments);

        string tempHtml = Path.Combine(Path.GetTempPath(), $"lof_dual_plan_{Guid.NewGuid():N}.html");
        try
        {
            var emptyAdj = new List<JumpEdge>[ctx.Surface.Nodes.Count];
            for (int i = 0; i < emptyAdj.Length; i++)
                emptyAdj[i] = [];
            Html3DExporter.Export(
                tempHtml,
                scene,
                ctx.Surface,
                emptyAdj,
                runner.LastExecutedRoute ?? finalRoute,
                simRes,
                humanRun: null,
                initialRoute: runner.LastInitialRoute);

            string html = File.ReadAllText(tempHtml);
            Assert.Contains("Executed Plan", html, StringComparison.Ordinal);
            Assert.Contains("Initial Plan", html, StringComparison.Ordinal);
            Assert.Contains("\"initialWalkLines\":[", html, StringComparison.Ordinal);
            Assert.Contains("\"initialJumpLines\":[", html, StringComparison.Ordinal);
        }
        finally
        {
            if (File.Exists(tempHtml))
                File.Delete(tempHtml);
        }
    }
}
