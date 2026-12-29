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
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class V3Review034Tests
{
    private const string SqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";

    private static readonly PlayerSpeedTimeline Jog = new(
        HasJog: true, HasSprint: false, SprintRemainingSec: 0f,
        CanUseSprint: true, SprintCooldownRemainingSec: 0f, AllowAutonomousSprint: true);

    private static CourseScene Load(LeapMapKind map, string variant) =>
        new SqPackCourseExtractor(SqPackPath).Extract(map, variant);

    private static void AddQuad(List<CollisionTriangle> tris, Vector3 a, Vector3 b, Vector3 c, Vector3 d)
    {
        tris.Add(new CollisionTriangle(a, b, c, ColliderMaterialFlags.None));
        tris.Add(new CollisionTriangle(a, c, d, ColliderMaterialFlags.None));
    }

    // Floor from z=-3 to 0 that rises by lowRise towards a riser at z=0, then a flat floor at topY.
    private static CollisionMesh Step(float lowRise, float topY)
    {
        var tris = new List<CollisionTriangle>();
        AddQuad(tris, new(-2f, 0f, -3f), new(-2f, lowRise, 0f), new(2f, lowRise, 0f), new(2f, 0f, -3f));
        AddQuad(tris, new(-2f, topY, 0f), new(-2f, topY, 3f), new(2f, topY, 3f), new(2f, topY, 0f));
        AddQuad(tris, new(-2f, lowRise, 0f), new(-2f, topY, 0f), new(2f, topY, 0f), new(2f, lowRise, 0f));
        return new CollisionMesh(tris);
    }

    [Theory]
    [InlineData(0f, 0.30f, false)]
    [InlineData(0f, 0.49f, false)]
    [InlineData(0f, 0.56f, true)]
    // The last step is only 0.45y, but the slope is lower where the body touches the lip (Sylphstep 2-1, 59.91, 15.43, -55.33).
    [InlineData(1.8f, 2.25f, true)]
    [InlineData(1.8f, 1.95f, false)]
    public void BodySphere_IsStoppedByLipHeightAtContact_NotByFinalStep(float lowRise, float topY, bool stopped)
    {
        var mesh = Step(lowRise, topY);
        Assert.True(mesh.RaycastDown(0f, 3f, -1.2f, 6f, out RaycastHit from, walkableOnly: true));
        Assert.True(mesh.RaycastDown(0f, 3f, 0.3f, 6f, out RaycastHit to, walkableOnly: true));
        Assert.Equal(stopped, SurfaceGraphBuilder.IsBodySphereStopped(mesh, from.Point, to.Point));
        Assert.False(SurfaceGraphBuilder.IsBodySphereStopped(mesh, to.Point, to.Point + new Vector3(0f, 0f, 1.5f)));
    }

    // 012113 and 012501: the straight chord ran into the overhanging side of the branch at (70.13, 16.67, -48.34).
    [Theory]
    [InlineData("2-1")]
    [InlineData("2-3")]
    public void Sylphstep_BranchEntryWalk_AvoidsTheOverhangingSide(string variant)
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var ctx = ZeroBakeCourseContext.Build(Load(LeapMapKind.Sylphstep, variant));
        var mesh = ctx.Scene.Collision;
        Assert.True(SurfaceGraphBuilder.IsBodySphereStopped(mesh, new(69.80f, 16.67f, -48.45f), new(70.35f, 16.67f, -48.30f)));

        Vector3 start = new(62.40f, 16.67f, -52.20f), end = new(79.32f, 20.79f, -43.99f);
        int a = ctx.Surface.FindNearestNode(start, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f);
        int b = ctx.Surface.FindNearestNode(end, maxRadiusXZ: 1.5f, maxDeltaY: 1.2f);
        Assert.True(ZeroBakeTourSolver.TryBuildStringPulledWalkPath(ctx, a, b, start, end, true, true, out var path));
        for (int i = 1; i < path.Count; i++)
        {
            int n = Math.Max(1, (int)MathF.Ceiling(Vector3.Distance(path[i - 1], path[i]) / 0.10f));
            Vector3 prev = path[i - 1];
            for (int k = 1; k <= n; k++)
            {
                Vector3 p = Vector3.Lerp(path[i - 1], path[i], (float)k / n);
                if (!mesh.RaycastDown(p.X, prev.Y + 0.51f, p.Z, 1.5f, out RaycastHit floor, walkableOnly: true))
                    continue;
                Assert.False(SurfaceGraphBuilder.IsBodySphereStopped(mesh, prev, floor.Point), $"stopped at {prev}");
                prev = floor.Point;
            }
        }
    }

    // Live runs do get over the step at (77.7, 137.3, 55.7) after slowing down. Deleting such edges made this course unsolvable.
    [Fact]
    public void Nym33_StalledClimbStaysWalkable()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var scene = Load(LeapMapKind.Nym, "3-3");
        var ctx = ZeroBakeCourseContext.Build(scene);
        var report = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [3], in Jog);
        Assert.True(report.Route.GoalReachable);
    }

    // 012656 and 010011: 377 -> 400 only had unstable front-edge jumps, so the route left the stepping stones for the ground.
    [Fact]
    public void Nym12_SkyStones_AreCrossedAfterRetargetingTheUnstableJump()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var scene = Load(LeapMapKind.Nym, "1-2");
        var ctx = ZeroBakeCourseContext.Build(scene);
        int from = ctx.Surface.Nodes[ctx.Surface.FindNearestNode(new Vector3(84.25f, 151.01f, 189.44f), maxRadiusXZ: 0.5f, maxDeltaY: 0.5f)].PlatformId;
        int to = ctx.Surface.Nodes[ctx.Surface.FindNearestNode(new Vector3(88.05f, 150.26f, 187.92f), maxRadiusXZ: 0.5f, maxDeltaY: 0.5f)].PlatformId;
        int unstable = 0, recovered = 0;
        foreach (var portal in ctx.Portals.Where(p => p.FromPlatformId == from && p.ToPlatformId == to))
        {
            if (!OnlineJumpSynthesizerV3.TrySynthesizeVerifiedManeuver(ctx, portal, MovementProfile.Jog, false, false, true, out var first) ||
                OnlineJumpSynthesizerV3.PassesEdgeEnsemble(ctx, first, to, false, MovementProfile.Jog, false, false, true))
                continue;
            unstable++;
            if (!OnlineJumpSynthesizerV3.TryRetargetUnstableEdge(ctx, portal, MovementProfile.Jog, false, true, out var steady))
                continue;
            recovered++;
            Assert.True(OnlineJumpSynthesizerV3.PassesEdgeEnsemble(ctx, steady, to, false, MovementProfile.Jog, false, false, true));
        }
        Assert.True(unstable > 0 && recovered > 0, $"unstable={unstable} recovered={recovered}");

        var report = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0, 1, 2, 3, 4, 5, 8, 11, 12, 15], in Jog);
        Assert.True(report.Route.GoalReachable);
        Assert.True(report.Route.TotalEstimatedSeconds < 50.5f, $"{report.Route.TotalEstimatedSeconds:F2}s");
    }

    // Ensure retargeted steady edges are mirrored to auxiliary VerifiedJumpCache/EdgeEnsembleCache keys (avoidGoal=false).
    [Fact]
    public void Nym12_RetargetedPortal_MirrorsSteadyEdgeToAuxiliaryCacheKeys()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var scene = Load(LeapMapKind.Nym, "1-2");
        var ctx = ZeroBakeCourseContext.Build(scene);
        int from = ctx.Surface.Nodes[ctx.Surface.FindNearestNode(new Vector3(84.25f, 151.01f, 189.44f), maxRadiusXZ: 0.5f, maxDeltaY: 0.5f)].PlatformId;
        int to = ctx.Surface.Nodes[ctx.Surface.FindNearestNode(new Vector3(88.05f, 150.26f, 187.92f), maxRadiusXZ: 0.5f, maxDeltaY: 0.5f)].PlatformId;

        var report = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0, 1, 2, 3, 4, 5, 8, 11, 12, 15], in Jog);
        Assert.True(report.Route.GoalReachable);

        var candidatePortals = ctx.Portals.Where(p => p.FromPlatformId == from && p.ToPlatformId == to).ToList();
        int checkedPairs = 0;
        foreach (var portal in candidatePortals)
        {
            for (int regime = 0; regime <= 2; regime++)
            {
                if (!ctx.EdgeEnsembleCache.TryGetValue((portal.Id, regime, true), out bool okTrue) || !okTrue)
                    continue;
                if (!ctx.VerifiedJumpCache.TryGetValue((portal.Id, regime, true), out var edgeTrue) || edgeTrue == null)
                    continue;

                bool hasFalse = ctx.VerifiedJumpCache.TryGetValue((portal.Id, regime, false), out var edgeFalse);
                Assert.True(hasFalse && edgeFalse != null, $"Missing avoidGoal=false cache mirror for portal {portal.Id} regime {regime}");
                var prof = regime == 0 ? MovementProfile.Run : MovementProfile.Jog;
                Assert.True(OnlineJumpSynthesizerV3.PassesEdgeEnsemble(ctx, edgeFalse!, to, false, prof, regime == 2, false, false),
                    $"Mirrored avoidGoal=false edge failed ensemble for portal {portal.Id} regime {regime}");
                checkedPairs++;
            }
        }
        Assert.True(checkedPairs > 0, "Expected at least one accepted 377->400 portal in cache.");
    }

    [Fact]
    public void Sylphstep21_PointARootStep_PlansCleanPreSnagJumpWithoutStoppedWalk()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var scene = Load(LeapMapKind.Sylphstep, "2-1");
        var ctx = ZeroBakeCourseContext.Build(scene);
        int[] seed42Slots = [0, 1, 2, 3, 4, 5, 8, 11, 13, 14];
        var report = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, seed42Slots, in Jog);
        Assert.True(report.Route.GoalReachable);

        bool foundPreSnagJump = false;
        var mesh = ctx.Scene.Collision;
        foreach (var seg in report.Route.Segments)
        {
            if (seg.Kind == RouteSegmentKind.Jump && seg.Maneuver != null)
            {
                var lp = seg.Maneuver.TakeoffPoint;
                var ld = seg.Maneuver.LandingPoint;
                if (lp.X >= 56.0f && lp.X <= 60.0f && lp.Z >= -57.0f && lp.Z <= -54.0f &&
                    ld.X >= 60.2f && ld.X <= 65.0f && ld.Y >= 16.2f)
                {
                    foundPreSnagJump = true;
                }
            }
            else if (seg.Kind == RouteSegmentKind.Walk && seg.Waypoints.Count >= 2)
            {
                bool touchesPointA = seg.Waypoints.Any(w => w.X >= 47.0f && w.X <= 61.0f && w.Z >= -58.0f && w.Z <= -53.0f && w.Y >= 10.0f && w.Y <= 17.5f) &&
                                     seg.Waypoints.Any(w => w.X >= 60.0f && w.X <= 84.0f && w.Z >= -58.0f && w.Z <= -42.0f && w.Y >= 15.0f && w.Y <= 23.0f);
                if (!touchesPointA)
                    continue;
                for (int i = 1; i < seg.Waypoints.Count; i++)
                {
                    int n = Math.Max(1, (int)MathF.Ceiling(Vector3.Distance(seg.Waypoints[i - 1], seg.Waypoints[i]) / 0.15f));
                    Vector3 prev = seg.Waypoints[i - 1];
                    for (int k = 1; k <= n; k++)
                    {
                        Vector3 p = Vector3.Lerp(seg.Waypoints[i - 1], seg.Waypoints[i], (float)k / n);
                        if (!mesh.RaycastDown(p.X, prev.Y + 0.55f, p.Z, 1.50f, out RaycastHit floor, walkableOnly: true))
                            continue;
                        if (prev.X >= 55.0f && prev.X <= 62.0f && prev.Z >= -58.0f && prev.Z <= -53.0f)
                        {
                            Assert.False(SurfaceGraphBuilder.IsBodySphereStopped(mesh, prev, floor.Point, maxFacingDot: -0.2f),
                                $"Planned walk on Sylphstep 2-1 Point A still hits body-sphere stop at {prev} -> {floor.Point}");
                        }
                        prev = floor.Point;
                    }
                }
            }
        }
        Assert.True(foundPreSnagJump, "Expected a certified pre-snag Jump segment clearing Sylphstep 2-1 Point A.");
    }

    [Fact]
    public void Sylphstep23_LiveAoiSprintHorizonReplan_JumpsDirectlyToLowerRightForkWithoutTwigBacktrack()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var scene = Load(LeapMapKind.Sylphstep, "2-3");
        var ctx = ZeroBakeCourseContext.Build(scene);

        static LivePlayerSnapshot Snap(float t, Vector3 p, float spd, bool spr, float sprRem, float cdRem) =>
            new(TimeSec: t, Position: p, YawRad: 0f, Velocity: Vector3.Zero, SpeedXZ: spd,
                IsJumping: false, IsWalking: false, HasJog: false, HasSprint: spr,
                HasMoonspore: false, MoonsporeRemainingSec: 0f, BetweenAreas: false, OccupiedInEvent: false,
                State: JumpState.Grounded, SprintRemainingSec: sprRem, CanUseSprint: !spr && cdRem <= 0f,
                SprintCooldownRemainingSec: cdRem, IsLegacyMoveMode: false);

        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = false, EnableHorizonLock = true };
        ctrl.EnterTerritory(LeapOfFaithProtocolConstants.SylphstepTerritoryId, 0f);
        ctrl.MarkPacketTrackingActive();

        var objs = new List<LiveObjectSnapshot>
        {
            new(1073807367u, 2009590u, scene.Trophies[0].Position),
            new(1073807365u, 2009590u, scene.Trophies[1].Position),
        };
        ctrl.SyncVisibleObjects(objs, 1.5f);
        var tl0 = new PlayerSpeedTimeline(false, false, 0f, true, 0f, AllowAutonomousSprint: true);
        var initRep = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0, 1], in tl0, solveBudgetMs: 2500.0);
        ctrl.AttachZeroBakeContext(ctx, "2-3", true, initRep);

        ctrl.UpdatePlayer(Snap(4.65f, new(0f, 28.5f, 24.37f), 0f, true, 20.0f, 60.0f));

        objs.Add(new(1073807361u, 2009589u, scene.Trophies[8].Position));
        objs.Add(new(1073807369u, 2009590u, scene.Trophies[2].Position));
        ctrl.SyncVisibleObjects(objs, 9.11f);
        ctrl.UpdatePlayer(Snap(9.11f, new(0.99f, 17.17f, -28.00f), 0f, true, 15.54f, 55.54f));
        ctrl.ForceReplan();

        objs.Add(new(1073807368u, 2009590u, scene.Trophies[4].Position));
        ctrl.UpdatePlayer(Snap(11.96f, new(17.76f, 16.04f, -32.86f), 7.80f, true, 12.69f, 52.69f));
        ctrl.SyncVisibleObjects(objs, 11.96f);

        var route = ctrl.GetSnapshot().CurrentRoute;
        Assert.NotNull(route);
        Assert.True(route!.GoalReachable);

        var forkJumps = route.Segments
            .Where(s => s.Kind == RouteSegmentKind.Jump && s.Maneuver != null &&
                        s.Maneuver.TakeoffPoint.X >= 77.0f && s.Maneuver.TakeoffPoint.X <= 86.0f &&
                        s.Maneuver.TakeoffPoint.Z >= -45.5f && s.Maneuver.TakeoffPoint.Z <= -43.0f &&
                        s.Maneuver.LandingPoint.X > s.Maneuver.TakeoffPoint.X)
            .ToList();
        Assert.NotEmpty(forkJumps);
        foreach (var j in forkJumps)
        {
            Assert.NotEqual(SpeedMode.Walk, j.Maneuver!.Speed);
            Assert.True(j.Maneuver.RunwayStart.X >= 78.8f,
                $"Trophy #2 -> #9 jump backed up behind Trophy #2: rw={j.Maneuver.RunwayStart} tk={j.Maneuver.TakeoffPoint} -> {j.Maneuver.LandingPoint} ({j.Maneuver.Speed})");
            Assert.True(j.Maneuver.LandingPoint.Z >= -43.15f,
                $"Trophy #2 -> #9 jump landed on dead-end twig instead of lower-right fork: {j.Maneuver.TakeoffPoint} -> {j.Maneuver.LandingPoint} ({j.Maneuver.Speed})");
        }

        int aoiT9JumpIdx = route.Segments.ToList().FindIndex(s =>
            s.Kind == RouteSegmentKind.Jump && s.Maneuver != null &&
            s.Maneuver.TakeoffPoint.X >= 86.5f && s.Maneuver.TakeoffPoint.X <= 93.0f &&
            s.Maneuver.TakeoffPoint.Z >= -43.2f && s.Maneuver.TakeoffPoint.Z <= -41.5f);
        Assert.True(aoiT9JumpIdx >= 0, "Expected outgoing jump from Trophy #9 twig in Live AOI route.");
        var aoiT9Jump = route.Segments[aoiT9JumpIdx].Maneuver!;
        Assert.True(aoiT9Jump.LandingPoint.X >= 86.0f && aoiT9Jump.LandingPoint.Z <= -45.2f,
            $"Live AOI Trophy #9 jumped backward to fork root instead of crossing directly: rw={aoiT9Jump.RunwayStart} tk={aoiT9Jump.TakeoffPoint} -> land={aoiT9Jump.LandingPoint}");
    }

    [Fact]
    public void Sylphstep23_Trophy9VFork_CrossesDirectlyWithoutJumpingBackToForkRoot()
    {
        if (!Directory.Exists(SqPackPath))
            return;
        var scene = Load(LeapMapKind.Sylphstep, "2-3");
        var ctx = ZeroBakeCourseContext.Build(scene);

        int[] slots10 = [0, 1, 2, 4, 5, 6, 8, 10, 11, 14];
        var rep = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, slots10, in Jog, solveBudgetMs: 3400.0);
        Assert.True(rep.Route.GoalReachable);

        var t2ToT9Jumps = rep.Route.Segments
            .Where(s => s.Kind == RouteSegmentKind.Jump && s.Maneuver != null &&
                        s.Maneuver.TakeoffPoint.X >= 77.0f && s.Maneuver.TakeoffPoint.X <= 86.0f &&
                        s.Maneuver.TakeoffPoint.Z >= -45.5f && s.Maneuver.TakeoffPoint.Z <= -43.0f &&
                        s.Maneuver.LandingPoint.X > s.Maneuver.TakeoffPoint.X)
            .ToList();
        Assert.NotEmpty(t2ToT9Jumps);
        foreach (var j in t2ToT9Jumps)
        {
            Assert.True(j.Maneuver!.RunwayStart.X >= 78.8f,
                $"Trophy #2 -> #9 jump backed up behind Trophy #2: rw={j.Maneuver.RunwayStart} tk={j.Maneuver.TakeoffPoint} -> {j.Maneuver.LandingPoint}");
            Assert.True(j.Maneuver.LandingPoint.Z >= -43.15f,
                $"Trophy #2 -> #9 jump landed on dead-end middle twig: {j.Maneuver.TakeoffPoint} -> {j.Maneuver.LandingPoint}");
        }

        Vector3 t9 = scene.Trophies[8].Position;
        int t9JumpIdx = rep.Route.Segments.ToList().FindIndex(s =>
            s.Kind == RouteSegmentKind.Jump && s.Maneuver != null &&
            s.Maneuver.TakeoffPoint.X >= 86.5f && s.Maneuver.TakeoffPoint.X <= 93.0f &&
            s.Maneuver.TakeoffPoint.Z >= -43.2f && s.Maneuver.TakeoffPoint.Z <= -41.5f);
        Assert.True(t9JumpIdx >= 0, $"Expected outgoing jump from Trophy #9 ({t9}) twig.");
        var t9Jump = rep.Route.Segments[t9JumpIdx].Maneuver!;
        Assert.True(t9Jump.LandingPoint.X >= 86.0f && t9Jump.LandingPoint.Z <= -45.2f,
            $"Trophy #9 jumped backward to fork root instead of crossing directly: rw={t9Jump.RunwayStart} tk={t9Jump.TakeoffPoint} -> land={t9Jump.LandingPoint}");

        var full60 = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(ctx, rep.Route, scene.StartPosition, slots10, in Jog, 1f / 60f);
        Assert.True(full60.Passed && full60.TrophiesCollected == 10,
            $"Full 10-trophy 60Hz rollout failed: passed={full60.Passed} trophies={full60.TrophiesCollected} fault={full60.FaultKind} seg={full60.FaultSegmentIndex} note={full60.Note}");

        int[] slotsAfterT9 = [2, 4, 5, 6, 10, 11, 14];
        var repFromT9 = ZeroBakeTourSolver.Solve(ctx, t9, slotsAfterT9, in Jog, solveBudgetMs: 2500.0);
        Assert.True(repFromT9.Route.GoalReachable);
        foreach (var (tag, dt, varFps) in new[] { ("60Hz", 1f / 60f, false), ("120Hz", 1f / 120f, false), ("180Hz", 1f / 180f, false), ("VarFPS", 1f / 60f, true) })
        {
            var r = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(ctx, repFromT9.Route, t9, slotsAfterT9, in Jog, dt, variableFps: varFps);
            Assert.True(r.Passed, $"T9-start {tag} rollout failed: fault={r.FaultKind} seg={r.FaultSegmentIndex} note={r.Note}");
        }
    }
}
