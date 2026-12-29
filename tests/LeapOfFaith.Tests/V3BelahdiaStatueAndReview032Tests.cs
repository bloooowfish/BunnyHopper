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

public sealed class V3BelahdiaStatueAndReview032Tests
{
    private const string SqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";

    private static List<int> MatchSlots(CourseScene scene, IReadOnlyList<Vector3> livePositions)
    {
        var slots = new List<int>(livePositions.Count);
        foreach (var pos in livePositions)
        {
            int bestIdx = -1;
            float bestDist = float.MaxValue;
            for (int i = 0; i < scene.Trophies.Count; i++)
            {
                float d = Vector3.Distance(scene.Trophies[i].Position, pos);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestIdx = i;
                }
            }
            Assert.True(bestIdx >= 0 && bestDist <= 1.25f, $"Could not match trophy {pos} (nearest idx={bestIdx}, dist={bestDist:F3})");
            Assert.DoesNotContain(bestIdx, slots);
            slots.Add(bestIdx);
        }
        return slots;
    }

    [Fact]
    public void Belahdia23_StatueBodyIsForceUnwalkable_GoalPalmRemainsWalkable_AndLiveTrophiesAvoidStatue()
    {
        if (!Directory.Exists(SqPackPath))
            return;

        var extractor = new SqPackCourseExtractor(SqPackPath);
        var scene = extractor.Extract(LeapMapKind.Belahdia, "2-3");

        // Statue shoulder triangles from w1eg_phs01 (e.g. around (3.0, -47.99, -84.64) -> (3.61, -46.34, -86.77))
        // must remain solid for raycasts yet never walkable.
        var shoulderTris = scene.Collision.Triangles.Where(t =>
        {
            var c = t.Centroid;
            return t.SourceTag == "w1eg_phs01" &&
                   c.X >= 1.5f && c.X <= 5.0f &&
                   c.Z >= -88.5f && c.Z <= -83.5f &&
                   c.Y >= -49.0f && c.Y <= -45.3f;
        }).ToList();
        Assert.NotEmpty(shoulderTris);
        Assert.All(shoulderTris, t =>
        {
            Assert.True((t.MaterialFlags & ColliderMaterialFlags.ForceUnwalkable) != 0);
            Assert.False(t.IsWalkable);
        });

        // Goal palm around (-8.3312, -52.02, -86.0889) must remain walkable.
        var goalPalmCenterXZ = new Vector2(-8.3312f, -86.0889f);
        var palmWalkable = scene.Collision.Triangles.Where(t =>
        {
            var c = t.Centroid;
            return t.SourceTag == "w1eg_phs01" &&
                   Vector2.Distance(new Vector2(c.X, c.Z), goalPalmCenterXZ) <= 4.60f &&
                   c.Y >= -53.20f && c.Y <= -50.40f &&
                   t.IsWalkable;
        }).ToList();
        Assert.NotEmpty(palmWalkable);

        var ctx = ZeroBakeCourseContext.Build(scene);
        Vector3[] liveTrophies =
        [
            new(-9.300f, -68.453f, -95.036f),
            new(-13.238f, -64.500f, -99.019f),
            new(-15.825f, -49.400f, -86.646f),
            new(-3.883f, -71.492f, -99.090f),
            new(-5.865f, -71.492f, -89.659f),
            new(-1.945f, -46.843f, -84.676f),
            new(3.383f, -44.349f, -85.578f),
            new(5.281f, -54.092f, -81.324f),
            new(4.765f, -64.492f, -83.795f),
            new(1.185f, -55.600f, -67.694f)
        ];
        var slots = MatchSlots(scene, liveTrophies);
        var tl = PlayerSpeedTimeline.DefaultJog;
        var report = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, slots, in tl);
        Assert.True(report.Route.GoalReachable);
        Assert.Equal(10, report.Route.TrophyOrder.Count);

        static bool InStatueShoulderZone(Vector3 p) =>
            p.X >= 1.5f && p.X <= 5.0f &&
            p.Z >= -88.5f && p.Z <= -83.5f &&
            p.Y >= -49.0f && p.Y <= -45.3f;

        foreach (var seg in report.Route.Segments)
        {
            if (seg.Kind == RouteSegmentKind.Walk)
            {
                foreach (var wp in seg.Waypoints)
                    Assert.False(InStatueShoulderZone(wp), $"Walk waypoint entered statue shoulder zone: {wp}");
            }
            else if (seg.Maneuver != null)
            {
                Assert.False(InStatueShoulderZone(seg.Maneuver.TakeoffPoint), $"Jump takeoff entered statue shoulder zone: {seg.Maneuver.TakeoffPoint}");
                Assert.False(InStatueShoulderZone(seg.Maneuver.LandingPoint), $"Jump landing entered statue shoulder zone: {seg.Maneuver.LandingPoint}");
            }
        }
    }

    [Fact]
    public void Sylphstep12_RimClearancePricing_SelectsSteppingStone112OverDirect105To113()
    {
        if (!Directory.Exists(SqPackPath))
            return;

        var extractor = new SqPackCourseExtractor(SqPackPath);
        var scene = extractor.Extract(LeapMapKind.Sylphstep, "1-2");
        var ctx = ZeroBakeCourseContext.Build(scene);

        Vector3[] liveTrophies =
        [
            new(18.300f, 15.740f, -32.211f),
            new(14.385f, 19.074f, -66.370f),
            new(-11.083f, 17.692f, -89.479f),
            new(0.334f, 10.361f, -101.415f),
            new(-16.788f, 45.938f, -135.534f),
            new(35.591f, 31.811f, -159.781f),
            new(-31.135f, 65.530f, -171.218f),
            new(33.676f, 32.517f, -177.719f),
            new(-30.079f, 51.530f, -183.679f),
            new(-19.210f, 69.406f, -201.994f)
        ];
        var slots = MatchSlots(scene, liveTrophies);
        var tl = PlayerSpeedTimeline.DefaultJog;
        var report = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, slots, in tl);
        Assert.True(report.Route.GoalReachable);

        var cap105 = new Vector3(-22.4f, 67.3f, -199.1f);
        var cap113 = new Vector3(-19.7f, 69.1f, -201.5f);
        foreach (var seg in report.Route.Segments)
        {
            if (seg.Kind == RouteSegmentKind.Jump && seg.Maneuver != null)
            {
                bool direct105To113 =
                    Vector3.Distance(seg.Maneuver.TakeoffPoint, cap105) <= 1.5f &&
                    Vector3.Distance(seg.Maneuver.LandingPoint, cap113) <= 1.5f;
                Assert.False(direct105To113,
                    $"Route still picks fragile direct 105 -> 113 jump: {seg.Maneuver.TakeoffPoint} -> {seg.Maneuver.LandingPoint}");
            }
        }
    }

    [Fact]
    public void Nym12_StaircaseWalk_AvoidsSteepCoveredWaypoint_17_50_134_77_99_28()
    {
        if (!Directory.Exists(SqPackPath))
            return;

        var extractor = new SqPackCourseExtractor(SqPackPath);
        var scene = extractor.Extract(LeapMapKind.Nym, "1-2");
        var ctx = ZeroBakeCourseContext.Build(scene);

        Vector3[] liveTrophies =
        [
            new(32.282f, 126.519f, 67.759f),
            new(13.779f, 128.188f, 87.852f),
            new(1.421f, 150.168f, 119.100f),
            new(16.339f, 147.296f, 122.111f),
            new(15.331f, 146.471f, 132.665f),
            new(16.678f, 140.535f, 165.175f),
            new(14.796f, 139.498f, 183.482f),
            new(20.230f, 140.000f, 188.730f),
            new(116.197f, 154.100f, 189.010f),
            new(31.200f, 140.713f, 190.390f)
        ];
        var slots = MatchSlots(scene, liveTrophies);
        var tl = PlayerSpeedTimeline.DefaultJog;
        var report = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, slots, in tl);
        Assert.True(report.Route.GoalReachable);

        var badWpXZ = new Vector2(17.50f, 99.28f);
        foreach (var seg in report.Route.Segments)
        {
            if (seg.Kind != RouteSegmentKind.Walk)
                continue;

            foreach (var wp in seg.Waypoints)
            {
                bool hitBadStairPocket =
                    Vector2.Distance(new Vector2(wp.X, wp.Z), badWpXZ) <= 0.15f &&
                    wp.Y >= 134.40f &&
                    wp.Y <= 134.90f;
                Assert.False(hitBadStairPocket, $"Route still plans steep-covered Nym 1-2 stair waypoint: {wp}");
            }
        }
    }
}
