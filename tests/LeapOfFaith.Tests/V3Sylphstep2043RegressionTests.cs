using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class V3Sylphstep2043RegressionTests
{
    private static void AddSlab(List<CollisionTriangle> tris, float minX, float maxX, float minZ, float maxZ, float y, string tag)
    {
        var box = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(minX, y - 0.8f, minZ), new Vector3(maxX, y, maxZ));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, tris);
    }

    private static TrackedTrophySlot MakeTrophy(uint entityId, Vector3 pos, int slotIndex, bool collected = false) =>
        new(entityId, LeapOfFaithProtocolConstants.SilverTrophyBaseId, "Silver", slotIndex, pos, slotIndex,
            CurrentlyInAoi: true, Collected: collected, ConfirmedByPacket: collected,
            ServerSlotIndex: slotIndex, DiscoveredTimeSec: 0f, CollectedTimeSec: collected ? 1f : null, CloseDwellSeconds: 0f);

    private static LivePlayerSnapshot MakePlayer(Vector3 pos, float timeSec, bool hasJog = true, bool hasSprint = false) =>
        new(timeSec, pos, 0f, Vector3.Zero, 0f, false, false, hasJog, hasSprint, false, hasSprint ? 5.0f : 0f, false, false, JumpState.Grounded);

    private static bool WaitUntil(Func<bool> condition, int timeoutMs = 8000)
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

    private static CourseScene BuildOneWayDropScene()
    {
        var startPos = new Vector3(0f, 30.0f, 0f);
        var upperTrophy = new Vector3(4.0f, 30.0f, 0f);
        var midPos = new Vector3(20.0f, 18.0f, 0f);
        var lowerTrophy = new Vector3(24.0f, 18.0f, 0f);
        var goalPos = new Vector3(30.0f, 18.0f, 0f);

        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -3.0f, 7.0f, -3.0f, 3.0f, 30.0f, "UpperStart");
        AddSlab(tris, 17.0f, 33.0f, -3.0f, 3.0f, 18.0f, "LowerMid");

        return new CourseScene
        {
            Name = "OneWayDrop2043",
            TerritoryId = LeapOfFaithProtocolConstants.SylphstepTerritoryId,
            VariantCode = "3-2",
            StartPosition = startPos,
            Goal = new CourseMarker(1, "G", goalPos, new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0_Upper", upperTrophy, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1_Lower", lowerTrophy, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-5f, 12f, -5f),
            ActiveBoundsMax = new Vector3(35f, 35f, 5f),
            Collision = new CollisionMesh(tris)
        };
    }

    [Fact]
    public void TrySnapTouchdownToNextSegment_WithUncollectedTrophyAtWp0_DoesNotSkipToWp1()
    {
        var trophyPos = new Vector3(-58.41f, 24.08f, -39.53f);
        var runwayStart = new Vector3(-57.64f, 23.75f, -39.71f);
        var landedPos = new Vector3(-58.57f, 23.88f, -40.16f); // dXZ = 0.65y from trophy

        var landedJump = new JumpEdge
        {
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Sprint,
            RunwayStart = new Vector3(-54.0f, 24.0f, -36.0f),
            TakeoffPoint = new Vector3(-55.0f, 24.0f, -37.0f),
            LandingPoint = new Vector3(-58.41f, 24.08f, -39.53f)
        };
        var nextJump = new JumpEdge
        {
            Kind = JumpEdgeKind.DropOff,
            Speed = SpeedMode.Sprint,
            RunwayStart = runwayStart,
            TakeoffPoint = new Vector3(-57.40f, 23.70f, -39.90f),
            LandingPoint = new Vector3(-64.00f, 20.61f, -43.95f),
            HeadingRad = MathF.Atan2(-6.6f, -4.05f)
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = [0],
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = landedJump, EstimatedSeconds = 0.8f },
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [trophyPos, runwayStart], EstimatedSeconds = 0.3f },
                new RouteSegment { Kind = RouteSegmentKind.DropOff, Maneuver = nextJump, EstimatedSeconds = 0.7f }
            ]
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, LeapOfFaithProtocolConstants.SylphstepTerritoryId, "Sylphstep", "3-2",
            true, 0f, MovementProfile.Jog, true, false, 19.1f, 10, 1, 0, 1, 50, 50, 1.0f, 0, 0,
            new Vector3(0f, 28.5f, 23.0f), new Vector3(-15.6f, 72.6f, -203.1f), true, false, 0f,
            route, [],
            [MakeTrophy(0x40002A24u, trophyPos, 0)],
            [], null, "Test");

        bool snapped = LiveAutoPilotController.TrySnapTouchdownToNextSegment(
            route, 1, landedJump, landedPos, out int snappedWp, out string rejectReason, collisionMesh: null, course: course);

        Assert.True(snapped, rejectReason);
        Assert.Equal(0, snappedWp);
    }

    [Fact]
    public void TrySnapTouchdownToNextSegment_NoEntryInDy_FormatsReadableRejectReason()
    {
        var landedJump = new JumpEdge
        {
            Kind = JumpEdgeKind.Jump,
            LandingPoint = new Vector3(0f, 20f, 0f)
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = landedJump },
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(0f, 40f, 0f), new Vector3(2f, 40f, 0f)] }
            ]
        };

        bool snapped = LiveAutoPilotController.TrySnapTouchdownToNextSegment(
            route, 1, landedJump, new Vector3(0f, 20f, 0f), out _, out string rejectReason);

        Assert.False(snapped);
        Assert.Contains("noEntryInDy", rejectReason);
        Assert.DoesNotContain("3402823", rejectReason);
    }

    [Fact]
    public void WalkSegment_JumpTail_SteersToSamePlatformUncollectedTrophyInsteadOfJumping()
    {
        var trophyPos = new Vector3(-58.41f, 24.08f, -39.53f);
        var runwayStart = new Vector3(-57.64f, 23.75f, -39.71f);
        var playerPos = new Vector3(-58.57f, 23.88f, -40.16f); // 0.65y from trophy (old dead zone 0.42..0.85)

        var nextJump = new JumpEdge
        {
            Kind = JumpEdgeKind.DropOff,
            Speed = SpeedMode.Sprint,
            RunwayStart = runwayStart,
            TakeoffPoint = new Vector3(-57.40f, 23.70f, -39.90f),
            LandingPoint = new Vector3(-64.00f, 20.61f, -43.95f),
            HeadingRad = MathF.Atan2(-6.6f, -4.05f)
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = [0],
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [trophyPos, runwayStart], EstimatedSeconds = 0.3f },
                new RouteSegment { Kind = RouteSegmentKind.DropOff, Maneuver = nextJump, EstimatedSeconds = 0.7f }
            ]
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, LeapOfFaithProtocolConstants.SylphstepTerritoryId, "Sylphstep", "3-2",
            true, 0f, MovementProfile.Jog, true, false, 19.1f, 10, 1, 0, 1, 50, 50, 1.0f, 0, 0,
            new Vector3(0f, 28.5f, 23.0f), new Vector3(-15.6f, 72.6f, -203.1f), true, false, 0f,
            route, [],
            [MakeTrophy(0x40002A24u, trophyPos, 0)],
            [], null, "Test");

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        var cmd = ap.Tick(course, MakePlayer(playerPos, 19.1f, hasJog: true, hasSprint: true), 1f / 60f);

        // Case 1: BindToRoute clamps _autoWpIdx to wp 0 (trophy) so player walks straight into trophy instead of jumping
        Assert.False(cmd.TriggerJump);
        Assert.Equal(0, cmd.ActiveSegmentIndex);
        Assert.Equal(0, cmd.ActiveWaypointIndex);
        Assert.True(cmd.DesiredDirXZ.Y > 0.5f, $"Expected steering toward trophy (+Z), got {cmd.DesiredDirXZ}");

        // Case 2: Even if player is already standing near wp 1 (jump tail), pre-jump guard steers back to trophy
        var cmdAtTail = ap.Tick(course, MakePlayer(runwayStart, 19.12f, hasJog: true, hasSprint: true), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, cmdAtTail.SubState);
        Assert.False(cmdAtTail.TriggerJump);
        Assert.True(cmdAtTail.DesiredDirXZ.X < -0.5f, $"Expected steering back toward trophy (-X), got {cmdAtTail.DesiredDirXZ}");
    }

    [Fact]
    public void PreGoal_WithUncollectedUpstreamTrophy_ReplansThenPausesBeforeGoal()
    {
        var goalPos = new Vector3(10f, 20f, 0f);
        var missedTrophy = new Vector3(-50f, 24f, -40f);
        var route = new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = [],
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(8.5f, 20f, 0f), goalPos], EstimatedSeconds = 0.5f }
            ]
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, LeapOfFaithProtocolConstants.SylphstepTerritoryId, "Sylphstep", "3-2",
            true, 0f, MovementProfile.Jog, true, false, 60.0f, 10, 1, 0, 1, 50, 50, 1.0f, 0, 0,
            new Vector3(0f, 28.5f, 23.0f), goalPos, true, false, 0f,
            route, [],
            [MakeTrophy(0x40002A24u, missedTrophy, 0)],
            [], null, "Test");

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        var first = ap.Tick(course, MakePlayer(new Vector3(9.0f, 20f, 0f), 60.0f), 1f / 60f);
        Assert.True(first.RequestReplan);

        // Same ReplanCount after attempted replan means trophy is unreachable -> hold before Goal
        var second = ap.Tick(course, MakePlayer(new Vector3(9.0f, 20f, 0f), 60.1f), 1f / 60f);
        Assert.Equal(AutoPilotSubState.PausedOnStuck, second.SubState);
        Assert.False(second.WantsControl);
    }

    [Fact]
    public void WaitGimmickCycle_DisabledByDefault_DoesNotHoldOnStaticSmallElevatedCap()
    {
        var jump = new JumpEdge
        {
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(23.5f, 46.1f, -109.0f),
            TakeoffPoint = new Vector3(23.9f, 46.16f, -109.3f),
            LandingPoint = new Vector3(26.5f, 46.5f, -112.0f),
            HeadingRad = MathF.Atan2(2.6f, -2.7f),
            SafeLateralHalfWidth = 0.45f,
            FlightTimeNom = 0.85f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 0.9f }]
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, LeapOfFaithProtocolConstants.SylphstepTerritoryId, "Sylphstep", "3-2",
            true, 0f, MovementProfile.Jog, true, false, 88.9f, 10, 0, 0, 1, 50, 50, 1.0f, 0, 0,
            new Vector3(0f, 28.5f, 23.0f), new Vector3(-15.6f, 72.6f, -203.1f), true, false, 0f,
            route, [], [],
            [new GimmickClockState(1u, LastPulseTimeSec: 88.0f, EstimatedPeriodSec: 10.0f, PulseCount: 6)],
            null, "Test");

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        var cmd = ap.Tick(course, MakePlayer(new Vector3(23.5f, 46.1f, -109.0f), 88.9f), 1f / 60f);

        Assert.NotEqual(AutoPilotSubState.WaitGimmickCycle, cmd.SubState);
    }

    [Fact]
    public void MidCourse_UnreachableUpstreamTrophyBehindOneWayDrop_NeverBindsStartPositionRoute()
    {
        var scene = BuildOneWayDropScene();
        var ctx = ZeroBakeCourseContext.Build(scene);
        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = true };
        ctrl.EnterTerritory(scene.TerritoryId, 0f);
        ctrl.MarkPacketTrackingActive();

        var t0 = scene.Trophies[0].Position;
        var t1 = scene.Trophies[1].Position;
        var midPlayerPos = new Vector3(20.0f, 18.0f, 0f);

        ctrl.UpdatePlayer(MakePlayer(midPlayerPos, 10.0f));
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x40001001u, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, t0),
            new LiveObjectSnapshot(0x40001002u, LeapOfFaithProtocolConstants.SilverTrophyBaseId, t1)
        ], 10.0f);
        ctrl.AttachZeroBakeContext(ctx, "3-2", confident: true, precomputedInitial: null);
        ctrl.ForceReplan();

        Assert.True(WaitUntil(() =>
        {
            ctrl.UpdatePlayer(MakePlayer(midPlayerPos, 10.2f));
            var s = ctrl.GetSnapshot();
            return !s.IsEmergencyReplanInProgress && s.CurrentRoute is { GoalReachable: true, Segments.Count: > 0 };
        }));

        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
        var snap = ctrl.GetSnapshot();
        Assert.NotNull(snap.CurrentRoute);
        Assert.True(snap.CurrentRoute!.GoalReachable);
        // Must contain reachable downstream trophy slot (1), NOT StartPosition anchor
        Assert.Contains(1, snap.CurrentRoute.TrophyOrder);
        Assert.DoesNotContain(0, snap.CurrentRoute.TrophyOrder);
        var firstWp = snap.CurrentRoute.Segments[0].Waypoints[0];
        Assert.True(Vector3.Distance(firstWp, midPlayerPos) < 5.0f, $"Route anchored too far from player: {firstWp}");
        Assert.True(MathF.Abs(firstWp.Y - scene.StartPosition.Y) > 6.0f, $"Route incorrectly fell back to StartPosition Y={scene.StartPosition.Y}");
    }
}
