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

public sealed class V3Nym0005RegressionTests
{
    private static void AddSlab(List<CollisionTriangle> tris, float minX, float maxX, float minZ, float maxZ, float y, string tag)
    {
        var box = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(minX, y - 0.8f, minZ), new Vector3(maxX, y, maxZ));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, tris);
    }

    private static LivePlayerSnapshot MakePlayer(Vector3 pos, float timeSec, JumpState state = JumpState.Grounded, bool hasJog = true, bool hasSprint = false) =>
        new(timeSec, pos, 0f, Vector3.Zero, 0f, state != JumpState.Grounded, false, hasJog, hasSprint, false, 0f, false, false, state);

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
    public void SprintActive_PreSynthesizedSprintWalkJump_PreservesPhysicsVerifiedTakeoffPoint()
    {
        var orig = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Walk,
            RunwayStart = new Vector3(15.03f, 131.40f, 83.25f),
            TakeoffPoint = new Vector3(15.04f, 131.40f, 83.30f),
            LipOrigin = new Vector3(15.09f, 131.40f, 83.75f),
            LandingPoint = new Vector3(15.05f, 132.58f, 85.27f),
            HeadingRad = 0f,
            TargetLiftoffSpeed = FfxivPhysicsConstants.SprintWalkSpeed,
            MinLiftoffSpeed = 2.60f,
            MaxLiftoffSpeed = FfxivPhysicsConstants.SprintWalkSpeed,
            FlightTimeNom = 0.56f,
            SupportsRolling = true
        };

        // Under Sprint, a pre-synthesized SprintWalk uphill jump must never be rewritten
        // by the Sprint partial-ramp branch (accel=30) closer to the vertical step wall.
        var adaptedSprint = DynamicJumpAdapter.AdaptEdgeForSpeed(
            orig,
            MovementProfile.Jog,
            sprintActive: true,
            moonsporeActive: false);
        Assert.Equal(SpeedMode.Walk, adaptedSprint.Speed);
        Assert.Equal(orig.TakeoffPoint, adaptedSprint.TakeoffPoint);
        Assert.Equal(FfxivPhysicsConstants.SprintWalkSpeed, adaptedSprint.TargetLiftoffSpeed, 3);

        // Once Sprint expires back to Jog, Walk speed smoothly caps to JogWalkSpeed (2.88)
        // while still preserving the physics-verified takeoff point.
        var adaptedJog = DynamicJumpAdapter.AdaptEdgeForSpeed(
            orig,
            MovementProfile.Jog,
            sprintActive: false,
            moonsporeActive: false);
        Assert.Equal(SpeedMode.Walk, adaptedJog.Speed);
        Assert.Equal(orig.TakeoffPoint, adaptedJog.TakeoffPoint);
        Assert.Equal(FfxivPhysicsConstants.JogWalkSpeed, adaptedJog.TargetLiftoffSpeed, 3);
    }

    [Fact]
    public void TrophyDwell_StepsInside024yBeforeStandFlush_Preventing036yDeadEndMiss()
    {
        var trophyPos = new Vector3(64.202f, 147.060f, 207.779f);
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(65.293f, 147.060f, 206.239f), trophyPos],
                    EstimatedSeconds = 0.35f
                }
            ]
        };
        var trophies = new List<TrackedTrophySlot>
        {
            new(0x400060e7u, 2009590u, "Bronze", 9, trophyPos, 1, true, false, false, 9, 29.79f, null, 0f)
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, LeapOfFaithProtocolConstants.NymTerritoryId, "Nym", "1-1",
            true, 78.78f, MovementProfile.Jog, true, false, 78.78f, 10, 9, 9, 1, 50, 50, 1.0f, 0, 0,
            new Vector3(31.5f, 122.4f, 41.7f), new Vector3(114.3f, 151.1f, 208.5f), true, false, 0f,
            route, [], trophies, [], null, "Test");

        var ap = new LiveAutoPilotController { Options = new AutoPilotOptions(WaitForTrophyAck: true, UseAsyncTrophyAck: true) };
        ap.StartContinuous();

        // At 0.357y (where retail TX466 failed to ACK): must keep stepping inward via Walk, NOT Stand/flush.
        var o357 = ap.Tick(course, MakePlayer(new Vector3(64.440f, 147.060f, 207.513f), 78.78f), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, o357.SubState);
        Assert.Equal(SpeedMode.Walk, o357.DesiredSpeed);

        // At 0.166y (inside 0.24y calibrated Stand radius): stops cleanly for TX466 flush.
        var o166 = ap.Tick(course, MakePlayer(new Vector3(64.264f, 147.060f, 207.625f), 78.82f), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, o166.SubState);
        Assert.Equal(SpeedMode.Stand, o166.DesiredSpeed);
    }

    [Fact]
    public void AirbornePendingAckTimeout_TriggersImmediateEmergencyRollbackOnLanding()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -3.0f, 3.0f, 0.0f, 16.0f, 0.0f, "Deck");
        var scene = new CourseScene
        {
            Name = "AirborneAckRollback",
            TerritoryId = 899,
            VariantCode = "1-1-rb",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 14.0f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", new Vector3(0f, 0f, 3.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1", new Vector3(0f, 0f, 11.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(5f, 5f, 18f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var tl = PlayerSpeedTimeline.DefaultJog;
        var initial = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0, 1], in tl);
        Assert.True(initial.Route.GoalReachable);

        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = true };
        ctrl.EnterTerritory(899u, 0f);
        ctrl.MarkPacketTrackingActive();
        ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, 0.1f));
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x4001u, 2009590u, scene.Trophies[0].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x4002u, 2009590u, scene.Trophies[1].Position, 0, 0, 0)
        ], 0.1f);
        ctrl.AttachZeroBakeContext(ctx, "1-1-rb", confident: true, initial);

        // Touch T0 inside 0.28y to start pending-ACK clock at t=0.2s
        ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, 0f, 3.10f), 0.2f, JumpState.Grounded));
        // Jump away while ACK never arrives; timeout expires while airborne at t=1.8s
        ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, 1.0f, 8.0f), 1.8f, JumpState.Falling));
        Assert.False(ctrl.GetSnapshot().IsEmergencyReplanInProgress);

        // Landing after timeout must immediately trigger an emergency rollback replan
        // (not a horizon-locked discovery solve that skips T0).
        int replansBeforeLand = ctrl.GetSnapshot().ReplanCount;
        ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, 0f, 8.5f), 2.0f, JumpState.Grounded));
        Assert.True(ctrl.GetSnapshot().IsEmergencyReplanInProgress || ctrl.GetSnapshot().ReplanCount > replansBeforeLand);
        Assert.True(WaitUntil(() =>
        {
            ctrl.UpdatePlayer(MakePlayer(new Vector3(0f, 0f, 8.5f), 2.1f, JumpState.Grounded));
            var s = ctrl.GetSnapshot();
            return !s.IsEmergencyReplanInProgress && s.ReplanCount > replansBeforeLand;
        }));
        Assert.Contains(0, ctrl.GetSnapshot().CurrentRoute!.TrophyOrder);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
    }

    [Fact]
    public void ServerTrophyAck_WithFarDownstreamAoiTrophyInFlight_ContinuesWithoutEmergencyStop()
    {
        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -3.0f, 3.0f, 0.0f, 65.0f, 0.0f, "LongDeck");
        var scene = new CourseScene
        {
            Name = "FarAoiAckTest",
            TerritoryId = 899,
            VariantCode = "1-1-aoi",
            StartPosition = new Vector3(0f, 0f, 1.0f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 62.0f), new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", new Vector3(0f, 0f, 5.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1", new Vector3(0f, 0f, 12.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(4, "T2", new Vector3(0f, 0f, 55.0f), new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(-5f, -3f, -2f),
            ActiveBoundsMax = new Vector3(5f, 5f, 66f),
            Collision = new CollisionMesh(tris)
        };

        var ctx = ZeroBakeCourseContext.Build(scene);
        var tl = PlayerSpeedTimeline.DefaultJog;
        var initial = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [0, 1], in tl);
        Assert.True(initial.Route.GoalReachable);

        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = true };
        ctrl.EnterTerritory(899u, 0f);
        ctrl.MarkPacketTrackingActive();
        ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, 0.1f));
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x4001u, 2009590u, scene.Trophies[0].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x4002u, 2009590u, scene.Trophies[1].Position, 0, 0, 0)
        ], 0.1f);
        ctrl.AttachZeroBakeContext(ctx, "1-1-aoi", confident: true, initial);

        // Player touches T0, then far-downstream T2 (>25y away, >12y past T1) streams into AOI right before ACK
        ctrl.UpdatePlayer(MakePlayer(scene.Trophies[0].Position, 1.0f));
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x4001u, 2009590u, scene.Trophies[0].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x4002u, 2009590u, scene.Trophies[1].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x4003u, 2009590u, scene.Trophies[2].Position, 0, 0, 0)
        ], 1.1f);

        // T0 ACK arrives while T2 is unplanned in currentRoute: must NOT trigger emergency stop freeze!
        ctrl.OnParsedRxEvent(new ParsedRxSelfEvent(
            RxSelfEventKind.ServerTrophyAck,
            new ServerTrophyAckEvent(0x80040011u, 0),
            default,
            default,
            default), 1.2f);

        var snap = ctrl.GetSnapshot();
        Assert.False(snap.IsEmergencyReplanInProgress);
        Assert.Equal(1, snap.CollectedTrophyCount);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
    }
}
