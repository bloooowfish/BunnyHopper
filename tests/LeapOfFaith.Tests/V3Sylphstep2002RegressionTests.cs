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

public sealed class V3Sylphstep2002RegressionTests
{
    private static void AddSlab(List<CollisionTriangle> tris, float minX, float maxX, float minZ, float maxZ, float y, string tag)
    {
        var box = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(minX, y - 0.8f, minZ), new Vector3(maxX, y, maxZ));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, tris);
    }

    private static CourseScene BuildSyntheticSylphstepScene()
    {
        var entryStart = new Vector3(0f, 28.5f, 23.0f);
        var canopyRespawn = new Vector3(1.0f, 17.19f, -28.0f);
        var t0 = new Vector3(4.0f, 17.19f, -28.0f);
        var t1 = new Vector3(7.0f, 17.19f, -28.0f);
        var goal = new Vector3(10.0f, 17.19f, -28.0f);

        var tris = new List<CollisionTriangle>();
        AddSlab(tris, -3.0f, 3.0f, 4.0f, 26.0f, 28.5f, "EntryDeck");
        AddSlab(tris, -1.5f, 12.5f, -30.5f, -25.5f, 17.19f, "CanopyDeck");

        return new CourseScene
        {
            Name = "Sylphstep 2002 Regression",
            TerritoryId = LeapOfFaithProtocolConstants.SylphstepTerritoryId,
            VariantCode = "1-2",
            StartPosition = entryStart,
            Goal = new CourseMarker(1, "G", goal, new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", t0, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1", t1, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            Updrafts =
            [
                new UpdraftPad("Entry Launch", new Vector3(0f, 28.5f, 6.0f), 3.0f, canopyRespawn, FlightSeconds: 2.21f)
            ],
            ActiveBoundsMin = new Vector3(-5f, 14f, -32f),
            ActiveBoundsMax = new Vector3(15f, 32f, 28f),
            Collision = new CollisionMesh(tris)
        };
    }

    private static LivePlayerSnapshot MakePlayer(Vector3 pos, float timeSec, bool hasJog = true) =>
        new(timeSec, pos, 0f, Vector3.Zero, 0f, false, false, hasJog, false, false, 0f, false, false, JumpState.Grounded);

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
    public void FallBlacklist_CoversSiblingPortalsOfTheSameCapPair()
    {
        var bl = new FailedManeuverBlacklist();
        bl.RegisterFailure(new Vector3(-22.41f, 67.28f, -199.57f), new Vector3(-19.76f, 69.14f, -201.64f), FailedManeuverBlacklist.FallReason);
        // Sibling direct 105 -> 113 portal the solver picks next, then the 105 -> 112 stepping stone
        Assert.True(bl.IsBlacklisted(new JumpEdge { TakeoffPoint = new Vector3(-22.33f, 67.28f, -198.77f), LandingPoint = new Vector3(-19.64f, 69.10f, -201.46f) }));
        Assert.False(bl.IsBlacklisted(new JumpEdge { TakeoffPoint = new Vector3(-22.58f, 67.35f, -198.57f), LandingPoint = new Vector3(-20.77f, 68.23f, -199.29f) }));
    }

    // Ramp ending at x = 0.5 plus a flat or domed landing block whose top is at landingY
    private static CollisionMesh BuildRimScene(float grade, float landingY, float frontRimDrop)
    {
        static void Quad(List<CollisionTriangle> tris, Vector3 a, Vector3 b, Vector3 c, Vector3 d)
        {
            tris.Add(new CollisionTriangle(a, b, c, ColliderMaterialFlags.None));
            tris.Add(new CollisionTriangle(a, c, d, ColliderMaterialFlags.None));
        }
        var tris = new List<CollisionTriangle>();
        Quad(tris, new(-3f, 3f * grade, -2f), new(-3f, 3f * grade, 2f), new(0.5f, -0.5f * grade, 2f), new(0.5f, -0.5f * grade, -2f));
        Quad(tris, new(3.4f, landingY - frontRimDrop, -2f), new(3.4f, landingY - frontRimDrop, 2f), new(4f, landingY, 2f), new(4f, landingY, -2f));
        Quad(tris, new(4f, landingY, -2f), new(4f, landingY, 2f), new(6f, landingY, 2f), new(6f, landingY, -2f));
        return new CollisionMesh(tris);
    }

    private static JumpEdge MakeRimEdge(float landingY) => new()
    {
        Kind = JumpEdgeKind.Jump,
        TakeoffPoint = Vector3.Zero,
        LipOrigin = new Vector3(0.5f, 0f, 0f),
        LandingPoint = new Vector3(4.2f, landingY, 0f),
        HeadingRad = MathF.PI * 0.5f,
        TargetLiftoffSpeed = 7.2f
    };

    [Theory]
    [InlineData(0f, 1.60f, 0f, false)]     // level takeoff, 0.20y above a flat rim
    [InlineData(0.55f, 1.60f, 0f, true)]   // same jump, height lost on a downhill takeoff
    [InlineData(0f, 1.83f, 0f, true)]      // T1098 3-2 t=94.61 / T792 3-2 t=81.98: 0.03y short of a flat rim
    [InlineData(0f, 1.83f, 0.25f, false)]  // same landing height, but the domed cap is entered over a lower rim
    public void LacksRimClearance_ComparesApexWithFrontRimNotLandingPoint(float grade, float landingY, float rimDrop, bool lacks)
    {
        Assert.Equal(lacks, OnlineJumpSynthesizerV3.LacksRimClearance(BuildRimScene(grade, landingY, rimDrop), MakeRimEdge(landingY)));
    }

    [Fact]
    public void RimClearanceRisk_PricesTightJumpsAndMakesSubRimJumpsLastResort()
    {
        Assert.Equal(0f, OnlineJumpSynthesizerV3.RimClearanceRisk(BuildRimScene(0f, 1.60f, 0f), MakeRimEdge(1.60f)));
        Assert.InRange(OnlineJumpSynthesizerV3.RimClearanceRisk(BuildRimScene(0f, 1.78f, 0f), MakeRimEdge(1.78f)), 0.05f, 0.20f);
        Assert.Equal(1f, OnlineJumpSynthesizerV3.RimClearanceRisk(BuildRimScene(0f, 1.83f, 0f), MakeRimEdge(1.83f)));
    }

    [Fact]
    public void PendingAckExcludedTrophy_ServerTrophyAck_DoesNotTriggerFalseEmergencyReplan()
    {
        var scene = BuildSyntheticSylphstepScene();
        var ctx = ZeroBakeCourseContext.Build(scene);
        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = true };
        ctrl.EnterTerritory(LeapOfFaithProtocolConstants.SylphstepTerritoryId, 0f);
        ctrl.MarkPacketTrackingActive();

        var canopyStart = scene.Updrafts[0].DestinationPosition;
        var t0Pos = scene.Trophies[0].Position;
        var t1Pos = scene.Trophies[1].Position;

        var tl = PlayerSpeedTimeline.DefaultJog;
        var initial = ZeroBakeTourSolver.Solve(ctx, canopyStart, [0, 1], in tl);
        Assert.True(initial.Route.GoalReachable);

        ctrl.UpdatePlayer(MakePlayer(canopyStart, 0.5f));
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x40000001u, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, t0Pos),
            new LiveObjectSnapshot(0x40000002u, LeapOfFaithProtocolConstants.SilverTrophyBaseId, t1Pos)
        ], 0.5f);
        ctrl.AttachZeroBakeContext(ctx, "1-2", confident: true, initial);

        // Stand directly on T0 so UpdatePendingTrophyAcks marks PendingAckSinceSec
        ctrl.UpdatePlayer(MakePlayer(t0Pos, 1.0f));

        // Force an async route solve that excludes pending-ACK T0 (contains only T1)
        ctrl.ForceReplan();
        Assert.True(WaitUntil(() =>
        {
            ctrl.UpdatePlayer(MakePlayer(t0Pos, 1.2f));
            var s = ctrl.GetSnapshot();
            return !s.IsEmergencyReplanInProgress && s.CurrentRoute is { GoalReachable: true };
        }));

        Assert.DoesNotContain(0, ctrl.GetSnapshot().CurrentRoute!.TrophyOrder);
        Assert.Contains(1, ctrl.GetSnapshot().CurrentRoute!.TrophyOrder);

        // Now delayed ServerTrophyAck arrives for T0: must continue cleanly without emergency replan
        int replansBeforeAck = ctrl.GetSnapshot().ReplanCount;
        ctrl.OnParsedRxEvent(new ParsedRxSelfEvent(
            RxSelfEventKind.ServerTrophyAck,
            new ServerTrophyAckEvent(LeapOfFaithProtocolConstants.SylphstepDirectorId, 0),
            default,
            default,
            default), 1.3f);

        var snapAfterAck = ctrl.GetSnapshot();
        Assert.False(snapAfterAck.IsEmergencyReplanInProgress);
        Assert.Equal(replansBeforeAck, snapAfterAck.ReplanCount);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
    }

    [Fact]
    public void SylphstepCanopyAbyssRespawn_RecognizesEntryLaunchDestinationAndBlacklistsFallJump()
    {
        var scene = BuildSyntheticSylphstepScene();
        var ctx = ZeroBakeCourseContext.Build(scene);
        var ctrl = new LiveCourseController { UseAsyncBackgroundReplan = true };
        ctrl.EnterTerritory(LeapOfFaithProtocolConstants.SylphstepTerritoryId, 0f);
        ctrl.MarkPacketTrackingActive();

        var canopyRespawn = scene.Updrafts[0].DestinationPosition;
        var badJump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(4.0f, 17.19f, -28.0f),
            TakeoffPoint = new Vector3(5.0f, 17.19f, -28.0f),
            LipOrigin = new Vector3(5.5f, 17.19f, -28.0f),
            LandingPoint = new Vector3(9.0f, 17.19f, -28.0f),
            HeadingRad = MathF.PI * 0.5f,
            PhysicalSeconds = 0.7f
        };
        var fakeRoute = new PlannedRoute
        {
            GoalReachable = true,
            TrophyOrder = [0],
            ReachableTrophyIndices = [0],
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [canopyRespawn, badJump.RunwayStart], EstimatedSeconds = 0.5f },
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = badJump, EstimatedSeconds = 0.7f }
            ],
            TotalEstimatedSeconds = 1.2f
        };

        ctrl.UpdatePlayer(MakePlayer(badJump.TakeoffPoint, 1.0f));
        ctrl.SyncVisibleObjects([new LiveObjectSnapshot(0x40000001u, LeapOfFaithProtocolConstants.GoldTrophyBaseId, scene.Trophies[0].Position)], 1.0f);
        ctrl.AttachZeroBakeContext(ctx, "1-2", confident: true, new ZeroBakeSolveReport(fakeRoute, 5.0, 1, 1, 0, 0));
        ctrl.SyncProgressFromAutoPilot(segIdx: 1, wpIdx: 0);

        // Simulate abyss fall and respawn teleport to Sylphstep canopy (1, 17.19, -28), NOT entry deck (0, 28.5, 23)
        ctrl.UpdatePlayer(MakePlayer(new Vector3(9.0f, 0.0f, -28.0f), 10.0f));
        ctrl.UpdatePlayer(MakePlayer(canopyRespawn, 11.0f));

        Assert.True(ctrl.FailedManeuvers.Count >= 1);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
        Assert.True(WaitUntil(() =>
        {
            ctrl.UpdatePlayer(MakePlayer(canopyRespawn, 11.2f));
            return !ctrl.GetSnapshot().IsEmergencyReplanInProgress;
        }));
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
    }

    [Fact]
    public void UpdraftSegment_DoesNotHoldOutsidePadForGimmickClock()
    {
        var updraft = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Updraft,
            Speed = SpeedMode.Stand,
            RunwayStart = new Vector3(-6.97f, 12.37f, -95.03f),
            TakeoffPoint = new Vector3(-6.97f, 12.37f, -95.03f),
            LandingPoint = new Vector3(1.0f, 45.0f, -100.0f),
            FlightTimeNom = 2.0f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Updraft, Maneuver = updraft, EstimatedSeconds = 2.0f }],
            TotalEstimatedSeconds = 2.0f
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "1-2", true, 0f, MovementProfile.Jog,
            true, false, 51.03f, 10, 0, 0, 1, 50, 50, 2.0f, 0, 0,
            new Vector3(0f, 28.5f, 23.0f), new Vector3(0f, 69.0f, -205.5f), true, false, 0f,
            route, [], [],
            [new GimmickClockState(1u, LastPulseTimeSec: 42.93f, EstimatedPeriodSec: 10.0f, PulseCount: 5)],
            null, "Test");

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        var player = MakePlayer(new Vector3(-6.97f, 12.37f, -94.25f), 51.03f); // 0.78y outside updraft pad
        var outCmd = ap.Tick(course, player, 1f / 60f);

        Assert.Equal(AutoPilotSubState.ApproachUpdraft, outCmd.SubState);
        Assert.NotEqual(SpeedMode.Stand, outCmd.DesiredSpeed);
    }
}
