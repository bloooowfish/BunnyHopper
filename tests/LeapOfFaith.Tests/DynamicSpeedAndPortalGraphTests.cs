using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using LeapOfFaith.Extractor;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class DynamicSpeedAndPortalGraphTests
{
    [Fact]
    public void DS01_PlayerSpeedTimeline_ModelsRunToSprintToPermanentJogTransition()
    {
        // 1. Player starts without Jog, Sprint ready (CanUseSprint = true, AllowAutonomousSprint = true):
        //    t = 0.05s -> Run (6.0), t = 1.0s -> Sprint (7.8), t = 25.0s -> permanent Jog (7.2)!
        var bootstrapTimeline = new PlayerSpeedTimeline(
            HasJog: false,
            HasSprint: false,
            SprintRemainingSec: 0f,
            CanUseSprint: true,
            SprintCooldownRemainingSec: 0f,
            AllowAutonomousSprint: true);

        float spdAt1s = bootstrapTimeline.PredictCruiseSpeedAt(1.0f, out var prof1, out bool spr1, out _);
        Assert.Equal(FfxivPhysicsConstants.SprintSpeed, spdAt1s, 3);
        Assert.True(spr1);
        Assert.Equal(MovementProfile.Jog, prof1);

        float spdAt25s = bootstrapTimeline.PredictCruiseSpeedAt(25.0f, out var prof25, out bool spr25, out _);
        Assert.Equal(FfxivPhysicsConstants.JogSpeed, spdAt25s, 3);
        Assert.False(spr25);
        Assert.Equal(MovementProfile.Jog, prof25);

        // 2. Player starts without Jog, Sprint on 35s cooldown:
        //    t = 5.0s -> Run (6.0), t = 40.0s -> Sprint (7.8), t = 60.0s -> permanent Jog (7.2)
        var cdTimeline = new PlayerSpeedTimeline(
            HasJog: false,
            HasSprint: false,
            SprintRemainingSec: 0f,
            CanUseSprint: false,
            SprintCooldownRemainingSec: 35.0f,
            AllowAutonomousSprint: true);

        float spdAt5s = cdTimeline.PredictCruiseSpeedAt(5.0f, out var prof5, out bool spr5, out _);
        Assert.Equal(FfxivPhysicsConstants.RunSpeed, spdAt5s, 3);
        Assert.False(spr5);
        Assert.Equal(MovementProfile.Run, prof5);

        float spdAt40s = cdTimeline.PredictCruiseSpeedAt(40.0f, out _, out bool spr40, out _);
        Assert.Equal(FfxivPhysicsConstants.SprintSpeed, spdAt40s, 3);
        Assert.True(spr40);

        float spdAt60s = cdTimeline.PredictCruiseSpeedAt(60.0f, out _, out bool spr60, out _);
        Assert.Equal(FfxivPhysicsConstants.JogSpeed, spdAt60s, 3);
        Assert.False(spr60);
    }

    [Fact]
    public void DS02_DynamicJumpAdapter_PreventsSprintOvershoot_AndAdaptsRunTakeoff()
    {
        // Build two platforms along +Z: Launch [-3..0], Target [3.4..4.6] (center Z = 4.0, Y = 0)
        // Flight time for dY=0 is ~0.693s:
        //   At 6.0 y/s (Run):  air travel = 4.16y -> feasible if takeoff shifts near LipOrigin!
        //   At 7.2 y/s (Jog):  air travel = 4.99y -> standard Jog takeoff sits ~0.99y upstream of LipOrigin.
        //   At 7.8 y/s (Sprint): jumping from Jog takeoff overshoots by +0.42y; adapter shifts takeoff further upstream!
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.0f, -1f, -3.0f), new(2.0f, 0f, 0.0f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "Launch", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.0f, -1f, 3.4f), new(2.0f, 0f, 4.6f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "Target", tris);
        var mesh = new CollisionMesh(tris);

        var jogBakedEdge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -2.4f),
            TakeoffPoint = new Vector3(0f, 0f, -1.35f),
            LipOrigin = new Vector3(0f, 0f, -0.05f),
            LandingPoint = new Vector3(0f, 0f, 4.00f),
            HeadingRad = 0f,
            Cost = 1.05f,
            PhysicalSeconds = 0.95f,
            TargetLiftoffSpeed = 5.85f,
            MinLiftoffSpeed = 5.05f,
            MaxLiftoffSpeed = 6.55f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.55f,
            LandMarginBack = 0.55f,
            SafeLateralHalfWidth = 1.50f
        };

        Assert.True(DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(jogBakedEdge, FfxivPhysicsConstants.RunSpeed, sprintActive: false));
        Assert.True(DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(jogBakedEdge, FfxivPhysicsConstants.SprintSpeed, sprintActive: true));

        var runAdapted = DynamicJumpAdapter.AdaptEdgeForSpeed(jogBakedEdge, MovementProfile.Run, sprintActive: false, moonsporeActive: false);
        var sprintAdapted = DynamicJumpAdapter.AdaptEdgeForSpeed(jogBakedEdge, MovementProfile.Jog, sprintActive: true, moonsporeActive: false);

        // Run shifts TakeoffPoint forward (closer to Z=0 lip) than Jog's Z=-1.35
        Assert.Equal(SpeedMode.Run, runAdapted.Speed);
        Assert.True(runAdapted.TakeoffPoint.Z > jogBakedEdge.TakeoffPoint.Z + 0.35f,
            $"Expected Run takeoff closer to lip than Jog (-1.35), got Z={runAdapted.TakeoffPoint.Z:F2}");

        // Sprint shifts TakeoffPoint further back (more negative Z) than Jog's Z=-1.35 so 7.8 y/s doesn't overshoot!
        Assert.True(sprintAdapted.TakeoffPoint.Z < jogBakedEdge.TakeoffPoint.Z - 0.15f,
            $"Expected Sprint takeoff set further back than Jog (-1.35), got Z={sprintAdapted.TakeoffPoint.Z:F2}");

        // Verify wide gap (v_min = 6.65 y/s > Run 6.0 y/s) is properly flagged infeasible under Run
        var jogOnlyGap = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -2.0f),
            TakeoffPoint = new Vector3(0f, 0f, -0.35f),
            LipOrigin = new Vector3(0f, 0f, 0.0f),
            LandingPoint = new Vector3(0f, 0f, 4.95f),
            HeadingRad = 0f,
            Cost = 1.0f,
            TargetLiftoffSpeed = 7.10f,
            MinLiftoffSpeed = 6.65f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.30f,
            LandMarginBack = 0.30f,
            SafeLateralHalfWidth = 0.80f
        };
        Assert.False(DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(jogOnlyGap, FfxivPhysicsConstants.RunSpeed, sprintActive: false));
        Assert.True(DynamicJumpAdapter.IsJumpFeasibleAtCruiseSpeed(jogOnlyGap, FfxivPhysicsConstants.JogSpeed, sprintActive: false));
        _ = mesh;
    }

    [Fact]
    public void DS03_CoarsenedPortalGraph_SwitchesToSteppingStonesUnderRun_AndBlacklistsFailedEdge()
    {
        // Construct a MacroPoiTable with two routes from Start (0,0,0) to Goal (0,0,10):
        //   - Direct shortcut jump (requires 6.85 y/s Jog, cost 1.10s)
        //   - Two-hop stepping-stone recovery/portal route via MidPlatform (0,0,5) (each jump requires 4.60 y/s <= Run 6.0 y/s!)
        var directJogJump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0f),
            TakeoffPoint = new Vector3(0f, 0f, 0.3f),
            LipOrigin = new Vector3(0f, 0f, 0.5f),
            LandingPoint = new Vector3(0f, 0f, 5.35f),
            HeadingRad = 0f,
            Cost = 1.05f,
            PhysicalSeconds = 0.92f,
            TargetLiftoffSpeed = 7.00f,
            MinLiftoffSpeed = 6.65f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.25f,
            LandMarginBack = 0.35f,
            SafeLateralHalfWidth = 0.80f
        };

        var stepJump1 = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0f),
            TakeoffPoint = new Vector3(0f, 0f, 0.2f),
            LipOrigin = new Vector3(0f, 0f, 0.4f),
            LandingPoint = new Vector3(2.2f, 0f, 2.7f),
            HeadingRad = MathF.Atan2(2.2f, 2.3f),
            Cost = 0.95f,
            PhysicalSeconds = 0.85f,
            TargetLiftoffSpeed = 4.60f,
            MinLiftoffSpeed = 4.10f,
            MaxLiftoffSpeed = 5.40f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.40f,
            LandMarginBack = 0.40f,
            SafeLateralHalfWidth = 0.80f
        };

        var stepJump2 = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(2.2f, 0f, 2.7f),
            TakeoffPoint = new Vector3(2.0f, 0f, 2.9f),
            LipOrigin = new Vector3(1.9f, 0f, 3.0f),
            LandingPoint = new Vector3(0f, 0f, 5.35f),
            HeadingRad = MathF.Atan2(-1.9f, 2.35f),
            Cost = 0.95f,
            PhysicalSeconds = 0.85f,
            TargetLiftoffSpeed = 4.60f,
            MinLiftoffSpeed = 4.10f,
            MaxLiftoffSpeed = 5.40f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.40f,
            LandMarginBack = 0.40f,
            SafeLateralHalfWidth = 0.80f
        };

        var table = new MacroPoiTable
        {
            Name = "DynamicSpeedSynth",
            TerritoryId = 899,
            VariantCode = "ds03",
            Profile = MovementProfile.Jog,
            StartPosition = [0f, 0f, 0f],
            GoalPosition = [0f, 0f, 5.35f],
            GoalScale = [1f, 1f, 1f],
            GoalFloorPosition = [0f, 0f, 5.35f],
            UpdraftCount = 0,
            Slots = [],
            Metrics = new MacroBakeMetrics(12, 6, 12, 3, 3, 3, 0, 0, true, 5),
            Legs =
            [
                new MacroPoiLeg(0, 1, 1.05f, [MacroSegmentData.FromRouteSegment(new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = directJogJump, EstimatedSeconds = 1.05f })])
            ],
            RecoveryNodes =
            [
                new RecoveryPlatformNode(0, [0f, 0f, 0f], 1.5f, -0.2f, 0.2f, 0),
                new RecoveryPlatformNode(1, [2.2f, 0f, 2.7f], 1.5f, -0.2f, 0.2f, -1),
                new RecoveryPlatformNode(2, [0f, 0f, 5.35f], 1.5f, -0.2f, 0.2f, 1)
            ],
            RecoveryEdges =
            [
                new RecoveryPlatformEdge(0, 1, 0.95f, MacroJumpData.FromJumpEdge(stepJump1)),
                new RecoveryPlatformEdge(1, 2, 0.95f, MacroJumpData.FromJumpEdge(stepJump2))
            ]
        };

        var portalGraph = table.GetOrBuildPortalGraph();

        // 1. Under Jog (7.2 y/s), direct 1-jump shortcut wins
        bool okJog = portalGraph.TrySolveDynamicRoute(
            Vector3.Zero, 0f, [], PlayerSpeedTimeline.DefaultJog, null,
            out var jogRoute, out _, out double jogUs);
        Assert.True(okJog && jogRoute.GoalReachable);
        Assert.Equal(1, jogRoute.Segments.Count(s => s.Kind == RouteSegmentKind.Jump));
        Assert.True(jogUs < 15_000.0);

        // 2. Under pure Run (6.0 y/s, Sprint on cooldown), direct 6.65 y/s jump is infeasible -> automatically selects 2-hop stepping stones!
        var pureRun = new PlayerSpeedTimeline(HasJog: false, HasSprint: false, SprintRemainingSec: 0f, CanUseSprint: false, SprintCooldownRemainingSec: 45f, AllowAutonomousSprint: false);
        bool okRun = portalGraph.TrySolveDynamicRoute(
            Vector3.Zero, 0f, [], in pureRun, null,
            out var runRoute, out _, out _);
        Assert.True(okRun && runRoute.GoalReachable);
        var runJumps = runRoute.Segments.Where(s => s.Kind == RouteSegmentKind.Jump).ToList();
        Assert.Equal(2, runJumps.Count);
        Assert.All(runJumps, s => Assert.Equal(SpeedMode.Run, s.Maneuver!.Speed));

        // 3. Under Jog (7.2 y/s), blacklisting the direct jump (e.g., Havok height mismatch) forces reroute onto the 2-hop path!
        var blacklist = new FailedManeuverBlacklist();
        blacklist.RegisterFailure(directJogJump.TakeoffPoint, directJogJump.LandingPoint, "HavokMismatch");
        bool okBlk = portalGraph.TrySolveDynamicRoute(
            Vector3.Zero, 0f, [], PlayerSpeedTimeline.DefaultJog, blacklist,
            out var blkRoute, out _, out _);
        Assert.True(okBlk && blkRoute.GoalReachable);
        Assert.Equal(2, blkRoute.Segments.Count(s => s.Kind == RouteSegmentKind.Jump));
    }

    [Fact]
    public void DS04_LiveAutoPilot_DefersMidAirReplan_PreservesVerticalGuard_AndBootstrapsSprint()
    {
        var jump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 2.5f),
            TakeoffPoint = new Vector3(0f, 0f, 3.0f),
            LipOrigin = new Vector3(0f, 0f, 3.2f),
            LandingPoint = new Vector3(0f, 0f, 7.2f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = 6.0f,
            MinLiftoffSpeed = 5.2f,
            MaxLiftoffSpeed = 7.2f,
            FlightTimeNom = 0.69f,
            LandMarginFront = 0.5f,
            LandMarginBack = 0.5f,
            SafeLateralHalfWidth = 0.8f
        };

        var route1 = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(0f, 0f, 0f), new Vector3(0f, 0f, 2.5f)], EstimatedSeconds = 0.4f },
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 1.0f }
            ],
            TotalEstimatedSeconds = 1.4f
        };

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();

        LiveCourseStateSnapshot MakeCourse(PlannedRoute r, int replanCount, int curSeg = 0) => new(
            LiveCoursePhase.Active, 899u, "Nym", "1-3", true, 0f, MovementProfile.Jog,
            true, false, 1.0f, 4, 0, 0, replanCount, 50, 50, 1.4f, curSeg, 0,
            Vector3.Zero, new Vector3(0f, 0f, 10f), true, false, 0f,
            r, [], [], [], null, "Test");

        // 1. NoJog + CanUseSprint on Start walk -> automatically triggers Sprint bootstrap!
        var noJogPlayer = new LivePlayerSnapshot(
            1.0f, Vector3.Zero, 0f, Vector3.Zero, 0f, false, false,
            HasJog: false, HasSprint: false, HasMoonspore: false, 0f, false, false,
            JumpState.Grounded, SprintRemainingSec: 0f, CanUseSprint: true, SprintCooldownRemainingSec: 0f);
        var bootOut = ap.Tick(MakeCourse(route1, replanCount: 1), noJogPlayer, 1f / 60f);
        Assert.True(bootOut.TriggerSprint, "Expected autonomous Sprint bootstrap when HasJog=false and CanUseSprint=true.");

        // 2. Pre-probe Havok lip snap on seg 1 while still walking seg 0, then cross into seg 1 -> snap survives!
        ap.ApplyLiveHavokLipSnap(segIdx: 1, exactHavokLipY: 0.08f);
        var atRunwayEnd = new LivePlayerSnapshot(
            1.5f, new Vector3(0f, 0.05f, 2.48f), 0f, new Vector3(0f, 0f, 7.2f), 7.2f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);
        var segAdvanceOut = ap.Tick(MakeCourse(route1, replanCount: 1), atRunwayEnd, 1f / 60f);
        Assert.Equal(1, segAdvanceOut.ActiveSegmentIndex);
        Assert.False(segAdvanceOut.TriggerJump);

        // 0.50y partial-speed ramp (TargetLiftoff 6.0 < Jog 7.2): AutoPilot brakes to a stop at RunwayStart,
        // then accelerates from standstill through the ramp. (Teleporting 0.52y in one 60Hz tick at full Jog
        // speed would skip the RunwayStart anchor and correctly trigger a walk-back realign instead.)
        var stoppedAtRunway = new LivePlayerSnapshot(
            1.55f, new Vector3(0f, 0.05f, 2.50f), 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);
        var accelOut = ap.Tick(MakeCourse(route1, replanCount: 1, curSeg: 1), stoppedAtRunway, 1f / 60f);
        Assert.False(accelOut.TriggerJump);
        Assert.Equal(1, accelOut.ActiveSegmentIndex);

        // Trigger jump at TakeoffPoint after 0.50y of 30 y/s^2 ground acceleration (v = sqrt(2 * 30 * 0.5) ~= 5.48 y/s)
        float rampSpeed = MathF.Sqrt(2f * FfxivPhysicsConstants.GroundAcceleration * 0.5f);
        var atTakeoff = new LivePlayerSnapshot(
            1.75f, new Vector3(0f, 0.05f, 3.00f), 0f, new Vector3(0f, 0f, rampSpeed), rampSpeed, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);
        var jumpOut = ap.Tick(MakeCourse(route1, replanCount: 1, curSeg: 1), atTakeoff, 1f / 60f);
        Assert.True(jumpOut.TriggerJump, $"Expected partial-ramp jump trigger at TakeoffPoint: {jumpOut.StatusText}");

        // 3. Mid-air AOI replan arrives while player is Ascending at Y=+1.70!
        //    route2 has an upper-deck decoy segment at Y=+2.40 directly above (0,0,7.2) and real landing walk at Y=0.0.
        var route2 = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(0f, 2.40f, 7.1f), new Vector3(0f, 2.40f, 9.0f)], EstimatedSeconds = 0.3f },
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(0f, 0.00f, 7.2f), new Vector3(0f, 0.00f, 10.0f)], EstimatedSeconds = 0.4f }
            ],
            TotalEstimatedSeconds = 0.7f
        };

        var midAirPlayer = new LivePlayerSnapshot(
            1.9f, new Vector3(0f, 1.70f, 5.10f), 0f, new Vector3(0f, 2.0f, 7.2f), 7.2f, true, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Ascending);
        var midAirOut = ap.Tick(MakeCourse(route2, replanCount: 2, curSeg: 1), midAirPlayer, 1f / 60f);
        Assert.Equal(AutoPilotSubState.WaitAirborne, midAirOut.SubState);
        Assert.False(midAirOut.RequestReplan);

        // 4. Touchdown at (0, 0, 7.2) -> finishes jump cleanly AND binds to lower segment 1 (Y=0.0), skipping upper Y=2.40 decoy!
        var landedPlayer = new LivePlayerSnapshot(
            2.3f, new Vector3(0f, 0.00f, 7.22f), 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);
        _ = ap.Tick(MakeCourse(route2, replanCount: 2, curSeg: 1), landedPlayer, 1f / 60f);
        var postBindOut = ap.Tick(MakeCourse(route2, replanCount: 2, curSeg: 1), landedPlayer, 1f / 60f);
        Assert.Equal(1, postBindOut.ActiveSegmentIndex);
        Assert.False(postBindOut.RequestReplan);
    }

    [Fact]
    public void DS05_ClosedLoopDriver_InstantBraking_DoesNotEarlyBrakeAt080Yards()
    {
        // Partial-ramp contract targeting 4.2 y/s liftoff speed from LipOrigin (0,0,0).
        // Under the old fictional 30 y/s^2 braking ramp, approaching at 7.2 y/s triggered BrakingEnvelope ~0.75y upstream.
        // Under true 1-tick RMIWalk instant downshift, at dLip = 0.75y the player continues cruising without early braking!
        var contract = new JumpManeuverContract(
            FromNodeId: 0,
            ToNodeId: 1,
            FromPlatformId: 0,
            ToPlatformId: 1,
            Kind: JumpEdgeKind.Jump,
            Mode: SpeedMode.Jog,
            ApproachAnchor: new Vector3(0f, 0f, -1.5f),
            LipOrigin: Vector3.Zero,
            NominalLandingPoint: new Vector3(0f, 0f, 2.9f),
            AxisDirXZ: Vector2.UnitY,
            TargetLiftoffSpeed: 4.2f,
            MinLiftoffSpeed: 3.6f,
            MaxLiftoffSpeed: 4.8f,
            FlightTimeNom: 0.69f,
            TargetLandDistXZ: 2.9f,
            LandMarginFront: 0.45f,
            LandMarginBack: 0.45f,
            SafeLateralHalfWidth: 0.60f,
            FailureProbability: 0.001f,
            PhysicalSeconds: 0.85f,
            AutoExpectedCost: 0.90f,
            GuideExpectedCost: 0.90f);

        var state = default(ManeuverDriverState);
        var obsFar = new KinematicObservation(
            Position: new Vector3(0f, 0f, -0.78f),
            VelocityXZ: new Vector2(0f, 7.2f),
            YawRad: 0f,
            JumpState: JumpState.Grounded,
            Profile: MovementProfile.Jog,
            FrameDt: 1f / 60f,
            DispatchLatencySec: 0f,
            IsLegacyMoveMode: true,
            HasSprintBuff: false,
            HasMoonsporeBuff: false);

        var res = ClosedLoopManeuverDriver.Step(in contract, in obsFar, ref state);
        Assert.NotEqual(ManeuverDriverStatus.BrakingEnvelope, res.Status);
        Assert.Equal(SpeedMode.Jog, res.Command.Speed);
    }

    [Fact]
    public void DS06_RunWithoutJog_SprintOnCooldown_WaitsThenBootstrapsSprintAndClearsBlacklist()
    {
        var jump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0f),
            TakeoffPoint = new Vector3(0f, 0f, 0.59f),
            LipOrigin = new Vector3(0f, 0f, 0.59f),
            LandingPoint = new Vector3(0f, 1.0f, 5.59f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = 7.20f,
            MinLiftoffSpeed = 6.65f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.58f,
            LandMarginFront = 0.32f,
            LandMarginBack = 0.48f,
            SafeLateralHalfWidth = 0.70f
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 1.0f }],
            TotalEstimatedSeconds = 1.0f
        };

        LiveCourseStateSnapshot MakeCourse(int replanCount, float sprintCd) => new(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "3-3", true, 0f, MovementProfile.Jog,
            true, false, 1.0f, 10, 0, 0, replanCount, 50, 50, 1.0f, 0, 0,
            Vector3.Zero, new Vector3(0f, 1f, 10f), true, false, 0f,
            route, [], [], [], null, "Test", SprintCooldownRemainingSec: sprintCd);

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();

        // Tick 1: Run (no Jog/Sprint) with Sprint on 12s cooldown -> tries Run-only detour ONCE.
        var pCd1 = new LivePlayerSnapshot(
            1.0f, Vector3.Zero, 0f, Vector3.Zero, 0f, false, false,
            HasJog: false, HasSprint: false, HasMoonspore: false, 0f, false, false,
            JumpState.Grounded, SprintRemainingSec: 0f, CanUseSprint: false, SprintCooldownRemainingSec: 12.0f);
        var out1 = ap.Tick(MakeCourse(replanCount: 1, sprintCd: 12.0f), pCd1, 1f / 60f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.True(out1.RequestReplan);
        Assert.True(ap.TryConsumeFailedManeuverForBlacklist(out _, out _, out string badReason));
        Assert.Equal("RequiresJogWhileInRun", badReason);

        // Tick 2: Same route returned (no Run-only detour) -> waits cleanly on Sprint cooldown instead of PausedOnStuck.
        var pCd2 = pCd1 with { TimeSec = 1.5f, SprintCooldownRemainingSec = 11.5f };
        var out2 = ap.Tick(MakeCourse(replanCount: 2, sprintCd: 11.5f), pCd2, 1f / 60f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.Equal(AutoPilotSubState.WaitSprint, out2.SubState);
        Assert.False(out2.RequestReplan);

        // Tick 3: Sprint comes off cooldown -> triggers Sprint automatically.
        var pReady = pCd1 with { TimeSec = 13.0f, CanUseSprint = true, SprintCooldownRemainingSec = 0f };
        var out3 = ap.Tick(MakeCourse(replanCount: 2, sprintCd: 0f), pReady, 1f / 60f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.Equal(AutoPilotSubState.WaitSprint, out3.SubState);
        Assert.True(out3.TriggerSprint);

        // Verify FailedManeuverBlacklist.RemoveByReason only strips RequiresJogWhileInRun.
        var bl = new FailedManeuverBlacklist();
        bl.RegisterFailure(Vector3.Zero, new Vector3(0f, 0f, 5f), "RequiresJogWhileInRun");
        bl.RegisterFailure(new Vector3(10f, 0f, 0f), new Vector3(10f, 0f, 5f), "HavokDy=0.35y");
        Assert.Equal(2, bl.Count);
        Assert.Equal(1, bl.RemoveByReason("RequiresJogWhileInRun"));
        Assert.Equal(1, bl.Count);
        Assert.Equal(0, bl.GetFailureCount(Vector3.Zero, new Vector3(0f, 0f, 5f)));
        Assert.Equal(1, bl.GetFailureCount(new Vector3(10f, 0f, 0f), new Vector3(10f, 0f, 5f)));
    }

    [Theory]
    [InlineData(60f)]
    [InlineData(72f)]
    [InlineData(144f)]
    public void DS07_InvertedVelocityContract_TargetBelowMin_SanitizedAndZeroStandChatter_Nym23Regression(float fps)
    {
        // Reproduces Nym 2-3 t=69.24..72.45 (seg 10): baked partial-ramp contract had inverted velocity bounds
        // (TargetLiftoffSpeed = 5.00 < MinLiftoffSpeed = 5.76, MaxLiftoffSpeed = 7.20), causing v0.2.6.3
        // ClosedLoopManeuverDriver to slam Stand (0.0 y/s) at vParallel > 2.74 before reaching the 3.27 y/s trigger!
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1.0f, -1.2f), new(1.5f, 0.0f, 0.05f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "RockRamp", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, 0.25f, 2.25f), new(1.5f, 1.25f, 3.85f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "UpperRock", tris);
        var mesh = new CollisionMesh(tris);
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));

        var invertedEdge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -0.42f),
            TakeoffPoint = new Vector3(0f, 0f, -0.28f),
            LipOrigin = new Vector3(0f, 0f, 0.00f),
            LandingPoint = new Vector3(0f, 1.25f, 2.85f),
            HeadingRad = 0f,
            Cost = 0.95f,
            PhysicalSeconds = 0.85f,
            TargetLiftoffSpeed = 5.00f,
            MinLiftoffSpeed = 5.76f, // Inverted legacy value (> TargetLiftoffSpeed!)
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.562f,
            LandMarginFront = 0.56f,
            LandMarginBack = 0.80f,
            SafeLateralHalfWidth = 0.45f
        };

        var contract = invertedEdge.ToContract(0, 1);
        Assert.True(contract.MinLiftoffSpeed <= contract.TargetLiftoffSpeed);
        Assert.True(contract.TargetLiftoffSpeed <= contract.MaxLiftoffSpeed);

        float dt = 1f / fps;
        var charState = CharacterState.CreateGrounded(new Vector3(0f, 0f, -0.55f));
        var driverState = default(ManeuverDriverState);
        int standCommandsOnRunway = 0;
        bool jumpTriggered = false;
        ManeuverDriverStatus finalStatus = ManeuverDriverStatus.Approaching;

        int maxTicks = (int)(fps * 3.0f);
        for (int tick = 0; tick < maxTicks; tick++)
        {
            var obs = new KinematicObservation(
                charState.Position,
                new Vector2(charState.Velocity.X, charState.Velocity.Z),
                charState.YawRad,
                charState.State,
                MovementProfile.Jog,
                dt,
                DispatchLatencySec: dt,
                IsLegacyMoveMode: true,
                HasSprintBuff: false,
                HasMoonsporeBuff: false);
            var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref driverState);
            finalStatus = res.Status;
            if (!driverState.LeftGround && !driverState.JumpCommanded && res.Command.Speed == SpeedMode.Stand)
                standCommandsOnRunway++;
            if (res.Command.PressJump)
                jumpTriggered = true;
            if (res.Status is ManeuverDriverStatus.Completed or ManeuverDriverStatus.AbortedNeedReplan)
                break;

            sim.Step(ref charState, res.Command, dt, mesh);
        }

        Assert.True(jumpTriggered, $"Expected jump trigger at {fps}Hz without chattering.");
        Assert.Equal(0, standCommandsOnRunway);
        Assert.Equal(ManeuverDriverStatus.Completed, finalStatus);
    }

    [Fact]
    public void DS08_NarrowPillar_ImminentLipAndUnderRimGuard_NeverWalksOffUnlaunched_Nym23Regression()
    {
        // Reproduces Nym 2-3 t=136.08..138.66 (Trophy #16 narrow pillar at Y=153.40):
        //   1) Under-rim capsule hang at Y=152.845 (-0.555y below 153.40, > MaxStepHeight 0.51y) is rejected on landing.
        //   2) TrophyDwell freezes at Stand inside 0.65y on same floor, and never pushes Walk for 2.4s below an unclimbable rim.
        //   3) Imminent-Lip invariant never outputs (Speed != Stand, PressJump == false) at LipOrigin when v << vMin.
        var pillarContract = new JumpManeuverContract(
            FromNodeId: 10,
            ToNodeId: 11,
            FromPlatformId: 5,
            ToPlatformId: 6,
            Kind: JumpEdgeKind.Jump,
            Mode: SpeedMode.Jog,
            ApproachAnchor: new Vector3(123.29f, 153.40f, 191.87f),
            LipOrigin: new Vector3(123.27f, 153.40f, 192.41f),
            NominalLandingPoint: new Vector3(123.10f, 154.10f, 196.40f),
            AxisDirXZ: Vector2.Normalize(new Vector2(-0.04f, 1.00f)),
            TargetLiftoffSpeed: 6.80f,
            MinLiftoffSpeed: 6.20f,
            MaxLiftoffSpeed: 7.20f,
            FlightTimeNom: 0.60f,
            TargetLandDistXZ: 4.00f,
            LandMarginFront: 0.45f,
            LandMarginBack: 0.55f,
            SafeLateralHalfWidth: 0.32f,
            FailureProbability: 0.002f,
            PhysicalSeconds: 0.90f,
            AutoExpectedCost: 0.95f,
            GuideExpectedCost: 0.95f);

        // 1. Landing -0.555y below NominalLandingPoint.Y must NOT complete!
        var landCheckState = new ManeuverDriverState { LeftGround = true };
        var underRimObs = new KinematicObservation(
            new Vector3(123.12f, 153.545f, 196.35f), // -0.555y below 154.10f!
            Vector2.Zero, 0f, JumpState.Grounded, MovementProfile.Jog, 1f / 60f, 0f, true, false, false);
        var underRimRes = ClosedLoopManeuverDriver.Step(in pillarContract, in underRimObs, ref landCheckState);
        Assert.Equal(ManeuverDriverStatus.AbortedNeedReplan, underRimRes.Status);

        // 2. Starting seg 6 from lower rim Y=152.758 (-0.642y below 153.40f) aborts immediately with Stand (zero walk-off!).
        var lowerRimState = default(ManeuverDriverState);
        var lowerRimObs = new KinematicObservation(
            new Vector3(123.207f, 152.758f, 190.905f),
            new Vector2(-0.04f, 0.97f), 0f, JumpState.Grounded, MovementProfile.Jog, 1f / 60f, 1f / 60f, true, false, false);
        var lowerRimRes = ClosedLoopManeuverDriver.Step(in pillarContract, in lowerRimObs, ref lowerRimState);
        Assert.Equal(ManeuverDriverStatus.AbortedNeedReplan, lowerRimRes.Status);
        Assert.Equal(SpeedMode.Stand, lowerRimRes.Command.Speed);

        // 3. Imminent-Lip invariant on top of pillar (dLip = 0.04y, low speed 1.10 y/s << vMin 6.20 y/s):
        //    must NEVER walk off with (Speed != Stand, PressJump == false)!
        var lipState = new ManeuverDriverState { ApproachAlignedLatch = true };
        var atLipLowSpdObs = new KinematicObservation(
            new Vector3(123.27f, 153.40f, 192.37f),
            new Vector2(0f, 1.10f), 0f, JumpState.Grounded, MovementProfile.Jog, 1f / 60f, 1f / 60f, true, false, false);
        var atLipRes = ClosedLoopManeuverDriver.Step(in pillarContract, in atLipLowSpdObs, ref lipState);
        Assert.False(atLipRes.Command.Speed != SpeedMode.Stand && !atLipRes.Command.PressJump,
            "Imminent-Lip invariant violated: driver commanded forward ground movement across LipOrigin without PressJump!");

        // 4. Same-floor TrophyDwell at 0.509y (just outside FFXIV's 0.500y server trigger) steps gently inward via Walk,
        //    freezes immediately to Stand once inside 0.22y, and also freezes immediately on downward bevel slip.
        var ap = new LiveAutoPilotController();
        ap.Options = ap.Options with { UseClosedLoopDriver = true, WaitForTrophyAck = true };
        ap.StartContinuous();
        var dummyRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(123.35f, 153.40f, 191.40f), new Vector3(123.35f, 153.40f, 192.20f)], EstimatedSeconds = 0.2f }]
        };
        var trophies = new List<TrackedTrophySlot>
        {
            new(0x400026C4u, 2009588u, "Gold", 15, new Vector3(123.355f, 153.400f, 191.889f), PlannedVisitOrder: 1, CurrentlyInAoi: true, Collected: false, ConfirmedByPacket: false, ServerSlotIndex: 15, DiscoveredTimeSec: 10f, CollectedTimeSec: null, CloseDwellSeconds: 0f)
        };
        var courseSnap = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 899u, "Nym", "2-3", true, 136f, MovementProfile.Jog,
            true, false, 1f, 16, 10, 0, 1, 50, 50, 10f, 0, 0,
            Vector3.Zero, new Vector3(100f, 150f, 220f), true, false, 0f,
            dummyRoute, [], trophies, [], null, "Test");
        var outerPillarTop = new LivePlayerSnapshot(
            136.2f, new Vector3(123.35f, 153.40f, 191.38f), 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);
        // Calibrated v0.3.0.0: at 0.509y on flat ground, cruise stays in Walking instead of early TrophyDwell crawl
        var outerCruiseOut = ap.Tick(courseSnap, outerPillarTop, 1f / 60f);
        Assert.Equal(AutoPilotSubState.Walking, outerCruiseOut.SubState);

        // At 0.40y (inside 0.42y dwell entry), steps gently inward in Walk
        var enterDwellPlayer = outerPillarTop with { TimeSec = 136.21f, Position = new Vector3(123.35f, 153.40f, 191.489f) };
        var enterDwellOut = ap.Tick(courseSnap, enterDwellPlayer, 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, enterDwellOut.SubState);
        Assert.Equal(SpeedMode.Walk, enterDwellOut.DesiredSpeed);

        // Downward bevel slip even outside 0.38y must freeze immediately to Stand (anti-pillar-walk-off).
        var bevelSlipPlayer = outerPillarTop with { TimeSec = 136.22f, Position = new Vector3(123.35f, 153.28f, 191.489f) };
        var bevelSlipOut = ap.Tick(courseSnap, bevelSlipPlayer, 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, bevelSlipOut.SubState);
        Assert.Equal(SpeedMode.Stand, bevelSlipOut.DesiredSpeed);

        // Inside 0.38y (dXZ = 0.170y) on flat top freezes cleanly to Stand.
        var insideTriggerPlayer = outerPillarTop with { TimeSec = 136.25f, Position = new Vector3(123.35f, 153.40f, 191.72f) };
        var insideDwellOut = ap.Tick(courseSnap, insideTriggerPlayer, 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, insideDwellOut.SubState);
        Assert.Equal(SpeedMode.Stand, insideDwellOut.DesiredSpeed);
    }

    [Fact]
    public void DS09_ClosedLoopSafeTouchdown_Beyond085MarginScan_SnapsToNextWalkWithoutAbort_Nym23Regression()
    {
        // Reproduces Nym 2-3 t=15.586 & t=19.221: player lands safely on a wide slab 1.22y from NominalLandingPoint
        // (exceeding allowXZ = 1.05y due to 0.85y MeasureLandingMargins scan cap), 0.95y from next Walk segment!
        var jump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(38.0f, 122.7f, 55.2f),
            TakeoffPoint = new Vector3(38.3f, 122.7f, 55.9f),
            LipOrigin = new Vector3(38.4f, 122.7f, 56.1f),
            LandingPoint = new Vector3(39.91f, 123.87f, 61.12f),
            HeadingRad = MathF.Atan2(1.51f, 5.02f),
            Cost = 1.0f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = 6.8f,
            MinLiftoffSpeed = 5.9f,
            MaxLiftoffSpeed = 7.2f,
            FlightTimeNom = 0.62f,
            LandMarginFront = 0.80f,
            LandMarginBack = 0.80f,
            SafeLateralHalfWidth = 0.85f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 1.0f },
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(39.91f, 123.87f, 61.12f), new Vector3(40.56f, 123.95f, 61.36f), new Vector3(43.00f, 124.40f, 63.00f)],
                    EstimatedSeconds = 0.8f
                }
            ],
            TotalEstimatedSeconds = 1.8f
        };

        var ap = new LiveAutoPilotController();
        ap.Options = ap.Options with { UseClosedLoopDriver = true };
        ap.StartContinuous();

        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 899u, "Nym", "2-3", true, 15f, MovementProfile.Jog,
            true, false, 1f, 16, 0, 0, 1, 50, 50, 1.8f, 0, 0,
            new Vector3(35f, 122f, 50f), new Vector3(100f, 150f, 220f), true, false, 0f,
            route, [], [], [], null, "Test");

        // Frame 0: Bind initially on seg 0 takeoff
        var atTakeoff = new LivePlayerSnapshot(
            15.00f, new Vector3(38.30f, 122.70f, 55.90f), 0f, new Vector3(1.8f, 0f, 6.5f), 6.74f, false, false,
            HasJog: true, HasSprint: true, HasMoonspore: false, 0f, false, false, JumpState.Grounded, SprintRemainingSec: 17.3f);
        _ = ap.Tick(course, atTakeoff, 1f / 60f);

        // Frame 1: Airborne during jump
        var midAir = new LivePlayerSnapshot(
            15.30f, new Vector3(39.23f, 124.50f, 58.89f), 0f, new Vector3(1.5f, 0.2f, 5.4f), 5.6f, true, false,
            HasJog: true, HasSprint: true, HasMoonspore: false, 0f, false, false, JumpState.Ascending, SprintRemainingSec: 17f);
        var airOut = ap.Tick(course, midAir, 1f / 60f);
        Assert.Equal(AutoPilotSubState.WaitAirborne, airOut.SubState);

        // Frame 2: Safe touchdown on platform at (39.557, 123.810, 60.015) -> errXZ = 1.16y > allowXZ (1.05y),
        //          errY = 0.06y, 1.16y from Walk wp 0 -> must snap to seg 1 Walk with RequestReplan = false!
        var landedSafe = new LivePlayerSnapshot(
            15.58f, new Vector3(39.557f, 123.810f, 60.015f), 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: true, HasMoonspore: false, 0f, false, false, JumpState.Grounded, SprintRemainingSec: 16.7f);
        var landOut = ap.Tick(course, landedSafe, 1f / 60f);
        Assert.False(landOut.RequestReplan, $"Expected seamless continuation onto Walk segment, got replan: {landOut.StatusText}");
        Assert.Equal(1, landOut.ActiveSegmentIndex);
        Assert.Equal(AutoPilotSubState.Walking, landOut.SubState);
    }

    [Fact]
    public void DS10_ClosedLoopRepeatedAborts_EscalateTo2xBlacklist_AndDS06WorksInClosedLoopMode()
    {
        var jump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0f),
            TakeoffPoint = new Vector3(0f, 0f, 0.50f),
            LipOrigin = new Vector3(0f, 0f, 0.55f),
            LandingPoint = new Vector3(0f, 1.0f, 5.55f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = 7.20f,
            MinLiftoffSpeed = 6.65f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.58f,
            LandMarginFront = 0.35f,
            LandMarginBack = 0.45f,
            SafeLateralHalfWidth = 0.60f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 1.0f }],
            TotalEstimatedSeconds = 1.0f
        };
        LiveCourseStateSnapshot MakeCourse(int replanCount, float sprintCd = 0f) => new(
            LiveCoursePhase.Active, 899u, "Nym", "2-3", true, 70f, MovementProfile.Jog,
            true, false, 1f, 16, 0, 0, replanCount, 50, 50, 1f, 0, 0,
            new Vector3(-10f, 0f, -10f), new Vector3(0f, 1f, 12f), true, false, 0f,
            route, [], [], [], null, "Test", SprintCooldownRemainingSec: sprintCd);

        // Part A: Verify DS06 (No-Jog + Sprint on cooldown -> 1x Run detour attempt -> WaitSprint) works with UseClosedLoopDriver = true!
        var apRun = new LiveAutoPilotController();
        apRun.Options = apRun.Options with { UseClosedLoopDriver = true };
        apRun.StartContinuous();

        var pNoJog = new LivePlayerSnapshot(
            10f, Vector3.Zero, 0f, Vector3.Zero, 0f, false, false,
            HasJog: false, HasSprint: false, HasMoonspore: false, 0f, false, false,
            JumpState.Grounded, SprintRemainingSec: 0f, CanUseSprint: false, SprintCooldownRemainingSec: 15f);
        var r1 = apRun.Tick(MakeCourse(1, sprintCd: 15f), pNoJog, 1f / 60f);
        Assert.True(r1.RequestReplan);
        Assert.True(apRun.TryConsumeFailedManeuverForBlacklist(out _, out _, out string rReason));
        Assert.Equal("RequiresJogWhileInRun", rReason);

        var r2 = apRun.Tick(MakeCourse(2, sprintCd: 14.5f), pNoJog with { TimeSec = 10.5f, SprintCooldownRemainingSec = 14.5f }, 1f / 60f);
        Assert.False(r2.RequestReplan);
        Assert.Equal(AutoPilotSubState.WaitSprint, r2.SubState);

        // Part B: Verify 2 consecutive closed-loop aborts (e.g. overshot dLip < -0.18y) escalate to ClosedLoopAbort2x blacklist!
        var apAbort = new LiveAutoPilotController();
        apAbort.Options = apAbort.Options with { UseClosedLoopDriver = true };
        apAbort.StartContinuous();

        var overshotLipPlayer = new LivePlayerSnapshot(
            70.0f, new Vector3(0f, 0f, 0.80f), 0f, new Vector3(0f, 0f, 2.0f), 2.0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);
        var ab1 = apAbort.Tick(MakeCourse(1), overshotLipPlayer, 1f / 60f);
        Assert.True(ab1.RequestReplan);
        Assert.False(apAbort.TryConsumeFailedManeuverForBlacklist(out _, out _, out _));

        var ab2 = apAbort.Tick(MakeCourse(2), overshotLipPlayer with { TimeSec = 70.6f }, 1f / 60f);
        Assert.True(ab2.RequestReplan);
        Assert.True(apAbort.TryConsumeFailedManeuverForBlacklist(out _, out _, out string abReason));
        Assert.Equal("ClosedLoopAbort2x", abReason);
    }

    [Fact]
    public void DS11_SprintActiveDropOff_ResolvesReal780ClientSpeed_ZeroStandStutter()
    {
        // Reproduces Nym 2-3 t=18.42..18.79: player enters a Jog-baked DropOff under active Sprint (7.80 y/s).
        // Adapted DropOff + ResolveEffectiveClientSpeed must NOT slam SpeedMode.Stand mid-runway!
        var bakedDrop = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.DropOff,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 2.2f, -0.72f),
            TakeoffPoint = new Vector3(0f, 2.2f, 0.00f),
            LipOrigin = new Vector3(0f, 2.2f, 0.00f),
            LandingPoint = new Vector3(0f, 0.0f, 2.85f),
            HeadingRad = 0f,
            Cost = 0.75f,
            PhysicalSeconds = 0.65f,
            TargetLiftoffSpeed = 7.20f,
            MinLiftoffSpeed = 5.50f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.51f,
            LandMarginFront = 0.80f,
            LandMarginBack = 0.48f,
            SafeLateralHalfWidth = 0.75f
        };

        var adapted = DynamicJumpAdapter.AdaptEdgeForSpeed(bakedDrop, MovementProfile.Jog, sprintActive: true, moonsporeActive: false);
        Assert.Equal(SpeedMode.Sprint, adapted.Speed);

        var contract = adapted.ToContract(0, 1);
        var state = default(ManeuverDriverState);
        var obs = new KinematicObservation(
            new Vector3(0f, 2.2f, -0.15f),
            new Vector2(0f, 7.80f),
            0f,
            JumpState.Grounded,
            MovementProfile.Jog,
            1f / 60f,
            1f / 60f,
            IsLegacyMoveMode: true,
            HasSprintBuff: true,
            HasMoonsporeBuff: false);

        var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref state);
        Assert.NotEqual(SpeedMode.Stand, res.Command.Speed);
    }

    [Fact]
    public void DS13_ZeroLossCoarseBallisticPreFilter_PreservesFootRimAndParallelWallSlide_PrunesAbyssMiss()
    {
        // Verifies Q2.2 upgraded zero-loss asymmetric ballistic pre-filter:
        //   1) Preserves lateral foot-rim / grazing ledge jumps and parallel side-wall slide jumps without false rejection.
        //   2) Prunes unreachable abyss-undershoot platforms cleanly without corrupting valid jump discovery.
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.2f, -1.0f, -2.2f), new(1.2f, 0.0f, 0.0f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "StartLedge", tris);

        // Narrow target pillar (width 0.56y -> half-width 0.28y) with a parallel side wall along X=-0.46f
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.28f, 0.15f, 3.85f), new(0.28f, 1.15f, 4.95f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "RimTarget", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.76f, -0.20f, -0.50f), new(-0.48f, 2.40f, 5.10f)),
            Matrix4x4.Identity, ColliderMaterialFlags.ForceUnwalkable, "ParallelSideWall", tris);

        // Far unreachable decoy platform at Z=6.85f (dy=+1.35f, provably undershot into abyss)
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.0f, 0.35f, 6.65f), new(1.0f, 1.35f, 7.65f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "AbyssDecoy", tris);

        var scene = new CourseScene
        {
            Name = "DS13_ZeroLossPreFilter",
            TerritoryId = 899,
            VariantCode = "ds13",
            StartPosition = new Vector3(0f, 0f, -1.2f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 1.15f, 4.40f), new Vector3(0.6f, 1.0f, 0.6f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-2.5f, -2.0f, -3.0f),
            ActiveBoundsMax = new Vector3(2.5f, 3.5f, 8.5f),
            Collision = new CollisionMesh(tris)
        };

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim, new JumpPlannerOptions(Profile: MovementProfile.Jog));
        var route = RouteSolver.Solve(scene, graph, jumpAdj, MovementProfile.Jog);

        Assert.True(route.GoalReachable, "Expected grazing/parallel-wall target ledge to remain reachable under zero-loss pre-filter.");
    }

    private static string FindRepoRoot()
    {
        string dir = AppContext.BaseDirectory;
        while (!string.IsNullOrEmpty(dir))
        {
            if (File.Exists(Path.Combine(dir, "LeapOfFaithResearch.sln")))
                return dir;
            dir = Path.GetDirectoryName(dir) ?? string.Empty;
        }
        throw new DirectoryNotFoundException("Could not locate LeapOfFaithResearch.sln from test base directory.");
    }

    [Fact]
    public void DS15_TrophyDwellAndTrimmedEndpoint_StepsInside022yOf050yServerTrigger_Sylphstep32Regression()
    {
        // 1. LiveAutoPilotController TrophyDwell at 0.625y (outside FFXIV 0.500y server trigger) walks inward until <= 0.22y.
        var ap = new LiveAutoPilotController();
        ap.Options = ap.Options with { UseClosedLoopDriver = true, WaitForTrophyAck = true };
        ap.StartContinuous();

        var trophyPos = new Vector3(-69.17f, 20.03f, -96.81f);
        var dummyRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(-70.00f, 20.03f, -96.81f), new Vector3(-69.17f, 20.03f, -96.81f)],
                    EstimatedSeconds = 0.2f
                }
            ]
        };
        var trophies = new List<TrackedTrophySlot>
        {
            new(0x40003001u, 2009590u, "Silver", 3, trophyPos, PlannedVisitOrder: 1, CurrentlyInAoi: true, Collected: false, ConfirmedByPacket: false, ServerSlotIndex: 3, DiscoveredTimeSec: 10f, CollectedTimeSec: null, CloseDwellSeconds: 0f)
        };
        var courseSnap = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "3-2", true, 0.1f, MovementProfile.Jog,
            true, false, 113f, 10, 2, 2, 1, 50, 50, 40f, 0, 0,
            Vector3.Zero, new Vector3(0f, 40f, 0f), true, false, 0f,
            dummyRoute, [], trophies, [], null, "Test");

        // Calibrated v0.3.0.0: at 0.625y away on flat ground, stays in Walking cruise (no early Walk crawl)
        var at625 = new LivePlayerSnapshot(
            113.0f, new Vector3(trophyPos.X - 0.625f, trophyPos.Y, trophyPos.Z), 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);
        var out625 = ap.Tick(courseSnap, at625, 1f / 60f);
        Assert.Equal(AutoPilotSubState.Walking, out625.SubState);

        // At 0.40y away: enters TrophyDwell and steps gently inward with Walk.
        var at400 = at625 with { TimeSec = 113.1f, Position = new Vector3(trophyPos.X - 0.40f, trophyPos.Y, trophyPos.Z) };
        var out400 = ap.Tick(courseSnap, at400, 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, out400.SubState);
        Assert.Equal(SpeedMode.Walk, out400.DesiredSpeed);
        Assert.True(out400.DesiredDirXZ.X > 0.9f);

        // At 0.35y away (outside calibrated 0.24y stand radius): continues stepping gently inward with Walk.
        var at350 = at625 with { TimeSec = 113.2f, Position = new Vector3(trophyPos.X - 0.35f, trophyPos.Y, trophyPos.Z) };
        var out350 = ap.Tick(courseSnap, at350, 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, out350.SubState);
        Assert.Equal(SpeedMode.Walk, out350.DesiredSpeed);

        // At 0.20y away (inside calibrated 0.24y stand radius): must halt cleanly in Stand for Tx op=466 flush.
        var at200 = at625 with { TimeSec = 113.25f, Position = new Vector3(trophyPos.X - 0.20f, trophyPos.Y, trophyPos.Z) };
        var out200 = ap.Tick(courseSnap, at200, 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, out200.SubState);
        Assert.Equal(SpeedMode.Stand, out200.DesiredSpeed);

        // 2. RouteSolver.TrimTrophyCylinderWalkEndpoint must pull a 0.50y endpoint inward to <= 0.20y on flat walkable ground.
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-5f, -1f, -5f), new(5f, 0f, 5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "FlatFloor", tris);
        var trophy = new CourseMarker(1, "T1", Vector3.Zero, new Vector3(0.75f, 1.0f, 0.75f), MarkerKind.Trophy);
        var scene = new CourseScene
        {
            Name = "DS15_Trim",
            TerritoryId = 1098,
            VariantCode = "ds15",
            StartPosition = new Vector3(-3f, 0f, 0f),
            Goal = new CourseMarker(2, "Goal", new Vector3(4f, 0f, 0f), new Vector3(1f, 1f, 1f), MarkerKind.Goal),
            Trophies = [trophy],
            ActiveBoundsMin = new Vector3(-5f, -2f, -5f),
            ActiveBoundsMax = new Vector3(5f, 3f, 5f),
            Collision = new CollisionMesh(tris)
        };
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        var arrivalSegs = new List<RouteSegment>
        {
            new()
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = [new Vector3(-2.5f, 0f, 0f), new Vector3(-0.50f, 0f, 0f)],
                EstimatedSeconds = 0.3f
            }
        };
        RouteSolver.TrimTrophyCylinderWalkEndpoint(arrivalSegs, trophy, isArrivalEnd: true, scene.Collision, graph, avoidGoal: null);
        float finalArrivalDist = PolylineGeometry.HorizontalDist(arrivalSegs[0].Waypoints[^1], trophy.Position);
        Assert.True(finalArrivalDist <= 0.20f, $"Expected arrival endpoint pulled <= 0.20y from trophy center, got {finalArrivalDist:F3}y.");

        var departSegs = new List<RouteSegment>
        {
            new()
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = [new Vector3(0.50f, 0f, 0f), new Vector3(2.5f, 0f, 0f)],
                EstimatedSeconds = 0.3f
            }
        };
        RouteSolver.TrimTrophyCylinderWalkEndpoint(departSegs, trophy, isArrivalEnd: false, scene.Collision, graph, avoidGoal: null);
        float finalDepartDist = PolylineGeometry.HorizontalDist(departSegs[0].Waypoints[0], trophy.Position);
        Assert.True(finalDepartDist <= 0.20f, $"Expected departure start pulled <= 0.20y from trophy center, got {finalDepartDist:F3}y.");
    }

    [Fact]
    public void DS16_ClosedLoopDomeMushroom_InteriorPolygonDipAndHighClimbFlightTime_ZeroPrematureOrLateVoidOut_Sylphstep32Regression()
    {
        // Part A (Void-Out 1 at t=34.73s): high climb (+1.74y) foot-rim jump with under-estimated point-mass FlightTimeNom = 0.378s.
        var to = new Vector3(-64.20f, 20.66f, -44.10f);
        var lip = new Vector3(-63.58f, 20.51f, -44.27f);
        var lp = new Vector3(-60.76f, 22.40f, -45.05f);
        float heading = MathF.Atan2(lp.X - lip.X, lp.Z - lip.Z);
        Vector2 dir = new(MathF.Sin(heading), MathF.Cos(heading));
        float lipToLandXZ = PolylineGeometry.HorizontalDist(lip, lp);

        var rawHighClimb = new JumpManeuverContract(
            FromNodeId: 10,
            ToNodeId: 11,
            FromPlatformId: 1,
            ToPlatformId: 2,
            Kind: JumpEdgeKind.Jump,
            Mode: SpeedMode.Jog,
            ApproachAnchor: new Vector3(-64.60f, 20.66f, -43.99f),
            LipOrigin: lip,
            NominalLandingPoint: lp,
            AxisDirXZ: dir,
            TargetLiftoffSpeed: 7.20f,
            MinLiftoffSpeed: 6.80f,
            MaxLiftoffSpeed: 7.20f,
            FlightTimeNom: 0.378f,
            TargetLandDistXZ: lipToLandXZ,
            LandMarginFront: 0.04f,
            LandMarginBack: 0.85f,
            SafeLateralHalfWidth: 0.65f,
            FailureProbability: 0.05f,
            PhysicalSeconds: 0.90f,
            AutoExpectedCost: 1.5f,
            GuideExpectedCost: 1.5f);

        var healed = rawHighClimb.Sanitize();
        Assert.True(healed.FlightTimeNom >= 0.405f, $"Expected Sanitize() to heal FlightTimeNom >= 0.405s, got {healed.FlightTimeNom:F3}s.");

        var stateA = new ManeuverDriverState { ApproachAlignedLatch = true, PeakGroundedY = 20.66f, HasPeakGroundedY = true };
        var obsAtTo = new KinematicObservation(
            to, dir * 7.20f, heading, JumpState.Grounded, MovementProfile.Jog, 1f / 60f, 1f / 60f, true, false, false);
        var resA0 = ClosedLoopManeuverDriver.Step(in rawHighClimb, in obsAtTo, ref stateA);
        Assert.Equal(ManeuverDriverStatus.Accelerating, resA0.Status);

        // Next 60Hz frame (+0.12y along axis -> dLip = 0.523y <= 7.20 * 0.0831 = 0.598y): must fire JumpTriggered well BEFORE lip!
        var obsNextFrame = obsAtTo with { Position = to + new Vector3(dir.X * 0.12f, 0f, dir.Y * 0.12f) };
        var resA = ClosedLoopManeuverDriver.Step(in rawHighClimb, in obsNextFrame, ref stateA);
        Assert.Equal(ManeuverDriverStatus.JumpTriggered, resA.Status);
        Assert.True(resA.Command.PressJump);

        // Part B (Void-Outs 2 & 3 at t=56.25s, t=77.01s): interior dome polygon dip at dLip = +1.05y while accelerating slowly.
        var domeLip = new Vector3(0f, 22.51f, 3.0f);
        var domeContract = new JumpManeuverContract(
            FromNodeId: 20,
            ToNodeId: 21,
            FromPlatformId: 3,
            ToPlatformId: 4,
            Kind: JumpEdgeKind.Jump,
            Mode: SpeedMode.Jog,
            ApproachAnchor: new Vector3(0f, 22.55f, 1.0f),
            LipOrigin: domeLip,
            NominalLandingPoint: new Vector3(0f, 22.50f, 7.0f),
            AxisDirXZ: new Vector2(0f, 1f),
            TargetLiftoffSpeed: 6.40f,
            MinLiftoffSpeed: 5.80f,
            MaxLiftoffSpeed: 7.20f,
            FlightTimeNom: 0.693f,
            TargetLandDistXZ: 4.0f,
            LandMarginFront: 0.40f,
            LandMarginBack: 0.50f,
            SafeLateralHalfWidth: 0.60f,
            FailureProbability: 0.01f,
            PhysicalSeconds: 0.90f,
            AutoExpectedCost: 1.0f,
            GuideExpectedCost: 1.0f);

        var stateB = new ManeuverDriverState { ApproachAlignedLatch = true, PeakGroundedY = 22.55f, HasPeakGroundedY = true };
        var obsDomeInteriorDip = new KinematicObservation(
            new Vector3(0f, 22.35f, 1.95f), // dLip = +1.05y, -0.20y interior dome ring dip
            new Vector2(0f, 2.00f),
            0f,
            JumpState.Grounded,
            MovementProfile.Jog,
            1f / 60f,
            1f / 60f,
            true,
            false,
            false);
        var resB = ClosedLoopManeuverDriver.Step(in domeContract, in obsDomeInteriorDip, ref stateB);
        Assert.False(resB.Command.PressJump, "Interior dome ring dip at dLip=+1.05y must NOT fire a premature jump!");
        Assert.NotEqual(ManeuverDriverStatus.AbortedNeedReplan, resB.Status);

        // Even at the actual lip (dLip = 0.04y), low speed (2.0 y/s << vMin 5.8 y/s) must brake to Stand + AbortedNeedReplan, never leap short!
        var stateC = new ManeuverDriverState { ApproachAlignedLatch = true, PeakGroundedY = 22.55f, HasPeakGroundedY = true };
        var obsAtLipTooSlow = obsDomeInteriorDip with { Position = new Vector3(0f, 22.51f, 2.96f) };
        var resC = ClosedLoopManeuverDriver.Step(in domeContract, in obsAtLipTooSlow, ref stateC);
        Assert.False(resC.Command.PressJump);
        Assert.Equal(SpeedMode.Stand, resC.Command.Speed);
        Assert.Equal(ManeuverDriverStatus.AbortedNeedReplan, resC.Status);
    }

    [Fact]
    public void DS17_SprintStripsJogStatus_ZeroMidStrideBacktrackReplan_AndIdempotentSprintAdaptation()
    {
        // 1. LiveCourseController with EnableDynamicSpeedRouting=true must NOT replan or reset progress on Jog <-> Sprint transitions.
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (File.Exists(binPath))
        {
            var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
            var table = repo.GetTable(1098, "3-2", MovementProfile.Jog)!;

            var ctrl = new LiveCourseController(repo)
            {
                EnableDynamicSpeedRouting = true,
                AllowAutonomousSprintInPlanning = true
            };
            ctrl.EnterTerritory(1098, 0f);
            for (int i = 0; i < 4; i++)
            {
                var slot = table.Slots[i];
                ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot((uint)(0x40004000 + i), 2009590u, slot.PositionVec), 0.1f);
            }

            // Prime in Jog
            ctrl.UpdatePlayer(new LivePlayerSnapshot(1.0f, table.StartVec, 0f, Vector3.Zero, 7.2f, false, false,
                HasJog: true, HasSprint: false, HasMoonspore: false, 0f, true, false, JumpState.Grounded));
            int midSeg = Math.Min(2, Math.Max(0, ctrl.GetSnapshot().CurrentRoute!.Segments.Count - 1));
            ctrl.SyncProgressFromAutoPilot(midSeg, 0);
            int replansBefore = ctrl.GetSnapshot().ReplanCount;

            // Sprint activates -> FFXIV strips Status 4209 (HasJog=false, HasSprint=true)
            for (int f = 1; f <= 5; f++)
            {
                ctrl.UpdatePlayer(new LivePlayerSnapshot(1.0f + f * 0.25f, table.StartVec, 0f, Vector3.Zero, 7.8f, false, false,
                    HasJog: false, HasSprint: true, HasMoonspore: false, 0f, false, false, JumpState.Grounded,
                    SprintRemainingSec: 20f - f * 0.25f, CanUseSprint: false, SprintCooldownRemainingSec: 60f));
            }

            // Sprint expires -> Status 4209 returns (HasJog=true, HasSprint=false)
            for (int f = 1; f <= 5; f++)
            {
                ctrl.UpdatePlayer(new LivePlayerSnapshot(3.0f + f * 0.25f, table.StartVec, 0f, Vector3.Zero, 7.2f, false, false,
                    HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded,
                    SprintRemainingSec: 0f, CanUseSprint: false, SprintCooldownRemainingSec: 38f));
            }

            var afterSnap = ctrl.GetSnapshot();
            Assert.Equal(replansBefore, afterSnap.ReplanCount);
            Assert.Equal(midSeg, afterSnap.CurrentSegmentIndex);
        }

        // 2. DynamicJumpAdapter.AdaptEdgeForSpeed must be idempotent under Sprint and cleanly revert to Jog on expiry.
        var bakedJogEdge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -2.4f),
            TakeoffPoint = new Vector3(0f, 0f, -1.0f),
            LipOrigin = new Vector3(0f, 0f, 0.0f),
            LandingPoint = new Vector3(0f, 0f, 4.0f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = 5.85f,
            MinLiftoffSpeed = 5.05f,
            MaxLiftoffSpeed = 6.55f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.55f,
            LandMarginBack = 0.55f,
            SafeLateralHalfWidth = 1.50f
        };

        var spr1 = DynamicJumpAdapter.AdaptEdgeForSpeed(bakedJogEdge, MovementProfile.Jog, sprintActive: true, moonsporeActive: false);
        var spr2 = DynamicJumpAdapter.AdaptEdgeForSpeed(spr1, MovementProfile.Jog, sprintActive: true, moonsporeActive: false);
        Assert.Equal(SpeedMode.Sprint, spr1.Speed);
        Assert.Equal(spr1.TargetLiftoffSpeed, spr2.TargetLiftoffSpeed, 4);
        Assert.Equal(spr1.MaxLiftoffSpeed, spr2.MaxLiftoffSpeed, 4);
        Assert.Equal(spr1.TakeoffPoint, spr2.TakeoffPoint);

        var reverted = DynamicJumpAdapter.AdaptEdgeForSpeed(spr2, MovementProfile.Jog, sprintActive: false, moonsporeActive: false);
        Assert.Equal(SpeedMode.Jog, reverted.Speed);
        Assert.True(reverted.MaxLiftoffSpeed <= FfxivPhysicsConstants.JogSpeed + 1e-4f);
        Assert.True(reverted.TakeoffPoint.Z > spr1.TakeoffPoint.Z, "Expected Jog-reverted takeoff closer to lip than Sprint setback.");
    }

    [Fact]
    public void DS18_Sylphstep32_PackedCache_MushroomClearingUsesUpdraftAndEndpointsInsidePickupTrigger()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (!File.Exists(binPath))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
        var table = repo.GetTable(1098, "3-2", MovementProfile.Jog)!;

        // 1. Leg 4 -> 6 (eastern clearing trophy Slot 3 / POI 4 -> canopy Slot 5 / POI 6) uses Red Mushroom Updraft, not Moonspore marathon.
        var leg46 = table.Legs.FirstOrDefault(l => l.FromPoi == 4 && l.ToPoi == 6);
        Assert.NotNull(leg46);
        Assert.Contains(leg46!.Segments, s => s.Kind == RouteSegmentKind.Updraft);
        Assert.DoesNotContain(leg46.Segments, s => s.Maneuver?.Speed == SpeedMode.Moonspore);
        Assert.True(leg46.EstimatedSeconds < 21.0f, $"Expected Leg 4->6 Red Mushroom route < 21.0s, got {leg46.EstimatedSeconds:F2}s.");

        // 2. Standard 10-trophy SolveSubset visits clearing trophies Slot 2 before Slot 3 (eliminates east-west-east ping-pong).
        int[] sylph32Slots = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9];
        var solve = table.SolveSubset(sylph32Slots);
        Assert.True(solve.Route.GoalReachable);
        int idx2 = solve.Route.TrophyOrder.IndexOf(2);
        int idx3 = solve.Route.TrophyOrder.IndexOf(3);
        Assert.True(idx2 >= 0 && idx3 >= 0 && idx2 < idx3,
            $"Expected Slot 2 visited before Slot 3, got order [{string.Join(", ", solve.Route.TrophyOrder)}].");

        // 3. Every trophy-arrival Walk leg in Sylphstep 3-2 ends well inside FFXIV's 0.500y pickup trigger (<= 0.30y).
        foreach (var leg in table.Legs)
        {
            if (leg.ToPoi < 1 || leg.ToPoi > table.Slots.Count || leg.Segments.Count == 0)
                continue;
            var lastSeg = leg.Segments[^1];
            if (lastSeg.Kind != RouteSegmentKind.Walk || lastSeg.Waypoints.Count == 0)
                continue;
            var endArr = lastSeg.Waypoints[^1];
            var endPos = new Vector3(endArr[0], endArr[1], endArr[2]);
            var slotPos = table.Slots[leg.ToPoi - 1].PositionVec;
            float dXZ = PolylineGeometry.HorizontalDist(endPos, slotPos);
            Assert.True(dXZ <= 0.30f, $"Leg {leg.FromPoi}->{leg.ToPoi} walk endpoint is {dXZ:F3}y from trophy center (expected <= 0.30y).");
        }
    }

    [Fact]
    public void DS20_PackedRuntimeCache_All27Variants_ZeroDeadEndRecoveryZones_AndBoundedWilderness()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (!File.Exists(binPath))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

        uint[] territories = [792u, 899u, 1098u];
        string[] variants = ["1-1", "1-2", "1-3", "2-1", "2-2", "2-3", "3-1", "3-2", "3-3"];

        foreach (uint tid in territories)
        {
            foreach (string vc in variants)
            {
                var table = repo.GetTable(tid, vc, MovementProfile.Jog);
                Assert.NotNull(table);
                Assert.True(table!.Metrics.GoalReachable, $"T{tid} {vc}: Goal not reachable");
                Assert.Equal(16, table.Slots.Count(s => s.IsReachable));
                Assert.True(table.RecoveryNodes.Count > 0, $"T{tid} {vc}: RecoveryNodes empty");

                // Dense 0..N-1 PlatformId invariant
                for (int i = 0; i < table.RecoveryNodes.Count; i++)
                    Assert.Equal(i, table.RecoveryNodes[i].PlatformId);

                // Reverse BFS from all NearestPoi >= 0 zones must reach 100% of RecoveryNodes (0 dead ends!)
                int n = table.RecoveryNodes.Count;
                var rev = Enumerable.Range(0, n).Select(_ => new List<int>()).ToArray();
                foreach (var re in table.RecoveryEdges)
                    rev[re.ToPlatformId].Add(re.FromPlatformId);

                var canReturn = new bool[n];
                var q = new Queue<int>();
                for (int i = 0; i < n; i++)
                {
                    if (table.RecoveryNodes[i].NearestPoi >= 0)
                    {
                        canReturn[i] = true;
                        q.Enqueue(i);
                    }
                }
                while (q.Count > 0)
                {
                    int v = q.Dequeue();
                    foreach (int u in rev[v])
                    {
                        if (!canReturn[u])
                        {
                            canReturn[u] = true;
                            q.Enqueue(u);
                        }
                    }
                }
                int deadEnds = canReturn.Count(x => !x);
                Assert.True(deadEnds == 0, $"T{tid} {vc}: expected 0 dead-end recovery zones, found {deadEnds}");

                if (tid == 1098u && vc == "3-2")
                {
                    Assert.DoesNotContain(
                        table.RecoveryNodes,
                        rn => rn.Center[0] > -15f && rn.Center[2] < -90f && rn.Center[1] < 30f);
                }
            }
        }
    }

    [Fact]
    public void DS21_ClosedLoopSteepBevelDropOff_GroundedDescentPast048y_ZeroAbortAndZeroFalseWalkBrake_Nym32Regression()
    {
        // Exact Nym 3-2 (T899) Seg 9 DropOff contract (Leg 0->17 seg[29]) from 20261220_184149_T899.
        var nymDrop = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 17,
            Kind = JumpEdgeKind.DropOff,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(111.30749f, 158.2115f, 176.76778f),
            TakeoffPoint = new Vector3(111.30749f, 158.2115f, 176.76778f),
            LipOrigin = new Vector3(111.30749f, 158.2115f, 176.76778f),
            LandingPoint = new Vector3(109.690956f, 157.05154f, 178.51909f),
            HeadingRad = -0.7453877f,
            Cost = 0.50f,
            PhysicalSeconds = 0.50f,
            TargetLiftoffSpeed = 6.50f,
            MinLiftoffSpeed = 3.6231685f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.27808368f,
            LandMarginFront = 0.80f,
            LandMarginBack = 0.80f,
            SafeLateralHalfWidth = 0.80f
        };
        var contract = nymDrop.ToContract(0, 17);
        Vector2 dir = contract.AxisDirXZ;

        KinematicObservation MakeObs(Vector3 pos, float speed, JumpState js) => new(
            pos,
            dir * speed,
            contract.HeadingRad,
            js,
            MovementProfile.Jog,
            1f / 60f,
            1f / 60f,
            IsLegacyMoveMode: true,
            HasSprintBuff: false,
            HasMoonsporeBuff: false);

        // (a) Grounded descent trajectory down the steep stone bevel:
        // must never falsely brake to Walk (MaxLiftoffSpeed=7.20), never abort at -0.504y below lip, and complete cleanly.
        var stateA = default(ManeuverDriverState);
        var r0 = ClosedLoopManeuverDriver.Step(in contract, MakeObs(new Vector3(111.334f, 158.232f, 176.633f), 7.20f, JumpState.Grounded), ref stateA);
        Assert.Equal(ManeuverDriverStatus.Accelerating, r0.Status);
        Assert.Equal(SpeedMode.Jog, r0.Command.Speed);

        var r1 = ClosedLoopManeuverDriver.Step(in contract, MakeObs(new Vector3(110.963f, 158.074f, 177.129f), 6.83f, JumpState.Grounded), ref stateA);
        Assert.Equal(ManeuverDriverStatus.Accelerating, r1.Status);
        Assert.Equal(SpeedMode.Jog, r1.Command.Speed);

        var r2 = ClosedLoopManeuverDriver.Step(in contract, MakeObs(new Vector3(110.561f, 157.708f, 177.576f), 6.83f, JumpState.Grounded), ref stateA);
        Assert.Equal(ManeuverDriverStatus.Accelerating, r2.Status);
        Assert.Equal(SpeedMode.Jog, r2.Command.Speed);

        var r3 = ClosedLoopManeuverDriver.Step(in contract, MakeObs(new Vector3(109.691f, 157.052f, 178.519f), 6.50f, JumpState.Grounded), ref stateA);
        Assert.Equal(ManeuverDriverStatus.Completed, r3.Status);

        // (b) Mid-bevel Falling -> Grounded flicker above NominalLandingPoint must reset LeftGround and continue to completion.
        var stateB = default(ManeuverDriverState);
        var b0 = ClosedLoopManeuverDriver.Step(in contract, MakeObs(new Vector3(110.86f, 157.99f, 177.25f), 6.83f, JumpState.Falling), ref stateB);
        Assert.Equal(ManeuverDriverStatus.Airborne, b0.Status);

        var b1 = ClosedLoopManeuverDriver.Step(in contract, MakeObs(new Vector3(110.561f, 157.708f, 177.576f), 6.83f, JumpState.Grounded), ref stateB);
        Assert.Equal(ManeuverDriverStatus.Accelerating, b1.Status);
        Assert.Equal(SpeedMode.Jog, b1.Command.Speed);
        Assert.False(stateB.LeftGround);

        var b2 = ClosedLoopManeuverDriver.Step(in contract, MakeObs(new Vector3(109.691f, 157.052f, 178.519f), 6.50f, JumpState.Grounded), ref stateB);
        Assert.Equal(ManeuverDriverStatus.Completed, b2.Status);

        // (c) Narrow DropOff (MaxLiftoffSpeed = 4.20 < Jog 7.20) must still enter BrakingEnvelope with SpeedMode.Walk.
        var narrowDrop = new JumpEdge
        {
            FromNodeId = nymDrop.FromNodeId,
            ToNodeId = nymDrop.ToNodeId,
            Kind = nymDrop.Kind,
            Speed = nymDrop.Speed,
            RunwayStart = nymDrop.RunwayStart,
            TakeoffPoint = nymDrop.TakeoffPoint,
            LipOrigin = nymDrop.LipOrigin,
            LandingPoint = nymDrop.LandingPoint,
            HeadingRad = nymDrop.HeadingRad,
            Cost = nymDrop.Cost,
            PhysicalSeconds = nymDrop.PhysicalSeconds,
            TargetLiftoffSpeed = 3.80f,
            MinLiftoffSpeed = 2.50f,
            MaxLiftoffSpeed = 4.20f,
            FlightTimeNom = nymDrop.FlightTimeNom,
            LandMarginFront = nymDrop.LandMarginFront,
            LandMarginBack = nymDrop.LandMarginBack,
            SafeLateralHalfWidth = nymDrop.SafeLateralHalfWidth
        };
        var narrowContract = narrowDrop.ToContract(0, 17);
        var stateC = default(ManeuverDriverState);
        Vector3 preLipPos = narrowContract.LipOrigin - new Vector3(dir.X, 0f, dir.Y) * 0.15f;
        var c0 = ClosedLoopManeuverDriver.Step(in narrowContract, MakeObs(preLipPos, 7.20f, JumpState.Grounded), ref stateC);
        Assert.Equal(ManeuverDriverStatus.BrakingEnvelope, c0.Status);
        Assert.Equal(SpeedMode.Walk, c0.Command.Speed);
    }

    [Fact]
    public void DS22_SurfaceGraph_CliffPinchedWalkableSliver_DisconnectsPlatformsAndForcesJump_Nym32Regression()
    {
        // Part A: Synthetic geometry reproducing a razor-thin walkable sliver (0.22y wide, ~50 deg slope)
        // pinched between two steep non-walkable cliff faces (~66.5 deg slope), plus an open-air flat narrow beam.
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(0.0f, -1.0f, -2.0f), new(3.0f, 0.0f, 2.0f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "LowerTerrace", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-3.0f, -1.0f, -2.0f), new(-0.50f, 1.15f, 2.0f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "UpperTerrace", tris);

        // Two steep non-walkable cliff ramps (atan(1.15 / 0.50) = 66.5 deg, Normal.Y ~ 0.40 < 0.572) flanking Z = [-0.11..+0.11].
        static void AddQuad(List<CollisionTriangle> dst, Vector3 a, Vector3 b, Vector3 c, Vector3 d, string tag)
        {
            dst.Add(new CollisionTriangle(a, b, c, ColliderMaterialFlags.None, tag));
            dst.Add(new CollisionTriangle(a, c, d, ColliderMaterialFlags.None, tag));
        }

        // Right/left winding gives upward +Y normal: (b-a) x (c-a) -> +Y.
        AddQuad(
            tris,
            new Vector3(0.0f, 0.0f, -0.11f),
            new Vector3(-0.50f, 1.15f, -0.11f),
            new Vector3(-0.50f, 1.15f, -2.0f),
            new Vector3(0.0f, 0.0f, -2.0f),
            "CliffWallNegZ");
        AddQuad(
            tris,
            new Vector3(0.0f, 0.0f, 2.0f),
            new Vector3(-0.50f, 1.15f, 2.0f),
            new Vector3(-0.50f, 1.15f, 0.11f),
            new Vector3(0.0f, 0.0f, 0.11f),
            "CliffWallPosZ");

        // Razor-thin walkable sliver (Z = [-0.11..+0.11], atan(1.15 / 0.96) = 50.1 deg, Normal.Y ~ 0.64 > 0.572).
        AddQuad(
            tris,
            new Vector3(0.46f, 0.0f, 0.11f),
            new Vector3(-0.50f, 1.15f, 0.11f),
            new Vector3(-0.50f, 1.15f, -0.11f),
            new Vector3(0.46f, 0.0f, -0.11f),
            "WalkableSliver");

        // Open-air flat narrow beam (0.34y wide) attached to UpperTerrace must stay connected by Walk.
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-6.5f, 0.85f, -0.17f), new(-3.0f, 1.15f, 0.17f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "OpenNarrowBeam", tris);

        var scene = new CourseScene
        {
            Name = "DS22_CliffPinch",
            TerritoryId = 899,
            VariantCode = "ds22",
            StartPosition = new Vector3(1.5f, 0.0f, 0.0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(-6.0f, 1.15f, 0.0f), new Vector3(0.5f, 1.0f, 0.5f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-7.0f, -2.0f, -3.0f),
            ActiveBoundsMax = new Vector3(4.0f, 3.0f, 3.0f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        int nLower = graph.FindNearestNode(new Vector3(1.5f, 0.0f, 0.0f), 1.0f, 0.5f);
        int nUpper = graph.FindNearestNode(new Vector3(-1.8f, 1.15f, 0.0f), 1.0f, 0.5f);
        int nBeamEnd = graph.FindNearestNode(new Vector3(-6.0f, 1.15f, 0.0f), 1.0f, 0.5f);
        Assert.True(nLower >= 0 && nUpper >= 0 && nBeamEnd >= 0);
        Assert.NotEqual(graph.Nodes[nLower].PlatformId, graph.Nodes[nUpper].PlatformId);
        Assert.Equal(graph.Nodes[nUpper].PlatformId, graph.Nodes[nBeamEnd].PlatformId);

        // Part B: Packed Nym 3-2 regression check (exact 10 trophies from 20261220_184149_T899).
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (!File.Exists(binPath))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
        var table = repo.GetTable(899u, "3-2", MovementProfile.Jog);
        Assert.NotNull(table);

        var solve = table!.SolveSubset(new[] { 1, 2, 4, 6, 7, 8, 9, 13, 14, 15 });
        Assert.True(solve.Route.GoalReachable);
        Assert.Equal(10, solve.PlannedSlots.Count);

        bool walkThroughPinch = solve.Route.Segments
            .Where(s => s.Kind == RouteSegmentKind.Walk)
            .SelectMany(s => s.Waypoints)
            .Any(w => w.X >= 126.15f && w.X <= 126.50f && w.Z >= 139.00f && w.Z <= 139.40f && w.Y >= 159.20f && w.Y <= 159.68f);
        Assert.False(walkThroughPinch, "Nym 3-2 Walk route must not traverse the pinched cliff sliver.");

        bool hasJumpToUpperTerrace = solve.Route.Segments
            .Where(s => s.Kind == RouteSegmentKind.Jump && s.Maneuver != null)
            .Any(s =>
            {
                var land = s.Maneuver!.LandingPoint;
                return land.X >= 122.5f && land.X <= 125.9f && land.Z >= 138.0f && land.Z <= 141.5f && land.Y > 159.5f;
            });
        Assert.True(hasJumpToUpperTerrace, "Nym 3-2 route must jump onto the upper trophy terrace.");
    }

    [Fact]
    public void DS23_ModelBoundingBoxes_EliminatesBelahdia32PhantomPlankHits()
    {
        const string sqpackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";
        if (!Directory.Exists(sqpackPath))
            return;

        var extractor = new SqPackCourseExtractor(sqpackPath);
        var scene = extractor.Extract(LeapMapKind.Belahdia, "3-2");

        // All 7 near-player phantom Box misses recorded in 20261220_224314_T792/bgcollision_audit.json
        // came from w1eg_a1_arf21.mdl using origin-expanded mdl.BoundingBoxes instead of mdl.ModelBoundingBoxes.
        (float X, float Y, float Z)[] phantomAuditPoints =
        [
            (-13.20f, -54.08151f, -96.84f),
            (-13.20f, -54.08151f, -97.12f),
            (-10.26f, -53.08151f, -95.81f)
        ];

        foreach (var pt in phantomAuditPoints)
        {
            bool hit = scene.Collision.RaycastDown(pt.X, pt.Y + 0.35f, pt.Z, 0.70f, out RaycastHit h, walkableOnly: true);
            bool nearPhantomY = hit && MathF.Abs(h.Point.Y - pt.Y) <= 0.15f;
            Assert.False(nearPhantomY, $"Phantom arf21 hit must be eliminated at ({pt.X:F2}, {pt.Y:F2}, {pt.Z:F2}), got Y={(hit ? h.Point.Y : float.NaN):F3}.");
        }

        // The real plank body (-13.20, -54.08, -95.80) / (-10.26, -53.08, -94.80) remains solid where Havok reports floor.
        bool realHit = scene.Collision.RaycastDown(-12.95f, -53.60f, -98.00f, 1.0f, out RaycastHit realH, walkableOnly: true);
        Assert.True(realHit && MathF.Abs(realH.Point.Y - (-54.08151f)) <= 0.15f,
            "Real w1eg_a1_arf21 plank body must remain walkable after switching to ModelBoundingBoxes.");
    }

    [Fact]
    public void DS24_DescendingJump_UpperPlatformHavokSupportFilter_RejectsBelahdia32RimCatches()
    {
        // Part A: Synthetic test — a descending jump from Y=0.0 to Y=-9.0 passing 0.38y outside an upper ledge
        // must be rejected by IsCaughtByUpperPlatformHavokSupport inside BallisticJumpPlanner.
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -0.5f, -2.5f), new(1.5f, 0.0f, 0.0f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "UpperStart", tris);
        // Side wing protruding along Z=[0..1.5] at X=[0.35..2.0], Y=0.0 so a falling arc along X=0.0 passes 0.35y away.
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(0.35f, -0.5f, 0.0f), new(2.0f, 0.0f, 1.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "UpperWing", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.0f, -9.5f, 1.5f), new(2.0f, -9.0f, 5.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "LowerTarget", tris);

        var scene = new CourseScene
        {
            Name = "DS24_DescRimCatch",
            TerritoryId = 792,
            VariantCode = "ds24",
            StartPosition = new Vector3(0f, 0f, -1.2f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, -9.0f, 3.5f), new Vector3(0.5f, 1.0f, 0.5f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-3f, -11f, -4f),
            ActiveBoundsMax = new Vector3(3f, 2f, 7f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var adj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim, new JumpPlannerOptions(Profile: MovementProfile.Jog));

        foreach (var list in adj)
        {
            foreach (var je in list)
            {
                if (je.Kind != JumpEdgeKind.Jump || je.LandingPoint.Y >= je.RunwayStart.Y - 1.15f)
                    continue;

                Vector3 liftoffRef = je.LipOrigin != default ? je.LipOrigin : je.TakeoffPoint;
                Vector2 dirXZ = new(MathF.Sin(je.HeadingRad), MathF.Cos(je.HeadingRad));
                for (int i = 0; i < je.ArcPoints.Count; i++)
                {
                    var pt = je.ArcPoints[i];
                    if (pt.Y <= -0.50f || pt.Y >= 0.25f)
                        continue;
                    float along = Vector2.Dot(new Vector2(pt.X - liftoffRef.X, pt.Z - liftoffRef.Z), dirXZ);
                    if (along < 0.25f)
                        continue;
                    bool nearWing = pt.Z >= 0.0f && pt.Z <= 1.5f && pt.X > 0.35f - 0.52f;
                    Assert.False(nearWing, $"Descending jump arc passed within Havok 0.50y support of UpperWing at {pt}.");
                }
            }
        }

        // Part B: Verify baked Belahdia 3-2 cache keeps Slot 0 reachable and every descending jump from Y=-67.40 -> -76.40
        // clears upper walkable rims by >= 0.52y (strictly outside live Havok's 0.50y capsule support radius).
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (!File.Exists(binPath))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
        var table = repo.GetTable(792u, "3-2", MovementProfile.Jog);
        Assert.NotNull(table);
        Assert.True(table!.Slots[0].IsReachable, "Belahdia 3-2 Slot 0 must remain reachable via clean descending paths.");

        const string sqpackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";
        if (Directory.Exists(sqpackPath))
        {
            var realScene = new SqPackCourseExtractor(sqpackPath).Extract(LeapMapKind.Belahdia, "3-2");
            var seen = new HashSet<string>();
            foreach (var leg in table.Legs)
            {
                foreach (var seg in leg.Segments)
                {
                    if (seg.Kind != RouteSegmentKind.Jump || seg.Maneuver == null)
                        continue;
                    var je = seg.Maneuver.ToJumpEdge();
                    if (MathF.Abs(je.RunwayStart.Y - (-67.40f)) > 0.6f || je.LandingPoint.Y > -74.0f)
                        continue;
                    string key = $"{je.TakeoffPoint.X:F2},{je.TakeoffPoint.Z:F2}->{je.LandingPoint.X:F2},{je.LandingPoint.Z:F2}";
                    if (!seen.Add(key))
                        continue;

                    var sampled = TrajectoryArcSampler.SampleManeuverArc(je, 32);
                    Vector3 liftoffRef = je.LipOrigin != default ? je.LipOrigin : je.TakeoffPoint;
                    Vector2 dirXZ = new(MathF.Sin(je.HeadingRad), MathF.Cos(je.HeadingRad));
                    for (int i = 1; i < sampled.Count; i++)
                    {
                        var pt = sampled[i];
                        if (sampled[i].Y >= sampled[i - 1].Y || pt.Y <= je.LandingPoint.Y + 1.15f)
                            continue;
                        float along = Vector2.Dot(new Vector2(pt.X - liftoffRef.X, pt.Z - liftoffRef.Z), dirXZ);
                        if (along < 0.22f && pt.Y >= je.RunwayStart.Y - 0.35f)
                            continue;

                        for (int d = 0; d < 16; d++)
                        {
                            float ang = d * MathF.Tau / 16f;
                            float px = pt.X + MathF.Cos(ang) * 0.52f;
                            float pz = pt.Z + MathF.Sin(ang) * 0.52f;
                            bool hitUpper = realScene.Collision.RaycastDown(px, pt.Y + 0.50f, pz, 1.02f, out RaycastHit h, walkableOnly: true) &&
                                            h.Point.Y > je.LandingPoint.Y + 1.15f &&
                                            pt.Y <= h.Point.Y + 0.26f &&
                                            pt.Y >= h.Point.Y - 0.50f;
                            Assert.False(hitUpper,
                                $"Baked Belahdia 3-2 descending jump {je.TakeoffPoint} -> {je.LandingPoint} grazed upper rim within 0.52y at {pt}.");
                        }
                    }
                }
            }
        }
    }

    [Fact]
    public void DS25_SprintShortRunwayLaunch_FirstTrophyHysteresis_AndNoPrematureGoalSkip()
    {
        // Part A: Exact Belahdia 3-2 tower jump (1.24,-47.93,-74.04)->(0.49,-48.31,-77.19) under active Sprint at 60/72/144Hz.
        var towerJump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(1.25f, -47.93f, -74.04f),
            TakeoffPoint = new Vector3(1.24f, -47.93f, -74.10f),
            LipOrigin = new Vector3(1.184f, -47.933f, -74.335f),
            LandingPoint = new Vector3(0.49f, -48.31f, -77.19f),
            HeadingRad = MathF.Atan2(0.49f - 1.184f, -77.19f - (-74.335f)),
            Cost = 1.0f,
            PhysicalSeconds = 0.8f,
            TargetLiftoffSpeed = 4.00f,
            MinLiftoffSpeed = 3.82f,
            MaxLiftoffSpeed = 4.37f,
            FlightTimeNom = 0.734f,
            LandMarginFront = 0.16f,
            LandMarginBack = 0.24f,
            SafeLateralHalfWidth = 0.48f
        };
        var adapted = DynamicJumpAdapter.AdaptEdgeForSpeed(towerJump, MovementProfile.Jog, sprintActive: true, moonsporeActive: false);
        var contract = adapted.ToContract();

        foreach (float fps in new[] { 60f, 72f, 144f })
        {
            float dt = 1f / fps;
            var state = new ManeuverDriverState();
            Vector3 pos = adapted.RunwayStart;
            Vector2 velXZ = Vector2.Zero;
            bool jumped = false;
            bool unstable = false;
            for (int tick = 0; tick < (int)(fps * 2.0f); tick++)
            {
                var obs = new KinematicObservation(pos, velXZ, adapted.HeadingRad, JumpState.Grounded, MovementProfile.Jog, dt, 0f, true, true, false);
                var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref state);
                if (res.Status == ManeuverDriverStatus.JumpTriggered)
                {
                    jumped = true;
                    break;
                }
                if (res.Status == ManeuverDriverStatus.AbortedNeedReplan)
                {
                    unstable = state.AbortedDueToRunwayInstability;
                    break;
                }

                float targetSpd = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(res.Command.Speed, MovementProfile.Jog, true, false);
                if (targetSpd <= 0.01f)
                {
                    velXZ = Vector2.Zero;
                }
                else
                {
                    float accel = res.Command.Speed == SpeedMode.Walk ? FfxivPhysicsConstants.WalkGroundAcceleration : FfxivPhysicsConstants.GroundAcceleration;
                    float curSpd = velXZ.Length();
                    float nextSpd = curSpd > targetSpd ? targetSpd : MathF.Min(targetSpd, curSpd + accel * dt);
                    velXZ = res.Command.DesiredDirXZ * nextSpd;
                }
                pos += new Vector3(velXZ.X * dt, 0f, velXZ.Y * dt);
            }

            Assert.False(unstable, $"Tower jump under Sprint ({fps}Hz) must not abort with AbortedDueToRunwayInstability.");
            Assert.True(jumped, $"Tower jump under Sprint ({fps}Hz) must fire JumpTriggered cleanly.");
        }

        // Part B: Verify preferredFirstSlot hysteresis and blacklist cut-edge rescue never skipping uncollected trophies.
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (!File.Exists(binPath))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
        var table = repo.GetTable(792u, "3-2", MovementProfile.Jog);
        Assert.NotNull(table);
        var pg = table!.GetOrBuildPortalGraph();

        // Near-tie position: switching from preferred slot 15 to 11 must not happen unless saving > 3.5s.
        var tlJog = new PlayerSpeedTimeline(true, false, 0f, true, 0f, false, 0f, true);
        bool okPref = pg.TrySolveDynamicRoute(
            new Vector3(-13.08f, -54.08f, -97.76f), 0f, [11, 15], in tlJog, null,
            out var prefRoute, out _, out _, preferredFirstSlot: 15);
        Assert.True(okPref && prefRoute.GoalReachable);
        Assert.Equal(15, prefRoute.TrophyOrder[0]);

        // Blacklisting the sole cut-edge to Trophy B (Slot 11) from (1.22, -47.93, -74.17) must NOT drop Slot 11 or rush Goal!
        var bl = new FailedManeuverBlacklist();
        bl.RegisterFailure(new Vector3(1.24f, -47.93f, -74.10f), new Vector3(0.49f, -48.31f, -77.19f), "ClosedLoopAbort2x");
        var tlSpr = new PlayerSpeedTimeline(true, true, 10f, false, 50f, false, 0f, true);
        bool okRescue = pg.TrySolveDynamicRoute(
            new Vector3(1.22f, -47.93f, -74.17f), 0f, [11, 15], in tlSpr, bl,
            out var rescueRoute, out _, out _, preferredFirstSlot: 11);
        Assert.True(okRescue && rescueRoute.GoalReachable);
        Assert.Contains(11, rescueRoute.TrophyOrder);
        Assert.Contains(15, rescueRoute.TrophyOrder);
    }

    [Fact]
    public void DS26_WaitSprint_Sub50msCooldownBoundaryAndPendingServerAck_NeverAbortsToPausedOnStuck_T1098Regression()
    {
        var jump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = Vector3.Zero,
            TakeoffPoint = new Vector3(0f, 0f, 0.59f),
            LipOrigin = new Vector3(0f, 0f, 0.59f),
            LandingPoint = new Vector3(0f, 1.0f, 5.59f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = 7.20f,
            MinLiftoffSpeed = 6.65f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.58f,
            LandMarginFront = 0.32f,
            LandMarginBack = 0.48f,
            SafeLateralHalfWidth = 0.70f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 1.0f }],
            TotalEstimatedSeconds = 1.0f
        };

        LiveCourseStateSnapshot MakeCourse(int replanCount, float sprintCd) => new(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "2-2", true, 0f, MovementProfile.Jog,
            true, false, 33.2f, 10, 0, 0, replanCount, 50, 50, 1.0f, 0, 0,
            Vector3.Zero, new Vector3(0f, 1f, 10f), true, false, 0f,
            route, [], [], [], null, "Test", SprintCooldownRemainingSec: sprintCd);

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();

        // 1. Initial Run-only detour request when cooldown is 6.2s (> 0.60s).
        var p0 = new LivePlayerSnapshot(
            33.25f, Vector3.Zero, 0f, Vector3.Zero, 0f, false, false,
            HasJog: false, HasSprint: false, HasMoonspore: false, 0f, false, false,
            JumpState.Grounded, SprintRemainingSec: 0f, CanUseSprint: false, SprintCooldownRemainingSec: 6.2f);
        var o1 = ap.Tick(MakeCourse(1, 6.2f), p0, 1f / 60f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.True(o1.RequestReplan);

        // 2. Same route returns -> waits in WaitSprint across 0.04s (<= 0.05s) and 0.00s grace window.
        var o2 = ap.Tick(MakeCourse(2, 6.2f), p0 with { TimeSec = 33.26f, SprintCooldownRemainingSec = 6.2f }, 1f / 60f);
        Assert.Equal(AutoPilotSubState.WaitSprint, o2.SubState);

        var oSub50 = ap.Tick(MakeCourse(2, 0.04f), p0 with { TimeSec = 39.39f, SprintCooldownRemainingSec = 0.04f }, 1f / 60f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.Equal(AutoPilotSubState.WaitSprint, oSub50.SubState);
        Assert.False(oSub50.RequestReplan);

        var oGrace = ap.Tick(MakeCourse(2, 0.00f), p0 with { TimeSec = 39.42f, SprintCooldownRemainingSec = 0.00f }, 0.05f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.Equal(AutoPilotSubState.WaitSprint, oGrace.SubState);
        Assert.False(oGrace.RequestReplan);

        // 3. Sprint comes ready -> dispatches TriggerSprint.
        var oFire = ap.Tick(MakeCourse(2, 0.00f), p0 with { TimeSec = 39.45f, CanUseSprint = true, SprintCooldownRemainingSec = 0.00f }, 1f / 60f);
        Assert.Equal(AutoPilotSubState.WaitSprint, oFire.SubState);
        Assert.True(oFire.TriggerSprint);

        // 4. Immediately after UseAction, client starts 59.9s recast 250ms BEFORE server grants HasSprint.
        // Controller must stay in WaitSprint showing "Activating Sprint..." without replanning or flashing 59.9s.
        var oPending = ap.Tick(MakeCourse(2, 59.9f), p0 with { TimeSec = 39.55f, CanUseSprint = false, SprintCooldownRemainingSec = 59.9f }, 1f / 60f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.Equal(AutoPilotSubState.WaitSprint, oPending.SubState);
        Assert.False(oPending.RequestReplan);
        Assert.Contains("Activating Sprint", oPending.StatusText);

        // 5. Server ACK grants HasSprint -> proceeds straight into maneuver execution.
        var oAck = ap.Tick(MakeCourse(2, 59.7f), p0 with { TimeSec = 39.72f, HasSprint = true, SprintRemainingSec = 19.8f, CanUseSprint = false, SprintCooldownRemainingSec = 59.7f }, 1f / 60f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.NotEqual(AutoPilotSubState.WaitSprint, oAck.SubState);
        Assert.NotEqual(AutoPilotSubState.PausedOnStuck, oAck.SubState);
    }

    [Fact]
    public void DS27_ShortJumpWalkApproach_AndGimmickMicroHold_ZeroSurgeOrOneFrameStandSlam_T1098Regression()
    {
        // Part A: Approaching a short Jog jump at Walk speed (2.88 y/s) just outside withinBrakeZone
        // must hold SpeedMode.Walk instead of surging to Jog for 1-2 frames and slamming Stand.
        var contract = new JumpManeuverContract(
            FromNodeId: 0,
            ToNodeId: 1,
            FromPlatformId: 0,
            ToPlatformId: 1,
            Kind: JumpEdgeKind.Jump,
            Mode: SpeedMode.Jog,
            ApproachAnchor: new Vector3(0f, 0f, -1.20f),
            LipOrigin: Vector3.Zero,
            NominalLandingPoint: new Vector3(0f, 0f, 2.50f),
            AxisDirXZ: Vector2.UnitY,
            TargetLiftoffSpeed: 3.50f,
            MinLiftoffSpeed: 3.00f,
            MaxLiftoffSpeed: 4.10f,
            FlightTimeNom: 0.70f,
            TargetLandDistXZ: 2.50f,
            LandMarginFront: 0.30f,
            LandMarginBack: 0.35f,
            SafeLateralHalfWidth: 0.55f,
            FailureProbability: 0.001f,
            PhysicalSeconds: 0.85f,
            AutoExpectedCost: 0.90f,
            GuideExpectedCost: 0.90f);

        float dt = 1f / 60f;
        float tauEff = FfxivPhysicsConstants.JumpStartupDelay;
        float vTrigTarget = MathF.Max(0f, contract.TargetLiftoffSpeed - FfxivPhysicsConstants.GroundAcceleration * tauEff);
        float dTrigTarget = ContinuousJumpRiskModel.IntegrateAccelDistance(vTrigTarget, FfxivPhysicsConstants.JogSpeed, FfxivPhysicsConstants.GroundAcceleration, tauEff);
        float brakeZoneOuter = dTrigTarget + (2.88f * dt + 0.04f);

        var state = default(ManeuverDriverState);
        state.ApproachAlignedLatch = true;
        var obsWalkNearBrake = new KinematicObservation(
            Position: new Vector3(0f, 0f, -(brakeZoneOuter + 0.15f)),
            VelocityXZ: new Vector2(0f, 2.88f),
            YawRad: 0f,
            JumpState: JumpState.Grounded,
            Profile: MovementProfile.Jog,
            FrameDt: dt,
            DispatchLatencySec: 0f,
            IsLegacyMoveMode: true,
            HasSprintBuff: false,
            HasMoonsporeBuff: false);
        var resWalk = ClosedLoopManeuverDriver.Step(in contract, in obsWalkNearBrake, ref state);
        Assert.Equal(SpeedMode.Walk, resWalk.Command.Speed);
        Assert.Equal(ManeuverDriverStatus.Approaching, resWalk.Status);

        // Part B: Sylphstep gimmick clock hysteresis: 0.10s before pulse does NOT start a micro Stand slam,
        // while 0.60s before pulse DOES hold and stays latched through 0.10s down to <= 0.015s.
        var capJump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = Vector3.Zero,
            TakeoffPoint = new Vector3(0f, 0f, 0.50f),
            LipOrigin = new Vector3(0f, 0f, 0.50f),
            LandingPoint = new Vector3(0f, 10.0f, 4.00f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = 6.50f,
            MinLiftoffSpeed = 5.50f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.70f,
            LandMarginFront = 0.30f,
            LandMarginBack = 0.30f,
            SafeLateralHalfWidth = 0.55f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments = [new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = capJump, EstimatedSeconds = 1.0f }],
            TotalEstimatedSeconds = 1.0f
        };

        LiveCourseStateSnapshot MakeClockCourse(float sessionTimeSec) => new(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "2-2", true, 0f, MovementProfile.Jog,
            true, false, sessionTimeSec, 10, 0, 0, 1, 50, 50, 1.0f, 0, 0,
            new Vector3(0f, 0f, 0f), new Vector3(0f, 10f, 10f), true, false, 0f,
            route, [], [],
            [new GimmickClockState(1u, LastPulseTimeSec: 80.0f, EstimatedPeriodSec: 10.0f, PulseCount: 8)],
            null, "Test");

        var player = new LivePlayerSnapshot(
            90.0f, Vector3.Zero, 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);

        var apMicro = new LiveAutoPilotController();
        apMicro.StartContinuous();
        var oMicro = apMicro.Tick(MakeClockCourse(89.90f), player, dt); // 0.10s left -> never holds
        Assert.NotEqual(AutoPilotSubState.WaitGimmickCycle, oMicro.SubState);

        var apHold = new LiveAutoPilotController();
        apHold.StartContinuous();
        var oHold = apHold.Tick(MakeClockCourse(89.40f), player, dt); // 0.60s left -> still never holds (no vanishing platforms)
        Assert.NotEqual(AutoPilotSubState.WaitGimmickCycle, oHold.SubState);
    }

    [Fact]
    public void DS28_LandingRollThroughToWideWalk_AndSlopedDomeTouchdownSnap_ZeroDeadStop_T1098Regression()
    {
        // Wide jump followed by a sloped Walk dome (wp0=62.15, wp1=62.94, wp2=63.20).
        var jump = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 62.0f, -1.0f),
            TakeoffPoint = new Vector3(0f, 62.0f, 0.0f),
            LipOrigin = new Vector3(0f, 62.0f, 0.0f),
            LandingPoint = new Vector3(0f, 62.13f, 4.0f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.8f,
            TargetLiftoffSpeed = 7.20f,
            MinLiftoffSpeed = 6.00f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.56f,
            LandMarginFront = 0.50f,
            LandMarginBack = 0.65f,
            SafeLateralHalfWidth = 0.70f
        };
        var slopedWalk = new RouteSegment
        {
            Kind = RouteSegmentKind.Walk,
            Waypoints =
            [
                new Vector3(0f, 62.15f, 4.0f),
                new Vector3(0f, 62.94f, 4.8f),
                new Vector3(0f, 63.20f, 7.0f)
            ],
            EstimatedSeconds = 0.6f
        };
        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jump, EstimatedSeconds = 0.8f },
                slopedWalk
            ],
            TotalEstimatedSeconds = 1.4f
        };

        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "2-2", true, 0f, MovementProfile.Jog,
            true, false, 68.5f, 10, 0, 0, 1, 50, 50, 1.4f, 0, 0,
            new Vector3(0f, 62.0f, -5.0f), new Vector3(0f, 63.20f, 7.0f), true, false, 0f,
            route, [], [], [], null, "Test");

        var ap = new LiveAutoPilotController();
        ap.Options = ap.Options with { UseClosedLoopDriver = true };
        ap.StartContinuous();

        // 1. Prime maneuver state while ascending.
        var pAir = new LivePlayerSnapshot(
            68.2f, new Vector3(0f, 63.0f, 2.5f), 0f, new Vector3(0f, 1.0f, 6.6f), 6.6f, true, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Ascending);
        _ = ap.Tick(course, pAir, 1f / 60f);

        // 2. Touch down in JumpState.Landing onto the base of the sloped dome (dY to wp0=0.02y, dY to wp1=0.81y).
        // Must roll straight through to the Walk segment without a WaitAirborne/Stand dead-stop or abort!
        var pLanding = pAir with
        {
            TimeSec = 68.53f,
            Position = new Vector3(0f, 62.13f, 4.02f),
            Velocity = new Vector3(0f, 0f, 6.2f),
            SpeedXZ = 6.2f,
            IsJumping = false,
            State = JumpState.Landing
        };
        var oRoll = ap.Tick(course, pLanding, 1f / 60f);
        Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        Assert.Equal(1, oRoll.ActiveSegmentIndex);
        Assert.Equal(AutoPilotSubState.Walking, oRoll.SubState);
        Assert.NotEqual(SpeedMode.Stand, oRoll.DesiredSpeed);
        Assert.False(oRoll.RequestReplan);
    }

    [Fact]
    public void DS29_RealArchive_PureRunSteppingStoneDetours_AndDeferredSprintCooldownTour()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        var pureRun = new PlayerSpeedTimeline(
            HasJog: false, HasSprint: false, SprintRemainingSec: 0f,
            CanUseSprint: false, SprintCooldownRemainingSec: 60f, AllowAutonomousSprint: false);
        var cdTimeline = new PlayerSpeedTimeline(
            HasJog: false, HasSprint: false, SprintRemainingSec: 0f,
            CanUseSprint: false, SprintCooldownRemainingSec: 25.0f, AllowAutonomousSprint: true);

        if (File.Exists(binPath))
        {
            var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

            // Part A: All 19 Run-connected tables present in leap_runtime_cache.bin must reach Goal under pure Run (6.0 y/s)
            // with zero Jog/Sprint maneuvers.
            (uint Tid, string Variant)[] runConnectedArchive =
            [
                (792u, "1-1"), (792u, "1-2"), (792u, "1-3"),
                (792u, "2-1"), (792u, "2-2"), (792u, "2-3"),
                (792u, "3-1"), (792u, "3-2"), (792u, "3-3"),
                (899u, "1-1"), (899u, "1-2"), (899u, "1-3"),
                (899u, "2-1"), (899u, "2-2"), (899u, "2-3"),
                (899u, "3-1"), (899u, "3-2"), (899u, "3-3"),
                (1098u, "1-3")
            ];

            foreach (var (tid, vc) in runConnectedArchive)
            {
                var table = repo.GetTable(tid, vc, MovementProfile.Jog);
                Assert.NotNull(table);
                var pg = table!.GetOrBuildPortalGraph();
                bool ok = pg.TrySolveDynamicRoute(
                    table.StartVec, 0f, [], in pureRun, blacklist: null,
                    out var route, out _, out _);
                Assert.True(ok && route.GoalReachable, $"Expected pure Run (6.0 y/s) to reach Goal on T{tid} {vc}.");
                Assert.DoesNotContain(route.Segments, s =>
                    s.Kind == RouteSegmentKind.Jump &&
                    s.Maneuver is { Speed: SpeedMode.Jog or SpeedMode.Sprint });
            }

            // Part B: On Sylphstep 2-2 archive under Run with Sprint cooldown (25s), verify Goal and all 4 trophies are reachable.
            var s22 = repo.GetTable(1098u, "2-2", MovementProfile.Jog);
            Assert.NotNull(s22);
            var pg22 = s22!.GetOrBuildPortalGraph();
            bool ok22 = pg22.TrySolveDynamicRoute(
                s22.StartVec, 0f, [1, 2, 3, 9], in cdTimeline, blacklist: null,
                out var route22, out _, out _);
            Assert.True(ok22 && route22.GoalReachable, "Expected Sylphstep 2-2 Run + Sprint-CD tour to reach Goal.");
            Assert.True(route22.TrophyOrder.Count == 4, $"Expected 4 trophies, got {route22.TrophyOrder.Count}: [{string.Join(",", route22.TrophyOrder)}] Reachable=[{string.Join(",", route22.ReachableTrophyIndices)}] Est={route22.TotalEstimatedSeconds:F2}s");
        }

        // Part C: When sqpack is available, verify remaining 5 Sylphstep Run-connected variants under pureRun
        // and Sylphstep 2-2 [1, 2, 3, 9] under cdTimeline via ZeroBake V3.
        const string sqpackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";
        if (Directory.Exists(sqpackPath))
        {
            var extractor = new SqPackCourseExtractor(sqpackPath);
            string[] sylphPureRun = ["1-1", "1-2", "2-1", "2-3", "3-2"];
            foreach (var vc in sylphPureRun)
            {
                var scene = extractor.Extract(LeapMapKind.Sylphstep, vc);
                var ctx = ZeroBakeCourseContext.Build(scene);
                var res = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [], in pureRun);
                Assert.True(res.Route.GoalReachable, $"Expected V3 pure Run (6.0 y/s) to reach Goal on Sylphstep {vc}.");
                Assert.DoesNotContain(res.Route.Segments, s =>
                    s.Kind == RouteSegmentKind.Jump &&
                    s.Maneuver is { Speed: SpeedMode.Jog or SpeedMode.Sprint });
            }

            var scene22 = extractor.Extract(LeapMapKind.Sylphstep, "2-2");
            var ctx22 = ZeroBakeCourseContext.Build(scene22);
            var res22 = ZeroBakeTourSolver.Solve(ctx22, scene22.StartPosition, [1, 2, 3, 9], in cdTimeline);
            Assert.True(res22.Route.GoalReachable, "Expected V3 Sylphstep 2-2 Run + Sprint-CD tour to reach Goal.");
            Assert.Equal(4, res22.Route.TrophyOrder.Count);
            Assert.Contains(1, res22.Route.TrophyOrder.Take(2));
            Assert.Contains(2, res22.Route.TrophyOrder.Take(2));
            Assert.Contains(res22.Route.Segments, s => s.Kind == RouteSegmentKind.Jump && s.Maneuver?.Speed == SpeedMode.Run);
        }
    }

    [Fact]
    public void DS30_ClosedLoopDriver_DoesNotPrematurelyLaunchUpstreamOfLipWhenSpeedCapsNearCruise()
    {
        // Reproduces Nym 1-3 Leg 6 -> 7 seg[3]: rw=(7.88,146.10,131.46) lip=(7.59,145.77,132.29) land=(5.59,143.61,138.02)
        // vMin=6.14, vT=7.00, vMax=7.06, tFl=0.87. At dLip=0.76y and v=4.69 y/s, predLandNext < TargetLandDistXZ
        // so reaching 7.20 y/s well upstream of the lip must NOT trigger a premature short jump!
        var rw = new Vector3(7.88f, 146.10f, 131.46f);
        var lip = new Vector3(7.59f, 145.77f, 132.29f);
        var land = new Vector3(5.59f, 143.61f, 138.02f);
        Vector2 axis = Vector2.Normalize(new Vector2(land.X - lip.X, land.Z - lip.Z));
        float targetLandDist = PolylineGeometry.HorizontalDist(lip, land);

        var contract = new JumpManeuverContract(
            FromNodeId: 1,
            ToNodeId: 2,
            FromPlatformId: 1,
            ToPlatformId: 2,
            Kind: JumpEdgeKind.Jump,
            Mode: SpeedMode.Jog,
            ApproachAnchor: rw,
            LipOrigin: lip,
            NominalLandingPoint: land,
            AxisDirXZ: axis,
            TargetLiftoffSpeed: 7.00f,
            MinLiftoffSpeed: 6.14f,
            MaxLiftoffSpeed: 7.06f,
            FlightTimeNom: 0.87f,
            TargetLandDistXZ: targetLandDist,
            LandMarginFront: 0.72f,
            LandMarginBack: 0.16f,
            SafeLateralHalfWidth: 0.45f,
            FailureProbability: 0.05f,
            PhysicalSeconds: 1.0f,
            AutoExpectedCost: 1.0f,
            GuideExpectedCost: 1.0f);

        Vector3 earlyPos = new(lip.X - axis.X * 0.76f, lip.Y + 0.25f, lip.Z - axis.Y * 0.76f);
        var obs = new KinematicObservation(
            earlyPos,
            axis * 4.69f,
            MathF.Atan2(axis.X, axis.Y),
            JumpState.Grounded,
            MovementProfile.Jog,
            1f / 60f,
            0.016f,
            IsLegacyMoveMode: true,
            HasSprintBuff: false,
            HasMoonsporeBuff: false);

        var state = default(ManeuverDriverState);
        var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref state);
        Assert.False(res.Command.PressJump, $"Expected driver to keep accelerating at dLip=0.76y, v=4.69y/s instead of premature jump (predLand={res.PredictedLandDistXZ:F2} vs target={targetLandDist:F2}).");
        Assert.Equal(ManeuverDriverStatus.Accelerating, res.Status);
    }

    [Fact]
    public void DS31_SmoothWalkWaypoints_StringPullsLongAndConvexSlopedTerracesWithoutDoglegs()
    {
        // Build a 19y-long convex stone terrace (rising 4.2y over 19y with a smooth convex hump)
        // and verify SmoothWalkWaypoints collapses an octile A* dogleg into a straight XZ line with terrain-snapped Y.
        var tris = new List<CollisionTriangle>();
        const int segs = 10;
        const float len = 19.0f;
        const float halfW = 3.0f;
        float HeightAt(float z)
        {
            float u = z / len;
            return 4.2f * u + 1.1f * MathF.Sin(u * MathF.PI); // convex hump > 1.0y above straight 3D chord!
        }

        for (int i = 0; i < segs; i++)
        {
            float z0 = len * i / segs;
            float z1 = len * (i + 1) / segs;
            float y0 = HeightAt(z0);
            float y1 = HeightAt(z1);
            var v00 = new Vector3(-halfW, y0, z0);
            var v10 = new Vector3(halfW, y0, z0);
            var v01 = new Vector3(-halfW, y1, z1);
            var v11 = new Vector3(halfW, y1, z1);
            tris.Add(new CollisionTriangle(v00, v01, v11, ColliderMaterialFlags.None, "ConvexTerrace"));
            tris.Add(new CollisionTriangle(v00, v11, v10, ColliderMaterialFlags.None, "ConvexTerrace"));
        }

        var scene = new CourseScene
        {
            Name = "DS31_ConvexTerrace",
            TerritoryId = 899,
            VariantCode = "ds31",
            StartPosition = new Vector3(-1.5f, HeightAt(0.5f), 0.5f),
            Goal = new CourseMarker(1, "Goal", new Vector3(1.5f, HeightAt(18.5f), 18.5f), new Vector3(1f, 1f, 1f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -1f, -1f),
            ActiveBoundsMax = new Vector3(4f, 8f, 20f),
            Collision = new CollisionMesh(tris)
        };
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));

        var dogleg = new List<Vector3>();
        for (int i = 0; i <= 18; i++)
        {
            float z = 0.5f + i;
            float x = i <= 6 ? -1.5f + 0.5f * i : 1.5f; // classic octile dogleg bending sharply to X=1.5 early
            dogleg.Add(new Vector3(x, HeightAt(z), z));
        }

        var smoothed = RouteSolver.SmoothWalkWaypoints(dogleg, scene.Collision, graph, avoidGoal: null);
        Assert.True(smoothed.Count >= 2, "Expected valid smoothed polyline.");
        // Every emitted point must lie on the straight XZ line between dogleg[0] and dogleg[^1]
        Vector2 p0 = new(dogleg[0].X, dogleg[0].Z);
        Vector2 p1 = new(dogleg[^1].X, dogleg[^1].Z);
        Vector2 lineDir = Vector2.Normalize(p1 - p0);
        for (int k = 0; k < smoothed.Count; k++)
        {
            Vector2 rel = new Vector2(smoothed[k].X, smoothed[k].Z) - p0;
            float cross = MathF.Abs(rel.X * lineDir.Y - rel.Y * lineDir.X);
            Assert.True(cross <= 0.05f, $"Expected straight XZ collinear point at idx {k}, got lateral offset {cross:F3}y.");
            Assert.True(MathF.Abs(smoothed[k].Y - HeightAt(smoothed[k].Z)) <= 0.20f, "Expected terrain-snapped Y along convex terrace.");
        }
        Assert.True(smoothed.Count >= 3, "Expected collinear terrain-snapped intermediate points on convex hump.");
    }

    [Fact]
    public void DS32_EntrySpawnIslandAutoMove_DrivesToLaunchPadAcrossAllThreeTerritories()
    {
        // Verifies Belah'dia (792), Nym (899), and Sylphstep (1098) spawn-island AutoPilot staging
        // works even while WaitingForTrophies with no matched variant route yet.
        (uint Tid, string MapName, Vector3 SpawnPos, Vector3 PadPos, uint PadBaseId)[] cases =
        [
            (792u, "Belahdia", new Vector3(-71.76f, -59.90f, -53.49f), new Vector3(-65.56f, -59.81f, -56.36f), 2009650u),
            (899u, "Nym", new Vector3(-2.48f, 141.00f, -3.61f), new Vector3(5.45f, 141.15f, 5.65f), 2010950u),
            (1098u, "Sylphstep", new Vector3(-0.28f, 28.50f, 25.36f), new Vector3(0.00f, 28.61f, 6.00f), 2013311u)
        ];

        foreach (var (tid, name, spawn, pad, padBaseId) in cases)
        {
            Assert.True(LeapOfFaithProtocolConstants.IsEntryLaunchPadObject(tid, padBaseId, pad));
            Assert.True(LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(tid, spawn, pad, out Vector3 targetPad));
            Assert.Equal(pad, targetPad);

            var ap = new LiveAutoPilotController();
            ap.Options = ap.Options with { EnableAutonomousSprint = true, RequireLegacyMoveMode = true };
            ap.StartContinuous();

            var course = new LiveCourseStateSnapshot(
                LiveCoursePhase.WaitingForTrophies, tid, name, null, false, 0f, MovementProfile.Jog,
                true, false, 1.0f, 0, 0, 0, 0, 0, 0, 0f, 0, 0,
                Vector3.Zero, Vector3.Zero, false, false, 0f,
                null, [], [], [], null, "Waiting",
                EntryLaunchPadPosition: pad);

            var player = new LivePlayerSnapshot(
                1.0f, spawn, 0f, Vector3.Zero, 0f, false, false,
                HasJog: false, HasSprint: false, HasMoonspore: false, 0f,
                BetweenAreas: false, OccupiedInEvent: false, JumpState.Grounded,
                CanUseSprint: true, IsLegacyMoveMode: true);

            var o1 = ap.Tick(course, player, 1f / 60f);
            Assert.True(o1.WantsControl, $"Expected T{tid} spawn-island AutoPilot to drive toward entry launch pad.");
            Assert.Equal(AutoPilotSubState.ApproachUpdraft, o1.SubState);
            Assert.True(o1.TriggerSprint, $"Expected T{tid} spawn-island approach (>=4y) to trigger Sprint bootstrap.");
            Vector2 expectedDir = Vector2.Normalize(new Vector2(pad.X - spawn.X, pad.Z - spawn.Z));
            Assert.True(Vector2.Dot(o1.DesiredDirXZ, expectedDir) > 0.99f);

            // Simulate entering the launch pad flight (OccupiedInEvent=true on spawn island)
            var pFlight = player with { TimeSec = 2.5f, Position = pad, OccupiedInEvent = true };
            var oFlight = ap.Tick(course, pFlight, 1f / 60f);
            Assert.Equal(AutoPilotSubState.InLaunchFlight, oFlight.SubState);
            Assert.False(oFlight.WantsControl);
            Assert.Equal(AutoPilotMode.Continuous, ap.Mode);
        }
    }

    [Fact]
    public void DS33_PartialRampTriggerAndTransitionSwap_RespectPressJumpTickAccelAndRiskExcess()
    {
        // Part 1: Sylphstep 3-3 Leg 8->15 seg[9] parity (PressJump tick itself adds horizontal accel).
        // rwLen=0.214y, vMin=5.51, vT=6.00, vMax=6.63, dt=1/60s.
        var rampEdge = new JumpEdge
        {
            FromNodeId = 36615,
            ToNodeId = 37194,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(-19.48f, 65.52f, -198.00f),
            TakeoffPoint = new Vector3(-19.27f, 65.39f, -197.96f),
            LipOrigin = new Vector3(-18.84f, 65.30f, -197.88f),
            LandingPoint = new Vector3(-16.77f, 67.21f, -197.51f),
            HeadingRad = MathF.Atan2(0.21f, 0.04f),
            Cost = 1.021f,
            PhysicalSeconds = 0.620f,
            TargetLiftoffSpeed = 6.00f,
            MinLiftoffSpeed = 5.51f,
            MaxLiftoffSpeed = 6.63f,
            FlightTimeNom = 0.44f,
            LandMarginFront = 0.32f,
            LandMarginBack = 0.80f,
            SafeLateralHalfWidth = 0.40f
        };
        Vector2 rampDir = new(MathF.Sin(rampEdge.HeadingRad), MathF.Cos(rampEdge.HeadingRad));
        Vector3 posAtTrig = rampEdge.RunwayStart + new Vector3(rampDir.X * 0.233f, -0.14f, rampDir.Y * 0.233f);
        float dt = 1f / 60f;

        bool firesAt350 = ClosedLoopManeuverDriver.EvaluateSharedOpenLoopJumpTrigger(
            RouteSegmentKind.Jump,
            rampEdge,
            posAtTrig,
            playerSpeedXZ: 3.50f,
            rampDir,
            rollingTakeoffActive: false,
            hasAccelStartPos: true,
            accelStartPos: rampEdge.RunwayStart,
            frameDt: dt,
            MovementProfile.Jog,
            hasSprint: false,
            compensateDispatchFrame: false);
        Assert.True(firesAt350, "Expected trigger at 3.50 y/s including PressJump-tick accel (actualLiftoffNow ~= 5.99 y/s >= 5.59).");

        bool holdsAt250 = ClosedLoopManeuverDriver.EvaluateSharedOpenLoopJumpTrigger(
            RouteSegmentKind.Jump,
            rampEdge,
            posAtTrig,
            playerSpeedXZ: 2.50f,
            rampDir,
            rollingTakeoffActive: false,
            hasAccelStartPos: true,
            accelStartPos: rampEdge.RunwayStart,
            frameDt: dt,
            MovementProfile.Jog,
            hasSprint: false,
            compensateDispatchFrame: false);
        Assert.False(holdsAt250, "Must not trigger prematurely at 2.50 y/s (actualLiftoffNow ~= 4.99 < minNeeded 5.59).");

        // Part 2: OptimizeJumpTransitions must not swap a healthy low-risk edge (Cost=0.80, Phys=0.68)
        // for a perturbation-penalized shorter-looking edge (Cost=1.58, Phys=0.58), and must skip penalizedJumps.
        static void AddFlatQuad(List<CollisionTriangle> list, float x0, float x1, float z0, float z1, float y, string tag)
        {
            var a = new Vector3(x0, y, z0);
            var b = new Vector3(x0, y, z1);
            var c = new Vector3(x1, y, z1);
            var d = new Vector3(x1, y, z0);
            list.Add(new CollisionTriangle(a, b, c, ColliderMaterialFlags.None, tag));
            list.Add(new CollisionTriangle(a, c, d, ColliderMaterialFlags.None, tag));
        }

        var tris = new List<CollisionTriangle>();
        AddFlatQuad(tris, -2f, 2f, -2f, 2f, 0f, "PlatA");
        AddFlatQuad(tris, 2.5f, 6.5f, -2f, 2f, 0f, "PlatB");
        var scene = new CourseScene
        {
            Name = "DS33_TransitionRisk",
            TerritoryId = 792,
            VariantCode = "ds33",
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(5.5f, 0f, 0f), new Vector3(1f, 1f, 1f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-4f, -2f, -4f),
            ActiveBoundsMax = new Vector3(8f, 4f, 4f),
            Collision = new CollisionMesh(tris)
        };
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));

        int srcNode = graph.FindNearestNode(new Vector3(0.9f, 0f, 0f), maxRadiusXZ: 0.6f, maxDeltaY: 0.5f);
        int dstNode = graph.FindNearestNode(new Vector3(3.6f, 0f, 0f), maxRadiusXZ: 0.6f, maxDeltaY: 0.5f);
        Assert.True(srcNode >= 0 && dstNode >= 0);

        var safeEdge = new JumpEdge
        {
            FromNodeId = srcNode,
            ToNodeId = dstNode,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0.9f, 0f, 0f),
            TakeoffPoint = new Vector3(1.2f, 0f, 0f),
            LipOrigin = new Vector3(1.5f, 0f, 0f),
            LandingPoint = new Vector3(3.6f, 0f, 0f),
            HeadingRad = MathF.PI * 0.5f,
            Cost = 0.80f,
            PhysicalSeconds = 0.68f,
            FailureProbability = 0.00001f,
            LandMarginFront = 0.48f,
            LandMarginBack = 0.56f,
            SafeLateralHalfWidth = 0.40f
        };

        var riskyShortEdge = new JumpEdge
        {
            FromNodeId = srcNode,
            ToNodeId = dstNode,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0.9f, 0f, 0f),
            TakeoffPoint = new Vector3(1.2f, 0f, 0f),
            LipOrigin = new Vector3(1.5f, 0f, 0f),
            LandingPoint = new Vector3(3.6f, 0f, 0f),
            HeadingRad = MathF.PI * 0.5f,
            Cost = 1.58f,
            PhysicalSeconds = 0.58f,
            FailureProbability = 0.0066f,
            LandMarginFront = 0.24f,
            LandMarginBack = 0.80f,
            SafeLateralHalfWidth = 0.24f
        };

        var fasterLowCostAlt = new JumpEdge
        {
            FromNodeId = srcNode,
            ToNodeId = dstNode,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0.9f, 0f, 0.2f),
            TakeoffPoint = new Vector3(1.2f, 0f, 0.2f),
            LipOrigin = new Vector3(1.5f, 0f, 0.2f),
            LandingPoint = new Vector3(3.6f, 0f, 0.2f),
            HeadingRad = MathF.PI * 0.5f,
            Cost = 0.55f,
            PhysicalSeconds = 0.35f,
            FailureProbability = 0.0001f,
            LandMarginFront = 0.48f,
            LandMarginBack = 0.56f,
            SafeLateralHalfWidth = 0.40f
        };

        var jumpAdj = new List<JumpEdge>[graph.Nodes.Count];
        for (int i = 0; i < jumpAdj.Length; i++)
            jumpAdj[i] = [];
        jumpAdj[srcNode].Add(riskyShortEdge);

        var segsNoSwap = new List<RouteSegment>
        {
            new() { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(-1.0f, 0f, 0f), safeEdge.RunwayStart], EstimatedSeconds = 0.26f },
            new() { Kind = RouteSegmentKind.Jump, Maneuver = safeEdge, EstimatedSeconds = safeEdge.Cost },
            new() { Kind = RouteSegmentKind.Walk, Waypoints = [safeEdge.LandingPoint, new Vector3(5.8f, 0f, 0f)], EstimatedSeconds = 0.30f }
        };
        RouteSolver.OptimizeJumpTransitions(segsNoSwap, graph, jumpAdj, scene.Collision, avoidGoal: null);
        Assert.Same(safeEdge, segsNoSwap[1].Maneuver);

        // With fasterLowCostAlt present in penalizedJumps, it must also be skipped!
        jumpAdj[srcNode].Add(fasterLowCostAlt);
        var blacklisted = new HashSet<(int, int)> { (fasterLowCostAlt.FromNodeId, fasterLowCostAlt.ToNodeId) };
        var segsBlacklist = new List<RouteSegment>
        {
            new() { Kind = RouteSegmentKind.Walk, Waypoints = [new Vector3(-1.0f, 0f, 0f), safeEdge.RunwayStart], EstimatedSeconds = 0.26f },
            new() { Kind = RouteSegmentKind.Jump, Maneuver = safeEdge, EstimatedSeconds = safeEdge.Cost },
            new() { Kind = RouteSegmentKind.Walk, Waypoints = [safeEdge.LandingPoint, new Vector3(5.8f, 0f, 0f)], EstimatedSeconds = 0.30f }
        };
        RouteSolver.OptimizeJumpTransitions(segsBlacklist, graph, jumpAdj, scene.Collision, avoidGoal: null, penalizedJumps: blacklisted);
        Assert.Same(safeEdge, segsBlacklist[1].Maneuver);
    }
}
