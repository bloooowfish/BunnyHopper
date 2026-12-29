using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Extractor;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class ClosedLoopControlTests
{
    private const string SqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";

    [Fact]
    public void CL01_VelocityLagCompensator_CompensatesGroundAccelOnly()
    {
        float dt = 1f / 60f;
        // Ground Jog accel: finite-diff = 3.0 y/s -> compensated = 3.0 + 0.5 * 30 * (1/60) = 3.25 y/s
        var jogComp = VelocityLagCompensator.EstimateInstantaneousGroundVelocityXZ(
            Vector3.Zero, new Vector3(0f, 0f, 3.0f * dt), dt,
            JumpState.Grounded, Vector2.UnitY, SpeedMode.Jog, MovementProfile.Jog, false);
        Assert.Equal(3.25f, jogComp.Y, 3);

        // Ground Walk accel: finite-diff = 1.5 y/s -> compensated = 1.5 + 0.5 * 12 * (1/60) = 1.60 y/s
        var walkComp = VelocityLagCompensator.EstimateInstantaneousGroundVelocityXZ(
            Vector3.Zero, new Vector3(0f, 0f, 1.5f * dt), dt,
            JumpState.Grounded, Vector2.UnitY, SpeedMode.Walk, MovementProfile.Jog, false);
        Assert.Equal(1.60f, walkComp.Y, 3);

        // Capped at Jog cruise speed (7.2 y/s)
        var capComp = VelocityLagCompensator.EstimateInstantaneousGroundVelocityXZ(
            Vector3.Zero, new Vector3(0f, 0f, 7.12f * dt), dt,
            JumpState.Grounded, Vector2.UnitY, SpeedMode.Jog, MovementProfile.Jog, false);
        Assert.Equal(7.20f, capComp.Y, 3);

        // No compensation while airborne
        var airComp = VelocityLagCompensator.EstimateInstantaneousGroundVelocityXZ(
            Vector3.Zero, new Vector3(0f, 0f, 3.0f * dt), dt,
            JumpState.Ascending, Vector2.UnitY, SpeedMode.Jog, MovementProfile.Jog, false);
        Assert.Equal(3.0f, airComp.Y, 3);

        // No compensation when commanding Stand
        var standComp = VelocityLagCompensator.EstimateInstantaneousGroundVelocityXZ(
            Vector3.Zero, new Vector3(0f, 0f, 3.0f * dt), dt,
            JumpState.Grounded, Vector2.Zero, SpeedMode.Stand, MovementProfile.Jog, false);
        Assert.Equal(3.0f, standComp.Y, 3);
    }

    [Fact]
    public void CL02_StandardModeInputs_PreservesForwardSpeedUpTo75Deg()
    {
        float[] degAngles = [15f, 45f, 70f];
        foreach (float deg in degAngles)
        {
            float rad = deg * (MathF.PI / 180f);
            VelocityLagCompensator.ComputeStandardModeInputs(rad, 0f, out float sl, out float sf, out float st, out byte bs);
            Assert.True(sf > 0f, $"Expected forward input > 0 at {deg} deg");
            Assert.InRange(MathF.Sqrt(sl * sl + sf * sf), 0.99f, 1.01f);
            Assert.Equal(1, bs);
            Assert.True(st > 0f);
        }

        // > 75 deg reversal switches to turn-in-place
        float revRad = 120f * (MathF.PI / 180f);
        VelocityLagCompensator.ComputeStandardModeInputs(revRad, 0f, out float rSl, out float rSf, out float rSt, out byte rBs);
        Assert.Equal(0f, rSl);
        Assert.Equal(0f, rSf);
        Assert.Equal(0, rBs);
        Assert.True(rSt > 0f);
    }

    [Theory]
    [InlineData(60f, 0)]
    [InlineData(72f, 0)]
    [InlineData(144f, 0)]
    [InlineData(60f, 1)]
    public void CL03_ClosedLoopManeuverDriver_MultiFpsAndDispatchLatency_LandsCleanly(float fps, int dispatchDelayFrames)
    {
        float dt = 1f / fps;
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));

        (string Name, float TargetMinZ, float TargetMaxZ, float StartZ)[] cases =
        [
            ("FullJog", 4.1f, 5.7f, -1.5f),
            ("MidPartialJog", 2.3f, 3.8f, -0.8f),
            ("WalkShort", 0.9f, 2.2f, -0.8f)
        ];

        foreach (var (name, tMinZ, tMaxZ, startZ) in cases)
        {
            var tris = new List<CollisionTriangle>();
            PrimitiveMeshes.AppendTransformed(
                PrimitiveMeshes.CreateBoxFromBounds(new(-2.5f, -1f, -3f), new(2.5f, 0f, 0f)),
                Matrix4x4.Identity, ColliderMaterialFlags.None, "Launch", tris);
            PrimitiveMeshes.AppendTransformed(
                PrimitiveMeshes.CreateBoxFromBounds(new(-2.5f, -1f, tMinZ), new(2.5f, 0f, tMaxZ)),
                Matrix4x4.Identity, ColliderMaterialFlags.None, "Target", tris);

            float tCenterZ = 0.5f * (tMinZ + tMaxZ);
            var scene = new CourseScene
            {
                Name = name,
                TerritoryId = 0,
                VariantCode = "cl03",
                StartPosition = new Vector3(0f, 0f, startZ),
                Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, tCenterZ), new Vector3(1f, 1f, 1f), MarkerKind.Goal),
                Trophies = [],
                ActiveBoundsMin = new Vector3(-3f, -2f, -4f),
                ActiveBoundsMax = new Vector3(3f, 3f, tMaxZ + 1f),
                Collision = new CollisionMesh(tris)
            };
            var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(UseRealistic758Clearance: true));
            int targetPid = graph.Nodes[graph.FindNearestNode(new Vector3(0f, 0f, tCenterZ), 1.5f, 1.0f)].PlatformId;

            var env = ContinuousJumpRiskModel.SolveInverseBallisticWindow(
                scene.Collision, graph, new Vector3(0f, 0f, 0f), Vector2.UnitY, new Vector3(0f, 0f, tCenterZ), targetPid, MovementProfile.Jog);
            Assert.True(env.IsValid, $"{name}: expected valid landing envelope.");

            var contract = new JumpManeuverContract(
                FromNodeId: 0,
                ToNodeId: 1,
                FromPlatformId: 0,
                ToPlatformId: targetPid,
                Kind: JumpEdgeKind.Jump,
                Mode: env.SelectedMode,
                ApproachAnchor: new Vector3(0f, 0f, startZ),
                LipOrigin: env.LipOrigin,
                NominalLandingPoint: env.NominalLanding,
                AxisDirXZ: Vector2.UnitY,
                TargetLiftoffSpeed: env.TargetLiftoffSpeed,
                MinLiftoffSpeed: env.MinLiftoffSpeed,
                MaxLiftoffSpeed: env.MaxLiftoffSpeed,
                FlightTimeNom: env.FlightTimeNom,
                TargetLandDistXZ: env.TargetDistXZ,
                LandMarginFront: env.MarginFront,
                LandMarginBack: env.MarginBack,
                SafeLateralHalfWidth: env.MarginLateral,
                FailureProbability: 0f,
                PhysicalSeconds: 0.9f,
                AutoExpectedCost: 0.9f,
                GuideExpectedCost: 0.9f);

            var charState = CharacterState.CreateGrounded(new Vector3(0f, 0f, startZ));
            var driverState = default(ManeuverDriverState);
            int pendingDelay = -1;
            ManeuverDriverStatus lastStatus = ManeuverDriverStatus.Approaching;

            int maxTicks = (int)(fps * 4.0f);
            for (int tick = 0; tick < maxTicks; tick++)
            {
                var obs = new KinematicObservation(
                    charState.Position,
                    new Vector2(charState.Velocity.X, charState.Velocity.Z),
                    charState.YawRad,
                    charState.State,
                    MovementProfile.Jog,
                    dt,
                    dispatchDelayFrames * dt,
                    IsLegacyMoveMode: true,
                    HasSprintBuff: false,
                    HasMoonsporeBuff: false);
                var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref driverState);
                lastStatus = res.Status;
                if (res.Status is ManeuverDriverStatus.Completed or ManeuverDriverStatus.AbortedNeedReplan)
                    break;

                MoveCommand cmd = res.Command;
                if (dispatchDelayFrames > 0)
                {
                    bool fire = false;
                    if (cmd.PressJump && pendingDelay < 0)
                        pendingDelay = dispatchDelayFrames;
                    if (pendingDelay == 0)
                    {
                        fire = true;
                        pendingDelay = -1;
                    }
                    else if (pendingDelay > 0)
                    {
                        pendingDelay--;
                    }
                    cmd = cmd with { PressJump = fire };
                }

                sim.Step(ref charState, cmd, dt, scene.Collision);
            }

            float errXZ = Vector2.Distance(
                new Vector2(charState.Position.X, charState.Position.Z),
                new Vector2(contract.NominalLandingPoint.X, contract.NominalLandingPoint.Z));
            Assert.True(lastStatus == ManeuverDriverStatus.Completed && errXZ <= 0.70f,
                $"{name} @{fps}Hz delay={dispatchDelayFrames}: status={lastStatus}, pos={charState.Position}, target={contract.NominalLandingPoint}, errXZ={errXZ:F2}");
        }
    }

    [Theory]
    [InlineData(60f, 0)]
    [InlineData(72f, 0)]
    [InlineData(144f, 0)]
    [InlineData(60f, 1)]
    public void CL05_SmallLedgeUpwardStartupOverhang_DiscoveredAndClosedLoopReliable(float fps, int dispatchDelayFrames)
    {
        float dt = 1f / fps;
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));

        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.65f, -1.0f, 0.00f), new(0.65f, 0.00f, 0.90f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "SourceLedge", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.65f, 0.20f, 4.15f), new(0.65f, 1.20f, 5.45f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "TargetStone", tris);

        var scene = new CourseScene
        {
            Name = "CL05_SmallLedgeOverhang",
            TerritoryId = 0,
            VariantCode = "cl05",
            StartPosition = new Vector3(0f, 0f, 0.20f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 1.20f, 4.80f), new Vector3(0.6f, 0.5f, 0.6f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-2f, -2f, -1f),
            ActiveBoundsMax = new Vector3(2f, 4f, 6.5f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        int srcPid = graph.Nodes[graph.FindNearestNode(new Vector3(0f, 0f, 0.45f), 0.6f, 0.5f)].PlatformId;
        int tgtPid = graph.Nodes[graph.FindNearestNode(new Vector3(0f, 1.20f, 4.80f), 0.6f, 0.5f)].PlatformId;

        var adj = Enumerable.Range(0, graph.Nodes.Count).Select(_ => new List<JumpEdge>()).ToList();
        BallisticJumpPlanner.ExpandFromPlatform(scene, graph, adj, srcPid, sim, new JumpPlannerOptions(Profile: MovementProfile.Jog));
        var edge = graph.PlatformNodes[srcPid]
            .SelectMany(nid => adj[nid])
            .Where(e => graph.Nodes[e.ToNodeId].PlatformId == tgtPid)
            .OrderBy(e => e.Cost)
            .FirstOrDefault();

        Assert.NotNull(edge);
        Assert.Equal(SpeedMode.Jog, edge.Speed);
        Assert.True(edge.FailureProbability <= ContinuousJumpRiskModel.AutoPilotMaxFailureProb,
            $"Expected pFail <= {ContinuousJumpRiskModel.AutoPilotMaxFailureProb:F4}, got {edge.FailureProbability:F4}");
        Assert.True(edge.Cost < 2.0f, $"Expected Cost < 2.0s, got {edge.Cost:F2}s");
        Assert.True(edge.LipOrigin.Z > edge.TakeoffPoint.Z + 0.20f,
            $"Expected startup-overhang liftoff LipOrigin.Z ({edge.LipOrigin.Z:F2}) > TakeoffPoint.Z ({edge.TakeoffPoint.Z:F2}) + 0.20");

        var contract = edge.ToContract(srcPid, tgtPid);
        var charState = CharacterState.CreateGrounded(edge.RunwayStart, edge.HeadingRad);
        var driverState = default(ManeuverDriverState);
        int pendingDelay = -1;
        ManeuverDriverStatus lastStatus = ManeuverDriverStatus.Approaching;

        int maxTicks = (int)(fps * 4.0f);
        for (int tick = 0; tick < maxTicks; tick++)
        {
            var obs = new KinematicObservation(
                charState.Position,
                new Vector2(charState.Velocity.X, charState.Velocity.Z),
                charState.YawRad,
                charState.State,
                MovementProfile.Jog,
                dt,
                dispatchDelayFrames * dt,
                IsLegacyMoveMode: true,
                HasSprintBuff: false,
                HasMoonsporeBuff: false);
            var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref driverState);
            lastStatus = res.Status;
            if (res.Status is ManeuverDriverStatus.Completed or ManeuverDriverStatus.AbortedNeedReplan)
                break;

            MoveCommand cmd = res.Command;
            if (dispatchDelayFrames > 0)
            {
                bool fire = false;
                if (cmd.PressJump && pendingDelay < 0)
                    pendingDelay = dispatchDelayFrames;
                if (pendingDelay == 0)
                {
                    fire = true;
                    pendingDelay = -1;
                }
                else if (pendingDelay > 0)
                {
                    pendingDelay--;
                }
                cmd = cmd with { PressJump = fire };
            }

            sim.Step(ref charState, cmd, dt, scene.Collision);
        }

        Assert.True(lastStatus == ManeuverDriverStatus.Completed,
            $"CL05 @{fps}Hz delay={dispatchDelayFrames}: status={lastStatus}, pos={charState.Position}, target={contract.NominalLandingPoint}");
    }

    [Fact]
    public void CL06_SharedOpenLoopTrigger_ShortPartialRamp_AccountsForPressJumpTick()
    {
        // Regression for Belahdia 3-1 / 3-2 short partial ramp (0.06y runway, vT=4.00, vMin=3.78, vMax=4.33):
        // CharacterPhysicsSimulator accelerates on the PressJump tick itself before StateTimer starts counting
        // JumpStartupDelay, so at 60Hz actual startup spans JumpStartupDelay + 1 frame (5 ticks = +2.50 y/s).
        // Triggering at 1.50 y/s yields exact 4.00 y/s liftoff; delaying until 2.00 y/s overshoots to 4.50 y/s.
        var edge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0.00f),
            TakeoffPoint = new Vector3(0f, 0f, 0.06f),
            LipOrigin = new Vector3(0f, 0f, 0.30f),
            LandingPoint = new Vector3(0f, -0.375f, 3.24f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.85f,
            TargetLiftoffSpeed = 4.00f,
            MinLiftoffSpeed = 3.78f,
            MaxLiftoffSpeed = 4.33f,
            FlightTimeNom = 0.72f
        };

        float dt = 1f / 60f;
        bool at150 = ClosedLoopManeuverDriver.EvaluateSharedOpenLoopJumpTrigger(
            RouteSegmentKind.Jump,
            edge,
            new Vector3(0f, 0f, 0.07f),
            playerSpeedXZ: 1.50f,
            Vector2.UnitY,
            rollingTakeoffActive: false,
            hasAccelStartPos: true,
            accelStartPos: edge.RunwayStart,
            frameDt: dt,
            MovementProfile.Jog,
            hasSprint: false,
            compensateDispatchFrame: false);
        Assert.True(at150, "Expected partial-ramp trigger at 1.50 y/s so 5-tick startup reaches 4.00 y/s within [3.78, 4.33].");

        bool at100 = ClosedLoopManeuverDriver.EvaluateSharedOpenLoopJumpTrigger(
            RouteSegmentKind.Jump,
            edge,
            new Vector3(0f, 0f, 0.07f),
            playerSpeedXZ: 1.00f,
            Vector2.UnitY,
            rollingTakeoffActive: false,
            hasAccelStartPos: true,
            accelStartPos: edge.RunwayStart,
            frameDt: dt,
            MovementProfile.Jog,
            hasSprint: false,
            compensateDispatchFrame: false);
        Assert.False(at100, "Must not trigger prematurely at 1.00 y/s (liftoff 3.50 < vMin 3.78).");
    }
}
