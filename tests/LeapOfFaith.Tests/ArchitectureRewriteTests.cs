using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class ArchitectureRewriteTests
{
    [Fact]
    public void AR02_SprintExpiryAdvisor_DoesNotFreezeWhenJogIsSafeOrLiftoffCompletes()
    {
        var wideJogEdge = new JumpEdge
        {
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            MinLiftoffSpeed = 5.80f,
            TargetLiftoffSpeed = 7.20f,
            MaxLiftoffSpeed = 7.80f,
            LandMarginFront = 0.50f,
            LandMarginBack = 0.55f
        };
        var playerExpiringSoon = new LivePlayerSnapshot(
            TimeSec: 10f,
            Position: Vector3.Zero,
            YawRad: 0f,
            Velocity: new Vector3(0, 0, 7.8f),
            SpeedXZ: 7.8f,
            IsJumping: false,
            IsWalking: false,
            HasJog: true,
            HasSprint: true,
            HasMoonspore: false,
            MoonsporeRemainingSec: 0f,
            BetweenAreas: false,
            OccupiedInEvent: false,
            State: JumpState.Grounded,
            SprintRemainingSec: 0.45f,
            CanUseSprint: false,
            SprintCooldownRemainingSec: 40f);

        // Jog lands cleanly with LandMarginBack=0.55 >= 0.30 -> MUST NOT freeze
        Assert.False(AutonomousSprintAdvisor.ShouldHoldBeforeJumpForSprintExpiry(in playerExpiringSoon, wideJogEdge, distToTakeoffXZ: 0.5f));

        // Sprint finishes cleanly before expiry (1.0s left, 0.20s to liftoff) -> MUST NOT freeze
        var tightSprintEdge = new JumpEdge
        {
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Sprint,
            MinLiftoffSpeed = 7.40f,
            TargetLiftoffSpeed = 7.80f,
            MaxLiftoffSpeed = 7.80f,
            LandMarginFront = 0.15f,
            LandMarginBack = 0.15f
        };
        var playerPlentyLeft = playerExpiringSoon with { SprintRemainingSec = 1.0f };
        Assert.False(AutonomousSprintAdvisor.ShouldHoldBeforeJumpForSprintExpiry(in playerPlentyLeft, tightSprintEdge, distToTakeoffXZ: 0.5f));

        // Tight Sprint-only edge with 0.35s left -> SHOULD hold briefly
        var playerTooTight = playerExpiringSoon with { SprintRemainingSec = 0.35f };
        Assert.True(AutonomousSprintAdvisor.ShouldHoldBeforeJumpForSprintExpiry(in playerTooTight, tightSprintEdge, distToTakeoffXZ: 2.0f));
    }

    [Fact]
    public void AR03_ClosedLoop_WalkableTakeoffOvershoot_DoesNotChargeOffRim()
    {
        var contract = new JumpManeuverContract(
            FromNodeId: 1,
            ToNodeId: 2,
            FromPlatformId: 1,
            ToPlatformId: 2,
            Kind: JumpEdgeKind.Jump,
            Mode: SpeedMode.Jog,
            ApproachAnchor: new Vector3(0f, 0f, 9.20f),
            LipOrigin: new Vector3(0f, 0f, 10.45f),
            NominalLandingPoint: new Vector3(0f, 0f, 14.50f),
            AxisDirXZ: new Vector2(0f, 1f),
            TargetLiftoffSpeed: 7.00f,
            MinLiftoffSpeed: 6.40f,
            MaxLiftoffSpeed: 7.20f,
            FlightTimeNom: 0.65f,
            TargetLandDistXZ: 4.05f,
            LandMarginFront: 0.40f,
            LandMarginBack: 0.60f,
            SafeLateralHalfWidth: 0.40f,
            FailureProbability: 0.001f,
            PhysicalSeconds: 0.80f,
            AutoExpectedCost: 0.85f,
            GuideExpectedCost: 0.85f,
            WalkableTakeoffPoint: new Vector3(0f, 0f, 10.00f));

        // Player landed past WalkableTakeoffPoint (z = 10.10) with v = 0 -> must step back in Walk or abort, NEVER charge forward!
        var state = default(ManeuverDriverState);
        var obs = new KinematicObservation(
            Position: new Vector3(0f, 0f, 10.10f),
            VelocityXZ: Vector2.Zero,
            YawRad: 0f,
            JumpState: JumpState.Grounded,
            Profile: MovementProfile.Jog,
            FrameDt: 1f / 60f,
            DispatchLatencySec: 0f,
            IsLegacyMoveMode: true,
            HasSprintBuff: false,
            HasMoonsporeBuff: false);

        var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref state);
        Assert.False(res.Command.PressJump);
        Assert.True(
            res.Status == ManeuverDriverStatus.AbortedNeedReplan ||
            (res.Status == ManeuverDriverStatus.Approaching && res.Command.DesiredDirXZ.Y < -0.5f && res.Command.Speed == SpeedMode.Walk),
            $"Expected step-back or abort when past WalkableTakeoffPoint at v=0, got status={res.Status} dir={res.Command.DesiredDirXZ} spd={res.Command.Speed}");
    }
}
