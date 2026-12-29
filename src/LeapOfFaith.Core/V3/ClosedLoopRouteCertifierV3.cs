using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Core.V3;

public enum RouteRolloutFaultKind : byte
{
    None = 0,
    AbyssFall = 1,
    ControllerReplan = 2,
    PrematureStopOrTimeout = 3
}

public readonly record struct RouteRolloutResult(
    bool Passed,
    int TrophiesCollected,
    float ElapsedSeconds,
    RouteRolloutFaultKind FaultKind,
    int FaultSegmentIndex,
    int LastJumpSegmentIndex,
    Vector3 FaultSegmentEntryPos,
    bool HadSprintAtFaultEntry,
    bool HadMoonsporeAtFaultEntry,
    string Note);

/// <summary>
/// Single-plan zero-replan, zero-respawn closed-loop rollout certifier using the exact
/// LiveAutoPilotController and CharacterPhysicsSimulator runtime path.
/// </summary>
public static class ClosedLoopRouteCertifierV3
{
    public static bool TryVerifyOneRun(
        ZeroBakeCourseContext ctx,
        PlannedRoute route,
        IReadOnlyList<int> activeSlotIndices,
        MovementProfile profile,
        float simDt,
        out RouteRolloutResult result)
    {
        var timeline = new PlayerSpeedTimeline(
            HasJog: profile == MovementProfile.Jog,
            HasSprint: false,
            SprintRemainingSec: 0f,
            CanUseSprint: profile != MovementProfile.Run,
            SprintCooldownRemainingSec: 0f,
            AllowAutonomousSprint: profile != MovementProfile.Run);
        result = RunSinglePlanRollout(ctx, route, ctx.Scene.StartPosition, activeSlotIndices, in timeline, simDt);
        return result.Passed;
    }

    public static bool TryVerifyOneRunVariableFps(
        ZeroBakeCourseContext ctx,
        PlannedRoute route,
        IReadOnlyList<int> activeSlotIndices,
        MovementProfile profile,
        out RouteRolloutResult result)
    {
        var timeline = new PlayerSpeedTimeline(
            HasJog: profile == MovementProfile.Jog,
            HasSprint: false,
            SprintRemainingSec: 0f,
            CanUseSprint: profile != MovementProfile.Run,
            SprintCooldownRemainingSec: 0f,
            AllowAutonomousSprint: profile != MovementProfile.Run);
        result = RunSinglePlanRollout(ctx, route, ctx.Scene.StartPosition, activeSlotIndices, in timeline, simDt: 1f / 60f, variableFps: true);
        return result.Passed;
    }

    public static RouteRolloutResult RunSinglePlanRollout(
        ZeroBakeCourseContext ctx,
        PlannedRoute route,
        Vector3 originPos,
        IReadOnlyList<int> activeSlotIndices,
        in PlayerSpeedTimeline initTimeline,
        float simDt = 1f / 60f,
        float simulatedTrophyAckDelaySec = 0.16f,
        bool variableFps = false,
        Func<float, float>? dtProvider = null)
    {
        var scene = ctx.Scene;
        if (!route.GoalReachable || route.Segments.Count == 0)
        {
            return new RouteRolloutResult(
                Passed: false,
                TrophiesCollected: 0,
                ElapsedSeconds: 0f,
                FaultKind: RouteRolloutFaultKind.PrematureStopOrTimeout,
                FaultSegmentIndex: 0,
                LastJumpSegmentIndex: -1,
                FaultSegmentEntryPos: originPos,
                HadSprintAtFaultEntry: initTimeline.HasSprint,
                HadMoonsporeAtFaultEntry: initTimeline.HasMoonspore,
                Note: "EmptyRoute");
        }

        float baseDt = Math.Clamp(simDt > 0f ? simDt : (1f / 60f), 0.004f, FfxivPhysicsConstants.MaxFrameDeltaClamp);

        // Ground-snap spawn position identically to LiveRuntimeSimulationRunner.
        Vector3 spawnPos = originPos;
        if (HorizontalDist(originPos, scene.StartPosition) <= 0.25f &&
            MathF.Abs(originPos.Y - scene.StartPosition.Y) <= 1.5f)
        {
            if (scene.Collision.RaycastDown(scene.StartPosition.X, scene.StartPosition.Y + 1.5f, scene.StartPosition.Z, 4.0f, out RaycastHit floorHit, walkableOnly: true))
                spawnPos = floorHit.Point;
        }
        else if (scene.Collision.RaycastDown(originPos.X, originPos.Y + 0.45f, originPos.Z, 0.95f, out RaycastHit localHit, walkableOnly: true) &&
                 MathF.Abs(localHit.Point.Y - originPos.Y) <= 0.45f)
        {
            spawnPos = localHit.Point;
        }

        MovementProfile initProfile = (initTimeline.HasJog || initTimeline.HasSprint)
            ? MovementProfile.Jog
            : MovementProfile.Run;
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(initProfile));
        var autoPilot = new LiveAutoPilotController
        {
            Options = new AutoPilotOptions(
                WaitForTrophyAck: simulatedTrophyAckDelaySec > 0f,
                CompensateJumpDispatchFrame: true,
                UseClosedLoopDriver: true,
                EnableAutonomousSprint: initTimeline.AllowAutonomousSprint,
                EnableDynamicSpeedAdaptation: true),
            LiveCollisionMesh = scene.Collision,
            LiveGoalMarker = scene.Goal
        };

        var orderBySlot = new Dictionary<int, int>(route.TrophyOrder.Count);
        for (int i = 0; i < route.TrophyOrder.Count; i++)
            orderBySlot[route.TrophyOrder[i]] = i;

        int trophyCount = activeSlotIndices.Count;
        var trophyPositions = new Vector3[trophyCount];
        var trophySlots = new int[trophyCount];
        var trophyEntityIds = new uint[trophyCount];
        var localCollected = new bool[trophyCount];
        var confirmedByAck = new bool[trophyCount];
        var serverSlotByLocal = new int?[trophyCount];
        var trackedTrophies = new List<TrackedTrophySlot>(trophyCount);

        for (int i = 0; i < trophyCount; i++)
        {
            int slotIdx = activeSlotIndices[i];
            trophySlots[i] = slotIdx;
            trophyPositions[i] = scene.Trophies[slotIdx].Position;
            trophyEntityIds[i] = 0x40001000u + (uint)i;
            int plannedOrder = orderBySlot.TryGetValue(slotIdx, out int ord) ? ord + 1 : 0;
            trackedTrophies.Add(new TrackedTrophySlot(
                EntityId: trophyEntityIds[i],
                BaseId: LeapOfFaithProtocolConstants.GoldTrophyBaseId,
                TierLabel: "Gold",
                SlotIndex: slotIdx,
                Position: trophyPositions[i],
                PlannedVisitOrder: plannedOrder,
                CurrentlyInAoi: true,
                Collected: false,
                ConfirmedByPacket: false,
                ServerSlotIndex: null,
                DiscoveredTimeSec: 0f,
                CollectedTimeSec: null,
                CloseDwellSeconds: 0f));
        }

        var emptyClocks = new List<GimmickClockState>();
        var emptySpans = new List<MacroLegSpan>();
        var pendingAcks = new List<(float DeliverTimeSec, int LocalIdx, int ServerSlot)>(4);
        int nextServerSlot = 0;
        int collectedCount = 0;
        int confirmedCount = 0;

        bool everUsedSprint = initTimeline.HasJog || initTimeline.HasSprint;
        float sprintRemSec = initTimeline.HasSprint ? MathF.Max(0f, initTimeline.SprintRemainingSec) : 0f;
        float sprintCdRemSec = initTimeline.CanUseSprint ? 0f : MathF.Max(0f, initTimeline.SprintCooldownRemainingSec);
        float moonsporeRemSec = initTimeline.HasMoonspore ? MathF.Max(0f, initTimeline.MoonsporeRemainingSec) : 0f;

        bool inUpdraftFlight = false;
        Vector3 updraftStart = default;
        Vector3 updraftDest = default;
        Vector3 updraftPrevPos = default;
        float updraftElapsed = 0f;
        float updraftDurationSec = 2.0f;
        float updraftCooldownSec = 0f;

        var state = CharacterState.CreateGrounded(spawnPos);
        int segCount = route.Segments.Count;
        var segVisited = new bool[segCount];
        var segEntryPos = new Vector3[segCount];
        var segHadSprint = new bool[segCount];
        var segHadMoon = new bool[segCount];
        int curSeg = 0;
        int curWp = 0;
        int lastJumpSeg = -1;

        void RecordSegEntry(int si)
        {
            if (si >= 0 && si < segCount && !segVisited[si])
            {
                segVisited[si] = true;
                segEntryPos[si] = state.Position;
                segHadSprint[si] = sprintRemSec > 0f;
                segHadMoon[si] = moonsporeRemSec > 0f;
            }
        }

        RouteRolloutResult MakeFault(RouteRolloutFaultKind kind, int faultSeg, string note)
        {
            int clampedSeg = Math.Clamp(faultSeg, 0, segCount - 1);
            return new RouteRolloutResult(
                Passed: false,
                TrophiesCollected: collectedCount,
                ElapsedSeconds: 0f,
                FaultKind: kind,
                FaultSegmentIndex: clampedSeg,
                LastJumpSegmentIndex: lastJumpSeg,
                FaultSegmentEntryPos: segVisited[clampedSeg] ? segEntryPos[clampedSeg] : state.Position,
                HadSprintAtFaultEntry: segVisited[clampedSeg] && segHadSprint[clampedSeg],
                HadMoonsporeAtFaultEntry: segVisited[clampedSeg] && segHadMoon[clampedSeg],
                Note: note);
        }

        autoPilot.StartContinuous();
        RecordSegEntry(0);

        float maxSimSec = Math.Clamp(route.TotalEstimatedSeconds * 1.25f + 8.0f, 12f, 160f);
        float elapsed = 0f;
        uint rngState = 0x9E3779B9u;

        while (elapsed < maxSimSec)
        {
            float dt = dtProvider != null
                ? Math.Clamp(dtProvider(elapsed), 0.004f, FfxivPhysicsConstants.MaxFrameDeltaClamp)
                : baseDt;
            if (variableFps && dtProvider == null)
            {
                rngState = rngState * 1664525u + 1013904223u;
                float mod6 = elapsed % 6.0f;
                float baseHz = (mod6 >= 2.2f && mod6 <= 2.65f)
                    ? 32f
                    : (105f + 55f * MathF.Sin(elapsed * 1.7f) + 20f * MathF.Cos(elapsed * 4.3f));
                float jitter = ((rngState >> 16) & 0xFFFFu) / 65535f;
                float targetHz = Math.Clamp(baseHz * (0.88f + 0.24f * jitter), 30f, 180f);
                dt = Math.Clamp(1f / targetHz, 1f / 180f, 1f / 30f);
            }
            // 1. Check Moonspore speed-boost pads when not in launch flight.
            if (!inUpdraftFlight && scene.SpeedBoosts.Count > 0)
            {
                for (int i = 0; i < scene.SpeedBoosts.Count; i++)
                {
                    var pad = scene.SpeedBoosts[i];
                    if (MathF.Abs(state.Position.Y - pad.TriggerPosition.Y) > 1.25f)
                        continue;
                    float dx = state.Position.X - pad.TriggerPosition.X;
                    float dz = state.Position.Z - pad.TriggerPosition.Z;
                    float r = pad.TriggerRadius + 0.35f;
                    if (dx * dx + dz * dz <= r * r)
                        moonsporeRemSec = pad.DurationSeconds;
                }
            }

            // 2. Check trophy pickups and schedule/deliver ServerTrophyAck packets.
            for (int i = 0; i < trophyCount; i++)
            {
                if (localCollected[i])
                    continue;
                Vector3 tp = trophyPositions[i];
                float dx = state.Position.X - tp.X;
                float dz = state.Position.Z - tp.Z;
                if (dx * dx + dz * dz <= FfxivPhysicsConstants.ServerTrophyPickupRadiusXZ * FfxivPhysicsConstants.ServerTrophyPickupRadiusXZ &&
                    MathF.Abs(state.Position.Y - tp.Y) <= 1.80f)
                {
                    localCollected[i] = true;
                    collectedCount++;
                    int srvSlot = nextServerSlot++;
                    if (simulatedTrophyAckDelaySec <= 0f)
                    {
                        confirmedByAck[i] = true;
                        serverSlotByLocal[i] = srvSlot;
                        confirmedCount++;
                        trackedTrophies[i] = trackedTrophies[i] with
                        {
                            Collected = true,
                            ConfirmedByPacket = true,
                            ServerSlotIndex = srvSlot,
                            CollectedTimeSec = elapsed
                        };
                    }
                    else
                    {
                        pendingAcks.Add((elapsed + simulatedTrophyAckDelaySec, i, srvSlot));
                    }
                }
            }

            for (int i = pendingAcks.Count - 1; i >= 0; i--)
            {
                if (elapsed >= pendingAcks[i].DeliverTimeSec)
                {
                    int li = pendingAcks[i].LocalIdx;
                    int srvSlot = pendingAcks[i].ServerSlot;
                    confirmedByAck[li] = true;
                    serverSlotByLocal[li] = srvSlot;
                    confirmedCount++;
                    trackedTrophies[li] = trackedTrophies[li] with
                    {
                        Collected = true,
                        ConfirmedByPacket = true,
                        ServerSlotIndex = srvSlot,
                        CollectedTimeSec = elapsed
                    };
                    pendingAcks.RemoveAt(i);
                }
            }

            // 3. Check Goal completion once all active trophies are collected.
            if (collectedCount == trophyCount && scene.Goal.ContainsPoint(state.Position, extraRadius: 0.05f))
            {
                return new RouteRolloutResult(
                    Passed: true,
                    TrophiesCollected: collectedCount,
                    ElapsedSeconds: elapsed,
                    FaultKind: RouteRolloutFaultKind.None,
                    FaultSegmentIndex: -1,
                    LastJumpSegmentIndex: lastJumpSeg,
                    FaultSegmentEntryPos: state.Position,
                    HadSprintAtFaultEntry: false,
                    HadMoonsporeAtFaultEntry: false,
                    Note: "OK");
            }

            // 4. Advance scripted Updraft flight or check Updraft pad triggers.
            bool justLandedUpdraft = false;
            if (inUpdraftFlight)
            {
                updraftElapsed += dt;
                float u = Math.Clamp(updraftElapsed / MathF.Max(0.10f, updraftDurationSec), 0f, 1f);
                Vector3 nextPos = BallisticJumpPlanner.SampleUpdraftArc(updraftStart, updraftDest, u);
                if (u >= 1f && scene.Collision.RaycastDown(nextPos.X, nextPos.Y + 1.0f, nextPos.Z, 3.0f, out RaycastHit landHit, walkableOnly: true))
                    nextPos = landHit.Point;

                state.Position = nextPos;
                state.Velocity = (nextPos - updraftPrevPos) / dt;
                state.State = u >= 1f
                    ? JumpState.Grounded
                    : (nextPos.Y >= updraftPrevPos.Y ? JumpState.Ascending : JumpState.Falling);
                updraftPrevPos = nextPos;

                if (u >= 1f)
                {
                    inUpdraftFlight = false;
                    justLandedUpdraft = true;
                    updraftCooldownSec = 0.75f;
                }
            }

            // 5. Build snapshots and tick LiveAutoPilotController.
            bool hasMoonspore = moonsporeRemSec > 0f;
            bool hasSprint = sprintRemSec > 0f;
            bool hasJog = !hasSprint && (initProfile == MovementProfile.Jog || everUsedSprint);
            bool canUseSprint = initTimeline.AllowAutonomousSprint && sprintCdRemSec <= 0f && sprintRemSec <= 0f;
            float spdXZ = MathF.Sqrt(state.Velocity.X * state.Velocity.X + state.Velocity.Z * state.Velocity.Z);

            var playerSnap = new LivePlayerSnapshot(
                TimeSec: elapsed,
                Position: state.Position,
                YawRad: state.YawRad,
                Velocity: state.Velocity,
                SpeedXZ: spdXZ,
                IsJumping: state.State is JumpState.Startup or JumpState.Ascending or JumpState.Falling,
                IsWalking: false,
                HasJog: hasJog,
                HasSprint: hasSprint,
                HasMoonspore: hasMoonspore,
                MoonsporeRemainingSec: moonsporeRemSec,
                BetweenAreas: false,
                OccupiedInEvent: inUpdraftFlight,
                State: state.State,
                SprintRemainingSec: sprintRemSec,
                CanUseSprint: canUseSprint,
                SprintCooldownRemainingSec: sprintCdRemSec,
                IsLegacyMoveMode: true);

            var courseSnap = new LiveCourseStateSnapshot(
                Phase: inUpdraftFlight ? LiveCoursePhase.InLaunchFlight : LiveCoursePhase.Active,
                TerritoryId: scene.TerritoryId,
                MapName: scene.Name,
                VariantCode: scene.VariantCode,
                VariantConfident: true,
                VariantMatchError: 0f,
                ActiveProfile: (hasJog || hasSprint || hasMoonspore) ? MovementProfile.Jog : initProfile,
                PacketTrackingActive: true,
                InLaunchFlight: inUpdraftFlight,
                SessionTimeSec: elapsed,
                DiscoveredTrophyCount: trophyCount,
                CollectedTrophyCount: simulatedTrophyAckDelaySec > 0f ? confirmedCount : collectedCount,
                PacketConfirmedCount: confirmedCount,
                ReplanCount: 1,
                LastSolveMicroseconds: 0,
                MaxSolveMicroseconds: 0,
                RemainingEstimatedSeconds: MathF.Max(0f, route.TotalEstimatedSeconds - elapsed),
                CurrentSegmentIndex: curSeg,
                CurrentWaypointIndex: curWp,
                StartPosition: scene.StartPosition,
                GoalPosition: scene.Goal.Position,
                GoalObserved: true,
                HasMoonspore: hasMoonspore,
                MoonsporeRemainingSec: moonsporeRemSec,
                CurrentRoute: route,
                CurrentLegSpans: emptySpans,
                TrackedTrophies: trackedTrophies,
                GimmickClocks: emptyClocks,
                NextManeuver: null,
                StatusNote: "Certify",
                SprintRemainingSec: sprintRemSec,
                SprintCooldownRemainingSec: sprintCdRemSec,
                CanUseSprint: canUseSprint);

            var apOut = autoPilot.Tick(courseSnap, playerSnap, dt);
            int nextSeg = Math.Clamp(apOut.ActiveSegmentIndex, 0, segCount - 1);
            if (nextSeg != curSeg)
            {
                curSeg = nextSeg;
                RecordSegEntry(curSeg);
            }
            curWp = Math.Max(0, apOut.ActiveWaypointIndex);

            if (route.Segments[curSeg].Kind is (RouteSegmentKind.Jump or RouteSegmentKind.DropOff) &&
                state.State != JumpState.Grounded)
            {
                lastJumpSeg = curSeg;
            }

            // 6. Zero replans allowed: fail immediately with exact fault context.
            if (apOut.RequestReplan)
            {
                var r = MakeFault(RouteRolloutFaultKind.ControllerReplan, curSeg, $"Abort@{curSeg}");
                return r with { ElapsedSeconds = elapsed };
            }

            // 7. Stop check.
            if (autoPilot.Mode == AutoPilotMode.Off)
            {
                if (collectedCount == trophyCount && scene.Goal.ContainsPoint(state.Position, extraRadius: 0.05f))
                {
                    return new RouteRolloutResult(
                        Passed: true,
                        TrophiesCollected: collectedCount,
                        ElapsedSeconds: elapsed,
                        FaultKind: RouteRolloutFaultKind.None,
                        FaultSegmentIndex: -1,
                        LastJumpSegmentIndex: lastJumpSeg,
                        FaultSegmentEntryPos: state.Position,
                        HadSprintAtFaultEntry: false,
                        HadMoonsporeAtFaultEntry: false,
                        Note: "OK");
                }
                var r = MakeFault(RouteRolloutFaultKind.PrematureStopOrTimeout, curSeg, $"Stop@{curSeg}");
                return r with { ElapsedSeconds = elapsed };
            }

            // 8. Sprint trigger + physics step.
            if (apOut.TriggerSprint && sprintCdRemSec <= 0f && sprintRemSec <= 0f)
            {
                sprintRemSec = FfxivPhysicsConstants.SprintDurationSec;
                sprintCdRemSec = FfxivPhysicsConstants.SprintCooldownSec;
                everUsedSprint = true;
                hasSprint = true;
                hasJog = false;
            }

            if (!inUpdraftFlight && !justLandedUpdraft)
            {
                if (updraftCooldownSec <= 0f &&
                    state.State == JumpState.Grounded &&
                    TryFindTriggeredUpdraft(scene, route, apOut.ActiveSegmentIndex, state.Position, out Vector3 trigDest, out float trigDur))
                {
                    inUpdraftFlight = true;
                    updraftStart = state.Position;
                    updraftDest = trigDest;
                    updraftPrevPos = state.Position;
                    updraftElapsed = 0f;
                    updraftDurationSec = trigDur;
                    state.State = JumpState.Ascending;
                }
                else
                {
                    SpeedMode effectiveSpeed = apOut.DesiredSpeed switch
                    {
                        SpeedMode.Stand => SpeedMode.Stand,
                        SpeedMode.Walk => SpeedMode.Walk,
                        _ => hasMoonspore
                            ? SpeedMode.Moonspore
                            : (hasSprint
                                ? SpeedMode.Sprint
                                : (hasJog ? SpeedMode.Jog : SpeedMode.Run))
                    };
                    sim.Step(ref state, new MoveCommand(apOut.DesiredDirXZ, effectiveSpeed, apOut.TriggerJump), dt, scene.Collision);
                }
            }

            // 9. Abyss fall check (zero respawns allowed).
            if (!inUpdraftFlight &&
                (state.Position.Y < scene.ActiveBoundsMin.Y - 6.0f ||
                 (state.State == JumpState.Falling && state.Position.Y < GetSegmentSafeFloorY(scene, route, curSeg) - 5.5f)))
            {
                var r = MakeFault(RouteRolloutFaultKind.AbyssFall, curSeg, $"Fall@{curSeg}");
                return r with { ElapsedSeconds = elapsed + dt };
            }

            sprintRemSec = MathF.Max(0f, sprintRemSec - dt);
            sprintCdRemSec = MathF.Max(0f, sprintCdRemSec - dt);
            moonsporeRemSec = MathF.Max(0f, moonsporeRemSec - dt);
            updraftCooldownSec = MathF.Max(0f, updraftCooldownSec - dt);
            elapsed += dt;
        }

        var timeoutRes = MakeFault(RouteRolloutFaultKind.PrematureStopOrTimeout, curSeg, $"Timeout@{curSeg}");
        return timeoutRes with { ElapsedSeconds = elapsed };
    }

    private static float GetSegmentSafeFloorY(CourseScene scene, PlannedRoute route, int segIdx)
    {
        if (segIdx >= 0 && segIdx < route.Segments.Count)
        {
            var seg = route.Segments[segIdx];
            if (seg.Maneuver != null)
                return MathF.Min(seg.Maneuver.RunwayStart.Y, seg.Maneuver.LandingPoint.Y);
            if (seg.Waypoints.Count >= 2)
                return MathF.Min(seg.Waypoints[0].Y, seg.Waypoints[^1].Y);
            if (seg.Waypoints.Count == 1)
                return seg.Waypoints[0].Y;
        }
        return scene.ActiveBoundsMin.Y;
    }

    private static bool TryFindTriggeredUpdraft(
        CourseScene scene,
        PlannedRoute route,
        int activeSegIdx,
        Vector3 playerPos,
        out Vector3 destination,
        out float durationSec)
    {
        destination = default;
        durationSec = 2.0f;

        for (int offset = 0; offset <= 1; offset++)
        {
            int idx = activeSegIdx + offset;
            if (idx < 0 || idx >= route.Segments.Count)
                continue;
            if (route.Segments[idx] is not { Kind: RouteSegmentKind.Updraft, Maneuver: { } upM })
                continue;

            UpdraftPad? matchedPad = FindMatchingUpdraftPad(scene, upM.RunwayStart);
            Vector3 trigPos = matchedPad?.TriggerPosition ?? upM.RunwayStart;
            float trigR = MathF.Max(0.50f, matchedPad?.TriggerRadius ?? 1.25f);
            float dx = playerPos.X - trigPos.X;
            float dz = playerPos.Z - trigPos.Z;
            if (dx * dx + dz * dz <= trigR * trigR && MathF.Abs(playerPos.Y - trigPos.Y) <= 1.50f)
            {
                destination = matchedPad?.DestinationPosition ?? upM.LandingPoint;
                durationSec = matchedPad != null && matchedPad.FlightSeconds > 0.25f
                    ? matchedPad.FlightSeconds
                    : FfxivPhysicsConstants.EstimateRedMushroomFlightSeconds(playerPos, destination);
                return true;
            }
        }

        for (int i = 0; i < scene.Updrafts.Count; i++)
        {
            var pad = scene.Updrafts[i];
            float trigR = MathF.Max(0.50f, pad.TriggerRadius);
            float dx = playerPos.X - pad.TriggerPosition.X;
            float dz = playerPos.Z - pad.TriggerPosition.Z;
            if (dx * dx + dz * dz <= trigR * trigR && MathF.Abs(playerPos.Y - pad.TriggerPosition.Y) <= 1.35f)
            {
                destination = pad.DestinationPosition;
                durationSec = pad.FlightSeconds > 0.25f
                    ? pad.FlightSeconds
                    : FfxivPhysicsConstants.EstimateRedMushroomFlightSeconds(playerPos, destination);
                return true;
            }
        }

        return false;
    }

    private static UpdraftPad? FindMatchingUpdraftPad(CourseScene scene, Vector3 triggerPos)
    {
        UpdraftPad? best = null;
        float bestDistSq = 3.5f * 3.5f;
        for (int i = 0; i < scene.Updrafts.Count; i++)
        {
            float dSq = Vector3.DistanceSquared(scene.Updrafts[i].TriggerPosition, triggerPos);
            if (dSq <= bestDistSq)
            {
                bestDistSq = dSq;
                best = scene.Updrafts[i];
            }
        }
        return best;
    }

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));
}
