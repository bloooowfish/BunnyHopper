using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.V3;

namespace LeapOfFaith.Core.Runtime;

/// <summary>
/// Pure-C# 60Hz closed-loop physics simulation runner driving LiveCourseController,
/// LiveAutoPilotController (closed-loop maneuver driver), and CharacterPhysicsSimulator
/// with Patch 7.2+ Run/Sprint/Jog/Moonspore speed mechanics, updraft flights, and trophy ACKs.
/// </summary>
public sealed class LiveRuntimeSimulationRunner
{
    private const float DefaultDt = 1.0f / 60.0f;
    private const float MaxSimSeconds = 300.0f;
    private const int MaxReplans = 24;
    private const int MaxRespawns = 12;

    private sealed record ActiveTrophyEntry(
        int LocalIndex,
        int SlotIndex,
        uint EntityId,
        CourseMarker Marker,
        Vector3 CanonicalPosition);

    public int LastSprintActivations { get; private set; }
    public int LastGroundedStopCount { get; private set; }
    public int LastTrophyAcks { get; private set; }
    public int LastRespawnCount { get; private set; }
    public int LastAbortReplanCount { get; private set; }
    public PlannedRoute? LastInitialRoute { get; private set; }
    public PlannedRoute? LastExecutedRoute { get; private set; }

    public (SimulationResult Result, PlannedRoute FinalRoute) Run(
        CourseScene scene,
        SurfaceGraph graph,
        MacroPoiTable table,
        IReadOnlyList<int> activeSlotIndices,
        CharacterPhysicsSimulator? sim = null,
        MovementProfile profile = MovementProfile.Jog,
        float simDt = DefaultDt,
        int dispatchDelayFrames = 0,
        float simulatedTrophyAckDelaySec = 0f)
    {
        ArgumentNullException.ThrowIfNull(scene);
        ArgumentNullException.ThrowIfNull(graph);
        ArgumentNullException.ThrowIfNull(table);
        ArgumentNullException.ThrowIfNull(activeSlotIndices);

        var activeTrophies = BuildActiveTrophies(scene, table, activeSlotIndices);
        var repo = RuntimeCacheRepository.FromTables([table]);
        var course = new LiveCourseController(repo)
        {
            EnableDynamicSpeedRouting = true,
            AllowAutonomousSprintInPlanning = true
        };
        var autoPilot = new LiveAutoPilotController
        {
            Options = new AutoPilotOptions(
                WaitForTrophyAck: simulatedTrophyAckDelaySec > 0f,
                CompensateJumpDispatchFrame: true,
                UseClosedLoopDriver: true,
                EnableAutonomousSprint: true,
                EnableDynamicSpeedAdaptation: true)
        };

        return RunCore(
            scene, table.TerritoryId, activeTrophies, course, autoPilot,
            fallbackRouteFactory: () => table.SolveSubset([]).Route,
            attachZeroBake: null,
            sim, profile, simDt, dispatchDelayFrames, simulatedTrophyAckDelaySec,
            isZeroBake: false,
            allowAutonomousSprint: true);
    }

    public (SimulationResult Result, PlannedRoute FinalRoute) RunZeroBake(
        CourseScene scene,
        ZeroBakeCourseContext ctx,
        IReadOnlyList<int> activeSlotIndices,
        CharacterPhysicsSimulator? sim = null,
        MovementProfile profile = MovementProfile.Jog,
        float simDt = DefaultDt,
        int dispatchDelayFrames = 0,
        float simulatedTrophyAckDelaySec = 0f,
        bool allowAutonomousSprint = true)
    {
        ArgumentNullException.ThrowIfNull(scene);
        ArgumentNullException.ThrowIfNull(ctx);
        ArgumentNullException.ThrowIfNull(activeSlotIndices);

        var activeTrophies = BuildZeroBakeTrophies(scene, activeSlotIndices);
        var course = new LiveCourseController(repository: null)
        {
            EnableDynamicSpeedRouting = true,
            AllowAutonomousSprintInPlanning = allowAutonomousSprint
        };
        var autoPilot = new LiveAutoPilotController
        {
            Options = new AutoPilotOptions(
                WaitForTrophyAck: simulatedTrophyAckDelaySec > 0f,
                CompensateJumpDispatchFrame: true,
                UseClosedLoopDriver: true,
                EnableAutonomousSprint: allowAutonomousSprint,
                EnableDynamicSpeedAdaptation: true),
            LiveCollisionMesh = scene.Collision,
            LiveGoalMarker = scene.Goal
        };

        return RunCore(
            scene, scene.TerritoryId, activeTrophies, course, autoPilot,
            fallbackRouteFactory: () => new PlannedRoute { GoalReachable = false },
            attachZeroBake: () => course.AttachZeroBakeContext(ctx, scene.VariantCode, confident: true),
            sim, profile, simDt, dispatchDelayFrames, simulatedTrophyAckDelaySec,
            isZeroBake: true,
            allowAutonomousSprint: allowAutonomousSprint);
    }

    private (SimulationResult Result, PlannedRoute FinalRoute) RunCore(
        CourseScene scene,
        uint territoryId,
        List<ActiveTrophyEntry> activeTrophies,
        LiveCourseController course,
        LiveAutoPilotController autoPilot,
        Func<PlannedRoute> fallbackRouteFactory,
        Action? attachZeroBake,
        CharacterPhysicsSimulator? sim,
        MovementProfile profile,
        float simDt,
        int dispatchDelayFrames,
        float simulatedTrophyAckDelaySec,
        bool isZeroBake,
        bool allowAutonomousSprint)
    {
        LastSprintActivations = 0;
        LastGroundedStopCount = 0;
        LastTrophyAcks = 0;
        LastRespawnCount = 0;
        LastAbortReplanCount = 0;
        LastInitialRoute = null;
        LastExecutedRoute = null;

        float dt = Math.Clamp(simDt > 0f ? simDt : DefaultDt, 0.004f, FfxivPhysicsConstants.MaxFrameDeltaClamp);
        sim ??= new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));

        Vector3 spawnPos = scene.StartPosition;
        if (scene.Collision.RaycastDown(spawnPos.X, spawnPos.Y + 1.5f, spawnPos.Z, 4.0f, out RaycastHit floorHit, walkableOnly: true))
            spawnPos = floorHit.Point;

        var state = CharacterState.CreateGrounded(spawnPos);
        var frames = new List<RecordedFrame>(2048);
        ushort trophyMask = 0;

        void Record(float timeSec)
        {
            frames.Add(new RecordedFrame(
                timeSec,
                state.Position.X,
                state.Position.Y,
                state.Position.Z,
                state.YawRad,
                state.Velocity.X,
                state.Velocity.Y,
                state.Velocity.Z,
                state.State,
                trophyMask));
        }

        if (activeTrophies.Count == 0 && !isZeroBake)
        {
            Record(0f);
            var fallbackRoute = fallbackRouteFactory();
            var emptyResult = new SimulationResult(
                ReachedGoal: false,
                TrophiesCollected: 0,
                TotalTrophies: 0,
                TrophyMask: 0,
                TotalTimeSec: 0f,
                ReplanCount: 0,
                StopReason: "No active trophies to match variant",
                Frames: frames,
                ExecutedSegments: [.. fallbackRoute.Segments]);
            return (emptyResult, fallbackRoute);
        }

        uint directorId = LeapOfFaithProtocolConstants.TryGetDirectorId(territoryId, out uint knownDir)
            ? knownDir
            : LeapOfFaithProtocolConstants.DirectorIdPrefix;

        course.EnterTerritory(territoryId, 0f);
        course.MarkPacketTrackingActive();

        bool everUsedSprint = false;
        float sprintRemSec = 0f;
        float sprintCdRemSec = 0f;
        float moonsporeRemSec = 0f;
        int sprintActivations = 0;
        int trophyAcksSent = 0;
        int groundedStops = 0;
        bool inGroundedStop = false;

        // Prime initial player snapshot before trophy discovery so conditional Sprint-skip routing sees CanUseSprint immediately.
        var initialPlayer = BuildPlayerSnapshot(
            timeSec: 0f,
            in state,
            hasJog: profile == MovementProfile.Jog,
            hasSprint: false,
            sprintRemSec: 0f,
            canUseSprint: allowAutonomousSprint,
            sprintCdRemSec: 0f,
            hasMoonspore: false,
            moonsporeRemSec: 0f,
            occupiedInEvent: false);
        course.UpdatePlayer(initialPlayer);

        var visibleObjects = new List<LiveObjectSnapshot>(activeTrophies.Count + 1)
        {
            new(0x40000001u, LeapOfFaithProtocolConstants.GoalBaseId, scene.Goal.Position)
        };
        for (int i = 0; i < activeTrophies.Count; i++)
        {
            var tr = activeTrophies[i];
            visibleObjects.Add(new LiveObjectSnapshot(tr.EntityId, LeapOfFaithProtocolConstants.GoldTrophyBaseId, tr.CanonicalPosition));
        }
        course.SyncVisibleObjects(visibleObjects, 0f);
        attachZeroBake?.Invoke();

        autoPilot.StartContinuous();

        var localTrophyCollected = new bool[activeTrophies.Count];
        var pendingAcks = new List<(float DeliverTimeSec, int ServerSlot)>();
        int nextServerSlot = 0;
        int collectedLocalCount = 0;

        bool inUpdraftFlight = false;
        Vector3 updraftStart = default;
        Vector3 updraftDest = default;
        Vector3 updraftPrevPos = default;
        float updraftElapsed = 0f;
        float updraftDurationSec = 2.0f;
        float updraftCooldownSec = 0f;

        int pendingJumpDelay = -1;
        int replanRequests = 0;
        int respawns = 0;
        float elapsed = 0f;
        int tick = 0;
        bool reachedGoal = false;
        string stopReason = "Max simulation time reached";
        PlannedRoute finalRoute = course.GetSnapshot().CurrentRoute ?? new PlannedRoute { GoalReachable = false };
        LastInitialRoute = finalRoute.GoalReachable && finalRoute.Segments.Count > 0 ? finalRoute : null;

        var executedSegments = new List<RouteSegment>(64);
        PlannedRoute? trackedRoute = finalRoute.Segments.Count > 0 ? finalRoute : null;
        int trackedMinSeg = -1;
        int trackedMaxSeg = -1;
        int trackedMaxWp = -1;
        Vector3 lastPosOnTracked = state.Position;

        void FlushTrackedRoute(bool isFinalSuccess)
        {
            if (trackedRoute == null || trackedRoute.Segments.Count == 0 || trackedMinSeg < 0 || trackedMaxSeg < trackedMinSeg)
                return;

            int lo = Math.Clamp(trackedMinSeg, 0, trackedRoute.Segments.Count - 1);
            int hi = isFinalSuccess ? trackedRoute.Segments.Count - 1 : Math.Clamp(trackedMaxSeg, lo, trackedRoute.Segments.Count - 1);
            for (int si = lo; si <= hi; si++)
            {
                var seg = trackedRoute.Segments[si];
                if (!isFinalSuccess && si == hi && seg.Kind == RouteSegmentKind.Walk && seg.Waypoints.Count > 2 &&
                    trackedMaxWp >= 0 && trackedMaxWp < seg.Waypoints.Count - 1)
                {
                    var trimmed = new List<Vector3>(trackedMaxWp + 2);
                    for (int wi = 0; wi <= trackedMaxWp; wi++)
                        trimmed.Add(seg.Waypoints[wi]);
                    if (Vector3.Distance(trimmed[^1], lastPosOnTracked) > 0.12f)
                        trimmed.Add(lastPosOnTracked);
                    executedSegments.Add(new RouteSegment
                    {
                        Kind = seg.Kind,
                        Waypoints = trimmed,
                        Maneuver = seg.Maneuver,
                        EstimatedSeconds = seg.EstimatedSeconds
                    });
                }
                else
                {
                    executedSegments.Add(seg);
                }
            }
        }

        Record(0f);

        while (elapsed < MaxSimSeconds)
        {
            bool eventRecordedThisTick = false;

            // 1. Check Moonspore speed-boost pads when not in launch flight.
            if (!inUpdraftFlight)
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
                    {
                        moonsporeRemSec = pad.DurationSeconds;
                    }
                }
            }

            // 2. Check trophy pickups and schedule/deliver ServerTrophyAck packets.
            for (int i = 0; i < activeTrophies.Count; i++)
            {
                if (localTrophyCollected[i])
                    continue;

                var tr = activeTrophies[i];
                bool picked = isZeroBake
                    ? (MathF.Sqrt((state.Position.X - tr.CanonicalPosition.X) * (state.Position.X - tr.CanonicalPosition.X) +
                                  (state.Position.Z - tr.CanonicalPosition.Z) * (state.Position.Z - tr.CanonicalPosition.Z)) <= FfxivPhysicsConstants.ServerTrophyPickupRadiusXZ &&
                       MathF.Abs(state.Position.Y - tr.CanonicalPosition.Y) <= 1.80f)
                    : tr.Marker.ContainsPoint(state.Position, extraRadius: 0.15f);
                if (picked)
                {
                    localTrophyCollected[i] = true;
                    collectedLocalCount++;
                    if (i < 16)
                        trophyMask |= (ushort)(1 << i);
                    eventRecordedThisTick = true;

                    int slot = nextServerSlot++;
                    if (simulatedTrophyAckDelaySec <= 0f)
                    {
                        SendTrophyAck(course, directorId, slot, elapsed);
                        trophyAcksSent++;
                    }
                    else
                    {
                        pendingAcks.Add((elapsed + simulatedTrophyAckDelaySec, slot));
                    }
                }
            }

            for (int i = pendingAcks.Count - 1; i >= 0; i--)
            {
                if (elapsed >= pendingAcks[i].DeliverTimeSec)
                {
                    SendTrophyAck(course, directorId, pendingAcks[i].ServerSlot, elapsed);
                    pendingAcks.RemoveAt(i);
                    trophyAcksSent++;
                }
            }

            // 3. Check Goal completion once all active trophies are collected.
            if (collectedLocalCount == activeTrophies.Count && scene.Goal.ContainsPoint(state.Position, extraRadius: 0.05f))
            {
                var goalEvt = new GoalOrExitEvent(GoalOrExitEventKind.GoalReached, directorId, 0u, 0u);
                course.OnParsedRxEvent(new ParsedRxSelfEvent(RxSelfEventKind.GoalOrExit, default, goalEvt, default, default), elapsed);
                reachedGoal = true;
                stopReason = "Goal reached";
                if (tick > 0)
                    Record(elapsed);
                break;
            }

            // 4. Advance scripted Updraft flight or check Updraft pad triggers.
            bool justLandedUpdraft = false;
            JumpState prevState = state.State;
            if (inUpdraftFlight)
            {
                updraftElapsed += dt;
                float u = Math.Clamp(updraftElapsed / MathF.Max(0.10f, updraftDurationSec), 0f, 1f);
                Vector3 nextPos = BallisticJumpPlanner.SampleUpdraftArc(updraftStart, updraftDest, u);
                if (u >= 1f && scene.Collision.RaycastDown(nextPos.X, nextPos.Y + 1.0f, nextPos.Z, 3.0f, out RaycastHit landHit, walkableOnly: true))
                    nextPos = landHit.Point;

                state.Position = nextPos;
                state.Velocity = dt > 0f ? (nextPos - updraftPrevPos) / dt : Vector3.Zero;
                state.State = u >= 1f
                    ? JumpState.Grounded
                    : (nextPos.Y >= updraftPrevPos.Y ? JumpState.Ascending : JumpState.Falling);
                updraftPrevPos = nextPos;

                if (u >= 1f)
                {
                    inUpdraftFlight = false;
                    justLandedUpdraft = true;
                    updraftCooldownSec = 0.75f;
                    eventRecordedThisTick = true;
                }
            }

            bool hasMoonspore = moonsporeRemSec > 0f;
            bool hasSprint = sprintRemSec > 0f;
            bool hasJog = !hasSprint && (profile == MovementProfile.Jog || everUsedSprint);
            bool canUseSprint = allowAutonomousSprint && sprintCdRemSec <= 0f && sprintRemSec <= 0f;

            var playerSnap = BuildPlayerSnapshot(
                elapsed,
                in state,
                hasJog,
                hasSprint,
                sprintRemSec,
                canUseSprint,
                sprintCdRemSec,
                hasMoonspore,
                moonsporeRemSec,
                occupiedInEvent: inUpdraftFlight);

            course.DeferReplanForCommittedManeuver = isZeroBake && autoPilot.IsManeuverCommitted;
            course.UpdatePlayer(playerSnap);
            var courseSnap = course.GetSnapshot();
            if (courseSnap.CurrentRoute is { Segments.Count: > 0 } liveRoute)
            {
                finalRoute = liveRoute;
                if (LastInitialRoute == null && liveRoute.GoalReachable)
                    LastInitialRoute = liveRoute;
                if (!ReferenceEquals(liveRoute, trackedRoute))
                {
                    FlushTrackedRoute(isFinalSuccess: false);
                    trackedRoute = liveRoute;
                    trackedMinSeg = -1;
                    trackedMaxSeg = -1;
                    trackedMaxWp = -1;
                }
            }

            var apOut = autoPilot.Tick(courseSnap, playerSnap, dt);
            if (trackedRoute != null && apOut.ActiveSegmentIndex >= 0 && apOut.ActiveSegmentIndex < trackedRoute.Segments.Count)
            {
                if (trackedMinSeg < 0)
                    trackedMinSeg = apOut.ActiveSegmentIndex;
                if (apOut.ActiveSegmentIndex > trackedMaxSeg)
                {
                    trackedMaxSeg = apOut.ActiveSegmentIndex;
                    trackedMaxWp = apOut.ActiveWaypointIndex;
                }
                else if (apOut.ActiveSegmentIndex == trackedMaxSeg && apOut.ActiveWaypointIndex > trackedMaxWp)
                {
                    trackedMaxWp = apOut.ActiveWaypointIndex;
                }
                lastPosOnTracked = state.Position;
            }

            if (autoPilot.Mode == AutoPilotMode.Off)
            {
                reachedGoal = course.Phase == LiveCoursePhase.GoalReached || autoPilot.SubState == AutoPilotSubState.PausedOnGoal;
                stopReason = autoPilot.LastStatusText;
                if (tick > 0)
                    Record(elapsed);
                break;
            }

            if (apOut.RequestReplan && replanRequests < MaxReplans)
            {
                replanRequests++;
                if (autoPilot.TryConsumeFailedManeuverForBlacklist(out var failTo, out var failLand, out var failReason))
                    course.RegisterFailedManeuver(failTo, failLand, failReason);
                course.ForceReplan();
                var replanned = course.GetSnapshot();
                if (replanned.CurrentRoute is { Segments.Count: > 0 } newRoute)
                    finalRoute = newRoute;
            }
            else if (!apOut.RequestReplan)
            {
                course.SyncProgressFromAutoPilot(apOut.ActiveSegmentIndex, apOut.ActiveWaypointIndex);
            }

            if (apOut.TriggerSprint && sprintCdRemSec <= 0f && sprintRemSec <= 0f)
            {
                sprintRemSec = FfxivPhysicsConstants.SprintDurationSec;
                sprintCdRemSec = FfxivPhysicsConstants.SprintCooldownSec;
                everUsedSprint = true;
                sprintActivations++;
                hasSprint = true;
                hasJog = false;
                canUseSprint = false;
            }

            if (!inUpdraftFlight && !justLandedUpdraft)
            {
                // Check scripted Updraft trigger pad entry (only when grounded so falling DropOffs cannot clip mid-air).
                if (updraftCooldownSec <= 0f &&
                    state.State == JumpState.Grounded &&
                    TryFindTriggeredUpdraft(scene, courseSnap.CurrentRoute, apOut.ActiveSegmentIndex, state.Position, out Vector3 trigDest, out float trigDur))
                {
                    if (trackedRoute != null)
                    {
                        for (int ui = Math.Max(0, trackedMaxSeg); ui < trackedRoute.Segments.Count; ui++)
                        {
                            var uCandidate = trackedRoute.Segments[ui];
                            if (uCandidate.Kind != RouteSegmentKind.Updraft)
                                continue;
                            Vector3 uDest = uCandidate.Maneuver?.LandingPoint ??
                                            (uCandidate.Waypoints.Count > 0 ? uCandidate.Waypoints[^1] : default);
                            if (Vector3.Distance(uDest, trigDest) <= 2.5f)
                            {
                                if (trackedMinSeg < 0)
                                    trackedMinSeg = 0;
                                if (ui > trackedMaxSeg)
                                {
                                    trackedMaxSeg = ui;
                                    trackedMaxWp = Math.Min(1, Math.Max(0, uCandidate.Waypoints.Count - 1));
                                }
                                break;
                            }
                        }
                    }

                    inUpdraftFlight = true;
                    updraftStart = state.Position;
                    updraftDest = trigDest;
                    updraftPrevPos = state.Position;
                    updraftElapsed = 0f;
                    updraftDurationSec = trigDur;
                    pendingJumpDelay = -1;
                    state.State = JumpState.Ascending;
                    eventRecordedThisTick = true;
                }
                else
                {
                    bool pressJump = false;
                    if (dispatchDelayFrames <= 0)
                    {
                        pressJump = apOut.TriggerJump;
                    }
                    else
                    {
                        if (apOut.TriggerJump && pendingJumpDelay < 0)
                            pendingJumpDelay = dispatchDelayFrames;
                        if (pendingJumpDelay == 0)
                        {
                            pressJump = true;
                            pendingJumpDelay = -1;
                        }
                        else if (pendingJumpDelay > 0)
                        {
                            pendingJumpDelay--;
                        }
                    }

                    // Match NativeMovementExecutor speed buff translation.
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

                    var cmd = new MoveCommand(apOut.DesiredDirXZ, effectiveSpeed, pressJump);
                    sim.Step(ref state, cmd, dt, scene.Collision);
                }
            }

            // Out-of-bounds respawn to Start.
            if (!inUpdraftFlight && state.Position.Y < scene.ActiveBoundsMin.Y - 6.0f)
            {
                respawns++;
                eventRecordedThisTick = true;
                if (respawns > MaxRespawns)
                {
                    stopReason = "Exceeded max out-of-bounds respawns";
                    Record(elapsed + dt);
                    break;
                }

                state = CharacterState.CreateGrounded(spawnPos);
                pendingJumpDelay = -1;
                course.UpdatePlayer(BuildPlayerSnapshot(
                    elapsed + dt,
                    in state,
                    hasJog: !hasSprint && (profile == MovementProfile.Jog || everUsedSprint),
                    hasSprint: sprintRemSec > 0f,
                    sprintRemSec: sprintRemSec,
                    canUseSprint: allowAutonomousSprint && sprintCdRemSec <= 0f && sprintRemSec <= 0f,
                    sprintCdRemSec: sprintCdRemSec,
                    hasMoonspore: moonsporeRemSec > 0f,
                    moonsporeRemSec: moonsporeRemSec,
                    occupiedInEvent: false));
                course.NotifyRespawnAtStart();
            }

            // Advance timers.
            sprintRemSec = MathF.Max(0f, sprintRemSec - dt);
            sprintCdRemSec = MathF.Max(0f, sprintCdRemSec - dt);
            moonsporeRemSec = MathF.Max(0f, moonsporeRemSec - dt);
            updraftCooldownSec = MathF.Max(0f, updraftCooldownSec - dt);

            elapsed += dt;
            tick++;

            float spdXZ = MathF.Sqrt(state.Velocity.X * state.Velocity.X + state.Velocity.Z * state.Velocity.Z);
            bool groundedSlow = state.State == JumpState.Grounded && spdXZ < 0.5f;
            if (groundedSlow)
            {
                if (!inGroundedStop)
                {
                    groundedStops++;
                    inGroundedStop = true;
                }
            }
            else
            {
                inGroundedStop = false;
            }

            bool landedThisTick = prevState != JumpState.Grounded && state.State == JumpState.Grounded;
            if (tick % 2 == 0 || landedThisTick || eventRecordedThisTick)
                Record(elapsed);
        }

        LastSprintActivations = sprintActivations;
        LastGroundedStopCount = groundedStops;
        LastTrophyAcks = trophyAcksSent;
        LastRespawnCount = respawns;
        LastAbortReplanCount = replanRequests;

        FlushTrackedRoute(isFinalSuccess: reachedGoal);
        var executedRoute = executedSegments.Count > 0
            ? new PlannedRoute
            {
                GoalReachable = reachedGoal || (LastInitialRoute?.GoalReachable ?? finalRoute.GoalReachable),
                TrophyOrder = finalRoute.TrophyOrder,
                ReachableTrophyIndices = finalRoute.ReachableTrophyIndices,
                Diagnostics = LastInitialRoute?.Diagnostics ?? finalRoute.Diagnostics,
                Segments = executedSegments,
                TotalEstimatedSeconds = elapsed
            }
            : (LastInitialRoute ?? finalRoute);
        LastExecutedRoute = executedRoute;

        var finalSnap = course.GetSnapshot();
        var result = new SimulationResult(
            ReachedGoal: reachedGoal,
            TrophiesCollected: collectedLocalCount,
            TotalTrophies: activeTrophies.Count,
            TrophyMask: trophyMask,
            TotalTimeSec: elapsed,
            ReplanCount: finalSnap.ReplanCount,
            StopReason: stopReason,
            Frames: frames,
            ExecutedSegments: [.. executedRoute.Segments]);

        return (result, finalRoute);
    }

    private static List<ActiveTrophyEntry> BuildActiveTrophies(
        CourseScene scene,
        MacroPoiTable table,
        IReadOnlyList<int> activeSlotIndices)
    {
        var entries = new List<ActiveTrophyEntry>(activeSlotIndices.Count);
        bool sceneMatchesFullSlots = scene.Trophies.Count == table.Slots.Count && activeSlotIndices.Count < table.Slots.Count;

        for (int i = 0; i < activeSlotIndices.Count; i++)
        {
            int slotIdx = activeSlotIndices[i];
            Vector3 canonicalPos = slotIdx >= 0 && slotIdx < table.Slots.Count
                ? table.Slots[slotIdx].PositionVec
                : (i < scene.Trophies.Count ? scene.Trophies[i].Position : Vector3.Zero);

            CourseMarker marker;
            if (sceneMatchesFullSlots && slotIdx >= 0 && slotIdx < scene.Trophies.Count)
            {
                marker = scene.Trophies[slotIdx];
            }
            else if (i < scene.Trophies.Count)
            {
                marker = scene.Trophies[i];
            }
            else if (slotIdx >= 0 && slotIdx < table.Slots.Count)
            {
                var slot = table.Slots[slotIdx];
                Vector3 scale = slot.Scale.Length >= 3
                    ? new Vector3(slot.Scale[0], slot.Scale[1], slot.Scale[2])
                    : new Vector3(1.25f, 1.5f, 1.25f);
                marker = new CourseMarker(slot.InstanceId, slot.Label, canonicalPos, scale, MarkerKind.Trophy);
            }
            else
            {
                continue;
            }

            entries.Add(new ActiveTrophyEntry(
                LocalIndex: entries.Count,
                SlotIndex: slotIdx,
                EntityId: 0x40001000u + (uint)entries.Count,
                Marker: marker,
                CanonicalPosition: canonicalPos));
        }

        return entries;
    }

    private static List<ActiveTrophyEntry> BuildZeroBakeTrophies(
        CourseScene scene,
        IReadOnlyList<int> activeSlotIndices)
    {
        var entries = new List<ActiveTrophyEntry>(activeSlotIndices.Count);
        for (int i = 0; i < activeSlotIndices.Count; i++)
        {
            int slotIdx = activeSlotIndices[i];
            if (slotIdx < 0 || slotIdx >= scene.Trophies.Count)
                continue;
            var marker = scene.Trophies[slotIdx];
            entries.Add(new ActiveTrophyEntry(
                LocalIndex: entries.Count,
                SlotIndex: slotIdx,
                EntityId: 0x40001000u + (uint)entries.Count,
                Marker: marker,
                CanonicalPosition: marker.Position));
        }
        return entries;
    }

    private static LivePlayerSnapshot BuildPlayerSnapshot(
        float timeSec,
        in CharacterState state,
        bool hasJog,
        bool hasSprint,
        float sprintRemSec,
        bool canUseSprint,
        float sprintCdRemSec,
        bool hasMoonspore,
        float moonsporeRemSec,
        bool occupiedInEvent)
    {
        float spdXZ = MathF.Sqrt(state.Velocity.X * state.Velocity.X + state.Velocity.Z * state.Velocity.Z);
        return new LivePlayerSnapshot(
            TimeSec: timeSec,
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
            OccupiedInEvent: occupiedInEvent,
            State: state.State,
            SprintRemainingSec: sprintRemSec,
            CanUseSprint: canUseSprint,
            SprintCooldownRemainingSec: sprintCdRemSec,
            IsLegacyMoveMode: true);
    }

    private static void SendTrophyAck(LiveCourseController course, uint directorId, int serverSlot, float timeSec)
    {
        var ack = new ServerTrophyAckEvent(directorId, serverSlot);
        course.OnParsedRxEvent(new ParsedRxSelfEvent(RxSelfEventKind.ServerTrophyAck, ack, default, default, default), timeSec);
    }

    private static bool TryFindTriggeredUpdraft(
        CourseScene scene,
        PlannedRoute? route,
        int activeSegIdx,
        Vector3 playerPos,
        out Vector3 destination,
        out float durationSec)
    {
        destination = default;
        durationSec = 2.0f;

        if (route != null)
        {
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
}
