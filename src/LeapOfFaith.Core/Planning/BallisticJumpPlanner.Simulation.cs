using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Numerics;
using System.Threading.Tasks;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Planning;

public static partial class BallisticJumpPlanner
{
    private static JumpEdge? ValidateSimulatedManeuver(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        JumpEdgeKind kind,
        SpeedMode mode,
        Vector3 runwayStart,
        Vector3 takeoffTriggerPos,
        Vector2 dirXZ,
        float heading,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        bool standDuringStartup = false,
        float maxAcceptableCost = float.PositiveInfinity,
        List<Vector3>? scratchArc = null,
        bool runwayAlreadyValidated = false,
        Vector3? lipOrigin = null,
        float envMinSpeed = 0f,
        float envMaxSpeed = 0f,
        float envFlightTime = 0f) =>
        ValidateSimulatedManeuverWithHint(
            scene, graph, a, b, kind, mode, runwayStart, takeoffTriggerPos, dirXZ, heading,
            sim, options, standDuringStartup, out _, maxAcceptableCost, scratchArc,
            runwayAlreadyValidated, lipOrigin, envMinSpeed, envMaxSpeed, envFlightTime);

    private static JumpEdge? ValidateSimulatedManeuverWithHint(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        JumpEdgeKind kind,
        SpeedMode mode,
        Vector3 runwayStart,
        Vector3 takeoffTriggerPos,
        Vector2 dirXZ,
        float heading,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        bool standDuringStartup,
        out bool sawObstacleOrNearMiss,
        float maxAcceptableCost = float.PositiveInfinity,
        List<Vector3>? scratchArc = null,
        bool runwayAlreadyValidated = false,
        Vector3? lipOrigin = null,
        float envMinSpeed = 0f,
        float envMaxSpeed = 0f,
        float envFlightTime = 0f)
    {
        sawObstacleOrNearMiss = false;
        // P2 / Blind Spot B2 Fix: Snap BOTH RunwayStart.Y and TakeoffPoint.Y to actual walkable surface
        float startProbeRefY = runwayAlreadyValidated ? runwayStart.Y : a.Position.Y;
        if (!scene.Collision.RaycastDown(runwayStart.X, startProbeRefY + 0.75f, runwayStart.Z, 1.55f, out RaycastHit startFloor, walkableOnly: true))
            return null;

        Vector3 startPos = new(runwayStart.X, startFloor.Point.Y, runwayStart.Z);
        Vector3 snappedTriggerPos = takeoffTriggerPos;
        if (scene.Collision.RaycastDown(takeoffTriggerPos.X, MathF.Max(a.Position.Y, takeoffTriggerPos.Y) + 0.75f, takeoffTriggerPos.Z, 1.55f, out RaycastHit trigFloor, walkableOnly: true))
            snappedTriggerPos = new Vector3(takeoffTriggerPos.X, trigFloor.Point.Y, takeoffTriggerPos.Z);

        if (!runwayAlreadyValidated && Vector3.Distance(a.Position, startPos) > 0.08f)
        {
            if (!TraceWalkableRunway(scene, graph, a, a.Position, new Vector2(startPos.X, startPos.Z), sim, out startPos))
                return null;
        }

        // Q2.2 Coarse Ballistic Trajectory & Upper-Body Pre-Filter:
        // Reject provable target-window misses and deep mid-air unwalkable wall penetrations in O(1) (~3-5 queries)
        // before running 45-90 frames of 4-sphere 60Hz CharacterPhysicsSimulator integration.
        if (!PassCoarseBallisticPreFilter(scene, b, kind, mode, startPos, snappedTriggerPos, dirXZ, sim, options, standDuringStartup, out bool coarseHitObstacle))
        {
            sawObstacleOrNearMiss = coarseHitObstacle;
            return null;
        }

        List<Vector3> arc = scratchArc ?? new List<Vector3>(32);
        arc.Clear();
        arc.Add(startPos);

        if (!SimulateSingleAttempt(scene, graph, a, b, kind, mode, startPos, snappedTriggerPos, dirXZ, heading, sim, options, out Vector3 landedPos, out int landedNodeId, out float elapsed, out bool nominalRimCatch, out float actualLiftoffSpeed, out Vector3 actualLiftoffPos, arc, out sawObstacleOrNearMiss, standDuringStartup))
            return null;

        arc.Add(landedPos);
        _ = graph.Nodes[landedNodeId];

        // P3 / Blind Spot B1 Fix: Bind FromNodeId to nearest walkable node at RunwayStart so Dijkstra never
        // triple-charges runway traversal or triggers implicit post-landing backward reversals.
        int fromNodeId = a.Id;
        int rwNode = graph.FindNearestNode(startPos, maxRadiusXZ: 0.48f, maxDeltaY: 0.48f, requiredPlatformId: a.PlatformId);
        if (rwNode >= 0 && !graph.Nodes[rwNode].IsGoalZone)
            fromNodeId = rwNode;

        float approachSpd = mode == SpeedMode.Moonspore
            ? FfxivPhysicsConstants.MoonsporeSpeed
            : CharacterPhysicsSimulator.GetBaseCruiseSpeed(options.Profile);
        float walkApproachTime = Vector3.Distance(graph.Nodes[fromNodeId].Position, startPos) / MathF.Max(1.0f, approachSpd);

        float standPhysicalSeconds = elapsed + walkApproachTime;
        float modePenalty = (mode == SpeedMode.Run && options.Profile != MovementProfile.Run ? 0.65f : 0.0f)
            + (standDuringStartup ? 0.35f : 0.0f);

        float runwayLen = Vector2.Distance(new(startPos.X, startPos.Z), new(snappedTriggerPos.X, snappedTriggerPos.Z));
        float modeAccelCheck = sim.GetGroundAcceleration(mode);
        bool isPartialRamp = false;
        if (kind == JumpEdgeKind.Jump && mode != SpeedMode.Stand && modeAccelCheck > 0f)
        {
            float modeSpdAccel = CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile);
            float vTrigAccel = MathF.Max(0f, modeSpdAccel - modeAccelCheck * FfxivPhysicsConstants.JumpStartupDelay);
            float fullRunway = (vTrigAccel * vTrigAccel) / (2f * modeAccelCheck) + 0.14f;
            isPartialRamp = runwayLen + 0.08f < fullRunway;
        }

        float climbDy = b.Position.Y - startPos.Y;

        // Q2.1 Lazy 4-Point Perturbation & Rolling Exact Lower-Bound Gate:
        // Measure landing margins once (~1.5us, 8 short raycasts) RIGHT AFTER nominal simulation succeeds so we can
        // compute the true mathematical lower bound of E[T] (including Gaussian failure risk pFail!) BEFORE burning
        // 4..8 extra full 60Hz capsule simulations on candidates that already cannot beat maxAcceptableCost!
        ContinuousJumpRiskModel.MeasureLandingMargins(
            scene.Collision, graph, landedPos, dirXZ, b.PlatformId,
            out float mFront, out float mBack, out float mLat);

        bool benignDropRim = kind == JumpEdgeKind.DropOff && mFront >= 0.40f && mBack >= 0.40f && mLat >= 0.40f;
        bool benignRimCatch = climbDy >= 0.95f || benignDropRim;
        float footRimAdd = nominalRimCatch ? (benignDropRim ? 0.04f : (climbDy >= 0.95f ? 0.08f : 0.25f)) : 0f;

        float estRecoverySec = ContinuousJumpRiskModel.EstimateFallRecoverySeconds(
            scene, graph, a, b, lipOrigin ?? snappedTriggerPos, landedPos);

        float estFlightTime = envFlightTime > 0.05f
            ? envFlightTime
            : (FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(
                   kind == JumpEdgeKind.DropOff
                       ? landedPos.Y - startPos.Y
                       : MathF.Min(landedPos.Y - startPos.Y, FfxivPhysicsConstants.JumpMaxHeight - 0.015f),
                   kind == JumpEdgeKind.DropOff ? 0f : FfxivPhysicsConstants.JumpInitialVelocity) ?? MathF.Max(0.20f, elapsed * 0.7f));

        float vLiftoff = actualLiftoffSpeed > 0.01f
            ? actualLiftoffSpeed
            : CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile);

        bool potentiallySupportsRolling = !isPartialRamp &&
                                          !standDuringStartup &&
                                          mode is SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore &&
                                          kind is JumpEdgeKind.Jump or JumpEdgeKind.DropOff;
        float minPossiblePhysSec = potentiallySupportsRolling
            ? MathF.Max(0.05f, standPhysicalSeconds - 0.55f)
            : standPhysicalSeconds;
        var (_, lbAutoCost, _) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            mode, vLiftoff, runwayLen, estFlightTime, mFront, mBack, mLat,
            minPossiblePhysSec, supportsRolling: potentiallySupportsRolling,
            isDropOff: kind == JumpEdgeKind.DropOff, options.Profile,
            estimatedRecoverySeconds: estRecoverySec);
        if (lbAutoCost + footRimAdd + modePenalty >= maxAcceptableCost)
            return null;

        // Kinematics-consistent 4-point perturbation (+-latMargin lateral parallel shift + +-1-tick trigger jitter / DropOff longitudinal shift)
        int lateralFails = 0;
        int timingFails = 0;
        int pertRims = 0;
        bool isTightGeometry = a.IsNarrowBeam || b.IsNarrowBeam ||
                               (graph.PlatformNodes.TryGetValue(a.PlatformId, out var platNodesA) && platNodesA.Count <= 35) ||
                               (graph.PlatformNodes.TryGetValue(b.PlatformId, out var platNodesB) && platNodesB.Count <= 35);
        Vector2 perpXZ = new(-dirXZ.Y, dirXZ.X);

        if (mode != SpeedMode.Stand)
        {
            float latMargin = isTightGeometry ? 0.05f : 0.09f;

            float modeSpd = CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile);
            float runwayLenForTick = Vector2.Distance(new(startPos.X, startPos.Z), new(snappedTriggerPos.X, snappedTriggerPos.Z));
            float modeAccelForTick = sim.GetGroundAcceleration(mode);
            float estTriggerSpd = (kind == JumpEdgeKind.Jump && modeAccelForTick > 0f && !standDuringStartup)
                ? MathF.Min(modeSpd, MathF.Sqrt(2f * modeAccelForTick * MathF.Max(0.005f, runwayLenForTick)))
                : modeSpd;
            float tickDist = MathF.Max(0.035f, estTriggerSpd * SimDt);

            for (int side = -1; side <= 1; side += 2)
            {
                Vector2 latOff = perpXZ * (latMargin * side);
                Vector3 pStart = new(startPos.X + latOff.X, startPos.Y, startPos.Z + latOff.Y);
                Vector3 pTrig = new(snappedTriggerPos.X + latOff.X, snappedTriggerPos.Y, snappedTriggerPos.Z + latOff.Y);
                if (!scene.Collision.RaycastDown(pStart.X, startPos.Y + 0.65f, pStart.Z, 1.35f, out RaycastHit latFloor, walkableOnly: true) ||
                    !SimulateSingleAttempt(scene, graph, a, b, kind, mode, new Vector3(pStart.X, latFloor.Point.Y, pStart.Z), pTrig, dirXZ, heading, sim, options, out _, out _, out _, out bool latRim, out _, out _, arc: null, out _, standDuringStartup))
                {
                    lateralFails++;
                }
                else if (latRim)
                {
                    pertRims++;
                }
            }

            if (lateralFails >= 2 || (lateralFails == 1 && !isTightGeometry))
                return null;

            if (kind == JumpEdgeKind.Jump)
            {
                ReadOnlySpan<float> trigJitters = [tickDist, -tickDist];
                for (int tj = 0; tj < trigJitters.Length; tj++)
                {
                    if (!SimulateSingleAttempt(scene, graph, a, b, kind, mode, startPos, snappedTriggerPos, dirXZ, heading, sim, options, out _, out _, out _, out bool timRim, out _, out _, arc: null, out _, standDuringStartup, triggerDistOffset: trigJitters[tj]))
                        timingFails++;
                    else if (timRim)
                        pertRims++;
                }

                if (timingFails >= 2)
                    return null;
            }
            else if (kind == JumpEdgeKind.DropOff)
            {
                ReadOnlySpan<float> lonJitters = [0.06f, -0.06f];
                for (int lj = 0; lj < lonJitters.Length; lj++)
                {
                    Vector2 lonOff = dirXZ * lonJitters[lj];
                    Vector3 pStart = new(startPos.X + lonOff.X, startPos.Y, startPos.Z + lonOff.Y);
                    Vector3 pTrig = new(snappedTriggerPos.X + lonOff.X, snappedTriggerPos.Y, snappedTriggerPos.Z + lonOff.Y);
                    if (!scene.Collision.RaycastDown(pStart.X, startPos.Y + 0.65f, pStart.Z, 1.35f, out RaycastHit lonFloor, walkableOnly: true) ||
                        !SimulateSingleAttempt(scene, graph, a, b, kind, mode, new Vector3(pStart.X, lonFloor.Point.Y, pStart.Z), pTrig, dirXZ, heading, sim, options, out _, out _, out _, out bool lonRim, out _, out _, arc: null, out _, standDuringStartup))
                    {
                        timingFails++;
                    }
                    else if (lonRim)
                    {
                        pertRims++;
                    }
                }

                if (timingFails >= 2)
                    return null;

                // Downhill-slope DropOff horizontal-speed loss guard
                if (actualLiftoffPos != default &&
                    climbDy < -4.0f &&
                    (startPos.Y - actualLiftoffPos.Y > 0.16f || snappedTriggerPos.Y - actualLiftoffPos.Y > 0.10f))
                {
                    if (!SimulateSingleAttempt(scene, graph, a, b, kind, mode, startPos, snappedTriggerPos, dirXZ, heading, sim, options, out _, out _, out _, out bool slopeRim, out _, out _, arc: null, out _, standDuringStartup, triggerDistOffset: 0f, initialCruiseFraction: 0.80f))
                    {
                        timingFails += 2;
                        if (mFront < 0.60f)
                            return null;
                    }
                    else if (slopeRim)
                    {
                        pertRims++;
                    }
                }
            }
        }

        bool requiresPrecisionAlign = lateralFails > 0 || timingFails > 0 || isPartialRamp;
        if (nominalRimCatch && !benignRimCatch && (lateralFails > 0 || timingFails >= 2))
            return null;

        bool benignDropClean = benignDropRim && lateralFails == 0 && timingFails == 0;
        if (benignDropClean)
            footRimAdd = 0f;
        float pertRimWeight = benignDropClean ? 0f : (benignDropRim ? 0.01f : 0.04f);
        float pertAdd = lateralFails * 0.45f + timingFails * 0.20f + pertRims * pertRimWeight;
        if (!potentiallySupportsRolling || requiresPrecisionAlign)
        {
            var (_, earlyStandAutoCost, _) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
                mode, vLiftoff, runwayLen, estFlightTime, mFront, mBack, mLat,
                standPhysicalSeconds, supportsRolling: false,
                isDropOff: kind == JumpEdgeKind.DropOff, options.Profile,
                estimatedRecoverySeconds: estRecoverySec);
            if (earlyStandAutoCost + footRimAdd + pertAdd + modePenalty >= maxAcceptableCost)
                return null;
        }
        else if (lbAutoCost + footRimAdd + pertAdd + modePenalty >= maxAcceptableCost)
        {
            return null;
        }

        // Rolling-Entry verification (1.00x center -> +-0.065y lateral -> conditional 0.92x climb)
        bool supportsRolling = false;
        float rollingTotalSeconds = float.PositiveInfinity;
        if (!requiresPrecisionAlign &&
            !standDuringStartup &&
            mode is SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore &&
            kind is JumpEdgeKind.Jump or JumpEdgeKind.DropOff)
        {
            float distStartToLipXZ = Vector2.Distance(new(startPos.X, startPos.Z), new(a.Position.X, a.Position.Z));
            Vector3 rollStartPos;
            bool rollStartOk;
            bool usedStartAsRoll = false;
            if ((kind == JumpEdgeKind.DropOff && distStartToLipXZ >= 0.35f) ||
                (kind == JumpEdgeKind.Jump && runwayLen >= 0.30f))
            {
                rollStartPos = startPos;
                rollStartOk = true;
                usedStartAsRoll = true;
            }
            else
            {
                Vector2 rollStartXZ = new(snappedTriggerPos.X - dirXZ.X * 0.30f, snappedTriggerPos.Z - dirXZ.Y * 0.30f);
                rollStartOk = TraceWalkableRunway(scene, graph, a, snappedTriggerPos, rollStartXZ, sim, out rollStartPos);
                if (rollStartOk && Vector2.Distance(new(rollStartPos.X, rollStartPos.Z), new(startPos.X, startPos.Z)) <= 0.01f)
                {
                    Vector2 rollApproachXZ = new(startPos.X - dirXZ.X * 0.35f, startPos.Z - dirXZ.Y * 0.35f);
                    rollStartOk = TraceWalkableRunway(scene, graph, a, startPos, rollApproachXZ, sim, out _);
                }
            }

            if (rollStartOk &&
                SimulateSingleAttempt(scene, graph, a, b, kind, mode, rollStartPos, snappedTriggerPos, dirXZ, heading, sim, options, out _, out _, out float rollElapsed100, out bool rollRim100, out _, out _, arc: null, out _, standDuringStartup: false, triggerDistOffset: 0f, initialCruiseFraction: 1.00f) &&
                (!rollRim100 || benignRimCatch))
            {
                bool rollLateralOk = true;
                for (int side = -1; side <= 1 && rollLateralOk; side += 2)
                {
                    Vector2 latOff = perpXZ * (0.065f * side);
                    Vector3 pRollStart = new(rollStartPos.X + latOff.X, rollStartPos.Y, rollStartPos.Z + latOff.Y);
                    Vector3 pRollTrig = new(snappedTriggerPos.X + latOff.X, snappedTriggerPos.Y, snappedTriggerPos.Z + latOff.Y);
                    if (!scene.Collision.RaycastDown(pRollStart.X, rollStartPos.Y + 0.65f, pRollStart.Z, 1.35f, out RaycastHit rollLatFloor, walkableOnly: true) ||
                        !SimulateSingleAttempt(scene, graph, a, b, kind, mode, new Vector3(pRollStart.X, rollLatFloor.Point.Y, pRollStart.Z), pRollTrig, dirXZ, heading, sim, options, out _, out _, out _, out bool rollLatRim, out _, out _, arc: null, out _, standDuringStartup: false, triggerDistOffset: 0f, initialCruiseFraction: 1.00f) ||
                        (rollLatRim && !benignRimCatch))
                    {
                        rollLateralOk = false;
                    }
                }

                bool roll92Ok = rollLateralOk &&
                                (climbDy <= 0.35f ||
                                 (SimulateSingleAttempt(scene, graph, a, b, kind, mode, rollStartPos, snappedTriggerPos, dirXZ, heading, sim, options, out _, out _, out _, out bool rollRim92, out _, out _, arc: null, out _, standDuringStartup: false, triggerDistOffset: 0f, initialCruiseFraction: 0.92f) &&
                                  (!rollRim92 || benignRimCatch)));

                if (roll92Ok)
                {
                    supportsRolling = true;
                    float nodeToRollStart;
                    if (usedStartAsRoll || Vector3.DistanceSquared(rollStartPos, startPos) <= 1e-4f)
                    {
                        nodeToRollStart = walkApproachTime;
                    }
                    else
                    {
                        float rollSpd = CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile);
                        nodeToRollStart = Vector3.Distance(graph.Nodes[fromNodeId].Position, rollStartPos) / MathF.Max(1.0f, rollSpd);
                    }
                    rollingTotalSeconds = nodeToRollStart + rollElapsed100;
                }
            }
        }

        float physicalSeconds = supportsRolling ? MathF.Min(standPhysicalSeconds, rollingTotalSeconds) : standPhysicalSeconds;

        var (pFail, baseAutoCost, baseGuideCost) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            mode,
            vLiftoff,
            runwayLen,
            estFlightTime,
            mFront,
            mBack,
            mLat,
            physicalSeconds,
            supportsRolling,
            kind == JumpEdgeKind.DropOff,
            options.Profile,
            estimatedRecoverySeconds: estRecoverySec);

        float runningCost = baseAutoCost + footRimAdd + pertAdd + modePenalty;
        float guideCost = baseGuideCost + footRimAdd + pertAdd + modePenalty;
        if (runningCost >= maxAcceptableCost)
            return null;

        Vector3 finalLipOrigin = (kind == JumpEdgeKind.Jump && actualLiftoffPos != default)
            ? actualLiftoffPos
            : (lipOrigin ?? snappedTriggerPos);

        // Reconcile analytical point-mass flight time with actual simulated horizontal travel from finalLipOrigin
        // so high-climb foot-rim catches (e.g. Sylphstep 3-2 Leg 2 -> 9 seg[5]) satisfy vLiftoff * FlightTimeNom >= TargetLandDistXZ.
        if (kind == JumpEdgeKind.Jump && actualLiftoffPos != default && vLiftoff > 0.25f)
        {
            float simHorizontalDist = Vector2.Distance(
                new Vector2(finalLipOrigin.X, finalLipOrigin.Z),
                new Vector2(landedPos.X, landedPos.Z));
            float simFlightTime = simHorizontalDist / vLiftoff;
            if (simFlightTime > estFlightTime)
                estFlightTime = simFlightTime;
        }

        // Shift analytical chord speed bounds to finalLipOrigin and strictly enforce Min <= Target <= Max
        // (prevents Nym 2-3 tSpd=5.00 < minS=5.76 contract inversion when partial-ramp liftoff differs from pre-sim lipOrigin!).
        float lipAdvanceShift = lipOrigin.HasValue
            ? Vector2.Dot(new Vector2(finalLipOrigin.X - lipOrigin.Value.X, finalLipOrigin.Z - lipOrigin.Value.Z), dirXZ)
            : 0f;
        float flightDenom = MathF.Max(0.15f, estFlightTime);
        float modeMaxCap = CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile);

        float rawMinSpeed = envMinSpeed > 0f
            ? MathF.Max(0f, envMinSpeed - lipAdvanceShift / flightDenom)
            : MathF.Max(0f, vLiftoff - mFront / flightDenom);
        float rawMaxSpeed = envMaxSpeed > 0f
            ? MathF.Min(modeMaxCap, MathF.Max(0.15f, envMaxSpeed - lipAdvanceShift / flightDenom))
            : MathF.Min(modeMaxCap, vLiftoff + mBack / flightDenom);

        if (supportsRolling)
        {
            rawMaxSpeed = modeMaxCap;
        }
        else if (!sawObstacleOrNearMiss && mBack > 0.20f)
        {
            float marginBackedMax = MathF.Min(modeMaxCap, vLiftoff + ((mBack - 0.16f) * 0.80f) / flightDenom);
            rawMaxSpeed = MathF.Max(rawMaxSpeed, marginBackedMax);
        }

        float effMinSpeed = mode == SpeedMode.Stand ? 0f : MathF.Min(rawMinSpeed, vLiftoff);
        float effMaxSpeed = mode == SpeedMode.Stand ? 0f : MathF.Max(MathF.Max(effMinSpeed, rawMaxSpeed), vLiftoff);

        return new JumpEdge
        {
            FromNodeId = fromNodeId,
            ToNodeId = landedNodeId,
            Kind = kind,
            Speed = mode,
            RunwayStart = startPos,
            TakeoffPoint = snappedTriggerPos,
            LandingPoint = landedPos,
            HeadingRad = heading,
            Cost = runningCost,
            ArcPoints = new List<Vector3>(arc),
            StandDuringStartup = standDuringStartup,
            SupportsRolling = supportsRolling,
            RequiresPrecisionAlign = requiresPrecisionAlign,
            PhysicalSeconds = physicalSeconds,
            GuideCost = guideCost,
            FailureProbability = pFail,
            TargetLiftoffSpeed = vLiftoff,
            MinLiftoffSpeed = effMinSpeed,
            MaxLiftoffSpeed = effMaxSpeed,
            FlightTimeNom = estFlightTime,
            LandMarginFront = mFront,
            LandMarginBack = mBack,
            SafeLateralHalfWidth = mLat,
            LipOrigin = finalLipOrigin
        };
    }

    /// <summary>
    /// Cruise-Speed-First rolling maneuver validator: simulates directly at full rolling cruise speed
    /// (initialCruiseFraction = 1.00f) with setback takeoff trigger and rolling perturbation checks
    /// (+-lateral shift, +-1-tick trigger jitter, optional 0.92f climb dip, downhill DropOff 0.80f probe).
    /// Eliminates v=0 stationary-start bias so players maintain continuous cruise speed through jumps.
    /// </summary>
    private static JumpEdge? ValidateCruiseRollingManeuver(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        JumpEdgeKind kind,
        SpeedMode mode,
        Vector3 runwayStart,
        Vector3 takeoffTriggerPos,
        Vector2 dirXZ,
        float heading,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        float maxAcceptableCost = float.PositiveInfinity,
        List<Vector3>? scratchArc = null,
        Vector3? lipOrigin = null,
        float envMinSpeed = 0f,
        float envMaxSpeed = 0f,
        float envFlightTime = 0f)
    {
        if (mode is not (SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore) ||
            kind is not (JumpEdgeKind.Jump or JumpEdgeKind.DropOff))
        {
            return null;
        }

        if (!scene.Collision.RaycastDown(runwayStart.X, MathF.Max(a.Position.Y, runwayStart.Y) + 0.75f, runwayStart.Z, 1.55f, out RaycastHit startFloor, walkableOnly: true))
            return null;

        Vector3 startPos = new(runwayStart.X, startFloor.Point.Y, runwayStart.Z);
        Vector3 snappedTriggerPos = takeoffTriggerPos;
        if (scene.Collision.RaycastDown(takeoffTriggerPos.X, MathF.Max(a.Position.Y, takeoffTriggerPos.Y) + 0.75f, takeoffTriggerPos.Z, 1.55f, out RaycastHit trigFloor, walkableOnly: true))
            snappedTriggerPos = new Vector3(takeoffTriggerPos.X, trigFloor.Point.Y, takeoffTriggerPos.Z);

        float runwayLen = Vector2.Distance(new(startPos.X, startPos.Z), new(snappedTriggerPos.X, snappedTriggerPos.Z));
        float runwayDy = snappedTriggerPos.Y - startPos.Y;
        float maxSlopeDy = MathF.Max(0.28f, runwayLen * MathF.Tan(FfxivPhysicsConstants.MaxWalkableSlopeRad) + 0.12f);
        if (MathF.Abs(runwayDy) > maxSlopeDy)
            return null;
        if (runwayLen < 0.75f && runwayDy < -0.25f)
            return null;

        List<Vector3> arc = scratchArc ?? new List<Vector3>(32);
        arc.Clear();
        arc.Add(startPos);

        if (!SimulateSingleAttempt(
                scene, graph, a, b, kind, mode, startPos, snappedTriggerPos, dirXZ, heading,
                sim, options, out Vector3 landedPos, out int landedNodeId, out float rollElapsed100,
                out bool nominalRimCatch, out float actualLiftoffSpeed, out Vector3 actualLiftoffPos,
                arc, out bool sawObstacleOrNearMiss, standDuringStartup: false, triggerDistOffset: 0f,
                initialCruiseFraction: 1.00f))
        {
            return null;
        }

        arc.Add(landedPos);

        int fromNodeId = a.Id;
        int rwNode = graph.FindNearestNode(startPos, maxRadiusXZ: 0.60f, maxDeltaY: 0.48f, requiredPlatformId: a.PlatformId, excludeGoal: true);
        if (rwNode >= 0)
            fromNodeId = rwNode;

        float modeSpd = CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile);
        float walkApproachTime = Vector3.Distance(graph.Nodes[fromNodeId].Position, startPos) / MathF.Max(1.0f, modeSpd);
        float physicalSeconds = rollElapsed100 + walkApproachTime;
        float climbDy = b.Position.Y - startPos.Y;

        ContinuousJumpRiskModel.MeasureLandingMargins(
            scene.Collision, graph, landedPos, dirXZ, b.PlatformId,
            out float mFront, out float mBack, out float mLat);

        bool benignDropRim = kind == JumpEdgeKind.DropOff && mFront >= 0.40f && mBack >= 0.40f && mLat >= 0.40f;
        bool benignRimCatch = climbDy >= 0.95f || benignDropRim;
        if (nominalRimCatch && !benignRimCatch)
            return null;

        float footRimAdd = nominalRimCatch ? (benignDropRim ? 0.04f : 0.08f) : 0f;
        float estRecoverySec = ContinuousJumpRiskModel.EstimateFallRecoverySeconds(
            scene, graph, a, b, lipOrigin ?? snappedTriggerPos, landedPos);
        float estFlightTime = envFlightTime > 0.05f
            ? envFlightTime
            : (FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(
                   kind == JumpEdgeKind.DropOff
                       ? landedPos.Y - startPos.Y
                       : MathF.Min(landedPos.Y - startPos.Y, FfxivPhysicsConstants.JumpMaxHeight - 0.015f),
                   kind == JumpEdgeKind.DropOff ? 0f : FfxivPhysicsConstants.JumpInitialVelocity) ?? MathF.Max(0.20f, rollElapsed100 * 0.7f));

        float vLiftoff = actualLiftoffSpeed > 0.01f ? actualLiftoffSpeed : modeSpd;

        var (pFail, baseAutoCost, baseGuideCost) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            mode, vLiftoff, runwayLen, estFlightTime, mFront, mBack, mLat,
            physicalSeconds, supportsRolling: true,
            isDropOff: kind == JumpEdgeKind.DropOff, options.Profile,
            estimatedRecoverySeconds: estRecoverySec);

        float runningCost = baseAutoCost + footRimAdd;
        float guideCost = baseGuideCost + footRimAdd;
        if (runningCost >= maxAcceptableCost || pFail > ContinuousJumpRiskModel.AutoPilotMaxFailureProb)
            return null;

        // Rolling-native perturbation checks (all at cruise speed):
        bool isTightGeometry = a.IsNarrowBeam || b.IsNarrowBeam ||
                               (graph.PlatformNodes.TryGetValue(a.PlatformId, out var platNodesA) && platNodesA.Count <= 35) ||
                               (graph.PlatformNodes.TryGetValue(b.PlatformId, out var platNodesB) && platNodesB.Count <= 35);
        float latMargin = isTightGeometry ? 0.055f : 0.080f;
        Vector2 perpXZ = new(-dirXZ.Y, dirXZ.X);
        int pertRims = 0;

        for (int side = -1; side <= 1; side += 2)
        {
            Vector2 latOff = perpXZ * (latMargin * side);
            Vector3 pStart = new(startPos.X + latOff.X, startPos.Y, startPos.Z + latOff.Y);
            Vector3 pTrig = new(snappedTriggerPos.X + latOff.X, snappedTriggerPos.Y, snappedTriggerPos.Z + latOff.Y);
            if (!scene.Collision.RaycastDown(pStart.X, startPos.Y + 0.65f, pStart.Z, 1.35f, out RaycastHit latFloor, walkableOnly: true) ||
                !SimulateSingleAttempt(scene, graph, a, b, kind, mode, new Vector3(pStart.X, latFloor.Point.Y, pStart.Z), pTrig, dirXZ, heading, sim, options, out _, out _, out _, out bool latRim, out _, out _, arc: null, out _, standDuringStartup: false, triggerDistOffset: 0f, initialCruiseFraction: 1.00f) ||
                (latRim && !benignRimCatch))
            {
                return null;
            }
            if (latRim)
                pertRims++;
        }

        if (kind == JumpEdgeKind.Jump)
        {
            float tickDist = MathF.Max(0.035f, modeSpd * SimDt);
            ReadOnlySpan<float> trigJitters = [tickDist, -tickDist];
            for (int tj = 0; tj < trigJitters.Length; tj++)
            {
                if (!SimulateSingleAttempt(scene, graph, a, b, kind, mode, startPos, snappedTriggerPos, dirXZ, heading, sim, options, out _, out _, out _, out bool timRim, out _, out _, arc: null, out _, standDuringStartup: false, triggerDistOffset: trigJitters[tj], initialCruiseFraction: 1.00f) ||
                    (timRim && !benignRimCatch))
                {
                    return null;
                }
                if (timRim)
                    pertRims++;
            }

            if (climbDy > 0.35f || mFront < 0.35f)
            {
                if (!SimulateSingleAttempt(scene, graph, a, b, kind, mode, startPos, snappedTriggerPos, dirXZ, heading, sim, options, out _, out _, out _, out bool dipRim, out _, out _, arc: null, out _, standDuringStartup: false, triggerDistOffset: 0f, initialCruiseFraction: 0.92f) ||
                    (dipRim && !benignRimCatch))
                {
                    return null;
                }
                if (dipRim)
                    pertRims++;
            }
        }
        else if (kind == JumpEdgeKind.DropOff)
        {
            ReadOnlySpan<float> lonJitters = [0.06f, -0.06f];
            for (int lj = 0; lj < lonJitters.Length; lj++)
            {
                Vector2 lonOff = dirXZ * lonJitters[lj];
                Vector3 pStart = new(startPos.X + lonOff.X, startPos.Y, startPos.Z + lonOff.Y);
                Vector3 pTrig = new(snappedTriggerPos.X + lonOff.X, snappedTriggerPos.Y, snappedTriggerPos.Z + lonOff.Y);
                if (!scene.Collision.RaycastDown(pStart.X, startPos.Y + 0.65f, pStart.Z, 1.35f, out RaycastHit lonFloor, walkableOnly: true) ||
                    !SimulateSingleAttempt(scene, graph, a, b, kind, mode, new Vector3(pStart.X, lonFloor.Point.Y, pStart.Z), pTrig, dirXZ, heading, sim, options, out _, out _, out _, out bool lonRim, out _, out _, arc: null, out _, standDuringStartup: false, triggerDistOffset: 0f, initialCruiseFraction: 1.00f) ||
                    (lonRim && !benignRimCatch))
                {
                    return null;
                }
                if (lonRim)
                    pertRims++;
            }

            if (actualLiftoffPos != default &&
                climbDy < -4.0f &&
                (startPos.Y - actualLiftoffPos.Y > 0.16f || snappedTriggerPos.Y - actualLiftoffPos.Y > 0.10f))
            {
                if (!SimulateSingleAttempt(scene, graph, a, b, kind, mode, startPos, snappedTriggerPos, dirXZ, heading, sim, options, out _, out _, out _, out bool slopeRim, out _, out _, arc: null, out _, standDuringStartup: false, triggerDistOffset: 0f, initialCruiseFraction: 0.80f))
                {
                    if (mFront < 0.60f)
                        return null;
                }
                else if (slopeRim)
                {
                    pertRims++;
                }
            }
        }

        // Dual-Start Safety Verification: ensure a player entering from rest (v = 0, e.g. after a sharp turn,
        // landing settle, or trophy dwell) can ALSO safely execute this maneuver from RunwayStart!
        if (!SimulateSingleAttempt(
                scene, graph, a, b, kind, mode, startPos, snappedTriggerPos, dirXZ, heading,
                sim, options, out _, out _, out _, out bool standRim, out _, out _, arc: null, out _,
                standDuringStartup: false, triggerDistOffset: 0f, initialCruiseFraction: 0.0f) ||
            (standRim && !benignRimCatch))
        {
            return null;
        }
        if (standRim)
            pertRims++;

        float pertRimWeight = (benignDropRim ? 0.01f : 0.04f);
        float pertAdd = pertRims * pertRimWeight;
        runningCost += pertAdd;
        guideCost += pertAdd;
        if (runningCost >= maxAcceptableCost)
            return null;

        Vector3 finalLipOrigin = (kind == JumpEdgeKind.Jump && actualLiftoffPos != default)
            ? actualLiftoffPos
            : (lipOrigin ?? snappedTriggerPos);

        if (kind == JumpEdgeKind.Jump && actualLiftoffPos != default && vLiftoff > 0.25f)
        {
            float simHorizontalDist = Vector2.Distance(
                new Vector2(finalLipOrigin.X, finalLipOrigin.Z),
                new Vector2(landedPos.X, landedPos.Z));
            float simFlightTime = simHorizontalDist / vLiftoff;
            if (simFlightTime > estFlightTime)
                estFlightTime = simFlightTime;
        }

        float lipAdvanceShift = lipOrigin.HasValue
            ? Vector2.Dot(new Vector2(finalLipOrigin.X - lipOrigin.Value.X, finalLipOrigin.Z - lipOrigin.Value.Z), dirXZ)
            : 0f;
        float flightDenom = MathF.Max(0.15f, estFlightTime);

        float rawMinSpeed = envMinSpeed > 0f
            ? MathF.Max(0f, envMinSpeed - lipAdvanceShift / flightDenom)
            : MathF.Max(0f, vLiftoff - mFront / flightDenom);
        float chordMaxSpeed = envMaxSpeed > 0f
            ? MathF.Max(0.15f, envMaxSpeed - lipAdvanceShift / flightDenom)
            : vLiftoff + mBack / flightDenom;

        // Preserve true Sprint-capable upper speed envelope when the landing pad genuinely accepts 7.80 y/s!
        float upperCap = (mode == SpeedMode.Jog && !sawObstacleOrNearMiss && mBack >= 0.35f)
            ? FfxivPhysicsConstants.SprintSpeed
            : modeSpd;
        float rawMaxSpeed = MathF.Min(upperCap, MathF.Max(modeSpd, chordMaxSpeed));
        float effMinSpeed = MathF.Min(rawMinSpeed, vLiftoff);
        float effMaxSpeed = MathF.Max(MathF.Max(effMinSpeed, rawMaxSpeed), vLiftoff);

        return new JumpEdge
        {
            FromNodeId = fromNodeId,
            ToNodeId = landedNodeId,
            Kind = kind,
            Speed = mode,
            RunwayStart = startPos,
            TakeoffPoint = snappedTriggerPos,
            LandingPoint = landedPos,
            HeadingRad = heading,
            Cost = runningCost,
            ArcPoints = new List<Vector3>(arc),
            StandDuringStartup = false,
            SupportsRolling = true,
            RequiresPrecisionAlign = false,
            PhysicalSeconds = physicalSeconds,
            GuideCost = guideCost,
            FailureProbability = pFail,
            TargetLiftoffSpeed = vLiftoff,
            MinLiftoffSpeed = effMinSpeed,
            MaxLiftoffSpeed = effMaxSpeed,
            FlightTimeNom = estFlightTime,
            LandMarginFront = mFront,
            LandMarginBack = mBack,
            SafeLateralHalfWidth = mLat,
            LipOrigin = finalLipOrigin
        };
    }

    /// <summary>
    /// Fast O(1) zero-loss asymmetric ballistic envelope + 7-point 2D foot-rim floor &amp; head-on wall pre-filter
    /// executed right before 60Hz SimulateSingleAttempt. Verified across all 16,009 physics-baked jumps of all 27
    /// course variants with 0.0000% false rejections while pruning ~75-tick (-3.0y) abyss misses and head-on walls.
    /// </summary>
    private static bool PassCoarseBallisticPreFilter(
        CourseScene scene,
        WalkNode b,
        JumpEdgeKind kind,
        SpeedMode mode,
        Vector3 startPos,
        Vector3 triggerPos,
        Vector2 dirXZ,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        bool standDuringStartup,
        out bool hitObstacle)
    {
        hitObstacle = false;
        if (kind != JumpEdgeKind.Jump || mode is SpeedMode.Stand or SpeedMode.Moonspore || b.IsGoalZone)
            return true;

        float vCruise = CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile);
        float accel = sim.GetGroundAcceleration(mode);
        float runwayAlong = MathF.Max(0f, Vector2.Dot(
            new Vector2(triggerPos.X - startPos.X, triggerPos.Z - startPos.Z),
            dirXZ));

        float vAtTrigger = standDuringStartup
            ? 0f
            : (accel > 0f ? MathF.Min(vCruise, MathF.Sqrt(2f * accel * runwayAlong)) : vCruise);

        // CharacterPhysicsSimulator accelerates on the PressJump tick itself + JumpStartupDelay (66.4ms)
        float startupDur = standDuringStartup ? SimDt : (FfxivPhysicsConstants.JumpStartupDelay + SimDt);
        float estVLiftoff = accel > 0f
            ? MathF.Min(vCruise, vAtTrigger + accel * startupDur)
            : vCruise;
        float startupAdv = standDuringStartup
            ? estVLiftoff * SimDt
            : (accel > 0f
                ? ContinuousJumpRiskModel.IntegrateAccelDistance(vAtTrigger, vCruise, accel, startupDur)
                : vCruise * FfxivPhysicsConstants.JumpStartupDelay);

        // Anchor directly from snapped triggerPos so lateral runway offsets never introduce projection drift
        Vector3 estLip = new(
            triggerPos.X + dirXZ.X * startupAdv,
            triggerPos.Y,
            triggerPos.Z + dirXZ.Y * startupAdv);

        float dy = b.Position.Y - estLip.Y;
        // Deep recovery drops (dy < -5.5y) enter terminal fall velocity clamping (-30 y/s); never pre-reject analytically
        if (dy < -5.5f)
            return true;

        float clampedDy = MathF.Min(dy, FfxivPhysicsConstants.JumpMaxHeight - 0.005f);
        float? tSurfOpt = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(clampedDy);
        float? tRimOpt = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(
            dy > 1.05f ? MathF.Max(0.75f, dy - 0.34f) : clampedDy);
        if (!tSurfOpt.HasValue || !tRimOpt.HasValue || tRimOpt.Value <= 0.05f)
            return true;

        float tSurf = tSurfOpt.Value;
        float tRim = tRimOpt.Value;
        Vector2 toB = new(b.Position.X - estLip.X, b.Position.Z - estLip.Z);
        float bAlong = Vector2.Dot(toB, dirXZ);
        float bLat = MathF.Abs(-toB.X * dirXZ.Y + toB.Y * dirXZ.X);

        float minReach = estVLiftoff * MathF.Min(tSurf, tRim);
        float maxReach = estVLiftoff * MathF.Max(tSurf, tRim);
        float undershoot = bAlong - maxReach;
        float overshoot = minReach - bAlong;

        // SimulateSingleAttempt (L3295) hard-rejects errTargetXZ > 3.0f; asymmetric bounds preserve backstop wall catches
        if (undershoot > 3.35f || bLat > 3.35f)
            return false;
        if (overshoot > 3.65f && bAlong > 1.15f)
            return false;

        // Asymmetric undershoot floor scan: static geometry can never add forward kinetic energy across empty space.
        // 7-point 2D foot-rim neighborhood (+-0.25y, +-0.55y longitudinal + +-0.20y lateral) eliminates grazing loss
        // while short-circuiting in 1 raycast whenever walkable floor exists at center estLandXZ.
        if (undershoot > 0.98f)
        {
            Vector2 estLandXZ = new(estLip.X + dirXZ.X * maxReach, estLip.Z + dirXZ.Y * maxReach);
            Vector2 perpXZ = new(-dirXZ.Y, dirXZ.X);
            float probeTop = MathF.Max(estLip.Y, b.Position.Y) + 1.35f;
            float probeLen = MathF.Abs(dy) + 2.85f;
            bool anyFloor =
                scene.Collision.RaycastDown(estLandXZ.X, probeTop, estLandXZ.Y, probeLen, out _, walkableOnly: true) ||
                scene.Collision.RaycastDown(estLandXZ.X - dirXZ.X * 0.55f, probeTop, estLandXZ.Y - dirXZ.Y * 0.55f, probeLen, out _, walkableOnly: true) ||
                scene.Collision.RaycastDown(estLandXZ.X + dirXZ.X * 0.55f, probeTop, estLandXZ.Y + dirXZ.Y * 0.55f, probeLen, out _, walkableOnly: true) ||
                scene.Collision.RaycastDown(estLandXZ.X - dirXZ.X * 0.25f, probeTop, estLandXZ.Y - dirXZ.Y * 0.25f, probeLen, out _, walkableOnly: true) ||
                scene.Collision.RaycastDown(estLandXZ.X + dirXZ.X * 0.25f, probeTop, estLandXZ.Y + dirXZ.Y * 0.25f, probeLen, out _, walkableOnly: true) ||
                scene.Collision.RaycastDown(estLandXZ.X + perpXZ.X * 0.20f, probeTop, estLandXZ.Y + perpXZ.Y * 0.20f, probeLen, out _, walkableOnly: true) ||
                scene.Collision.RaycastDown(estLandXZ.X - perpXZ.X * 0.20f, probeTop, estLandXZ.Y - perpXZ.Y * 0.20f, probeLen, out _, walkableOnly: true);
            if (!anyFloor)
                return false;
        }

        // Conservative 4-sample mid-air head-on blocking wall check (R=0.36 < true 0.50, stops 0.55y before bAlong
        // and requires head-on angle dot < -0.55 so parallel glancing wall-slides and backstop walls are never dropped).
        if (sim.Config.UpperBodyWallRadius > sim.Config.BodyRadius + 1e-3f && tSurf >= 0.24f && bAlong > 1.35f)
        {
            const float conservativeWallRad = 0.36f;
            ReadOnlySpan<float> sampleFracs = [0.28f, 0.46f, 0.64f, 0.76f];
            float minClearHeight = MathF.Max(estLip.Y, b.Position.Y) + FfxivPhysicsConstants.MaxStepHeight + 0.12f;
            for (int i = 0; i < sampleFracs.Length; i++)
            {
                float t = tSurf * sampleFracs[i];
                float dAlong = estVLiftoff * t;
                if (t <= 0.10f || t >= tSurf - 0.09f || dAlong >= bAlong - 0.55f)
                    continue;
                float py = FfxivPhysicsConstants.ComputeAirY(estLip.Y, t, FfxivPhysicsConstants.JumpInitialVelocity);
                Vector3 sampleCenter = new(
                    estLip.X + dirXZ.X * dAlong,
                    py + FfxivPhysicsConstants.UpperBodyWallCenterY,
                    estLip.Z + dirXZ.Y * dAlong);
                if (scene.Collision.CheckSphereOverlap(
                        sampleCenter,
                        conservativeWallRad,
                        out SphereHit wallHit,
                        ignoreFlyThrough: true,
                        walkableOnly: false,
                        unwalkableOnly: true) &&
                    MathF.Abs(wallHit.Normal.Y) < FfxivPhysicsConstants.MinWalkableNormalY &&
                    wallHit.ContactPoint.Y > minClearHeight)
                {
                    Vector2 outXZ = new(sampleCenter.X - wallHit.ContactPoint.X, sampleCenter.Z - wallHit.ContactPoint.Z);
                    float outLen = outXZ.Length();
                    Vector2 normXZ = new(wallHit.Normal.X, wallHit.Normal.Z);
                    float normLen = normXZ.Length();
                    if (outLen > 1e-4f &&
                        normLen > 1e-4f &&
                        Vector2.Dot(dirXZ, outXZ) / outLen < -0.55f)
                    {
                        float nDot = Vector2.Dot(dirXZ, normXZ) / normLen;
                        bool isTwoSided = (wallHit.Flags & ColliderMaterialFlags.TwoSided) != 0;
                        if ((isTwoSided && MathF.Abs(nDot) > 0.55f) || (!isTwoSided && nDot < -0.55f))
                        {
                            hitObstacle = true;
                            return false;
                        }
                    }
                }
            }
        }

        return true;
    }

    private static bool SimulateSingleAttempt(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        JumpEdgeKind kind,
        SpeedMode mode,
        Vector3 startPos,
        Vector3 takeoffTriggerPos,
        Vector2 dirXZ,
        float heading,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        out Vector3 landedPos,
        out int landedNodeId,
        out float elapsed,
        out bool landedViaFootRim,
        out float actualLiftoffSpeed,
        out Vector3 actualLiftoffPos,
        List<Vector3>? arc,
        out bool sawObstacleOrNearMiss,
        bool standDuringStartup = false,
        float triggerDistOffset = 0f,
        float initialCruiseFraction = 0f,
        float simDt = SimDt)
    {
        landedPos = default;
        landedNodeId = -1;
        elapsed = 0f;
        landedViaFootRim = false;
        actualLiftoffSpeed = 0f;
        actualLiftoffPos = default;
        sawObstacleOrNearMiss = false;
        var state = CharacterState.CreateGrounded(startPos, heading);
        if (initialCruiseFraction > 0f && mode != SpeedMode.Stand)
        {
            float initSpd = CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile) * initialCruiseFraction;
            state.Velocity = new Vector3(dirXZ.X * initSpd, 0f, dirXZ.Y * initSpd);
        }

        bool jumpPressed = false;
        bool leftGround = false;
        const float maxSimTime = 3.8f;

        Vector2 triggerVec = new(takeoffTriggerPos.X - startPos.X, takeoffTriggerPos.Z - startPos.Z);
        float triggerDistAlong = MathF.Max(0f, Vector2.Dot(triggerVec, dirXZ) + triggerDistOffset);
        float prevGroundedY = startPos.Y;

        int stepCount = 0;
        while (elapsed < maxSimTime)
        {
            float movedAlong = Vector2.Dot(
                new Vector2(state.Position.X - startPos.X, state.Position.Z - startPos.Z),
                dirXZ);

            bool pressJump = false;
            if (kind == JumpEdgeKind.Jump && !jumpPressed && state.State == JumpState.Grounded)
            {
                if (mode == SpeedMode.Stand || movedAlong >= triggerDistAlong - 0.02f)
                {
                    pressJump = true;
                    jumpPressed = true;
                }
            }

            Vector2 activeDir = (state.State is JumpState.Grounded or JumpState.Startup) ? dirXZ : Vector2.Zero;
            SpeedMode activeSpeed = (kind == JumpEdgeKind.Jump && jumpPressed && mode == SpeedMode.Stand) ? SpeedMode.Stand : mode;
            if (standDuringStartup && kind == JumpEdgeKind.Jump)
            {
                if (pressJump || (state.State == JumpState.Startup && state.StateTimer < FfxivPhysicsConstants.JumpStartupDelay - simDt * 1.1f))
                {
                    activeDir = Vector2.Zero;
                    activeSpeed = SpeedMode.Stand;
                }
                else if (state.State == JumpState.Startup)
                {
                    activeDir = dirXZ;
                    activeSpeed = mode;
                }
            }
            if (state.State == JumpState.Landing)
            {
                activeDir = Vector2.Zero;
                activeSpeed = SpeedMode.Stand;
            }

            sim.Step(ref state, new MoveCommand(activeDir, activeSpeed, pressJump), simDt, scene.Collision);
            elapsed += simDt;
            stepCount++;

            if (state.HitObstacleInAir)
            {
                sawObstacleOrNearMiss = true;
                return false;
            }

            // Guard against shared-rim tie-break masking in SweepSphere (Q1.3): when the upper-body wall sphere
            // (R=0.50 at h=1.011, bottom tangent +0.511y ~ MaxStepHeight) grazes a chest-high platform corner
            // shared by a walkable top triangle and a steep side wall, reject true oncoming wall penetrations
            // while excluding source-takeoff rims (first 0.08s <= TakeoffY + MaxStepHeight) and parallel wall faces.
            if (leftGround &&
                state.AirTime > 0.03f &&
                state.State is JumpState.Ascending or JumpState.Falling &&
                sim.Config.UpperBodyWallRadius > sim.Config.BodyRadius + 1e-3f)
            {
                Vector2 airVelXZ = new(state.Velocity.X, state.Velocity.Z);
                float airSpdSq = airVelXZ.LengthSquared();
                if (airSpdSq > 1e-6f &&
                    scene.Collision.CheckSphereOverlap(
                        state.Position + new Vector3(0f, FfxivPhysicsConstants.UpperBodyWallCenterY, 0f),
                        sim.Config.UpperBodyWallRadius,
                        out SphereHit upperWallHit,
                        ignoreFlyThrough: true,
                        walkableOnly: false,
                        unwalkableOnly: true) &&
                    MathF.Abs(upperWallHit.Normal.Y) < FfxivPhysicsConstants.MinWalkableNormalY)
                {
                    bool isSourceTakeoffRim = state.AirTime <= 0.085f &&
                                              upperWallHit.ContactPoint.Y <= state.TakeoffY + FfxivPhysicsConstants.MaxStepHeight + 0.02f;
                    if (!isSourceTakeoffRim)
                    {
                        Vector2 outXZ = new(
                            upperWallHit.CenterAtImpact.X - upperWallHit.ContactPoint.X,
                            upperWallHit.CenterAtImpact.Z - upperWallHit.ContactPoint.Z);
                        if (outXZ.LengthSquared() < 1e-8f)
                            outXZ = new Vector2(upperWallHit.Normal.X, upperWallHit.Normal.Z);
                        float outLenSq = outXZ.LengthSquared();
                        Vector2 triNormXZ = new(upperWallHit.Normal.X, upperWallHit.Normal.Z);
                        bool oncomingTriFace = (upperWallHit.Flags & ColliderMaterialFlags.TwoSided) != 0 ||
                                               triNormXZ.LengthSquared() < 1e-8f ||
                                               Vector2.Dot(airVelXZ, triNormXZ) < -0.03f * MathF.Sqrt(airSpdSq);
                        if (outLenSq > 1e-8f &&
                            oncomingTriFace &&
                            Vector2.Dot(airVelXZ, outXZ) < -1e-4f * MathF.Sqrt(outLenSq))
                        {
                            sawObstacleOrNearMiss = true;
                            return false;
                        }
                    }
                }
            }

            if (kind == JumpEdgeKind.DropOff && !leftGround && elapsed > 0.55f)
                return false;

            if (kind == JumpEdgeKind.DropOff && !leftGround && state.State == JumpState.Grounded)
            {
                if (prevGroundedY - state.Position.Y > 0.45f || startPos.Y - state.Position.Y > 0.65f)
                    return false;
                prevGroundedY = state.Position.Y;
            }

            if (arc != null && stepCount % 2 == 0)
                arc.Add(state.Position);

            if (!leftGround && state.State is JumpState.Ascending or JumpState.Falling)
            {
                leftGround = true;
                actualLiftoffSpeed = MathF.Sqrt(state.Velocity.X * state.Velocity.X + state.Velocity.Z * state.Velocity.Z);
                actualLiftoffPos = new Vector3(
                    state.Position.X - state.Velocity.X * state.AirTime,
                    state.TakeoffY,
                    state.Position.Z - state.Velocity.Z * state.AirTime);
            }

            if (kind == JumpEdgeKind.Jump &&
                leftGround &&
                state.State == JumpState.Falling &&
                b.Position.Y < startPos.Y - 1.15f &&
                state.Position.Y > b.Position.Y + 1.15f)
            {
                Vector3 liftoffRef = actualLiftoffPos != default ? actualLiftoffPos : takeoffTriggerPos;
                float alongFromLiftoff = Vector2.Dot(
                    new Vector2(state.Position.X - liftoffRef.X, state.Position.Z - liftoffRef.Z),
                    dirXZ);
                if ((alongFromLiftoff >= 0.22f || state.Position.Y < startPos.Y - 0.35f) &&
                    IsCaughtByUpperPlatformHavokSupport(scene, b.Position, state.Position))
                {
                    sawObstacleOrNearMiss = true;
                    return false;
                }
            }

            // Prevent premature entry into Goal cylinder during intermediate jumps
            if (!b.IsGoalZone && scene.Goal.ContainsPoint(state.Position, extraRadius: 0.15f))
                return false;

            // If we're doing a Jump and fell off the ledge BEFORE Startup finished (missed takeoff!)
            if (kind == JumpEdgeKind.Jump && state.State == JumpState.Falling && state.InitialVerticalVelocity <= 0f)
            {
                sawObstacleOrNearMiss = true;
                return false;
            }

            if (leftGround && state.State == JumpState.Grounded)
            {
                float longMiss = MathF.Abs(Vector2.Dot(new Vector2(state.Position.X - b.Position.X, state.Position.Z - b.Position.Z), dirXZ));
                // Confirm landed cleanly on target platform (including inland landings beyond front-edge anchor)
                int landedNode = graph.FindNearestNode(
                    state.Position,
                    maxRadiusXZ: 0.65f,
                    maxDeltaY: 0.45f,
                    requiredPlatformId: b.PlatformId);
                if (landedNode < 0 &&
                    kind == JumpEdgeKind.Jump &&
                    initialCruiseFraction >= 0.90f &&
                    !state.LandedViaFootRim &&
                    !b.IsNarrowBeam &&
                    !b.IsGoalZone)
                {
                    float expandedRadiusXZ = options.LandingToleranceXZ + 0.35f;
                    int candidateNode = graph.FindNearestNode(
                        state.Position,
                        maxRadiusXZ: expandedRadiusXZ,
                        maxDeltaY: 0.45f,
                        requiredPlatformId: b.PlatformId);
                    if (candidateNode >= 0 &&
                        candidateNode != a.Id &&
                        graph.Nodes[candidateNode].PlatformId == b.PlatformId &&
                        !graph.Nodes[candidateNode].IsNarrowBeam &&
                        HasSafeRollingLandingMargin(scene, graph, state.Position, dirXZ, b.PlatformId))
                    {
                        landedNode = candidateNode;
                    }
                }
                if (landedNode < 0)
                {
                    if (longMiss <= 1.25f)
                        sawObstacleOrNearMiss = true;
                    return false;
                }

                float errTargetXZ = MathF.Sqrt(
                    (state.Position.X - b.Position.X) * (state.Position.X - b.Position.X) +
                    (state.Position.Z - b.Position.Z) * (state.Position.Z - b.Position.Z));
                float errLandNodeY = MathF.Abs(state.Position.Y - graph.Nodes[landedNode].Position.Y);

                if (errLandNodeY > options.LandingToleranceY || errTargetXZ > 3.0f)
                    return false;

                if (b.IsGoalZone && errTargetXZ > options.LandingToleranceXZ && !scene.Goal.ContainsPoint(state.Position, extraRadius: 0.25f))
                    return false;

                if (landedNode == a.Id)
                    return false;

                float moved3D = Vector3.Distance(startPos, state.Position);
                if (kind == JumpEdgeKind.Jump && mode != SpeedMode.Stand && moved3D < 0.45f && MathF.Abs(state.Position.Y - startPos.Y) < 0.35f)
                    return false;

                Vector3 landedNodePos = graph.Nodes[landedNode].Position;
                float snapXZ = MathF.Sqrt(
                    (state.Position.X - landedNodePos.X) * (state.Position.X - landedNodePos.X) +
                    (state.Position.Z - landedNodePos.Z) * (state.Position.Z - landedNodePos.Z));
                if (snapXZ > 0.08f)
                {
                    if (!scene.Collision.HasLineOfSightCapsule(state.Position, landedNodePos, 0.24f, heightOffset: 0.80f) ||
                        !scene.Collision.HasLineOfSightCapsule(state.Position, landedNodePos, 0.24f, heightOffset: 1.40f))
                    {
                        return false;
                    }
                }

                if (snapXZ > 0.20f)
                {
                    Vector3 mid = 0.5f * (state.Position + landedNodePos);
                    float probeTop = MathF.Max(state.Position.Y, landedNodePos.Y) + 0.50f;
                    if (!scene.Collision.RaycastDown(mid.X, probeTop, mid.Z, 1.05f, out RaycastHit midHit, walkableOnly: false) ||
                        !midHit.IsWalkable ||
                        MathF.Abs(midHit.Point.Y - mid.Y) > 0.35f)
                    {
                        return false;
                    }
                }

                landedPos = state.Position;
                landedNodeId = landedNode;
                landedViaFootRim = state.LandedViaFootRim;
                return true;
            }

            if (state.Position.Y < MathF.Min(a.Position.Y, b.Position.Y) - 3.0f)
            {
                if (!leftGround || MathF.Abs(Vector2.Dot(new Vector2(state.Position.X - b.Position.X, state.Position.Z - b.Position.Z), dirXZ)) <= 1.25f)
                    sawObstacleOrNearMiss = true;
                return false;
            }
        }

        if (!leftGround)
            sawObstacleOrNearMiss = true;
        return false;
    }

    private static bool HasSafeRollingLandingMargin(
        CourseScene scene,
        SurfaceGraph graph,
        Vector3 landedPos,
        Vector2 dirXZ,
        int targetPlatformId)
    {
        if (!scene.Collision.RaycastDown(landedPos.X, landedPos.Y + 0.50f, landedPos.Z, 1.05f, out RaycastHit floorHit, walkableOnly: false) ||
            !floorHit.IsWalkable ||
            MathF.Abs(floorHit.Point.Y - landedPos.Y) > 0.35f)
        {
            return false;
        }

        if (!SurfaceGraphBuilder.HasBodyWallClearance(landedPos, scene.Collision, 0.245f))
            return false;

        ContinuousJumpRiskModel.MeasureLandingMargins(
            scene.Collision, graph, landedPos, dirXZ, targetPlatformId,
            out float rollMFront, out float rollMBack, out float rollMLat);
        return rollMBack >= 0.56f && rollMFront >= 0.48f && rollMLat >= 0.25f;
    }

    private static bool IsCaughtByUpperPlatformHavokSupport(CourseScene scene, Vector3 targetPos, Vector3 samplePos)
    {
        float minUpperY = targetPos.Y + 1.15f;
        float probeTopY = samplePos.Y + 0.50f;
        if (scene.Collision.RaycastDown(samplePos.X, probeTopY, samplePos.Z, 1.02f, out RaycastHit centerHit, walkableOnly: true) &&
            centerHit.Point.Y > minUpperY &&
            samplePos.Y <= centerHit.Point.Y + 0.26f &&
            samplePos.Y >= centerHit.Point.Y - 0.50f)
        {
            return true;
        }

        ReadOnlySpan<float> radii = [0.16f, 0.32f, 0.48f, 0.64f];
        const int dirCount = 16;
        const float step = MathF.Tau / dirCount;
        for (int rIdx = 0; rIdx < radii.Length; rIdx++)
        {
            float r = radii[rIdx];
            for (int d = 0; d < dirCount; d++)
            {
                float ang = d * step;
                float px = samplePos.X + MathF.Cos(ang) * r;
                float pz = samplePos.Z + MathF.Sin(ang) * r;
                if (scene.Collision.RaycastDown(px, probeTopY, pz, 1.02f, out RaycastHit upperHit, walkableOnly: true) &&
                    upperHit.Point.Y > minUpperY &&
                    samplePos.Y <= upperHit.Point.Y + 0.26f &&
                    samplePos.Y >= upperHit.Point.Y - 0.50f)
                {
                    return true;
                }
            }
        }
        return false;
    }
}
