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
    private static JumpEdge? TryCreateBestJumpOrDropEdge(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        List<Vector3>? scratchArc = null,
        float maxAcceptableCost = float.PositiveInfinity,
        bool allowYawSweep = true)
    {
        bool cacheEligible = options.SharedCache != null && options.SharedCache.IsEligibleFixedTerrainPair(scene, a, b);
        if (cacheEligible && options.SharedCache!.TryLookup(scene, graph, a, b, options, maxAcceptableCost, allowYawSweep, out var cachedEdge))
            return cachedEdge;

        var result = TryCreateBestJumpOrDropEdgeCore(
            scene, graph, a, b, sim, options, scratchArc, maxAcceptableCost, allowYawSweep);

        if (cacheEligible)
            options.SharedCache!.StoreResult(scene, graph, a, b, maxAcceptableCost, allowYawSweep, result);

        return result;
    }

    private static JumpEdge? TryCreateBestJumpOrDropEdgeCore(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        List<Vector3>? scratchArc = null,
        float maxAcceptableCost = float.PositiveInfinity,
        bool allowYawSweep = true)
    {
        Vector2 deltaXZ = new(b.Position.X - a.Position.X, b.Position.Z - a.Position.Z);
        float distXZ = deltaXZ.Length();
        Vector2 dirXZ = deltaXZ / distXZ;
        float heading = MathF.Atan2(dirXZ.X, dirXZ.Y);
        float dy = b.Position.Y - a.Position.Y;

        float analyticalDy = MathF.Min(dy, FfxivPhysicsConstants.JumpMaxHeight - 0.015f);
        float? flightTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(
            dy > 1.25f ? MathF.Max(0.80f, dy - 0.28f) : analyticalDy);
        if (!flightTime.HasValue)
            return null;

        bool realistic = sim.Config.GroundAcceleration > 0f;

        // 1. Try DropOff if target is strictly below and within analytical drop reach.
        // Cruise-Speed-First: try full-speed Rolling DropOff at baseMode BEFORE stationary/Walk fallbacks.
        JumpEdge? bestDrop = null;
        if (a.IsBoundary && dy <= -0.65f)
        {
            float? dropTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(dy, initialVy: 0f);
            if (dropTime.HasValue && dropTime.Value > 0f)
            {
                float tDrop = dropTime.Value;
                SpeedMode dropBaseMode = CharacterPhysicsSimulator.GetBaseCruiseSpeedMode(options.Profile);
                float baseDropReach = FfxivPhysicsConstants.GetAirborneHorizontalSpeed(
                    CharacterPhysicsSimulator.GetSpeedValue(dropBaseMode, options.Profile),
                    isDropOff: true) * tDrop + options.LandingToleranceXZ + 1.85f;
                if (realistic && distXZ >= 0.85f && distXZ <= baseDropReach)
                {
                    ReadOnlySpan<float> rollBackDists = [1.05f, 0.88f, 0.72f];
                    for (int rb = 0; rb < rollBackDists.Length; rb++)
                    {
                        Vector2 backXZ = new(a.Position.X - dirXZ.X * rollBackDists[rb], a.Position.Z - dirXZ.Y * rollBackDists[rb]);
                        if (!TraceWalkableRunway(scene, graph, a, a.Position, backXZ, sim, out Vector3 rollDropRw))
                            continue;

                        float dropCutoff = MathF.Min(maxAcceptableCost, bestDrop?.Cost ?? float.PositiveInfinity);
                        var rollDrop = ValidateCruiseRollingManeuver(
                            scene, graph, a, b, JumpEdgeKind.DropOff, dropBaseMode,
                            runwayStart: rollDropRw, takeoffTriggerPos: rollDropRw,
                            dirXZ, heading, sim, options,
                            maxAcceptableCost: dropCutoff, scratchArc: scratchArc,
                            lipOrigin: a.Position, envFlightTime: tDrop);
                        if (rollDrop != null && (bestDrop == null || rollDrop.Cost < bestDrop.Cost))
                        {
                            bestDrop = rollDrop;
                            if (bestDrop.Cost <= tDrop + 1.5f)
                                return bestDrop;
                        }
                    }
                }

                SpeedMode[] dropModes = options.Profile == MovementProfile.Run
                    ? (distXZ < 1.15f ? [SpeedMode.Walk, SpeedMode.Run] : [SpeedMode.Run, SpeedMode.Walk])
                    : (distXZ < 1.15f
                        ? [SpeedMode.Walk, SpeedMode.Jog]
                        : (realistic || dy > -3.5f ? [SpeedMode.Jog, SpeedMode.Walk] : [SpeedMode.Jog, SpeedMode.Run, SpeedMode.Walk]));

                Span<Vector3> dropStarts = stackalloc Vector3[4];
                int dropStartCount = 0;
                if (realistic)
                {
                    Vector2 backFullXZ = new(a.Position.X - dirXZ.X * 1.00f, a.Position.Z - dirXZ.Y * 1.00f);
                    if (TraceWalkableRunway(scene, graph, a, a.Position, backFullXZ, sim, out Vector3 snappedBackFull))
                        dropStarts[dropStartCount++] = snappedBackFull;
                    Vector2 backCruiseXZ = new(a.Position.X - dirXZ.X * 0.68f, a.Position.Z - dirXZ.Y * 0.68f);
                    if (TraceWalkableRunway(scene, graph, a, a.Position, backCruiseXZ, sim, out Vector3 snappedBackCruise))
                        dropStarts[dropStartCount++] = snappedBackCruise;
                }
                Vector2 backDropXZ = new(a.Position.X - dirXZ.X * 0.20f, a.Position.Z - dirXZ.Y * 0.20f);
                if (TraceWalkableRunway(scene, graph, a, a.Position, backDropXZ, sim, out Vector3 snappedBackDrop))
                    dropStarts[dropStartCount++] = snappedBackDrop;
                dropStarts[dropStartCount++] = a.Position;

                foreach (var dMode in dropModes)
                {
                    float maxDropReach = FfxivPhysicsConstants.GetAirborneHorizontalSpeed(
                        CharacterPhysicsSimulator.GetSpeedValue(dMode, options.Profile),
                        isDropOff: true) * tDrop + options.LandingToleranceXZ + 1.85f;
                    if (distXZ > maxDropReach)
                        continue;

                    for (int ds = 0; ds < dropStartCount; ds++)
                    {
                        float dropCutoff = MathF.Min(maxAcceptableCost, bestDrop?.Cost ?? float.PositiveInfinity);
                        var dropEdge = ValidateSimulatedManeuver(
                            scene,
                            graph,
                            a,
                            b,
                            JumpEdgeKind.DropOff,
                            dMode,
                            runwayStart: dropStarts[ds],
                            takeoffTriggerPos: dropStarts[ds],
                            dirXZ,
                            heading,
                            sim,
                            options,
                            maxAcceptableCost: dropCutoff,
                            scratchArc: scratchArc,
                            runwayAlreadyValidated: true);
                        if (dropEdge != null && (bestDrop == null || dropEdge.Cost < bestDrop.Cost))
                        {
                            bestDrop = dropEdge;
                            if (bestDrop.Cost <= tDrop + 1.5f)
                                return bestDrop;
                        }
                    }
                }
            }
        }

        // 2. Try ballistic Jump regimes under normal Patch 7.2+ Jog controls (plus Walk/Stand),
        // falling back to Run/Sprint or small-pillar standing-start jumps only when needed.
        bool isSmallPlatform = a.PlatformId >= 0 &&
                               graph.PlatformNodes.TryGetValue(a.PlatformId, out var aPlatNodes) &&
                               aPlatNodes.Count <= 42;
        float cleanCostCutoff = flightTime.Value + 1.50f;
        float walkReach = CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Walk, options.Profile) * flightTime.Value;
        float runReach = FfxivPhysicsConstants.RunSpeed * flightTime.Value;
        float jogReach = FfxivPhysicsConstants.JogSpeed * flightTime.Value;

        JumpEdge? EvaluateMode(SpeedMode mode, bool standDuringStartup = false, bool allowPartialRamp = false, float bestCostSoFar = float.PositiveInfinity, bool partialRampOnly = false, bool enableYawGrid = true)
        {
            float speed = CharacterPhysicsSimulator.GetSpeedValue(mode, options.Profile);
            float airReach = speed * flightTime.Value;
            if (mode == SpeedMode.Stand)
            {
                if (distXZ > options.LandingToleranceXZ + 0.35f)
                    return null;
            }
            else if (distXZ > airReach + options.LandingToleranceXZ + 0.45f)
            {
                return null;
            }

            float startupAdvance = standDuringStartup
                ? speed * SimDt
                : speed * FfxivPhysicsConstants.JumpStartupDelay;
            float fullAccelRunway = 0f;
            float modeAccel = sim.GetGroundAcceleration(mode);
            if (realistic && !standDuringStartup && speed > 0f && modeAccel > 0f)
            {
                float dvStartup = modeAccel * FfxivPhysicsConstants.JumpStartupDelay;
                float vTrig = MathF.Max(0f, speed - dvStartup);
                fullAccelRunway = (vTrig * vTrig) / (2f * modeAccel) + 0.14f;
            }

            Vector3 PickBackRunway(Vector3 trigPos, float defaultBack)
            {
                if (realistic && fullAccelRunway > 0.05f)
                {
                    Span<float> tryDists = [fullAccelRunway, fullAccelRunway * 0.72f, fullAccelRunway * 0.48f, 0.30f, 0.22f, 0.14f];
                    for (int ti = 0; ti < tryDists.Length; ti++)
                    {
                        float d = tryDists[ti];
                        if (d < 0.05f)
                            continue;
                        Vector2 candXZ = new(trigPos.X - dirXZ.X * d, trigPos.Z - dirXZ.Y * d);
                        if (TraceWalkableRunway(scene, graph, a, trigPos, candXZ, sim, out Vector3 snappedCand))
                            return snappedCand;
                    }
                    return trigPos;
                }

                if (defaultBack <= 0f)
                    return trigPos;
                Vector2 fbXZ = new(trigPos.X - dirXZ.X * defaultBack, trigPos.Z - dirXZ.Y * defaultBack);
                return TraceWalkableRunway(scene, graph, a, trigPos, fbXZ, sim, out Vector3 snappedFb) ? snappedFb : trigPos;
            }

            JumpEdge? modeBest = null;
            void EvalCandidate(Vector3 runway, Vector3 trigger, bool validated)
            {
                float cutoff = modeBest != null ? MathF.Min(bestCostSoFar, modeBest.Cost) : bestCostSoFar;
                var edge = ValidateSimulatedManeuver(
                    scene,
                    graph,
                    a,
                    b,
                    JumpEdgeKind.Jump,
                    mode,
                    runway,
                    trigger,
                    dirXZ,
                    heading,
                    sim,
                    options,
                    standDuringStartup,
                    maxAcceptableCost: cutoff,
                    scratchArc: scratchArc,
                    runwayAlreadyValidated: validated);
                if (edge != null && (modeBest == null || edge.Cost < modeBest.Cost))
                    modeBest = edge;
            }

            if (!partialRampOnly)
            {
                Vector2 idealLiftoffXZ = new Vector2(b.Position.X, b.Position.Z) - dirXZ * airReach;
            float distFromA = Vector2.Dot(idealLiftoffXZ - new Vector2(a.Position.X, a.Position.Z), dirXZ);

            Span<Vector3> candidateRunways = stackalloc Vector3[6];
            Span<Vector3> candidateTriggers = stackalloc Vector3[6];
            Span<bool> candidateValidated = stackalloc bool[6];
            int count = 0;

            if (distFromA <= 0.35f && distFromA >= -2.4f)
            {
                if (TraceWalkableRunway(scene, graph, a, a.Position, idealLiftoffXZ, sim, out Vector3 liftoffOnA))
                {
                    Vector2 trigXZ = idealLiftoffXZ - dirXZ * startupAdvance;
                    if (!TraceWalkableRunway(scene, graph, a, liftoffOnA, trigXZ, sim, out Vector3 trigPos))
                        trigPos = liftoffOnA;
                    Vector3 runwayPos = standDuringStartup ? trigPos : PickBackRunway(trigPos, 0.30f);

                    candidateRunways[count] = runwayPos;
                    candidateTriggers[count] = trigPos;
                    candidateValidated[count] = true;
                    count++;
                }
            }

            Vector3 edgeTrigger = a.Position;
            if (!standDuringStartup && startupAdvance > 0.1f)
            {
                float backDist = startupAdvance + 0.06f;
                Vector2 backPlusXZ = new(a.Position.X - dirXZ.X * backDist, a.Position.Z - dirXZ.Y * backDist);
                Vector2 backExactXZ = new(a.Position.X - dirXZ.X * startupAdvance, a.Position.Z - dirXZ.Y * startupAdvance);
                if (TraceWalkableRunway(scene, graph, a, a.Position, backPlusXZ, sim, out Vector3 snappedBackPlus))
                    edgeTrigger = snappedBackPlus;
                else if (TraceWalkableRunway(scene, graph, a, a.Position, backExactXZ, sim, out Vector3 snappedBackExact))
                    edgeTrigger = snappedBackExact;
            }

            Vector3 edgeRunway = (realistic && !standDuringStartup && fullAccelRunway > 0.05f)
                ? PickBackRunway(edgeTrigger, 0f)
                : edgeTrigger;

            candidateRunways[count] = edgeRunway;
            candidateTriggers[count] = edgeTrigger;
            candidateValidated[count] = true;
            count++;

            if (realistic && !standDuringStartup && edgeTrigger != a.Position && count < 6)
            {
                candidateRunways[count] = PickBackRunway(a.Position, 0f);
                candidateTriggers[count] = a.Position;
                candidateValidated[count] = true;
                count++;
            }

            // Forward lip candidate when anchor sits inland on a sloped dome or terrace
            if (!standDuringStartup && count < 6)
            {
                Vector2 fwdLipXZ = new(a.Position.X + dirXZ.X * 0.22f, a.Position.Z + dirXZ.Y * 0.22f);
                if (TraceWalkableRunway(scene, graph, a, a.Position, fwdLipXZ, sim, out Vector3 snappedFwdTrig))
                {
                    candidateRunways[count] = PickBackRunway(snappedFwdTrig, 0.30f);
                    candidateTriggers[count] = snappedFwdTrig;
                    candidateValidated[count] = true;
                    count++;
                }
            }
            else if (!realistic && edgeTrigger != a.Position && (isSmallPlatform || distXZ > airReach - 0.35f) && count < 6)
            {
                candidateRunways[count] = a.Position;
                candidateTriggers[count] = a.Position;
                candidateValidated[count] = true;
                count++;
            }

            for (int c = 0; c < count; c++)
            {
                EvalCandidate(candidateRunways[c], candidateTriggers[c], candidateValidated[c]);
                if (modeBest != null &&
                    modeBest.Cost <= cleanCostCutoff &&
                    !modeBest.RequiresPrecisionAlign &&
                    (modeBest.SupportsRolling || c >= 1 || mode is SpeedMode.Walk or SpeedMode.Stand))
                {
                    return modeBest;
                }
            }
            }

            // Partial-ramp short-runway ladder for tiny pillars and overshoot control under 30.0 y/s^2 acceleration.
            if (allowPartialRamp && realistic && !standDuringStartup &&
                (modeBest == null || modeBest.Cost > cleanCostCutoff) &&
                mode is SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Walk)
            {
                void EvalPartialRamp(float trigBackDist, ReadOnlySpan<float> runwayBackDists)
                {
                    if (modeBest != null && modeBest.Cost <= cleanCostCutoff)
                        return;
                    Vector2 trigXZ = new(a.Position.X - dirXZ.X * trigBackDist, a.Position.Z - dirXZ.Y * trigBackDist);
                    if (!TraceWalkableRunway(scene, graph, a, a.Position, trigXZ, sim, out Vector3 trig))
                        return;
                    Vector3 chosenRunway = trig;
                    for (int ri = 0; ri < runwayBackDists.Length; ri++)
                    {
                        float d = runwayBackDists[ri];
                        Vector2 candXZ = new(trig.X - dirXZ.X * d, trig.Z - dirXZ.Y * d);
                        if (TraceWalkableRunway(scene, graph, a, trig, candXZ, sim, out Vector3 cand))
                        {
                            chosenRunway = cand;
                            break;
                        }
                    }
                    EvalCandidate(chosenRunway, trig, true);
                }

                EvalPartialRamp(0.20f, [0.28f, 0.20f, 0.12f]);
                EvalPartialRamp(0.10f, [0.15f, 0.08f]);
                if (modeBest == null)
                {
                    EvalPartialRamp(0.08f, [0.09f, 0.06f]);
                    EvalPartialRamp(0.02f, [0.09f, 0.06f]);
                }

                if (modeBest == null)
                {
                    EvalPartialRamp(0.06f, []);
                    EvalPartialRamp(0.00f, []);
                }

                if (enableYawGrid && modeBest == null && isSmallPlatform && mode != SpeedMode.Walk && bestCostSoFar > flightTime.Value + 8.0f)
                {
                    float vMaxPartial18 = modeAccel > 0f
                        ? MathF.Min(speed, MathF.Sqrt(2f * modeAccel * 0.18f) + modeAccel * (FfxivPhysicsConstants.JumpStartupDelay + SimDt))
                        : speed;
                    float maxYawGridReach = 0.20f + 0.18f + vMaxPartial18 * (flightTime.Value + FfxivPhysicsConstants.JumpStartupDelay + SimDt) + options.LandingToleranceXZ + 0.85f;
                    if (distXZ <= maxYawGridReach)
                    {
                        // Back-of-pillar forward partial-ramp with small overhang-clearance yaw offsets;
                        // keep scanning until a low-cost perturbation-robust edge is found rather than stopping on first hit.
                        ReadOnlySpan<float> yawOffsetsRad = [0f, -0.032f, 0.032f, -0.068f, 0.068f];
                        ReadOnlySpan<float> straightStartShifts = [0f, -0.06f, 0.20f];
                        ReadOnlySpan<float> straightFwdDists = [0.00f, 0.06f, 0.09f, 0.14f, 0.18f];
                        ReadOnlySpan<float> yawStartShifts = [0f, 0.20f];
                        ReadOnlySpan<float> yawFwdDists = [0.00f, 0.06f, 0.12f, 0.18f];
                        float goodEnoughCost = cleanCostCutoff + 4.0f;
                        bool anyStraightWorthYaw = false;
                        for (int yi = 0; yi < yawOffsetsRad.Length && (modeBest == null || (yi == 0 && modeBest.Cost > goodEnoughCost)); yi++)
                        {
                            if (yi > 0)
                            {
                                if (modeBest != null || !anyStraightWorthYaw)
                                    break;
                            }
                            float hCand = heading + yawOffsetsRad[yi];
                            Vector2 dCand = new(MathF.Sin(hCand), MathF.Cos(hCand));
                            ReadOnlySpan<float> startShifts = yi == 0 ? straightStartShifts : yawStartShifts;
                            ReadOnlySpan<float> fwdDists = yi == 0 ? straightFwdDists : yawFwdDists;
                            for (int si = 0; si < startShifts.Length && (modeBest == null || (yi == 0 && modeBest.Cost > goodEnoughCost)); si++)
                            {
                                float sDist = startShifts[si];
                                Vector3 rwCand = MathF.Abs(sDist) > 1e-4f
                                    ? new Vector3(a.Position.X + dCand.X * sDist, a.Position.Y, a.Position.Z + dCand.Y * sDist)
                                    : a.Position;
                                if (MathF.Abs(sDist) > 1e-4f && !HasWalkableSurfaceAndClearPath(scene, graph, a, rwCand, sim))
                                    continue;
                                for (int fi = 0; fi < fwdDists.Length && (modeBest == null || (yi == 0 && modeBest.Cost > goodEnoughCost)); fi++)
                                {
                                    if (yi == 0 && MathF.Abs(sDist) <= 1e-4f && fwdDists[fi] <= 1e-4f)
                                        continue; // Already evaluated by EvalPartialRamp(0.00f, [])

                                    Vector3 trigFwd;
                                    if (fwdDists[fi] <= 1e-4f)
                                    {
                                        trigFwd = rwCand;
                                    }
                                    else
                                    {
                                        trigFwd = new(rwCand.X + dCand.X * fwdDists[fi], a.Position.Y, rwCand.Z + dCand.Y * fwdDists[fi]);
                                        if (!HasWalkableSurfaceAndClearPath(scene, graph, a, trigFwd, sim))
                                            continue;
                                    }
                                    float cutoff = modeBest != null ? MathF.Min(bestCostSoFar, modeBest.Cost) : bestCostSoFar;
                                    var edge = ValidateSimulatedManeuverWithHint(
                                        scene,
                                        graph,
                                        a,
                                        b,
                                        JumpEdgeKind.Jump,
                                        mode,
                                        rwCand,
                                        trigFwd,
                                        dCand,
                                        hCand,
                                        sim,
                                        options,
                                        standDuringStartup,
                                        out bool sawHint,
                                        maxAcceptableCost: cutoff,
                                        scratchArc: scratchArc,
                                        runwayAlreadyValidated: true);
                                    if (yi == 0 && sawHint)
                                        anyStraightWorthYaw = true;
                                    if (edge != null && (modeBest == null || edge.Cost < modeBest.Cost))
                                        modeBest = edge;
                                }
                            }
                        }
                    }
                }
            }

            return modeBest;
        }

        SpeedMode baseMode = CharacterPhysicsSimulator.GetBaseCruiseSpeedMode(options.Profile);
        float baseReach = CharacterPhysicsSimulator.GetBaseCruiseSpeed(options.Profile) * flightTime.Value;
        SpeedMode[] primaryModes = distXZ < 1.15f && dy > 0.35f
            ? [SpeedMode.Stand, SpeedMode.Walk, baseMode]
            : (distXZ <= walkReach + options.LandingToleranceXZ + 0.45f
                ? [baseMode, SpeedMode.Walk]
                : [baseMode]);

        JumpEdge? best = bestDrop;

        // Run legacy primaryModes first only when non-realistic or ultra-short vertical hop (<0.45y XZ where Stand is primary).
        // In realistic mode, O(1) analytical SolveInverseBallisticWindow runs FIRST to avoid redundant 3-pass 60Hz sweeps!
        bool deferLegacyPrimaryGrid = realistic && !(distXZ < 1.15f && dy > 0.35f);
        if (!deferLegacyPrimaryGrid)
        {
            foreach (var mode in primaryModes)
            {
                float cutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
                var edge = EvaluateMode(mode, bestCostSoFar: cutoff);
                if (edge != null && (best == null || edge.Cost < best.Cost))
                {
                    best = edge;
                    if (best.Cost <= cleanCostCutoff &&
                        best.FailureProbability <= ContinuousJumpRiskModel.AutoPilotMaxFailureProb &&
                        !best.RequiresPrecisionAlign &&
                        (best.SupportsRolling || best.Kind == JumpEdgeKind.DropOff || best.Speed is SpeedMode.Walk or SpeedMode.Stand))
                    {
                        return best;
                    }
                }
            }
        }

        float currentCutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);

        // Cruise-Speed-First Setback Rolling Jump Pass (NEW PRIMARY ARCHITECTURE):
        // Synthesizes full cruise-speed (7.20 y/s Jog / 6.00 y/s Run) rolling jumps FIRST by setting
        // the takeoff trigger back along platform A so vCruise * T_air lands centered on targetChord.
        // Only falls back to stationary inverse-ballistic / Walk / Stand if setback depth does not exist.
        bool anyAnalyticalWindowValid = false;
        if (realistic && (best == null || best.Cost > cleanCostCutoff || best.FailureProbability > ContinuousJumpRiskModel.AutoPilotMaxFailureProb))
        {
            Vector3 walkableLip = FindForwardWalkableLip(
                scene, graph, a, dirXZ, MathF.Min(1.20f, MathF.Max(0f, distXZ - 0.55f)), sim);

            // Scan target platform landing chord ONCE per (a, b) candidate; reuse in O(1) across ALL passes.
            var targetChord = ContinuousJumpRiskModel.ScanTargetLandingChord(
                scene.Collision, graph, walkableLip, dirXZ, b.Position, b.PlatformId);
            if (!targetChord.IsValid && walkableLip != a.Position)
            {
                targetChord = ContinuousJumpRiskModel.ScanTargetLandingChord(
                    scene.Collision, graph, a.Position, dirXZ, b.Position, b.PlatformId);
            }

            if (targetChord.IsValid && (best == null || !best.SupportsRolling || best.Cost > cleanCostCutoff))
            {
                float vCruise = CharacterPhysicsSimulator.GetBaseCruiseSpeed(options.Profile);
                float startupAdvCruise = vCruise * FfxivPhysicsConstants.JumpStartupDelay;
                float chordEffDyBase = targetChord.CenterPos.Y - walkableLip.Y;
                float chordAnalyticDy = chordEffDyBase > 1.25f
                    ? MathF.Max(0.80f, chordEffDyBase - 0.28f)
                    : MathF.Min(chordEffDyBase, FfxivPhysicsConstants.JumpMaxHeight - 0.015f);
                float? tCruiseOpt = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(chordAnalyticDy);
                if (tCruiseOpt.HasValue && tCruiseOpt.Value > 0.08f)
                {
                    float tCruise = tCruiseOpt.Value;
                    float cruiseAirDist = vCruise * tCruise;
                    float dLipToFirst = Vector2.Dot(new Vector2(targetChord.FirstPos.X - walkableLip.X, targetChord.FirstPos.Z - walkableLip.Z), dirXZ);
                    float dLipToLast = Vector2.Dot(new Vector2(targetChord.LastPos.X - walkableLip.X, targetChord.LastPos.Z - walkableLip.Z), dirXZ);

                    // Compute raw un-capped speed envelope along chord relative to lipOrigin
                    float? tFirstOpt = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(
                        MathF.Min(targetChord.FirstPos.Y - walkableLip.Y, FfxivPhysicsConstants.JumpMaxHeight - 0.015f));
                    float? tLastOpt = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(
                        MathF.Min(targetChord.LastPos.Y - walkableLip.Y, FfxivPhysicsConstants.JumpMaxHeight - 0.015f));
                    float chordMinSpd = tFirstOpt.HasValue && tFirstOpt.Value > 0.05f ? MathF.Max(0f, dLipToFirst / tFirstOpt.Value) : 0f;
                    float chordMaxSpd = tLastOpt.HasValue && tLastOpt.Value > 0.05f ? MathF.Max(0.15f, dLipToLast / tLastOpt.Value) : vCruise;

                    // Target priority: center of chord, slightly rear-biased, slightly front-biased, plus cliff edge if reachable
                    Vector3 tCenter = targetChord.CenterPos;
                    Vector3 tRear = Vector3.Lerp(targetChord.CenterPos, targetChord.LastPos, 0.35f);
                    Vector3 tFront = Vector3.Lerp(targetChord.FirstPos, targetChord.CenterPos, 0.35f);
                    Span<Vector3> setbackTargets = [tCenter, tRear, tFront];
                    Span<Vector2> idealTrigs = stackalloc Vector2[4];
                    int idealTrigCount = 0;

                    for (int si = 0; si < setbackTargets.Length; si++)
                    {
                        Vector3 targetPt = setbackTargets[si];
                        float tDy = targetPt.Y - walkableLip.Y;
                        float tAnalytic = tDy > 1.25f ? MathF.Max(0.80f, tDy - 0.28f) : MathF.Min(tDy, FfxivPhysicsConstants.JumpMaxHeight - 0.015f);
                        float? tt = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(tAnalytic);
                        if (!tt.HasValue || tt.Value <= 0.08f)
                            continue;
                        Vector2 idealLiftoffXZ = new Vector2(targetPt.X, targetPt.Z) - dirXZ * (vCruise * tt.Value);
                        float setbackFromLip = Vector2.Dot(new Vector2(walkableLip.X - idealLiftoffXZ.X, walkableLip.Z - idealLiftoffXZ.Y), dirXZ);
                        if (setbackFromLip >= -0.05f && setbackFromLip <= 3.60f)
                        {
                            idealTrigs[idealTrigCount++] = idealLiftoffXZ - dirXZ * startupAdvCruise;
                        }
                    }

                    if (cruiseAirDist >= dLipToFirst - 0.15f && cruiseAirDist <= dLipToLast + 0.15f && idealTrigCount < 4)
                    {
                        idealTrigs[idealTrigCount++] = new Vector2(walkableLip.X, walkableLip.Z) - dirXZ * startupAdvCruise;
                    }

                    Span<Vector3> testedTrigs = stackalloc Vector3[4];
                    int testedTrigCount = 0;
                    ReadOnlySpan<float> rollRwDists = [0.92f, 0.66f, 0.54f];

                    for (int ti = 0; ti < idealTrigCount; ti++)
                    {
                        Vector3 trigPos;
                        if (!TraceWalkableRunway(scene, graph, a, walkableLip, idealTrigs[ti], sim, out trigPos))
                        {
                            if (!TraceWalkableRunway(scene, graph, a, a.Position, idealTrigs[ti], sim, out trigPos))
                                continue;
                        }

                        bool dup = false;
                        for (int pi = 0; pi < testedTrigCount; pi++)
                        {
                            if (Vector3.DistanceSquared(trigPos, testedTrigs[pi]) < 0.08f * 0.08f)
                            {
                                dup = true;
                                break;
                            }
                        }
                        if (dup)
                            continue;
                        testedTrigs[testedTrigCount++] = trigPos;

                        Vector3 rwPos = default;
                        bool foundRw = false;
                        for (int ri = 0; ri < rollRwDists.Length; ri++)
                        {
                            Vector2 rwXZ = new(trigPos.X - dirXZ.X * rollRwDists[ri], trigPos.Z - dirXZ.Y * rollRwDists[ri]);
                            if (TraceWalkableRunway(scene, graph, a, trigPos, rwXZ, sim, out rwPos))
                            {
                                foundRw = true;
                                break;
                            }
                        }
                        if (!foundRw)
                            continue;

                        anyAnalyticalWindowValid = true;
                        float cutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
                        Vector3 estLipPos = new(trigPos.X + dirXZ.X * startupAdvCruise, trigPos.Y, trigPos.Z + dirXZ.Y * startupAdvCruise);
                        float shiftFromWalkableLip = Vector2.Dot(new Vector2(estLipPos.X - walkableLip.X, estLipPos.Z - walkableLip.Z), dirXZ);
                        float estT = MathF.Max(0.15f, tCruise);
                        float localMinSpd = MathF.Max(0f, chordMinSpd - shiftFromWalkableLip / estT);
                        float localMaxSpd = MathF.Max(0.15f, chordMaxSpd - shiftFromWalkableLip / estT);

                        var rollEdge = ValidateCruiseRollingManeuver(
                            scene, graph, a, b, JumpEdgeKind.Jump, baseMode,
                            rwPos, trigPos, dirXZ, heading, sim, options,
                            maxAcceptableCost: cutoff, scratchArc: scratchArc,
                            lipOrigin: estLipPos,
                            envMinSpeed: localMinSpd,
                            envMaxSpeed: localMaxSpd,
                            envFlightTime: tCruise);
                        if (rollEdge != null && (best == null || rollEdge.Cost < best.Cost))
                        {
                            best = rollEdge;
                            if (best.SupportsRolling && best.Cost <= cleanCostCutoff && best.FailureProbability <= ContinuousJumpRiskModel.AutoPilotMaxFailureProb)
                                return best;
                        }
                    }
                }
            }

            // Fallback Pass 1: On-floor reduced-speed inverse-ballistic liftoff (only when rolling setback failed or is unreachable)
            Vector3 lipPos = walkableLip;
            ContinuousJumpRiskModel.LandingEnvelope env = targetChord.IsValid
                ? ContinuousJumpRiskModel.SolveInverseBallisticFromChord(in targetChord, lipPos, dirXZ, options.Profile)
                : default;
            if (!env.IsValid && targetChord.IsValid && lipPos != a.Position)
            {
                lipPos = a.Position;
                env = ContinuousJumpRiskModel.SolveInverseBallisticFromChord(in targetChord, lipPos, dirXZ, options.Profile);
            }

            if (env.IsValid)
            {
                anyAnalyticalWindowValid = true;
                void TryWindowMode(SpeedMode winMode, float vTarget, float vMin, float vMax, float flightNom, float startupAdv, float reqRw)
                {
                    Vector2 lipXZ = new(lipPos.X, lipPos.Z);
                    Vector2 trigXZ = lipXZ - dirXZ * startupAdv;
                    Vector3 trigPos = TraceWalkableRunway(scene, graph, a, lipPos, trigXZ, sim, out Vector3 snappedTrig)
                        ? snappedTrig
                        : (TraceWalkableRunway(scene, graph, a, a.Position, trigXZ, sim, out Vector3 snappedTrigA) ? snappedTrigA : a.Position);

                    Span<float> rwScales = reqRw > 0.02f ? [1.0f, 0.70f, 0.35f, 0.0f] : [0.0f];
                    for (int ri = 0; ri < rwScales.Length; ri++)
                    {
                        float dRw = reqRw * rwScales[ri];
                        Vector3 rwPos = trigPos;
                        if (dRw > 0.01f)
                        {
                            Vector2 rwXZ = new(trigPos.X - dirXZ.X * dRw, trigPos.Z - dirXZ.Y * dRw);
                            if (!TraceWalkableRunway(scene, graph, a, trigPos, rwXZ, sim, out rwPos))
                                continue;
                        }

                        float cutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
                        var edge = ValidateSimulatedManeuver(
                            scene,
                            graph,
                            a,
                            b,
                            JumpEdgeKind.Jump,
                            winMode,
                            rwPos,
                            trigPos,
                            dirXZ,
                            heading,
                            sim,
                            options,
                            standDuringStartup: false,
                            maxAcceptableCost: cutoff,
                            scratchArc: scratchArc,
                            runwayAlreadyValidated: true,
                            lipOrigin: lipPos,
                            envMinSpeed: vMin,
                            envMaxSpeed: vMax,
                            envFlightTime: flightNom);
                        if (edge != null && (best == null || edge.Cost < best.Cost))
                        {
                            best = edge;
                            if (best.FailureProbability <= 0.02f)
                                break;
                        }
                    }
                }

                TryWindowMode(env.SelectedMode, env.TargetLiftoffSpeed, env.MinLiftoffSpeed, env.MaxLiftoffSpeed, env.FlightTimeNom, env.StartupAdvance, env.RequiredRunwayLen);

                float walkCruiseSpd = CharacterPhysicsSimulator.GetSpeedValue(SpeedMode.Walk, options.Profile);
                if (env.SelectedMode != SpeedMode.Walk && env.MinLiftoffSpeed <= walkCruiseSpd + 0.05f)
                {
                    float wAccel = FfxivPhysicsConstants.WalkGroundAcceleration;
                    float wTau = FfxivPhysicsConstants.JumpStartupDelay;
                    float wTarget = Math.Clamp(0.5f * (env.MinLiftoffSpeed + MathF.Min(walkCruiseSpd, env.MaxLiftoffSpeed)), 0.15f, walkCruiseSpd);
                    float wVTrig = MathF.Max(0f, wTarget - wAccel * wTau);
                    float wReqRw = wAccel > 0f ? (wVTrig * wVTrig) / (2f * wAccel) : 0f;
                    float wStartAdv = ContinuousJumpRiskModel.IntegrateAccelDistance(wVTrig, walkCruiseSpd, wAccel, wTau);
                    TryWindowMode(SpeedMode.Walk, wTarget, env.MinLiftoffSpeed, MathF.Min(walkCruiseSpd, env.MaxLiftoffSpeed), env.FlightTimeNom, wStartAdv, wReqRw);
                }

                if (best != null && best.Cost <= cleanCostCutoff && best.FailureProbability <= ContinuousJumpRiskModel.AutoPilotMaxFailureProb)
                    return best;
            }

            // Pass 2: Startup-overhang edge liftoff for tight ledges and long upward jumps.
            // During JumpStartupDelay (66.4ms), FFXIV keeps elevation flat while sliding forward past the edge.
            Vector2 walkableLipXZ = new(walkableLip.X, walkableLip.Z);
            float baseCruiseOver = CharacterPhysicsSimulator.GetBaseCruiseSpeed(options.Profile);
            float estStartAdv = baseCruiseOver * FfxivPhysicsConstants.JumpStartupDelay;
            ReadOnlySpan<float> triggerEdgeMargins = [0.14f, 0.22f, 0.08f];
            Vector3 prevTrigPos = default;
            bool hasPrevTrig = false;
            bool p2FoundAcceptable = false;
            for (int mi = 0; mi < triggerEdgeMargins.Length && targetChord.IsValid && !p2FoundAcceptable; mi++)
            {
                float edgeMargin = triggerEdgeMargins[mi];
                Vector2 trigCandXZ = walkableLipXZ - dirXZ * edgeMargin;
                Vector3 trigPos;
                if (!TraceWalkableRunway(scene, graph, a, walkableLip, trigCandXZ, sim, out trigPos))
                {
                    if (edgeMargin <= 0.085f)
                        trigPos = walkableLip;
                    else
                        continue;
                }
                if (hasPrevTrig && Vector3.DistanceSquared(trigPos, prevTrigPos) < 0.0009f)
                    continue;
                prevTrigPos = trigPos;
                hasPrevTrig = true;

                Vector3 estLiftoff = new(trigPos.X + dirXZ.X * estStartAdv, trigPos.Y, trigPos.Z + dirXZ.Y * estStartAdv);
                float estDistXZ = Vector2.Distance(new Vector2(estLiftoff.X, estLiftoff.Z), new Vector2(b.Position.X, b.Position.Z));
                if (estDistXZ > baseReach + options.LandingToleranceXZ + 0.90f)
                    continue;
                var envOver = ContinuousJumpRiskModel.SolveInverseBallisticFromChord(
                    in targetChord, estLiftoff, dirXZ, options.Profile);
                if (!envOver.IsValid)
                    continue;
                anyAnalyticalWindowValid = true;

                Vector3 overhangLip = estLiftoff;
                if (MathF.Abs(envOver.StartupAdvance - estStartAdv) > 0.05f)
                {
                    Vector3 refinedLiftoff = new(
                        trigPos.X + dirXZ.X * envOver.StartupAdvance,
                        trigPos.Y,
                        trigPos.Z + dirXZ.Y * envOver.StartupAdvance);
                    var envRefined = ContinuousJumpRiskModel.SolveInverseBallisticFromChord(
                        in targetChord, refinedLiftoff, dirXZ, options.Profile);
                    if (envRefined.IsValid)
                    {
                        envOver = envRefined;
                        overhangLip = refinedLiftoff;
                    }
                }

                if (!scene.Collision.HasLineOfSightCapsule(trigPos, overhangLip, 0.24f, 0.85f))
                    continue;

                float reqRw = envOver.RequiredRunwayLen;
                Span<float> rwScales = reqRw > 0.02f ? [1.0f, 0.70f, 0.35f, 0.0f] : [0.0f];
                bool triedFullBack = false;
                for (int ri = 0; ri < rwScales.Length; ri++)
                {
                    float dRw = reqRw * rwScales[ri];
                    Vector3 rwPos = trigPos;
                    if (dRw > 0.01f)
                    {
                        Vector2 rwXZ = new(trigPos.X - dirXZ.X * dRw, trigPos.Z - dirXZ.Y * dRw);
                        if (!TraceWalkableRunway(scene, graph, a, trigPos, rwXZ, sim, out rwPos))
                        {
                            if (ri == 0 && !triedFullBack)
                            {
                                triedFullBack = true;
                                rwPos = FindMaxWalkableBackRunway(scene, graph, a, trigPos, dirXZ, reqRw, sim);
                            }
                            else
                            {
                                continue;
                            }
                        }
                    }

                    float cutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
                    var edge = ValidateSimulatedManeuver(
                        scene,
                        graph,
                        a,
                        b,
                        JumpEdgeKind.Jump,
                        envOver.SelectedMode,
                        rwPos,
                        trigPos,
                        dirXZ,
                        heading,
                        sim,
                        options,
                        standDuringStartup: false,
                        maxAcceptableCost: cutoff,
                        scratchArc: scratchArc,
                        runwayAlreadyValidated: true,
                        lipOrigin: overhangLip,
                        envMinSpeed: envOver.MinLiftoffSpeed,
                        envMaxSpeed: envOver.MaxLiftoffSpeed,
                        envFlightTime: envOver.FlightTimeNom);
                    if (edge != null && (best == null || edge.Cost < best.Cost))
                    {
                        best = edge;
                        if (best.Cost <= cleanCostCutoff && best.FailureProbability <= ContinuousJumpRiskModel.AutoPilotMaxFailureProb)
                            return best;
                        if (best.Cost <= cleanCostCutoff && best.FailureProbability <= 0.02f)
                        {
                            p2FoundAcceptable = true;
                            break;
                        }
                    }
                }
            }

            // Fallback to legacy primaryModes grid unless provably out of reach with no analytical chord.
            bool skipLegacyFallback = !anyAnalyticalWindowValid && best == null && distXZ > baseReach + options.LandingToleranceXZ + 0.45f;
            if (deferLegacyPrimaryGrid &&
                !skipLegacyFallback &&
                (best == null || best.Cost > cleanCostCutoff + 0.35f || best.FailureProbability > ContinuousJumpRiskModel.AutoPilotMaxFailureProb))
            {
                foreach (var mode in primaryModes)
                {
                    float cutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
                    var edge = EvaluateMode(mode, bestCostSoFar: cutoff, enableYawGrid: false);
                    if (edge != null && (best == null || edge.Cost < best.Cost))
                    {
                        best = edge;
                        if (best.Cost <= cleanCostCutoff &&
                            best.FailureProbability <= ContinuousJumpRiskModel.AutoPilotMaxFailureProb &&
                            !best.RequiresPrecisionAlign &&
                            (best.SupportsRolling || best.Kind == JumpEdgeKind.DropOff || best.Speed is SpeedMode.Walk or SpeedMode.Stand))
                        {
                            return best;
                        }
                    }
                }
            }
        }

        // Partial ramps reach strictly shorter horizontal distances than full cruise speed; never run 8..28
        // doomed partial-ramp + yaw-grid simulations when full cruise reach already missed with no analytical chord!
        bool reachableByPartialRamp = anyAnalyticalWindowValid || distXZ <= baseReach + options.LandingToleranceXZ + 0.35f;
        currentCutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
        if (realistic && reachableByPartialRamp && (best == null || best.Cost > flightTime.Value + 4.5f))
        {
            var partialEdge = EvaluateMode(baseMode, allowPartialRamp: true, bestCostSoFar: currentCutoff, partialRampOnly: true, enableYawGrid: allowYawSweep);
            if (partialEdge != null && (best == null || partialEdge.Cost < best.Cost))
            {
                best = partialEdge;
                if (best.Cost <= cleanCostCutoff)
                    return best;
            }
        }

        currentCutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
        if (realistic && best == null && dy >= 0.65f && distXZ <= walkReach + options.LandingToleranceXZ + 0.45f)
        {
            var walkPartial = EvaluateMode(SpeedMode.Walk, allowPartialRamp: true, bestCostSoFar: currentCutoff, partialRampOnly: true);
            if (walkPartial != null && (best == null || walkPartial.Cost < best.Cost))
            {
                best = walkPartial;
                if (best.Cost <= cleanCostCutoff)
                    return best;
            }
        }

        currentCutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
        if (!realistic &&
            options.Profile == MovementProfile.Jog &&
            currentCutoff > flightTime.Value + 2.0f &&
            (best == null || best.Cost > flightTime.Value + 16.0f) &&
            distXZ < jogReach + 0.10f &&
            distXZ >= walkReach + 0.15f &&
            distXZ <= runReach + options.LandingToleranceXZ + 0.45f)
        {
            var runEdge = EvaluateMode(SpeedMode.Run, bestCostSoFar: currentCutoff);
            if (runEdge != null && (best == null || runEdge.Cost < best.Cost))
                best = runEdge;
        }

        currentCutoff = MathF.Min(maxAcceptableCost, best?.Cost ?? float.PositiveInfinity);
        if (!realistic &&
            currentCutoff > flightTime.Value + 3.0f &&
            (best == null || best.Cost > flightTime.Value + 16.0f) &&
            isSmallPlatform)
        {
            if (options.Profile == MovementProfile.Jog &&
                distXZ >= jogReach - 1.15f && distXZ <= jogReach + 0.45f)
            {
                var edge = EvaluateMode(SpeedMode.Jog, standDuringStartup: true, bestCostSoFar: currentCutoff);
                if (edge != null && (best == null || edge.Cost < best.Cost))
                {
                    best = edge;
                    currentCutoff = MathF.Min(maxAcceptableCost, best.Cost);
                }
            }
            if (currentCutoff > flightTime.Value + 3.0f &&
                distXZ >= runReach - 1.35f && distXZ <= runReach + 0.55f)
            {
                var edge = EvaluateMode(SpeedMode.Run, standDuringStartup: true, bestCostSoFar: currentCutoff);
                if (edge != null && (best == null || edge.Cost < best.Cost))
                    best = edge;
            }
        }

        return best;
    }

    private static JumpEdge? TryCreateMoonsporeJumpEdge(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        CharacterPhysicsSimulator sim,
        JumpPlannerOptions options,
        List<Vector3>? scratchArc = null,
        float maxAcceptableCost = float.PositiveInfinity)
    {
        Vector2 deltaXZ = new(b.Position.X - a.Position.X, b.Position.Z - a.Position.Z);
        float distXZ = deltaXZ.Length();
        if (distXZ < 1e-4f)
            return null;

        Vector2 dirXZ = deltaXZ / distXZ;
        float heading = MathF.Atan2(dirXZ.X, dirXZ.Y);
        float dy = b.Position.Y - a.Position.Y;

        float effDy = dy > 0f ? MathF.Max(0f, dy - 0.36f) : dy;
        float? flightTime = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(
            MathF.Min(effDy, FfxivPhysicsConstants.JumpMaxHeight - 0.015f));
        if (!flightTime.HasValue)
            return null;

        float startupAdvance = FfxivPhysicsConstants.MoonsporeSpeed * FfxivPhysicsConstants.JumpStartupDelay;
        float airReach = FfxivPhysicsConstants.MoonsporeSpeed * flightTime.Value;
        if (distXZ > airReach + startupAdvance + options.LandingToleranceXZ + 0.65f)
            return null;

        bool realistic = sim.Config.GroundAcceleration > 0f;
        float moonAccelRunway = 0f;
        if (realistic)
        {
            float vTrig = MathF.Max(0f, FfxivPhysicsConstants.MoonsporeSpeed - sim.Config.GroundAcceleration * FfxivPhysicsConstants.JumpStartupDelay);
            moonAccelRunway = (vTrig * vTrig) / (2f * sim.Config.GroundAcceleration) + 0.14f;
        }

        Vector3 PickMoonRunway(Vector3 trigPos, float defaultBack)
        {
            if (realistic)
            {
                Span<float> tryDists = [moonAccelRunway, moonAccelRunway * 0.70f, 0.80f, 0.45f, 0.25f];
                for (int ti = 0; ti < tryDists.Length; ti++)
                {
                    Vector2 candXZ = new(trigPos.X - dirXZ.X * tryDists[ti], trigPos.Z - dirXZ.Y * tryDists[ti]);
                    if (TraceWalkableRunway(scene, graph, a, trigPos, candXZ, sim, out Vector3 snappedCand))
                        return snappedCand;
                }
                return trigPos;
            }

            Vector2 fbXZ = new(trigPos.X - dirXZ.X * defaultBack, trigPos.Z - dirXZ.Y * defaultBack);
            return TraceWalkableRunway(scene, graph, a, trigPos, fbXZ, sim, out Vector3 snappedFb) ? snappedFb : trigPos;
        }

        Vector2 idealLiftoffXZ = new Vector2(b.Position.X, b.Position.Z) - dirXZ * airReach;
        float distFromA = Vector2.Dot(idealLiftoffXZ - new Vector2(a.Position.X, a.Position.Z), dirXZ);

        Span<Vector3> candidateRunways = stackalloc Vector3[4];
        Span<Vector3> candidateTriggers = stackalloc Vector3[4];
        int count = 0;

        if (distFromA <= 0.35f && distFromA >= -2.6f)
        {
            if (TraceWalkableRunway(scene, graph, a, a.Position, idealLiftoffXZ, sim, out Vector3 liftoffOnA))
            {
                Vector2 trigXZ = idealLiftoffXZ - dirXZ * startupAdvance;
                if (!TraceWalkableRunway(scene, graph, a, liftoffOnA, trigXZ, sim, out Vector3 trigPos))
                    trigPos = liftoffOnA;
                Vector3 runwayPos = PickMoonRunway(trigPos, 0.30f);

                candidateRunways[count] = runwayPos;
                candidateTriggers[count] = trigPos;
                count++;
            }
        }

        Vector3 edgeTrigger = a.Position;
        if (startupAdvance > 0.1f)
        {
            float backDist = startupAdvance + 0.06f;
            Vector2 backPlusXZ = new(a.Position.X - dirXZ.X * backDist, a.Position.Z - dirXZ.Y * backDist);
            Vector2 backExactXZ = new(a.Position.X - dirXZ.X * startupAdvance, a.Position.Z - dirXZ.Y * startupAdvance);
            if (TraceWalkableRunway(scene, graph, a, a.Position, backPlusXZ, sim, out Vector3 snappedPlus))
                edgeTrigger = snappedPlus;
            else if (TraceWalkableRunway(scene, graph, a, a.Position, backExactXZ, sim, out Vector3 snappedExact))
                edgeTrigger = snappedExact;
        }
        Vector3 edgeRunway = realistic ? PickMoonRunway(edgeTrigger, 0f) : edgeTrigger;

        candidateRunways[count] = edgeRunway;
        candidateTriggers[count] = edgeTrigger;
        count++;

        if (edgeTrigger != a.Position && count < 3)
        {
            candidateRunways[count] = realistic ? PickMoonRunway(a.Position, 0f) : a.Position;
            candidateTriggers[count] = a.Position;
            count++;
        }

        float cleanCostCutoff = flightTime.Value + 1.50f;
        JumpEdge? best = null;
        for (int c = 0; c < count; c++)
        {
            float cutoff = best != null ? MathF.Min(maxAcceptableCost, best.Cost) : maxAcceptableCost;
            var edge = ValidateSimulatedManeuver(
                scene,
                graph,
                a,
                b,
                JumpEdgeKind.Jump,
                SpeedMode.Moonspore,
                candidateRunways[c],
                candidateTriggers[c],
                dirXZ,
                heading,
                sim,
                options,
                standDuringStartup: false,
                maxAcceptableCost: cutoff,
                scratchArc: scratchArc,
                runwayAlreadyValidated: true);
            if (edge != null && (best == null || edge.Cost < best.Cost))
            {
                best = edge;
                if (best.Cost <= cleanCostCutoff)
                    return best;
            }
        }

        return best;
    }

    private static bool TraceWalkableRunway(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode anchorA,
        Vector3 traceOrigin,
        Vector2 targetXZ,
        CharacterPhysicsSimulator? sim,
        out Vector3 snappedEnd)
    {
        snappedEnd = traceOrigin;
        Vector2 curXZ = new(traceOrigin.X, traceOrigin.Z);
        Vector2 delta = targetXZ - curXZ;
        float totalDist = delta.Length();
        float clearanceR = sim?.Config.EnforceContactNormalWallSweep == true ? 0.285f : 0.245f;

        if (totalDist < 1e-4f)
        {
            if (scene.Collision.RaycastDown(traceOrigin.X, traceOrigin.Y + 0.70f, traceOrigin.Z, 1.45f, out RaycastHit h0, walkableOnly: true))
                snappedEnd = h0.Point;
            return true;
        }

        int steps = Math.Max(1, (int)MathF.Ceiling(totalDist / 0.20f));
        float stepXZ = totalDist / steps;
        float maxStepUp = FfxivPhysicsConstants.MaxStepHeight - 0.03f;
        float maxSlopeDy = stepXZ * MathF.Tan(FfxivPhysicsConstants.MaxWalkableSlopeRad) + 0.08f;
        float maxAllowedDy = MathF.Max(maxStepUp, maxSlopeDy);

        Vector3 prevPt = traceOrigin;
        float curY = traceOrigin.Y;
        for (int s = 1; s <= steps; s++)
        {
            Vector2 pXZ = Vector2.Lerp(curXZ, targetXZ, (float)s / steps);
            if (!scene.Collision.RaycastDown(pXZ.X, curY + 0.75f, pXZ.Y, 1.55f, out RaycastHit hit, walkableOnly: true))
                return false;

            if (MathF.Abs(hit.Point.Y - curY) > maxAllowedDy)
                return false;

            if (!SurfaceGraphBuilder.HasBodyWallClearance(hit.Point, scene.Collision, clearanceR, checkUpperWallSphere: sim != null && sim.Config.UpperBodyWallRadius > sim.Config.BodyRadius + 1e-3f))
                return false;

            if (!scene.Collision.HasLineOfSightCapsule(prevPt, hit.Point, 0.24f, 0.85f))
                return false;

            curY = hit.Point.Y;
            prevPt = hit.Point;
            snappedEnd = hit.Point;
        }

        return graph.FindNearestNode(snappedEnd, maxRadiusXZ: 0.65f, maxDeltaY: 0.55f, requiredPlatformId: anchorA.PlatformId) >= 0;
    }

    private static Vector3 FindForwardWalkableLip(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode anchorA,
        Vector2 dirXZ,
        float maxForwardDist,
        CharacterPhysicsSimulator sim)
    {
        Vector3 curPos = anchorA.Position;
        if (maxForwardDist <= 0.05f)
            return curPos;

        const float coarseStep = 0.15f;
        float traveled = 0f;
        while (traveled + coarseStep <= maxForwardDist + 1e-4f)
        {
            Vector2 nextXZ = new(curPos.X + dirXZ.X * coarseStep, curPos.Z + dirXZ.Y * coarseStep);
            if (!TraceWalkableRunway(scene, graph, anchorA, curPos, nextXZ, sim, out Vector3 nextPos) ||
                MathF.Abs(nextPos.Y - anchorA.Position.Y) > 0.45f)
            {
                break;
            }

            curPos = nextPos;
            traveled += coarseStep;
        }

        // Single fine bisection probe to locate the walkable lip within ~0.04y
        const float fineStep = 0.075f;
        if (traveled + fineStep <= maxForwardDist + 1e-4f)
        {
            Vector2 fineXZ = new(curPos.X + dirXZ.X * fineStep, curPos.Z + dirXZ.Y * fineStep);
            if (TraceWalkableRunway(scene, graph, anchorA, curPos, fineXZ, sim, out Vector3 finePos) &&
                MathF.Abs(finePos.Y - anchorA.Position.Y) <= 0.45f)
            {
                curPos = finePos;
            }
        }

        return curPos;
    }

    private static Vector3 FindMaxWalkableBackRunway(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode anchorA,
        Vector3 trigPos,
        Vector2 dirXZ,
        float maxBackDist,
        CharacterPhysicsSimulator sim)
    {
        if (maxBackDist <= 0.01f)
            return trigPos;

        Vector2 fullXZ = new(trigPos.X - dirXZ.X * maxBackDist, trigPos.Z - dirXZ.Y * maxBackDist);
        if (TraceWalkableRunway(scene, graph, anchorA, trigPos, fullXZ, sim, out Vector3 fullBack))
            return fullBack;

        Vector3 curPos = trigPos;
        const float step = 0.10f;
        for (float d = step; d <= maxBackDist + 1e-4f; d += step)
        {
            Vector2 nextXZ = new(trigPos.X - dirXZ.X * d, trigPos.Z - dirXZ.Y * d);
            if (!TraceWalkableRunway(scene, graph, anchorA, curPos, nextXZ, sim, out Vector3 nextPos))
                break;
            curPos = nextPos;
        }

        return curPos;
    }

    private static bool HasWalkableSurfaceAndClearPath(CourseScene scene, SurfaceGraph graph, WalkNode anchorA, Vector3 candidatePos, CharacterPhysicsSimulator? sim = null) =>
        TraceWalkableRunway(scene, graph, anchorA, anchorA.Position, new Vector2(candidatePos.X, candidatePos.Z), sim, out _);

    internal static JumpEdge? TryVerifySinglePortalEdge(
        CourseScene scene,
        SurfaceGraph graph,
        int fromNodeId,
        int toNodeId,
        MovementProfile profile,
        bool allowSprint,
        bool avoidGoal)
    {
        if (fromNodeId < 0 || fromNodeId >= graph.Nodes.Count || toNodeId < 0 || toNodeId >= graph.Nodes.Count)
            return null;

        var a = graph.Nodes[fromNodeId];
        var b = graph.Nodes[toNodeId];
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        var options = new JumpPlannerOptions(Profile: profile, EnableConditionalSprintSkips: allowSprint);
        var scratchArc = new List<Vector3>(32);

        JumpEdge? edge = TryCreateBestJumpOrDropEdge(
            scene, graph, a, b, sim, options, scratchArc: scratchArc, allowYawSweep: true);

        if (edge == null && allowSprint)
        {
            Vector2 deltaXZ = new(b.Position.X - a.Position.X, b.Position.Z - a.Position.Z);
            float distXZ = deltaXZ.Length();
            if (distXZ > 0.25f)
            {
                Vector2 dirXZ = deltaXZ / distXZ;
                float heading = MathF.Atan2(dirXZ.X, dirXZ.Y);
                float sprintSpeed = FfxivPhysicsConstants.SprintSpeed;
                float sprintStartup = sprintSpeed * FfxivPhysicsConstants.JumpStartupDelay;
                float jumpRunwayBack = (sprintSpeed * sprintSpeed) / (2f * FfxivPhysicsConstants.GroundAcceleration) + 0.14f;

                Vector3 lip = FindForwardWalkableLip(scene, graph, a, dirXZ, MathF.Min(1.20f, MathF.Max(0f, distXZ - 0.55f)), sim);
                Vector3 trigPos = lip;
                Vector2 trigPlusXZ = new(lip.X - dirXZ.X * (sprintStartup + 0.06f), lip.Z - dirXZ.Y * (sprintStartup + 0.06f));
                Vector2 trigExactXZ = new(lip.X - dirXZ.X * sprintStartup, lip.Z - dirXZ.Y * sprintStartup);
                if (TraceWalkableRunway(scene, graph, a, lip, trigPlusXZ, sim, out Vector3 snappedPlus))
                    trigPos = snappedPlus;
                else if (TraceWalkableRunway(scene, graph, a, lip, trigExactXZ, sim, out Vector3 snappedExact))
                    trigPos = snappedExact;

                Vector3 rwPos = FindMaxWalkableBackRunway(scene, graph, a, trigPos, dirXZ, jumpRunwayBack, sim);
                edge = ValidateSimulatedManeuver(
                    scene, graph, a, b, JumpEdgeKind.Jump, SpeedMode.Sprint,
                    runwayStart: rwPos, takeoffTriggerPos: trigPos,
                    dirXZ, heading, sim, options,
                    standDuringStartup: false,
                    maxAcceptableCost: float.PositiveInfinity,
                    scratchArc: scratchArc,
                    runwayAlreadyValidated: true);

                if (edge == null)
                {
                    float midBack = MathF.Max(0.18f, sprintStartup * 0.45f);
                    Vector2 trigMidXZ = new(lip.X - dirXZ.X * midBack, lip.Z - dirXZ.Y * midBack);
                    Span<Vector3> fallbackTrigs = stackalloc Vector3[2];
                    int fbCount = 0;
                    if (TraceWalkableRunway(scene, graph, a, lip, trigMidXZ, sim, out Vector3 snappedMid))
                        fallbackTrigs[fbCount++] = snappedMid;
                    fallbackTrigs[fbCount++] = lip;

                    for (int fi = 0; fi < fbCount && edge == null; fi++)
                    {
                        Vector3 candTrig = fallbackTrigs[fi];
                        Vector3 fbRwPos = FindMaxWalkableBackRunway(scene, graph, a, candTrig, dirXZ, jumpRunwayBack, sim);
                        edge = ValidateSimulatedManeuver(
                            scene, graph, a, b, JumpEdgeKind.Jump, SpeedMode.Sprint,
                            runwayStart: fbRwPos, takeoffTriggerPos: candTrig,
                            dirXZ, heading, sim, options,
                            standDuringStartup: false,
                            maxAcceptableCost: float.PositiveInfinity,
                            scratchArc: scratchArc,
                            runwayAlreadyValidated: true);
                    }
                }
            }
        }

        if (edge == null)
            return null;
        if (!allowSprint && edge.Speed == SpeedMode.Sprint)
            return null;
        if (avoidGoal)
        {
            if (scene.Goal.ContainsPoint(edge.LandingPoint, extraRadius: 0.25f))
                return null;
            for (int i = 0; i < edge.ArcPoints.Count; i++)
            {
                if (scene.Goal.ContainsPoint(edge.ArcPoints[i], extraRadius: 0.25f))
                    return null;
            }
        }

        return edge;
    }
}
