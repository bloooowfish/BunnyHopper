using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Runtime;

public sealed partial class LiveAutoPilotController
{
    private const float TrophyDwellStandRadiusXZ = 0.24f;
    private bool _dwellCenterCrossed;

    private bool TryEvaluateWalkSegment(
        LiveCourseStateSnapshot course,
        PlannedRoute route,
        RouteSegment seg,
        LivePlayerSnapshot player,
        SpeedMode cruise,
        float dt,
        out AutoPilotOutput output)
    {
        output = default;
        if (_walkHopActive)
        {
            if (player.State is JumpState.Ascending or JumpState.Falling)
            {
                _walkHopLeftGround = true;
                int hopWpIdx = Math.Clamp(_autoWpIdx, 0, Math.Max(0, seg.Waypoints.Count - 1));
                Vector3 hopWp = seg.Waypoints.Count > 0 ? seg.Waypoints[hopWpIdx] : player.Position;
                Vector2 hopDir = _walkHopDir.LengthSquared() > 1e-6f ? _walkHopDir : HorizontalDir(player.Position, hopWp);
                _subState = AutoPilotSubState.Walking;
                _lastStatusText = "Airborne (uphill ledge hop)";
                output = MakeControlOutput(hopDir, _walkHopSpeed, false, false, false);
                return true;
            }

            if ((_walkHopLeftGround && player.State == JumpState.Grounded) ||
                (!_walkHopLeftGround && player.TimeSec - _lastWalkHopTime > 0.30f))
            {
                _walkHopActive = false;
                _walkHopLeftGround = false;
                _walkHopDir = Vector2.Zero;
                _walkHopSpeed = SpeedMode.Walk;
                _postHopWideSearch = true;
            }
        }

        if (player.State is JumpState.Ascending or JumpState.Falling)
        {
            if (_autoSegIdx + 1 < route.Segments.Count &&
                route.Segments[_autoSegIdx + 1] is { Kind: RouteSegmentKind.Updraft, Maneuver: { } nextUp } &&
                HorizontalDist(player.Position, nextUp.RunwayStart) <= 2.25f &&
                MathF.Abs(player.Position.Y - nextUp.RunwayStart.Y) <= 2.5f)
            {
                _wasInLaunchFlight = true;
                _subState = AutoPilotSubState.InLaunchFlight;
                _lastStatusText = "Updraft airborne";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
                return true;
            }

            if (!_fellDuringWalk)
                _fellStartPos = player.Position;
            _fellDuringWalk = true;
            _subState = AutoPilotSubState.Walking;
            _lastStatusText = "Walk interrupted (airborne)";
            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
            return true;
        }

        if (_fellDuringWalk && player.State == JumpState.Grounded)
        {
            float targetY = _autoWpIdx < seg.Waypoints.Count ? seg.Waypoints[_autoWpIdx].Y : _fellStartPos.Y;
            float effectiveTargetDy = MathF.Abs(player.Position.Y - targetY);
            if (_autoWpIdx > 0 && _autoWpIdx < seg.Waypoints.Count)
            {
                Vector3 prevWp = seg.Waypoints[_autoWpIdx - 1];
                Vector3 curWp = seg.Waypoints[_autoWpIdx];
                effectiveTargetDy = MathF.Min(effectiveTargetDy, MathF.Abs(player.Position.Y - prevWp.Y));
                Vector2 chordXZ = new(curWp.X - prevWp.X, curWp.Z - prevWp.Z);
                float chordLenSq = chordXZ.LengthSquared();
                if (chordLenSq > 1e-4f)
                {
                    float frac = Math.Clamp(
                        Vector2.Dot(new Vector2(player.Position.X - prevWp.X, player.Position.Z - prevWp.Z), chordXZ) / chordLenSq,
                        0f, 1f);
                    float expectedY = prevWp.Y + (curWp.Y - prevWp.Y) * frac;
                    effectiveTargetDy = MathF.Min(effectiveTargetDy, MathF.Abs(player.Position.Y - expectedY));
                }
            }

            float dropY = _fellStartPos.Y - player.Position.Y;
            float dropXZ = HorizontalDist(_fellStartPos, player.Position);
            bool benignMicroStep = dropY <= 0.35f && dropXZ <= 0.90f && effectiveTargetDy <= 0.55f;
            if (benignMicroStep ||
                (_microDropRecoveriesInSeg < 4 && dropY <= 0.55f && dropXZ <= 1.05f && effectiveTargetDy <= 0.65f))
            {
                _fellDuringWalk = false;
                if (!benignMicroStep)
                    _microDropRecoveriesInSeg++;
            }
            else if (dropY <= 1.25f && dropXZ <= 2.20f)
            {
                bool plannedDownhillStep = false;
                int scanStart = Math.Max(0, _autoWpIdx - 1);
                int scanEnd = Math.Min(seg.Waypoints.Count - 2, _autoWpIdx + 2);
                for (int k = scanStart; k <= scanEnd; k++)
                {
                    Vector3 a = seg.Waypoints[k];
                    Vector3 b = seg.Waypoints[k + 1];
                    if (b.Y >= _fellStartPos.Y - 0.25f)
                        continue;
                    Vector2 ab = new(b.X - a.X, b.Z - a.Z);
                    float abLenSq = ab.LengthSquared();
                    float frac = abLenSq > 1e-4f
                        ? Math.Clamp(Vector2.Dot(new Vector2(player.Position.X - a.X, player.Position.Z - a.Z), ab) / abLenSq, 0f, 1f)
                        : 0f;
                    Vector2 projXZ = new Vector2(a.X, a.Z) + ab * frac;
                    float projY = a.Y + (b.Y - a.Y) * frac;
                    float distXZ = Vector2.Distance(new Vector2(player.Position.X, player.Position.Z), projXZ);
                    if (distXZ <= 0.65f && MathF.Abs(player.Position.Y - projY) <= 0.45f)
                    {
                        plannedDownhillStep = true;
                        _fellDuringWalk = false;
                        if (k + 1 < seg.Waypoints.Count && frac > 0.75f)
                            _autoWpIdx = Math.Max(_autoWpIdx, k + 1);
                        break;
                    }
                }
                if (!plannedDownhillStep)
                {
                    _fellDuringWalk = false;
                    _lastStatusText = "Walk landed unexpectedly; replanning";
                    output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                    return true;
                }
            }
            else
            {
                _fellDuringWalk = false;
                _lastStatusText = "Walk landed unexpectedly; replanning";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                return true;
            }
        }

        // A bypass slides ~1.5y along the riser and can still come back to the same spot: only climbing is progress
        if (_walkSnagBypassAttempts > 0 && player.Position.Y >= _walkSnagBypassOrigin.Y + 0.20f)
            _walkSnagBypassAttempts = 0;

        if (_walkSnagBypassTimer > 0f)
        {
            _walkSnagBypassTimer = MathF.Max(0f, _walkSnagBypassTimer - dt);
            if (player.State == JumpState.Grounded && _walkSnagBypassDir.LengthSquared() > 1e-6f)
            {
                _subState = AutoPilotSubState.Walking;
                _lastStatusText = $"Snag bypass seg {_autoSegIdx + 1} wp {_autoWpIdx + 1}";
                output = MakeControlOutput(_walkSnagBypassDir, _walkSnagBypassSpeed, false, false, false);
                return true;
            }
        }

        AdvanceWalkForwardProjection(seg, route, course, player.Position, _postHopWideSearch);
        _postHopWideSearch = false;

        if (Options.WaitForTrophyAck && player.State == JumpState.Grounded && seg.Waypoints.Count > 0)
        {
            TrackedTrophySlot? missedAnchorTrophy = null;
            float bestAnchorDist = float.MaxValue;
            int maxScanWp = Math.Min(_autoWpIdx, seg.Waypoints.Count - 1);
            for (int w = 0; w <= maxScanWp; w++)
            {
                if (!HasUncollectedWaypointTrophy(course, seg.Waypoints[w], 1.15f, 1.35f, out var cand) || cand == null)
                    continue;
                if (!IsTrophyAnchoredAtWaypoint(seg, w, cand.Position, 1.15f, 1.35f, route, _autoSegIdx))
                    continue;

                bool playerPastAnchor = w < _autoWpIdx;
                if (!playerPastAnchor && w + 1 < seg.Waypoints.Count)
                {
                    Vector3 a = seg.Waypoints[w];
                    Vector3 b = seg.Waypoints[w + 1];
                    Vector2 abXZ = new(b.X - a.X, b.Z - a.Z);
                    float abLen = abXZ.Length();
                    if (abLen > 0.05f)
                    {
                        float along = Vector2.Dot(new Vector2(player.Position.X - a.X, player.Position.Z - a.Z), abXZ / abLen);
                        if (along > 0.05f)
                            playerPastAnchor = true;
                    }
                }
                if (!playerPastAnchor)
                    continue;

                float dToT = HorizontalDist(player.Position, cand.Position);
                if (dToT <= 2.50f &&
                    MathF.Abs(player.Position.Y - cand.Position.Y) <= 1.35f &&
                    (cand.Position.Y - player.Position.Y) <= FfxivPhysicsConstants.MaxStepHeight &&
                    HasContinuousWalkableFloor(LiveCollisionMesh, player.Position, cand.Position) &&
                    dToT < bestAnchorDist)
                {
                    bestAnchorDist = dToT;
                    missedAnchorTrophy = cand;
                }
            }
            if (missedAnchorTrophy != null)
            {
                _committedWalkTrophyEntityId = missedAnchorTrophy.EntityId;
                Vector2 dirToTrophy = bestAnchorDist > 1e-4f
                    ? new Vector2((missedAnchorTrophy.Position.X - player.Position.X) / bestAnchorDist, (missedAnchorTrophy.Position.Z - player.Position.Z) / bestAnchorDist)
                    : Vector2.Zero;
                SpeedMode anchorSpd = bestAnchorDist <= TrophyDwellStandRadiusXZ
                    ? SpeedMode.Stand
                    : (bestAnchorDist <= 0.80f ? SpeedMode.Walk : cruise);
                _subState = AutoPilotSubState.TrophyDwell;
                _lastStatusText = anchorSpd == SpeedMode.Stand
                    ? $"Waiting trophy ACK ({bestAnchorDist:F2}y)"
                    : $"Collecting platform trophy ({bestAnchorDist:F2}y)";
                output = MakeControlOutput(dirToTrophy, anchorSpd, false, false, false);
                return true;
            }
        }

        bool advancedSegment = false;
        string? walkNote = null;
        while (_autoWpIdx < seg.Waypoints.Count)
        {
            Vector3 wp = seg.Waypoints[_autoWpIdx];
            float dXZ = HorizontalDist(player.Position, wp);
            float dY = MathF.Abs(player.Position.Y - wp.Y);

            bool isGoalFinal = _autoSegIdx == route.Segments.Count - 1 && _autoWpIdx == seg.Waypoints.Count - 1;
            float maxAllowedDy = isGoalFinal
                ? 2.50f
                : MathF.Max(1.50f, MathF.Min(3.80f, dXZ * 0.70f + 0.80f));
            float effectiveDy = dY;
            if (!isGoalFinal && _autoWpIdx > 0)
            {
                Vector3 prevWp = seg.Waypoints[_autoWpIdx - 1];
                Vector2 chordXZ = new(wp.X - prevWp.X, wp.Z - prevWp.Z);
                float chordLenSq = chordXZ.LengthSquared();
                if (chordLenSq > 1e-4f)
                {
                    float frac = Math.Clamp(
                        Vector2.Dot(new Vector2(player.Position.X - prevWp.X, player.Position.Z - prevWp.Z), chordXZ) / chordLenSq,
                        0f, 1f);
                    float expectedY = prevWp.Y + (wp.Y - prevWp.Y) * frac;
                    effectiveDy = MathF.Min(dY, MathF.Abs(player.Position.Y - expectedY));
                }
            }
            if (effectiveDy > maxAllowedDy &&
                player.State == JumpState.Grounded &&
                MathF.Abs(player.Velocity.Y) < 2.0f)
            {
                float distFromCourseStartXZ = HorizontalDist(player.Position, course.StartPosition);
                float distFromCourseStartY = MathF.Abs(player.Position.Y - course.StartPosition.Y);
                if (_autoSegIdx == 0 &&
                    _autoWpIdx == 0 &&
                    course.CollectedTrophyCount == 0 &&
                    !LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(course.TerritoryId, player.Position, course.EntryLaunchPadPosition, out _) &&
                    ((dY > 8.0f && dXZ > 15.0f && course.StartPosition == Vector3.Zero) ||
                     (course.StartPosition != Vector3.Zero && distFromCourseStartY > 8.0f && distFromCourseStartXZ > 15.0f)))
                {
                    Stop(AutoPilotSubState.PausedOnStuck, $"In lobby / off-course (dXZ={dXZ:F1}y, dY={dY:F1}y) - enter start pad first");
                    output = MakeIdleOutput();
                    return true;
                }

                _lastStatusText = $"Walk height mismatch (dY={effectiveDy:F2}y); replanning";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                return true;
            }

            bool rollingNext = _autoSegIdx + 1 < route.Segments.Count &&
                               BallisticJumpPlanner.IsRollingApproachEligible(seg, route.Segments[_autoSegIdx + 1], cruise, player.Position);

            bool isJumpTail = _autoWpIdx == seg.Waypoints.Count - 1 &&
                              _autoSegIdx + 1 < route.Segments.Count &&
                              route.Segments[_autoSegIdx + 1].Maneuver != null;

            MovementProfile walkEffProfile = Options.EnableDynamicSpeedAdaptation
                ? ((player.HasJog || player.HasSprint || player.HasMoonspore) ? MovementProfile.Jog : MovementProfile.Run)
                : course.ActiveProfile;

            bool closedLoopSmoothHandoff = false;
            bool moderateTurnCruiseHandoff = false;
            JumpEdge? adaptedNextManeuver = null;
            Vector2 nextJumpDirForCurve = Vector2.Zero;
            Vector3 nextRunwayStartForCurve = default;
            float nextRunwaySpanForCurve = 0f;
            if (isJumpTail)
            {
                var nextSeg = route.Segments[_autoSegIdx + 1];
                var rawNextM = nextSeg.Maneuver!;
                var nextM = Options.EnableDynamicSpeedAdaptation
                    ? DynamicJumpAdapter.AdaptEdgeForSpeed(rawNextM, walkEffProfile, player.HasSprint, player.HasMoonspore)
                    : rawNextM;
                adaptedNextManeuver = nextM;
                if (Options.UseClosedLoopDriver)
                {
                    Vector3 nextLip = nextM.LipOrigin != default ? nextM.LipOrigin : nextM.TakeoffPoint;
                    float runwaySpan = HorizontalDist(nextM.RunwayStart, nextLip);
                    Vector2 jumpDir = new(MathF.Sin(nextM.HeadingRad), MathF.Cos(nextM.HeadingRad));
                    nextJumpDirForCurve = jumpDir;
                    nextRunwayStartForCurve = nextM.RunwayStart;
                    nextRunwaySpanForCurve = runwaySpan;
                    Vector2 inDir = Vector2.Zero;
                    float toRunwayXZ = HorizontalDist(player.Position, nextM.RunwayStart);
                    if (toRunwayXZ >= 0.20f)
                    {
                        inDir = new Vector2((nextM.RunwayStart.X - player.Position.X) / toRunwayXZ, (nextM.RunwayStart.Z - player.Position.Z) / toRunwayXZ);
                    }
                    else if (seg.Waypoints.Count >= 2)
                    {
                        Vector3 prevWp = seg.Waypoints[^2];
                        Vector3 tailWp = seg.Waypoints[^1];
                        float lastLen = HorizontalDist(prevWp, tailWp);
                        if (lastLen > 1e-4f)
                            inDir = new Vector2((tailWp.X - prevWp.X) / lastLen, (tailWp.Z - prevWp.Z) / lastLen);
                    }
                    float cosIn = inDir != Vector2.Zero ? Vector2.Dot(inDir, jumpDir) : -1f;
                    float effNextCruise = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(nextM.Speed, walkEffProfile, player.HasSprint, player.HasMoonspore);
                    float minSmoothTargetSpd = MathF.Min(5.8f, effNextCruise - 0.80f);
                    bool fullCruiseNext = nextSeg.Kind == RouteSegmentKind.DropOff
                        ? (nextM.MaxLiftoffSpeed <= 0.1f || nextM.MaxLiftoffSpeed >= effNextCruise - 0.15f)
                        : (runwaySpan >= 0.30f && nextM.TargetLiftoffSpeed >= minSmoothTargetSpd);
                    closedLoopSmoothHandoff =
                        nextSeg.Kind is RouteSegmentKind.Jump or RouteSegmentKind.DropOff &&
                        !nextM.StandDuringStartup &&
                        nextM.Speed is SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore &&
                        fullCruiseNext &&
                        cosIn >= 0.68f;
                    moderateTurnCruiseHandoff =
                        !rollingNext &&
                        !closedLoopSmoothHandoff &&
                        dt <= 0.020f &&
                        MaxRecentFrameDt <= 0.024f &&
                        nextSeg.Kind == RouteSegmentKind.Jump &&
                        !nextM.StandDuringStartup &&
                        !nextM.RequiresPrecisionAlign &&
                        nextM.Speed is SpeedMode.Jog or SpeedMode.Run or SpeedMode.Sprint or SpeedMode.Moonspore &&
                        runwaySpan >= 0.36f &&
                        nextM.SafeLateralHalfWidth >= 0.20f &&
                        nextM.TargetLiftoffSpeed >= MathF.Min(5.8f, effNextCruise - 0.35f) &&
                        (nextM.MaxLiftoffSpeed <= 0.1f || nextM.MaxLiftoffSpeed >= effNextCruise - 0.08f) &&
                        cosIn >= 0.45f;
                }
            }

            if (isGoalFinal &&
                HorizontalDist(player.Position, course.GoalPosition) <= 2.25f &&
                MathF.Abs(player.Position.Y - course.GoalPosition.Y) <= 2.0f &&
                HasGenuinelyUnvisitedNonGoalTrophy(course, out _))
            {
                if (_prematureGoalReplanAtCount != course.ReplanCount)
                {
                    _prematureGoalReplanAtCount = course.ReplanCount;
                    _subState = AutoPilotSubState.Walking;
                    _lastStatusText = $"Uncollected trophies remain ({course.CollectedTrophyCount}/{course.DiscoveredTrophyCount}); replanning";
                    output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, requestReplan: true);
                    return true;
                }

                Stop(AutoPilotSubState.PausedOnStuck, "Paused before Goal: missed trophy behind one-way drop (respawn to collect)");
                output = MakeIdleOutput();
                return true;
            }

            bool smoothNext = rollingNext || closedLoopSmoothHandoff;
            if (isJumpTail)
            {
                TrackedTrophySlot? missedPlatformTrophy = null;
                float bestMissedDist = float.MaxValue;
                for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
                {
                    var t = course.TrackedTrophies[ti];
                    if (t.Collected || IsTrophyPendingOrTimedOut(course, t.EntityId))
                        continue;
                    bool nearSegWp = false;
                    for (int w = 0; w < seg.Waypoints.Count; w++)
                    {
                        if (HorizontalDist(seg.Waypoints[w], t.Position) <= 1.35f &&
                            MathF.Abs(seg.Waypoints[w].Y - t.Position.Y) <= 1.35f)
                        {
                            nearSegWp = true;
                            break;
                        }
                    }
                    if (!nearSegWp)
                        continue;
                    float dToT = HorizontalDist(player.Position, t.Position);
                    if (dToT < bestMissedDist)
                    {
                        bestMissedDist = dToT;
                        missedPlatformTrophy = t;
                    }
                }
                bool hasSkippedUncollectedTrophy = missedPlatformTrophy != null;

                if (missedPlatformTrophy != null &&
                    player.State == JumpState.Grounded &&
                    bestMissedDist <= 2.50f &&
                    MathF.Abs(player.Position.Y - missedPlatformTrophy.Position.Y) <= 1.35f &&
                    (missedPlatformTrophy.Position.Y - player.Position.Y) <= FfxivPhysicsConstants.MaxStepHeight &&
                    HasContinuousWalkableFloor(LiveCollisionMesh, player.Position, missedPlatformTrophy.Position))
                {
                    _committedWalkTrophyEntityId = missedPlatformTrophy.EntityId;
                    Vector2 dirToTrophy = bestMissedDist > 1e-4f
                        ? new Vector2((missedPlatformTrophy.Position.X - player.Position.X) / bestMissedDist, (missedPlatformTrophy.Position.Z - player.Position.Z) / bestMissedDist)
                        : Vector2.Zero;
                    _subState = AutoPilotSubState.TrophyDwell;
                    _lastStatusText = $"Collecting platform trophy ({bestMissedDist:F2}y) before maneuver";
                    output = MakeControlOutput(dirToTrophy, bestMissedDist <= 0.80f ? SpeedMode.Walk : cruise, false, false, false);
                    return true;
                }

                var nextManeuver = adaptedNextManeuver ?? route.Segments[_autoSegIdx + 1].Maneuver!;
                float tailAllowedDy = MathF.Max(0.35f, MathF.Abs(nextManeuver.TakeoffPoint.Y - nextManeuver.RunwayStart.Y) * 0.6f + 0.35f);
                float distToNextRwXZ = HorizontalDist(player.Position, nextManeuver.RunwayStart);
                float sweptDistToNextRwXZ = (_hasPrevTickPos && (smoothNext || moderateTurnCruiseHandoff))
                    ? DistPointToSegmentXZ(nextManeuver.RunwayStart, _prevTickPlayerPos, player.Position)
                    : distToNextRwXZ;
                bool insideRollingRunwayCorridor = false;
                bool insideModerateTurnCorridor = false;
                if (smoothNext || moderateTurnCruiseHandoff)
                {
                    Vector2 jDir = new(MathF.Sin(nextManeuver.HeadingRad), MathF.Cos(nextManeuver.HeadingRad));
                    Vector2 fromRw = new(player.Position.X - nextManeuver.RunwayStart.X, player.Position.Z - nextManeuver.RunwayStart.Z);
                    float rwLen = HorizontalDist(nextManeuver.RunwayStart, nextManeuver.TakeoffPoint);
                    float along = Vector2.Dot(fromRw, jDir);
                    float lat = MathF.Abs(fromRw.X * jDir.Y - fromRw.Y * jDir.X);
                    float vSpd = player.SpeedXZ;
                    float cosVel = vSpd > 0.25f ? (player.Velocity.X * jDir.X + player.Velocity.Z * jDir.Y) / vSpd : 1f;
                    if (smoothNext)
                        insideRollingRunwayCorridor = along >= -0.10f && along <= MathF.Max(0.25f, rwLen - 0.10f) && lat <= 0.22f && cosVel >= 0.80f;
                    else
                        insideModerateTurnCorridor = along >= -0.06f && along <= MathF.Max(0.18f, rwLen * 0.55f) && lat <= MathF.Max(0.08f, MathF.Min(0.15f, nextManeuver.SafeLateralHalfWidth * 0.70f)) && cosVel >= 0.78f;
                }
                bool tightPrecisionNext = !smoothNext && !moderateTurnCruiseHandoff &&
                    (nextManeuver.RequiresPrecisionAlign ||
                     nextManeuver.StandDuringStartup ||
                     HorizontalDist(nextManeuver.RunwayStart, nextManeuver.TakeoffPoint) < 0.25f);
                float walkStepDt = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(SpeedMode.Walk, walkEffProfile, player.HasSprint, player.HasMoonspore) * dt;
                float tightHandoff = MathF.Max(0.075f, walkStepDt * 1.05f);
                float earlyHandoffRad = smoothNext
                    ? 0.35f
                    : (moderateTurnCruiseHandoff
                        ? MathF.Max(0.18f, player.SpeedXZ * dt * 0.85f)
                        : ((tightPrecisionNext && player.SpeedXZ > 0.35f) ? tightHandoff : 0.14f));
                if (!hasSkippedUncollectedTrophy &&
                    MathF.Abs(player.Position.Y - nextManeuver.RunwayStart.Y) <= tailAllowedDy &&
                    (sweptDistToNextRwXZ <= earlyHandoffRad || insideRollingRunwayCorridor || insideModerateTurnCorridor))
                {
                    _autoSegIdx++;
                    _autoWpIdx = 0;
                    ResetManeuverState();
                    advancedSegment = true;
                    break;
                }
            }

            bool sharpCorner = IsSharpCorner(seg, _autoWpIdx, player.Position, dXZ);
            bool steepUphillBend = false;
            bool tightClusterBend = false;
            if (!isJumpTail && _autoWpIdx > 0 && _autoWpIdx + 1 < seg.Waypoints.Count)
            {
                Vector3 prevWp = seg.Waypoints[_autoWpIdx - 1];
                Vector3 nextWp = seg.Waypoints[_autoWpIdx + 1];
                Vector2 inV = new(wp.X - prevWp.X, wp.Z - prevWp.Z);
                Vector2 outV = new(nextWp.X - wp.X, nextWp.Z - wp.Z);
                float inLen = inV.Length();
                float outLen = outV.Length();
                if (inLen > 1e-3f && outLen > 1e-3f)
                {
                    float turnCos = Vector2.Dot(inV / inLen, outV / outLen);
                    float outSlope = (nextWp.Y - wp.Y) / MathF.Max(0.25f, outLen);
                    if (turnCos < 0.35f && nextWp.Y - wp.Y > 0.28f && outSlope > 0.45f && outLen <= 1.80f)
                        steepUphillBend = true;
                    if (turnCos < 0.25f && inLen <= 0.45f && outLen <= 0.45f)
                        tightClusterBend = true;
                }
            }
            bool mandatoryLandingStep = IsMandatoryLandingWp0(course, route, seg, player.Position);
            float tolXZ = (isJumpTail && smoothNext)
                ? 0.24f
                : ((steepUphillBend || tightClusterBend)
                    ? MathF.Min(tightClusterBend ? 0.08f : 0.055f, Options.CornerArriveToleranceXZ)
                    : ((isJumpTail || sharpCorner) ? Options.CornerArriveToleranceXZ : Options.WalkArriveToleranceXZ));
            if (mandatoryLandingStep)
                tolXZ = MathF.Min(tolXZ, 0.06f);
            float walkStepDtTol = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(SpeedMode.Walk, walkEffProfile, player.HasSprint, player.HasMoonspore) * dt;
            float minWalkFrameTol = walkStepDtTol * 0.60f;
            tolXZ = MathF.Max(tolXZ, minWalkFrameTol);
            if (!isJumpTail && !isGoalFinal && !sharpCorner && !mandatoryLandingStep && !steepUphillBend && !tightClusterBend)
            {
                tolXZ = MathF.Max(tolXZ, MathF.Min(0.28f, player.SpeedXZ * dt * 0.95f));
            }
            float tolY = isGoalFinal ? 1.50f : 0.65f;
            float sweptDXZ = (_hasPrevTickPos && !(isJumpTail && !smoothNext && !moderateTurnCruiseHandoff))
                ? DistPointToSegmentXZ(wp, _prevTickPlayerPos, player.Position)
                : dXZ;
            bool uphillStepPending = wp.Y > player.Position.Y + 0.22f && dXZ <= 0.85f && ((wp.Y - player.Position.Y) / MathF.Max(0.20f, dXZ)) > 0.42f;
            bool arrivedWp = uphillStepPending
                ? (sweptDXZ <= 0.10f && dY <= 0.45f) || (sweptDXZ <= tolXZ && dY <= 0.18f) || (sweptDXZ <= 0.045f && dXZ <= 0.065f && dY <= tolY)
                : (sweptDXZ <= tolXZ && dY <= tolY);

            // On top of the waypoint but on another layer: walking cannot fix that. No speed condition, the body
            // oscillates at ~3 y/s here. Normal waypoint passes stay below 0.13s.
            if (!arrivedWp &&
                !isGoalFinal &&
                player.State == JumpState.Grounded &&
                dXZ <= MathF.Max(0.15f, tolXZ) &&
                dY > tolY)
            {
                _layerMismatchTimer += MathF.Min(dt, 0.05f);
                if (_layerMismatchTimer >= LayerMismatchReplanSec)
                {
                    _layerMismatchTimer = 0f;
                    _lastStatusText = $"Waypoint on another layer (dY={dY:F2}); replanning";
                    output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, requestReplan: true);
                    return true;
                }
            }
            else
            {
                _layerMismatchTimer = 0f;
            }

            if (arrivedWp)
            {
                if (Options.WaitForTrophyAck &&
                    player.State == JumpState.Grounded &&
                    HasUncollectedWaypointTrophy(course, wp, 0.95f, 1.35f, out var wpTrophy) &&
                    wpTrophy != null &&
                    IsTrophyAnchoredAtWaypoint(seg, _autoWpIdx, wpTrophy.Position, 0.95f, 1.35f, route, _autoSegIdx))
                {
                    float dToWpTrophy = HorizontalDist(player.Position, wpTrophy.Position);
                    if (MathF.Abs(player.Position.Y - wpTrophy.Position.Y) <= 1.35f &&
                        (wpTrophy.Position.Y - player.Position.Y) <= FfxivPhysicsConstants.MaxStepHeight &&
                        HasContinuousWalkableFloor(LiveCollisionMesh, player.Position, wpTrophy.Position))
                    {
                        _committedWalkTrophyEntityId = wpTrophy.EntityId;
                        Vector2 dirToWpTrophy = dToWpTrophy > 1e-4f
                            ? new Vector2((wpTrophy.Position.X - player.Position.X) / dToWpTrophy, (wpTrophy.Position.Z - player.Position.Z) / dToWpTrophy)
                            : Vector2.Zero;
                        SpeedMode wpTrophySpd = dToWpTrophy <= TrophyDwellStandRadiusXZ
                            ? SpeedMode.Stand
                            : (dToWpTrophy <= 0.80f ? SpeedMode.Walk : cruise);
                        _subState = AutoPilotSubState.TrophyDwell;
                        _lastStatusText = dToWpTrophy <= TrophyDwellStandRadiusXZ
                            ? $"Waiting trophy ACK ({dToWpTrophy:F2}y)"
                            : $"Stepping into trophy ({dToWpTrophy:F2}y)";
                        output = MakeControlOutput(dirToWpTrophy, wpTrophySpd, false, false, false);
                        return true;
                    }
                }

                _autoWpIdx++;
                _microDropRecoveriesInSeg = 0;
                _walkSnagBypassTimer = 0f;
                _walkSnagBypassDir = Vector2.Zero;
                _walkSnagBypassAttempts = 0;
                _walkHopAfterBackstep = false;
                continue;
            }

            if (_lastWalkSegForHop != _autoSegIdx || _lastWalkWpForHop != _autoWpIdx)
            {
                _lastWalkSegForHop = _autoSegIdx;
                _lastWalkWpForHop = _autoWpIdx;
                _walkBlockTimer = 0f;
                _walkFlatBlockTimer = 0f;
                _walkSnagBypassTimer = 0f;
                _walkSnagBypassDir = Vector2.Zero;
                _walkSnagBypassAttempts = 0;
                _walkHopCountForWp = 0;
                _walkHopAfterBackstep = false;
            }

            Vector2 dir = dXZ > 1e-5f
                ? new Vector2((wp.X - player.Position.X) / dXZ, (wp.Z - player.Position.Z) / dXZ)
                : Vector2.Zero;

            if (_walkHopAfterBackstep &&
                player.State == JumpState.Grounded &&
                (player.Velocity.X * dir.X + player.Velocity.Z * dir.Y) >= 2.0f &&
                dXZ > tolXZ &&
                dXZ <= 1.20f &&
                wp.Y > player.Position.Y + 0.15f)
            {
                _walkHopAfterBackstep = false;
                if (TrySelectSafeWalkHop(seg, _autoWpIdx, player, walkEffProfile, dir, requireClimb: true, out Vector2 safeBackHopDir, out SpeedMode safeBackHopSpd))
                {
                    _walkHopCountForWp++;
                    _lastWalkHopTime = player.TimeSec;
                    _walkBlockTimer = 0f;
                    _walkHopDir = safeBackHopDir;
                    _walkHopSpeed = safeBackHopSpd;
                    _walkHopActive = true;
                    _walkHopLeftGround = false;
                    _subState = AutoPilotSubState.Walking;
                    _lastStatusText = $"Running uphill hop seg {_autoSegIdx + 1} wp {_autoWpIdx + 1}";
                    output = MakeControlOutput(safeBackHopDir, safeBackHopSpd, true, false, false);
                    return true;
                }
            }

            float forwardVel = dXZ > 1e-5f ? (player.Velocity.X * dir.X + player.Velocity.Z * dir.Y) : player.SpeedXZ;
            bool hasDownstreamClimb = _autoWpIdx + 1 < seg.Waypoints.Count &&
                                      seg.Waypoints[_autoWpIdx + 1].Y > player.Position.Y + 0.32f &&
                                      HorizontalDist(player.Position, seg.Waypoints[_autoWpIdx + 1]) <= 1.50f;

            if ((wp.Y > player.Position.Y + 0.22f || hasDownstreamClimb) &&
                (player.SpeedXZ < 1.0f || forwardVel < 0.65f) &&
                !arrivedWp &&
                dXZ <= 2.20f &&
                player.State == JumpState.Grounded)
            {
                _walkBlockTimer += MathF.Min(dt, 0.045f);
                // A snag at another place starts a new count
                if (_walkBlockTimer >= 0.16f && _walkSnagBypassAttempts > 0 && HorizontalDist(player.Position, _walkSnagBypassOrigin) >= 0.28f)
                    _walkSnagBypassAttempts = 0;
                if (_walkBlockTimer >= 0.16f &&
                    _walkSnagBypassAttempts < 2 &&
                    player.SpeedXZ < 0.35f &&
                    LiveCollisionMesh != null &&
                    dir.LengthSquared() > 1e-6f)
                {
                    ComputeDownstreamWalkCorridorTarget(seg, _autoWpIdx, player.Position, dir, out Vector2 corridorDir, out Vector3 lookTarget);
                    if (TryFindGroundedUphillUnsnagDir(LiveCollisionMesh, walkEffProfile, player.Position, dir, corridorDir, lookTarget, out Vector2 unsnagDir))
                    {
                        _walkSnagBypassOrigin = player.Position;
                        _walkSnagBypassAttempts++;
                        _walkSnagBypassDir = unsnagDir;
                        _walkSnagBypassSpeed = SpeedMode.Run;
                        _walkSnagBypassTimer = 0.22f;
                        _walkBlockTimer = 0.04f;
                        _subState = AutoPilotSubState.Walking;
                        _lastStatusText = $"Uphill snag bypass seg {_autoSegIdx + 1} wp {_autoWpIdx + 1}";
                        output = MakeControlOutput(unsnagDir, SpeedMode.Run, false, false, false);
                        return true;
                    }
                }
                if (_walkBlockTimer >= 0.22f &&
                    _walkHopCountForWp >= 1 &&
                    _walkHopCountForWp < 3 &&
                    player.SpeedXZ < 0.35f &&
                    _walkSnagBypassAttempts < 2 &&
                    LiveCollisionMesh != null &&
                    dir.LengthSquared() > 1e-6f)
                {
                    Vector2 backDir = (_autoWpIdx > 0 && HorizontalDist(player.Position, seg.Waypoints[_autoWpIdx - 1]) >= 0.30f)
                        ? HorizontalDir(player.Position, seg.Waypoints[_autoWpIdx - 1])
                        : -dir;
                    Vector3 back25 = new(player.Position.X + backDir.X * 0.25f, player.Position.Y, player.Position.Z + backDir.Y * 0.25f);
                    Vector3 back48 = new(player.Position.X + backDir.X * 0.48f, player.Position.Y, player.Position.Z + backDir.Y * 0.48f);
                    bool hasB25 = LiveCollisionMesh.RaycastDown(back25.X, player.Position.Y + 0.65f, back25.Z, 1.20f, out RaycastHit bHit25, walkableOnly: true) &&
                                  MathF.Abs(bHit25.Point.Y - player.Position.Y) <= 0.55f;
                    bool hasB48 = LiveCollisionMesh.RaycastDown(back48.X, player.Position.Y + 0.65f, back48.Z, 1.20f, out RaycastHit bHit48, walkableOnly: true) &&
                                  MathF.Abs(bHit48.Point.Y - player.Position.Y) <= 0.55f;
                    if (hasB25 || hasB48)
                    {
                        _walkSnagBypassOrigin = player.Position;
                        _walkSnagBypassAttempts++;
                        _walkSnagBypassDir = backDir;
                        _walkSnagBypassSpeed = SpeedMode.Walk;
                        _walkSnagBypassTimer = 0.14f;
                        _walkBlockTimer = 0.14f;
                        _walkHopAfterBackstep = true;
                        _subState = AutoPilotSubState.Walking;
                        _lastStatusText = $"Back-step momentum seg {_autoSegIdx + 1} wp {_autoWpIdx + 1}";
                        output = MakeControlOutput(backDir, SpeedMode.Walk, false, false, false);
                        return true;
                    }
                }
                if (_walkBlockTimer >= 0.22f &&
                    _walkHopCountForWp < 3 &&
                    player.TimeSec - _lastWalkHopTime >= 0.65f)
                {
                    if (TrySelectSafeWalkHop(seg, _autoWpIdx, player, walkEffProfile, dir, requireClimb: true, out Vector2 safeHopDir, out SpeedMode safeHopSpd))
                    {
                        _walkHopCountForWp++;
                        _lastWalkHopTime = player.TimeSec;
                        _walkBlockTimer = 0f;
                        _walkHopDir = safeHopDir;
                        _walkHopSpeed = safeHopSpd;
                        _walkHopActive = true;
                        _walkHopLeftGround = false;
                        _subState = AutoPilotSubState.Walking;
                        _lastStatusText = $"Uphill ledge hop seg {_autoSegIdx + 1} wp {_autoWpIdx + 1}";
                        output = MakeControlOutput(safeHopDir, safeHopSpd, true, false, false);
                        return true;
                    }

                    _walkHopAfterBackstep = false;
                    _walkHopCountForWp = 3;
                }
                if (_walkBlockTimer >= 0.45f)
                {
                    _walkBlockTimer = 0f;
                    _lastStatusText = "Walk blocked near cliff; replanning";
                    output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, requestReplan: true);
                    return true;
                }
            }
            else
            {
                _walkBlockTimer = forwardVel >= 1.50f ? 0f : MathF.Max(0f, _walkBlockTimer - MathF.Min(dt, 0.045f));
            }

            bool canWallSnagSkip = !isJumpTail &&
                                   !isGoalFinal &&
                                   !hasDownstreamClimb &&
                                   !(Options.WaitForTrophyAck && HasUncollectedWaypointTrophy(course, wp, 1.15f, 1.35f, out _)) &&
                                   _autoWpIdx + 1 < seg.Waypoints.Count &&
                                   MathF.Abs(wp.Y - player.Position.Y) <= 0.35f &&
                                   player.SpeedXZ < 0.35f &&
                                   dXZ > tolXZ &&
                                   dXZ <= 0.75f &&
                                   player.State == JumpState.Grounded;
            bool wallSnagDirectionOk = false;
            if (canWallSnagSkip)
            {
                Vector3 nextWp = seg.Waypoints[_autoWpIdx + 1];
                float nextDy = MathF.Abs(nextWp.Y - player.Position.Y);
                float nextDxz = HorizontalDist(player.Position, nextWp);
                Vector2 toNext = nextDxz > 1e-4f
                    ? new Vector2((nextWp.X - player.Position.X) / nextDxz, (nextWp.Z - player.Position.Z) / nextDxz)
                    : Vector2.Zero;
                bool directionCompatible = dir == Vector2.Zero || toNext == Vector2.Zero || Vector2.Dot(dir, toNext) > -0.50f;
                wallSnagDirectionOk = nextDy <= 0.75f && nextDxz <= 4.0f && directionCompatible;
            }

            bool canFlatBoulderHop = !isJumpTail &&
                                     !isGoalFinal &&
                                     player.State == JumpState.Grounded &&
                                     player.SpeedXZ < 0.25f &&
                                     dXZ > tolXZ &&
                                     dXZ <= 2.20f &&
                                     MathF.Abs(wp.Y - player.Position.Y) <= 0.55f;

            bool generalFlatStall = player.State == JumpState.Grounded &&
                                    player.SpeedXZ < 0.25f &&
                                    dXZ > tolXZ;
            if (wallSnagDirectionOk || canFlatBoulderHop || generalFlatStall)
            {
                _walkFlatBlockTimer += MathF.Min(dt, 0.045f);
                if (wallSnagDirectionOk && _walkFlatBlockTimer >= 0.22f)
                {
                    int skippedWp = _autoWpIdx;
                    _autoWpIdx++;
                    _walkFlatBlockTimer = 0f;
                    _walkBlockTimer = 0f;
                    walkNote = $"Wall-snag skip seg {_autoSegIdx + 1} wp {skippedWp + 1}->{_autoWpIdx + 1}";
                    continue;
                }

                if (canFlatBoulderHop &&
                    _walkFlatBlockTimer >= 0.45f &&
                    _walkHopCountForWp < (_walkSnagBypassAttempts > 0 ? 2 : 1) &&
                    player.TimeSec - _lastWalkHopTime >= 0.80f &&
                    dXZ >= 0.45f &&
                    TrySelectSafeWalkHop(seg, _autoWpIdx, player, walkEffProfile, dir, requireClimb: false, out Vector2 safeFlatHopDir, out SpeedMode safeFlatHopSpd))
                {
                    _walkHopDir = safeFlatHopDir;
                    _walkHopSpeed = safeFlatHopSpd;
                    _walkHopActive = true;
                    _walkHopLeftGround = false;
                    _walkHopCountForWp++;
                    _lastWalkHopTime = player.TimeSec;
                    _walkFlatBlockTimer = 0f;
                    _subState = AutoPilotSubState.Walking;
                    _lastStatusText = $"Flat-boulder hop seg {_autoSegIdx + 1} wp {_autoWpIdx + 1}";
                    output = MakeControlOutput(safeFlatHopDir, safeFlatHopSpd, true, false, false);
                    return true;
                }

                if (_walkFlatBlockTimer >= 0.24f &&
                    _walkSnagBypassAttempts < 4 &&
                    LiveCollisionMesh != null &&
                    dir.LengthSquared() > 1e-6f)
                {
                    ReadOnlySpan<float> bypassDegs = [90f, -90f, 120f, -120f, 180f];
                    for (int bi = 0; bi < bypassDegs.Length; bi++)
                    {
                        int idx = (bi + _walkSnagBypassAttempts) % bypassDegs.Length;
                        float rad = bypassDegs[idx] * (MathF.PI / 180f);
                        float cosB = MathF.Cos(rad);
                        float sinB = MathF.Sin(rad);
                        Vector2 candDir = new(dir.X * cosB - dir.Y * sinB, dir.X * sinB + dir.Y * cosB);
                        Vector3 probe22 = new(player.Position.X + candDir.X * 0.22f, player.Position.Y, player.Position.Z + candDir.Y * 0.22f);
                        Vector3 probe42 = new(player.Position.X + candDir.X * 0.42f, player.Position.Y, player.Position.Z + candDir.Y * 0.42f);
                        if (LiveCollisionMesh.RaycastDown(probe22.X, player.Position.Y + 0.65f, probe22.Z, 1.15f, out RaycastHit hit22, walkableOnly: true) &&
                            MathF.Abs(hit22.Point.Y - player.Position.Y) <= 0.45f &&
                            LiveCollisionMesh.RaycastDown(probe42.X, player.Position.Y + 0.65f, probe42.Z, 1.15f, out RaycastHit hit42, walkableOnly: true) &&
                            MathF.Abs(hit42.Point.Y - player.Position.Y) <= 0.62f &&
                            MathF.Abs(hit42.Point.Y - hit22.Point.Y) <= 0.40f &&
                            SurfaceGraphBuilder.HasBodyWallClearance(hit42.Point, LiveCollisionMesh, radius: 0.24f))
                        {
                            _walkSnagBypassOrigin = player.Position;
                            _walkSnagBypassAttempts++;
                            _walkSnagBypassDir = candDir;
                            _walkSnagBypassSpeed = SpeedMode.Walk;
                            _walkSnagBypassTimer = 0.20f;
                            _walkFlatBlockTimer = 0.10f;
                            _subState = AutoPilotSubState.Walking;
                            _lastStatusText = $"Snag bypass seg {_autoSegIdx + 1} wp {_autoWpIdx + 1}";
                            output = MakeControlOutput(candDir, SpeedMode.Walk, false, false, false);
                            return true;
                        }
                    }
                }
            }
            else
            {
                _walkFlatBlockTimer = 0f;
            }

            float cruiseSpdVal = CharacterPhysicsSimulator.GetSpeedValue(cruise, walkEffProfile, player.HasSprint);
            float slowRadius = MathF.Max(player.HasMoonspore ? 0.44f : 0.28f, cruiseSpdVal * dt * 1.65f);
            float mandatorySlowRadius = MathF.Max(0.22f, cruiseSpdVal * dt * 1.45f);
            float tightBendSlowRadius = MathF.Max(0.30f, cruiseSpdVal * dt * 1.50f);
            bool approachingUncollectedTrophy = false;
            if (cruiseSpdVal * dt * 1.50f > 0.36f && dXZ < cruiseSpdVal * dt * 1.50f)
            {
                for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
                {
                    var t = course.TrackedTrophies[ti];
                    if (!t.Collected && HorizontalDist(wp, t.Position) <= 0.45f && MathF.Abs(wp.Y - t.Position.Y) <= 1.2f)
                    {
                        approachingUncollectedTrophy = true;
                        break;
                    }
                }
            }
            bool moderateCornerOrSteepDown = false;
            if (_autoWpIdx + 1 < seg.Waypoints.Count && dXZ > 1e-4f)
            {
                Vector3 nextWp = seg.Waypoints[_autoWpIdx + 1];
                Vector2 v1 = new(wp.X - player.Position.X, wp.Z - player.Position.Z);
                Vector2 v2 = new(nextWp.X - wp.X, nextWp.Z - wp.Z);
                float len1 = v1.Length();
                float dNextXZ = v2.Length();
                if (len1 > 1e-4f && dNextXZ > 1e-4f)
                {
                    if (Vector2.Dot(v1 / len1, v2 / dNextXZ) < 0.45f &&
                        dXZ < MathF.Max(0.28f, cruiseSpdVal * dt * 2.0f))
                    {
                        moderateCornerOrSteepDown = true;
                    }
                }
                if ((nextWp.Y - wp.Y) < -0.30f &&
                    (wp.Y - nextWp.Y) / MathF.Max(0.25f, dNextXZ) > 0.55f &&
                    dXZ < MathF.Max(0.35f, cruiseSpdVal * dt * 2.0f))
                {
                    moderateCornerOrSteepDown = true;
                }
            }
            bool useSlowWalk = (mandatoryLandingStep && dXZ < mandatorySlowRadius) ||
                               ((steepUphillBend || tightClusterBend) && dXZ < tightBendSlowRadius) ||
                               moderateCornerOrSteepDown ||
                               approachingUncollectedTrophy ||
                               (((isJumpTail && !rollingNext && !closedLoopSmoothHandoff && !moderateTurnCruiseHandoff) || sharpCorner) && dXZ < slowRadius);
            SpeedMode walkSpd = useSlowWalk ? SpeedMode.Walk : cruise;

            if (moderateTurnCruiseHandoff &&
                !approachingUncollectedTrophy &&
                dXZ <= 0.42f &&
                nextJumpDirForCurve != Vector2.Zero &&
                LiveCollisionMesh != null)
            {
                float leadOffset = Math.Clamp((0.42f - dXZ) * 0.50f, 0f, MathF.Min(0.16f, nextRunwaySpanForCurve * 0.45f));
                if (leadOffset > 0.01f)
                {
                    Vector3 leadPt = nextRunwayStartForCurve + new Vector3(nextJumpDirForCurve.X, 0f, nextJumpDirForCurve.Y) * leadOffset;
                    if (LiveCollisionMesh.RaycastDown(leadPt.X, nextRunwayStartForCurve.Y + 0.55f, leadPt.Z, 1.0f, out RaycastHit leadHit, walkableOnly: true) &&
                        MathF.Abs(leadHit.Point.Y - nextRunwayStartForCurve.Y) <= 0.24f)
                    {
                        Vector2 toLead = new(leadPt.X - player.Position.X, leadPt.Z - player.Position.Z);
                        float leadLen = toLead.Length();
                        if (leadLen > 1e-4f)
                            dir = toLead / leadLen;
                    }
                }
            }

            bool autoSprintOnWalk = !useSlowWalk &&
                                    player.TimeSec - _lastSprintTriggerTime >= 0.30f &&
                                    AutonomousSprintAdvisor.ShouldTriggerAutonomousSprint(
                                        in player,
                                        route,
                                        _autoSegIdx,
                                        _autoWpIdx,
                                        Options.EnableAutonomousSprint);
            if (autoSprintOnWalk)
                _lastSprintTriggerTime = player.TimeSec;

            _subState = AutoPilotSubState.Walking;
            _lastStatusText = autoSprintOnWalk
                ? (!player.HasJog ? "Bootstrapping Sprint (20s -> permanent Jog)" : "Opportunistic Sprint on straightaway")
                : (walkNote ?? $"Walk seg {_autoSegIdx + 1}/{route.Segments.Count} wp {_autoWpIdx + 1}/{seg.Waypoints.Count} ({dXZ:F2}y)");
            output = MakeControlOutput(dir, walkSpd, false, autoSprintOnWalk, false);
            return true;
        }

        if (advancedSegment)
            return false;

        if (_autoWpIdx >= seg.Waypoints.Count)
        {
            if (Options.WaitForTrophyAck && player.State == JumpState.Grounded && seg.Waypoints.Count > 0)
            {
                TrackedTrophySlot? segEndTrophy = null;
                float bestSegEndDist = float.MaxValue;
                for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
                {
                    var t = course.TrackedTrophies[ti];
                    if (t.Collected || IsTrophyPendingOrTimedOut(course, t.EntityId))
                        continue;
                    bool nearSegWp = false;
                    float minSegWpDist = float.MaxValue;
                    for (int wi = 0; wi < seg.Waypoints.Count; wi++)
                    {
                        float dWp = HorizontalDist(seg.Waypoints[wi], t.Position);
                        if (dWp <= 1.25f &&
                            MathF.Abs(seg.Waypoints[wi].Y - t.Position.Y) <= 1.35f)
                        {
                            nearSegWp = true;
                            if (dWp < minSegWpDist)
                                minSegWpDist = dWp;
                        }
                    }
                    if (!nearSegWp)
                        continue;
                    bool downstreamWalkOwnsTrophy = false;
                    for (int ns = _autoSegIdx + 1; ns < route.Segments.Count && route.Segments[ns].Kind == RouteSegmentKind.Walk; ns++)
                    {
                        var nextWalkSeg = route.Segments[ns];
                        for (int nw = 0; nw < nextWalkSeg.Waypoints.Count; nw++)
                        {
                            if (MathF.Abs(nextWalkSeg.Waypoints[nw].Y - t.Position.Y) <= 1.35f &&
                                HorizontalDist(nextWalkSeg.Waypoints[nw], t.Position) <= minSegWpDist + 0.05f)
                            {
                                downstreamWalkOwnsTrophy = true;
                                break;
                            }
                        }
                        if (downstreamWalkOwnsTrophy)
                            break;
                    }
                    if (downstreamWalkOwnsTrophy)
                        continue;
                    float dToT = HorizontalDist(player.Position, t.Position);
                    if (dToT <= 2.50f &&
                        MathF.Abs(player.Position.Y - t.Position.Y) <= 1.35f &&
                        (t.Position.Y - player.Position.Y) <= FfxivPhysicsConstants.MaxStepHeight &&
                        HasContinuousWalkableFloor(LiveCollisionMesh, player.Position, t.Position) &&
                        dToT < bestSegEndDist)
                    {
                        bestSegEndDist = dToT;
                        segEndTrophy = t;
                    }
                }
                if (segEndTrophy != null)
                {
                    _committedWalkTrophyEntityId = segEndTrophy.EntityId;
                    _autoWpIdx = seg.Waypoints.Count - 1;
                    Vector2 dirToSegEndTrophy = bestSegEndDist > 1e-4f
                        ? new Vector2((segEndTrophy.Position.X - player.Position.X) / bestSegEndDist, (segEndTrophy.Position.Z - player.Position.Z) / bestSegEndDist)
                        : Vector2.Zero;
                    SpeedMode segEndSpd = bestSegEndDist <= TrophyDwellStandRadiusXZ
                        ? SpeedMode.Stand
                        : (bestSegEndDist <= 0.80f ? SpeedMode.Walk : cruise);
                    _subState = AutoPilotSubState.TrophyDwell;
                    _lastStatusText = segEndSpd == SpeedMode.Stand
                        ? $"Waiting trophy ACK ({bestSegEndDist:F2}y)"
                        : $"Collecting platform trophy ({bestSegEndDist:F2}y)";
                    output = MakeControlOutput(dirToSegEndTrophy, segEndSpd, false, false, false);
                    return true;
                }
            }

            _autoSegIdx++;
            _autoWpIdx = 0;
            ResetManeuverState();
            return false;
        }
        output = default;
        return false;
    }

    private bool TryEvaluateSpeedBoostSegment(
        RouteSegment seg,
        LivePlayerSnapshot player,
        SpeedMode cruise,
        out AutoPilotOutput output)
    {
        output = default;
        Vector3 target = seg.Waypoints.Count > 0 ? seg.Waypoints[0] : player.Position;
        float dXZ = HorizontalDist(player.Position, target);
        float dY = MathF.Abs(player.Position.Y - target.Y);

        if (player.HasMoonspore || (dXZ <= 0.45f && dY <= 0.85f))
        {
            _autoSegIdx++;
            _autoWpIdx = 0;
            ResetManeuverState();
            return false;
        }

        Vector2 dir = dXZ > 1e-5f
            ? new Vector2((target.X - player.Position.X) / dXZ, (target.Z - player.Position.Z) / dXZ)
            : Vector2.Zero;
        _subState = AutoPilotSubState.SpeedBoostPad;
        _lastStatusText = $"Approaching Moonspore pad ({dXZ:F2}y)";
        output = MakeControlOutput(dir, dXZ < 0.30f ? SpeedMode.Walk : cruise, false, false, false);
        return true;
    }

    private bool TryEvaluateUpdraftSegment(
        LiveCourseStateSnapshot course,
        PlannedRoute route,
        RouteSegment seg,
        LivePlayerSnapshot player,
        SpeedMode cruise,
        float dt,
        out AutoPilotOutput output)
    {
        output = default;
        var m = seg.Maneuver!;
        if (player.State == JumpState.Grounded &&
            HorizontalDist(player.Position, m.LandingPoint) <= 2.50f &&
            MathF.Abs(player.Position.Y - m.LandingPoint.Y) <= 1.50f &&
            HorizontalDist(player.Position, m.RunwayStart) > 2.50f &&
            _autoSegIdx + 1 < route.Segments.Count)
        {
            _autoSegIdx++;
            _autoWpIdx = 0;
            ResetManeuverState();
            return false;
        }

        if (MathF.Abs(player.Position.Y - m.RunwayStart.Y) > 3.5f && !player.IsJumping)
        {
            _lastStatusText = "Updraft height mismatch; replanning";
            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
            return true;
        }

        float dXZ = HorizontalDist(player.Position, m.RunwayStart);
        if (player.IsJumping && dXZ <= 1.8f)
        {
            _updraftStandTimer = 0f;
            _wasInLaunchFlight = true;
            _subState = AutoPilotSubState.InLaunchFlight;
            _lastStatusText = "Updraft airborne";
            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
            return true;
        }

        if (dXZ <= 0.45f || (_standingOnUpdraft && dXZ <= 0.80f))
        {
            _standingOnUpdraft = true;
            _updraftStandTimer += dt;
            if (_updraftStandTimer >= 13.5f)
            {
                _updraftStandTimer = 0f;
                _standingOnUpdraft = false;
                _subState = AutoPilotSubState.ApproachUpdraft;
                _lastStatusText = "Updraft launch timeout; replanning";
                output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
                return true;
            }
            _subState = AutoPilotSubState.ApproachUpdraft;
            _lastStatusText = $"Standing on updraft ({dXZ:F2}y)";
            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, false);
            return true;
        }

        _standingOnUpdraft = false;
        _updraftStandTimer = 0f;
        Vector2 dir = dXZ > 1e-5f
            ? new Vector2((m.RunwayStart.X - player.Position.X) / dXZ, (m.RunwayStart.Z - player.Position.Z) / dXZ)
            : Vector2.Zero;
        _subState = AutoPilotSubState.ApproachUpdraft;
        _lastStatusText = $"Approaching updraft ({dXZ:F2}y)";
        output = MakeControlOutput(dir, dXZ < 1.00f ? SpeedMode.Walk : cruise, false, false, false);
        return true;
    }

    private bool TryGetTrophyDwellOutput(
        LiveCourseStateSnapshot course,
        LivePlayerSnapshot player,
        float dt,
        out AutoPilotOutput output)
    {
        if (player.State != JumpState.Grounded)
        {
            output = default;
            return false;
        }

        // Prune confirmed or expired async-flushed trophies
        if (_dwellAsyncFlushedAtSec.Count > 0)
        {
            List<uint>? toRemove = null;
            foreach (var kv in _dwellAsyncFlushedAtSec)
            {
                bool confirmed = false;
                for (int i = 0; i < course.TrackedTrophies.Count; i++)
                {
                    if (course.TrackedTrophies[i].EntityId == kv.Key && course.TrackedTrophies[i].Collected)
                    {
                        confirmed = true;
                        break;
                    }
                }
                if (confirmed || (course.SessionTimeSec - kv.Value) >= Options.AsyncTrophyPendingWindowSec)
                {
                    toRemove ??= new List<uint>(2);
                    toRemove.Add(kv.Key);
                }
            }
            if (toRemove != null)
            {
                for (int i = 0; i < toRemove.Count; i++)
                    _dwellAsyncFlushedAtSec.Remove(toRemove[i]);
            }
        }

        if (_committedWalkTrophyEntityId != 0)
        {
            bool stillValidCommitted = false;
            for (int i = 0; i < course.TrackedTrophies.Count; i++)
            {
                var ct = course.TrackedTrophies[i];
                if (ct.EntityId != _committedWalkTrophyEntityId)
                    continue;
                if (ct.Collected || _dwellTimedOutEntities.Contains(ct.EntityId))
                    break;
                if (_dwellAsyncFlushedAtSec.TryGetValue(ct.EntityId, out float cFlushedAt) &&
                    (course.SessionTimeSec - cFlushedAt) < Options.AsyncTrophyPendingWindowSec)
                    break;
                float cdXZ = HorizontalDist(player.Position, ct.Position);
                float cdY = MathF.Abs(player.Position.Y - ct.Position.Y);
                if (cdXZ <= 2.60f &&
                    cdY <= 1.45f &&
                    (ct.Position.Y - player.Position.Y) <= FfxivPhysicsConstants.MaxStepHeight + 0.10f &&
                    HasContinuousWalkableFloor(LiveCollisionMesh, player.Position, ct.Position))
                {
                    stillValidCommitted = true;
                }
                break;
            }
            if (!stillValidCommitted)
                _committedWalkTrophyEntityId = 0;
        }

        TrackedTrophySlot? closeTrophy = null;
        float bestDist = float.MaxValue;

        for (int i = 0; i < course.TrackedTrophies.Count; i++)
        {
            var t = course.TrackedTrophies[i];
            if (t.Collected || _dwellTimedOutEntities.Contains(t.EntityId))
                continue;
            if (_dwellAsyncFlushedAtSec.TryGetValue(t.EntityId, out float flushedAt) &&
                (course.SessionTimeSec - flushedAt) < Options.AsyncTrophyPendingWindowSec)
            {
                continue;
            }

            float dXZ = HorizontalDist(player.Position, t.Position);
            float dY = MathF.Abs(player.Position.Y - t.Position.Y);
            float climbNeededCand = t.Position.Y - player.Position.Y;
            bool isCommitted = _committedWalkTrophyEntityId != 0 && t.EntityId == _committedWalkTrophyEntityId;
            float maxMatchXZ = isCommitted
                ? 2.60f
                : ((_dwellEntityId != 0 && t.EntityId == _dwellEntityId)
                    ? 0.65f
                    : (climbNeededCand > 0.46f ? 1.10f : 0.42f));
            float maxMatchDY = isCommitted ? 1.45f : 1.35f;
            if (dXZ <= maxMatchXZ && dY <= maxMatchDY && dXZ < bestDist)
            {
                bestDist = dXZ;
                closeTrophy = t;
            }
        }

        if (closeTrophy == null)
        {
            _dwellEntityId = 0;
            _dwellTimer = 0f;
            _dwellStallTimer = 0f;
            _dwellFlushHoldTimer = 0f;
            _dwellCenterCrossed = false;
            output = default;
            return false;
        }

        bool isNewDwellEntity = _dwellEntityId != closeTrophy.EntityId;
        if (isNewDwellEntity)
        {
            _dwellEntityId = closeTrophy.EntityId;
            _dwellTimer = 0f;
            _dwellEntryY = player.Position.Y;
            _dwellStallTimer = 0f;
            _dwellFlushHoldTimer = 0f;
            _dwellCenterCrossed = false;
        }
        else if (player.Position.Y > _dwellEntryY)
        {
            _dwellEntryY = player.Position.Y;
        }

        _dwellTimer += dt;
        if (_dwellTimer >= Options.TrophyAckWaitTimeoutSec)
        {
            _dwellTimedOutEntities.Add(closeTrophy.EntityId);
            if (_committedWalkTrophyEntityId == closeTrophy.EntityId)
                _committedWalkTrophyEntityId = 0;
            _dwellEntityId = 0;
            _dwellTimer = 0f;
            _dwellStallTimer = 0f;
            _dwellCenterCrossed = false;
            output = default;
            return false;
        }

        float climbNeeded = closeTrophy.Position.Y - player.Position.Y;
        bool bevelSlipDetected = player.Position.Y < closeTrophy.Position.Y - 0.10f &&
                                 (_dwellEntryY - player.Position.Y) > 0.045f;

        if (bevelSlipDetected)
        {
            _dwellCenterCrossed = false;
        }
        else if (isNewDwellEntity)
        {
            _dwellCenterCrossed = bestDist <= TrophyDwellStandRadiusXZ;
        }
        else if (bestDist <= TrophyDwellStandRadiusXZ)
        {
            _dwellCenterCrossed = true;
        }

        if (bestDist > TrophyDwellStandRadiusXZ && _dwellTimer > 0.06f)
        {
            if (player.SpeedXZ < 0.15f)
                _dwellStallTimer += dt;
            else if (player.SpeedXZ >= 0.25f)
                _dwellStallTimer = 0f;
        }

        // Case A (Incident 2 prevention): Player landed on an unclimbable lower rim/step below the trophy floor.
        // Never fire a blind hop off narrow terrain or push Walk into a vertical pillar wall; abort cleanly to replan.
        bool unclimbableRimStall = climbNeeded > 0.46f &&
                                   (climbNeeded > FfxivPhysicsConstants.MaxStepHeight + bestDist * 0.85f ||
                                    bevelSlipDetected ||
                                    _dwellStallTimer >= 0.18f);
        if (unclimbableRimStall)
        {
            _dwellTimedOutEntities.Add(closeTrophy.EntityId);
            if (_committedWalkTrophyEntityId == closeTrophy.EntityId)
                _committedWalkTrophyEntityId = 0;
            _dwellEntityId = 0;
            _dwellTimer = 0f;
            _dwellStallTimer = 0f;
            _dwellCenterCrossed = false;
            _subState = AutoPilotSubState.TrophyDwell;
            _lastStatusText = "Trophy above unclimbable rim; replanning";
            output = MakeControlOutput(Vector2.Zero, SpeedMode.Stand, false, false, true);
            return true;
        }

        // Case B (Calibrated 0.50y server pickup trigger): stop completely (SpeedMode.Stand) once inside 0.38y
        // to trigger immediate client Tx op=466 flush instead of 333ms straight-line packet tunneling,
        // or immediately if any downward bevel slip or wall stall occurs.
        bool holdAfterCross = _dwellCenterCrossed && bestDist <= 0.46f;
        bool needGentleStepIn = bestDist > TrophyDwellStandRadiusXZ && !holdAfterCross && !bevelSlipDetected && _dwellStallTimer < 0.18f;

        bool canFlushAsyncAck = (_dwellCenterCrossed && bestDist <= 0.28f) ||
                                (_dwellStallTimer >= 0.18f && bestDist <= 0.36f);
        if (canFlushAsyncAck && !bevelSlipDetected)
        {
            _dwellFlushHoldTimer += dt;
            if (Options.UseAsyncTrophyAck &&
                course.PacketTrackingActive &&
                course.CurrentLegSpans.Count == 0 &&
                _dwellFlushHoldTimer >= Options.AsyncTrophyFlushHoldSec &&
                (player.SpeedXZ <= 0.35f || _dwellFlushHoldTimer >= 0.095f))
            {
                _dwellAsyncFlushedAtSec[closeTrophy.EntityId] = course.SessionTimeSec;
                _dwellEntityId = 0;
                _dwellTimer = 0f;
                _dwellFlushHoldTimer = 0f;
                _dwellStallTimer = 0f;
                _dwellCenterCrossed = false;
                output = default;
                return false;
            }
        }
        else
        {
            _dwellFlushHoldTimer = 0f;
        }

        Vector2 dir = needGentleStepIn
            ? new Vector2((closeTrophy.Position.X - player.Position.X) / bestDist, (closeTrophy.Position.Z - player.Position.Z) / bestDist)
            : Vector2.Zero;
        SpeedMode spd = needGentleStepIn
            ? (bestDist > 0.80f ? CharacterPhysicsSimulator.GetBaseCruiseSpeedMode(course.ActiveProfile) : SpeedMode.Walk)
            : SpeedMode.Stand;

        _subState = AutoPilotSubState.TrophyDwell;
        _lastStatusText = needGentleStepIn
            ? $"Stepping into trophy ({bestDist:F2}y)"
            : $"Waiting trophy ACK ({bestDist:F2}y, {_dwellTimer:F1}s)";
        output = MakeControlOutput(dir, spd, false, false, false);
        return true;
    }

    private static bool TryGetSafePassThroughWalkDirection(
        PlannedRoute? route,
        int startSegIdx,
        int startWpIdx,
        Vector3 playerPos,
        Vector3 trophyPos,
        out Vector2 glideDirXZ)
    {
        glideDirXZ = Vector2.Zero;
        if (route == null || startSegIdx < 0 || startSegIdx >= route.Segments.Count)
            return false;
        if (route.Segments[startSegIdx].Kind != RouteSegmentKind.Walk)
            return false;

        List<Vector3> pts = new();
        int firstWpToInclude = Math.Max(0, startWpIdx - 1);
        for (int s = startSegIdx; s < route.Segments.Count; s++)
        {
            var seg = route.Segments[s];
            if (seg.Kind != RouteSegmentKind.Walk)
                break;

            int fromWp = s == startSegIdx ? firstWpToInclude : 0;
            for (int w = fromWp; w < seg.Waypoints.Count; w++)
            {
                Vector3 wp = seg.Waypoints[w];
                if (pts.Count == 0 || Vector3.DistanceSquared(pts[^1], wp) > 1e-4f)
                    pts.Add(wp);
            }
        }

        if (pts.Count < 2)
            return false;

        int bestSeg = -1;
        float bestSegT = 0f;
        float bestDistSq = float.MaxValue;
        for (int i = 0; i + 1 < pts.Count; i++)
        {
            Vector2 a = new(pts[i].X, pts[i].Z);
            Vector2 b = new(pts[i + 1].X, pts[i + 1].Z);
            Vector2 ab = b - a;
            float lenSq = ab.LengthSquared();
            float t = lenSq > 1e-6f
                ? Math.Clamp(Vector2.Dot(new Vector2(trophyPos.X - a.X, trophyPos.Z - a.Y), ab) / lenSq, 0f, 1f)
                : 0f;
            Vector2 projXZ = a + ab * t;
            float projY = pts[i].Y + (pts[i + 1].Y - pts[i].Y) * t;
            if (MathF.Abs(projY - trophyPos.Y) > 0.65f)
                continue;
            float dx = projXZ.X - trophyPos.X;
            float dz = projXZ.Y - trophyPos.Z;
            float dSq = dx * dx + dz * dz;
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestSeg = i;
                bestSegT = t;
            }
        }

        if (bestSeg < 0 || bestDistSq > 1.25f * 1.25f)
            return false;

        Vector3 trophyProj = Vector3.Lerp(pts[bestSeg], pts[bestSeg + 1], bestSegT);
        int firstForwardWpIdx = bestSeg + 1;

        Vector2 polylineFallbackDir = Vector2.Zero;
        for (int i = firstForwardWpIdx; i < pts.Count; i++)
        {
            Vector2 segVec = new(pts[i].X - pts[i - 1].X, pts[i].Z - pts[i - 1].Z);
            float segLen = segVec.Length();
            if (segLen <= 1e-3f)
                continue;
            Vector2 segDir = segVec / segLen;
            if (polylineFallbackDir == Vector2.Zero)
                polylineFallbackDir = segDir;

            Vector2 toWp = new(pts[i].X - playerPos.X, pts[i].Z - playerPos.Z);
            float toWpLen = toWp.Length();
            if (toWpLen >= 0.25f && Vector2.Dot(toWp, segDir) > 0.05f)
            {
                glideDirXZ = toWp / toWpLen;
                break;
            }
        }
        if (glideDirXZ == Vector2.Zero)
        {
            if (polylineFallbackDir == Vector2.Zero)
                return false;
            glideDirXZ = polylineFallbackDir;
        }

        const float MaxCheckDist = 1.85f;
        const float MinRequiredWalkDist = 1.80f;
        const float MaxCoplanarDeltaY = 0.45f;
        const float MinTurnDot = 0.35f;
        const float TurnCheckStartDist = 0.30f;

        Vector2 refDir = Vector2.Zero;
        float coplanarWalkDist = 0f;
        Vector3 prevPt = trophyProj;

        for (int i = firstForwardWpIdx; i < pts.Count; i++)
        {
            Vector3 wp = pts[i];
            Vector2 stepXZ = new(wp.X - prevPt.X, wp.Z - prevPt.Z);
            float stepLen = stepXZ.Length();
            if (stepLen <= 1e-3f)
            {
                prevPt = wp;
                continue;
            }

            Vector2 stepDir = stepXZ / stepLen;
            float nextDist = coplanarWalkDist + stepLen;

            if (coplanarWalkDist < MaxCheckDist)
            {
                if (nextDist <= MaxCheckDist)
                {
                    if (MathF.Abs(wp.Y - trophyPos.Y) > MaxCoplanarDeltaY)
                        return false;
                }
                else
                {
                    float frac = (MaxCheckDist - coplanarWalkDist) / stepLen;
                    float checkY = prevPt.Y + (wp.Y - prevPt.Y) * frac;
                    if (MathF.Abs(checkY - trophyPos.Y) > MaxCoplanarDeltaY)
                        return false;
                }

                if (refDir == Vector2.Zero)
                {
                    refDir = stepDir;
                    if (Vector2.Dot(glideDirXZ, refDir) < MinTurnDot)
                        return false;
                }
                else if (nextDist > TurnCheckStartDist && Vector2.Dot(refDir, stepDir) < MinTurnDot)
                {
                    return false;
                }
            }

            if (MathF.Abs(wp.Y - trophyPos.Y) > MaxCoplanarDeltaY)
                break;

            coplanarWalkDist = nextDist;
            prevPt = wp;
            if (coplanarWalkDist >= MinRequiredWalkDist && coplanarWalkDist >= MaxCheckDist)
                return true;
        }

        return coplanarWalkDist >= MinRequiredWalkDist;
    }

    private void AdvanceWalkCursorDuringTrophyGlide(PlannedRoute? route, Vector3 playerPos)
    {
        if (route == null || _autoSegIdx < 0 || _autoSegIdx >= route.Segments.Count)
            return;

        for (int iter = 0; iter < 4 && _autoSegIdx < route.Segments.Count; iter++)
        {
            var seg = route.Segments[_autoSegIdx];
            if (seg.Kind != RouteSegmentKind.Walk || seg.Waypoints.Count == 0)
                break;

            if (_autoWpIdx < 0)
                _autoWpIdx = 0;

            if (_autoWpIdx >= seg.Waypoints.Count)
            {
                if (_autoSegIdx + 1 < route.Segments.Count &&
                    route.Segments[_autoSegIdx + 1].Kind == RouteSegmentKind.Walk)
                {
                    _autoSegIdx++;
                    _autoWpIdx = 0;
                    continue;
                }
                break;
            }

            Vector3 wp = seg.Waypoints[_autoWpIdx];
            if (HorizontalDist(playerPos, wp) <= 0.28f && MathF.Abs(playerPos.Y - wp.Y) <= 0.45f)
            {
                if (_autoWpIdx + 1 < seg.Waypoints.Count)
                {
                    _autoWpIdx++;
                    continue;
                }
                if (_autoSegIdx + 1 < route.Segments.Count &&
                    route.Segments[_autoSegIdx + 1].Kind == RouteSegmentKind.Walk)
                {
                    _autoSegIdx++;
                    _autoWpIdx = 0;
                    continue;
                }
            }
            break;
        }
    }

    private static bool IsAlreadyDownstreamPastFlatWalkStart(
        RouteSegment seg,
        Vector3 pos,
        LiveCourseStateSnapshot? course)
    {
        if (seg.Kind != RouteSegmentKind.Walk || seg.Waypoints.Count < 2)
            return false;

        Vector3 wp0 = seg.Waypoints[0];
        Vector3 wp1 = seg.Waypoints[1];
        Vector2 chordXZ = new(wp1.X - wp0.X, wp1.Z - wp0.Z);
        float chordLen = chordXZ.Length();
        if (chordLen < 0.25f)
            return false;

        Vector2 dir = chordXZ / chordLen;
        Vector2 rel = new(pos.X - wp0.X, pos.Z - wp0.Z);
        float along = Vector2.Dot(rel, dir);
        float lat = MathF.Abs(rel.X * dir.Y - rel.Y * dir.X);
        if (along < 0.10f || along > chordLen + 0.15f || lat > 0.30f)
            return false;

        if (MathF.Abs(pos.Y - wp0.Y) > 0.25f ||
            MathF.Abs(wp1.Y - wp0.Y) > 0.22f ||
            (wp1.Y - pos.Y) > 0.20f)
        {
            return false;
        }

        if (HorizontalDist(pos, wp1) >= chordLen)
            return false;

        if (course != null)
        {
            for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
            {
                var t = course.TrackedTrophies[ti];
                if (!t.Collected &&
                    HorizontalDist(t.Position, wp0) <= 1.25f &&
                    MathF.Abs(t.Position.Y - wp0.Y) <= 1.35f)
                {
                    return false;
                }
            }
        }

        return true;
    }

    private bool IsMandatoryLandingWp0(
        LiveCourseStateSnapshot? course,
        PlannedRoute route,
        RouteSegment seg,
        Vector3 playerPos) =>
        _autoWpIdx == 0 &&
        seg.Waypoints.Count >= 2 &&
        _autoSegIdx > 0 &&
        route.Segments[_autoSegIdx - 1] is { Kind: RouteSegmentKind.Jump or RouteSegmentKind.DropOff, Maneuver: { } prevM } &&
        HorizontalDist(prevM.LandingPoint, seg.Waypoints[0]) >= 0.04f &&
        !IsAlreadyDownstreamPastFlatWalkStart(seg, playerPos, course);

    private static bool IsTrophyAnchoredAtWaypoint(
        RouteSegment seg,
        int wpIdx,
        Vector3 trophyPos,
        float maxXZ,
        float maxDY,
        PlannedRoute? route = null,
        int segIdx = -1)
    {
        if (wpIdx < 0 || wpIdx >= seg.Waypoints.Count)
            return false;
        Vector3 wp = seg.Waypoints[wpIdx];
        if (MathF.Abs(wp.Y - trophyPos.Y) > maxDY)
            return false;
        float distAtIdx = HorizontalDist(wp, trophyPos);
        if (distAtIdx > maxXZ)
            return false;

        for (int i = 0; i < seg.Waypoints.Count; i++)
        {
            if (i == wpIdx)
                continue;
            Vector3 other = seg.Waypoints[i];
            if (MathF.Abs(other.Y - trophyPos.Y) > maxDY)
                continue;
            float dOther = HorizontalDist(other, trophyPos);
            if (dOther < distAtIdx - 0.05f)
                return false;
            if (i > wpIdx && MathF.Abs(dOther - distAtIdx) <= 0.05f)
                return false;
        }

        if (route != null && segIdx >= 0)
        {
            for (int ns = segIdx + 1; ns < route.Segments.Count && route.Segments[ns].Kind == RouteSegmentKind.Walk; ns++)
            {
                var nextSeg = route.Segments[ns];
                for (int i = 0; i < nextSeg.Waypoints.Count; i++)
                {
                    Vector3 other = nextSeg.Waypoints[i];
                    if (MathF.Abs(other.Y - trophyPos.Y) > maxDY)
                        continue;
                    if (HorizontalDist(other, trophyPos) <= distAtIdx + 0.05f)
                        return false;
                }
            }

            if (segIdx - 1 >= 0 && route.Segments[segIdx - 1].Kind == RouteSegmentKind.Walk)
            {
                var prevSeg = route.Segments[segIdx - 1];
                for (int i = 0; i < prevSeg.Waypoints.Count; i++)
                {
                    Vector3 other = prevSeg.Waypoints[i];
                    if (MathF.Abs(other.Y - trophyPos.Y) > maxDY)
                        continue;
                    if (HorizontalDist(other, trophyPos) < distAtIdx - 0.05f)
                        return false;
                }
            }
        }
        return true;
    }

    private bool HasUncollectedWaypointTrophy(
        LiveCourseStateSnapshot course,
        Vector3 wp,
        float maxXZ,
        float maxDY,
        out TrackedTrophySlot? matchedTrophy)
    {
        matchedTrophy = null;
        float bestDist = float.MaxValue;
        for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
        {
            var t = course.TrackedTrophies[ti];
            if (t.Collected || IsTrophyPendingOrTimedOut(course, t.EntityId))
                continue;
            if (MathF.Abs(wp.Y - t.Position.Y) > maxDY)
                continue;
            float dXZ = HorizontalDist(wp, t.Position);
            if (dXZ <= maxXZ && dXZ < bestDist)
            {
                bestDist = dXZ;
                matchedTrophy = t;
            }
        }
        return matchedTrophy != null;
    }

    private void AdvanceWalkForwardProjection(RouteSegment seg, PlannedRoute route, LiveCourseStateSnapshot course, Vector3 pos, bool wideSearch)
    {
        if (seg.Waypoints.Count < 2 || IsMandatoryLandingWp0(course, route, seg, pos))
            return;

        if (wideSearch)
        {
            int targetIdx = _autoWpIdx;
            int maxLookahead = Math.Min(seg.Waypoints.Count - 1, _autoWpIdx + 6);
            for (int k = maxLookahead; k > _autoWpIdx; k--)
            {
                Vector3 w = seg.Waypoints[k];
                if (HorizontalDist(pos, w) <= 0.75f && MathF.Abs(pos.Y - w.Y) <= 0.75f)
                {
                    targetIdx = k;
                    break;
                }
            }

            int edgeLimit = Math.Min(seg.Waypoints.Count - 2, targetIdx + 5);
            for (int k = edgeLimit; k >= targetIdx; k--)
            {
                Vector3 a = seg.Waypoints[k];
                Vector3 b = seg.Waypoints[k + 1];
                Vector2 abXZ = new(b.X - a.X, b.Z - a.Z);
                float abLen = abXZ.Length();
                if (abLen <= 0.05f)
                    continue;

                Vector2 dirXZ = abXZ / abLen;
                Vector2 apXZ = new(pos.X - a.X, pos.Z - a.Z);
                float along = Vector2.Dot(apXZ, dirXZ);
                if (along < MathF.Min(0.35f, abLen * 0.45f) || along > abLen + 0.25f)
                    continue;

                float t = Math.Clamp(along / abLen, 0f, 1f);
                Vector3 proj = a + (b - a) * t;
                if (HorizontalDist(pos, proj) <= 0.75f && MathF.Abs(pos.Y - proj.Y) <= 0.75f)
                {
                    targetIdx = k + 1;
                    break;
                }
            }

            if (Options.WaitForTrophyAck && targetIdx > _autoWpIdx)
            {
                for (int m = _autoWpIdx; m < targetIdx; m++)
                {
                    if (HasUncollectedWaypointTrophy(course, seg.Waypoints[m], 0.95f, 1.35f, out var mTrophy) &&
                        mTrophy != null &&
                        IsTrophyAnchoredAtWaypoint(seg, m, mTrophy.Position, 0.95f, 1.35f, route, _autoSegIdx))
                    {
                        targetIdx = m;
                        break;
                    }
                }
            }

            _autoWpIdx = targetIdx;
            return;
        }

        if (_autoWpIdx + 1 >= seg.Waypoints.Count)
            return;

        if (Options.WaitForTrophyAck &&
            HasUncollectedWaypointTrophy(course, seg.Waypoints[_autoWpIdx], 0.95f, 1.35f, out var curTrophy) &&
            curTrophy != null &&
            IsTrophyAnchoredAtWaypoint(seg, _autoWpIdx, curTrophy.Position, 0.95f, 1.35f, route, _autoSegIdx))
        {
            return;
        }

        bool isJumpTail = _autoWpIdx == seg.Waypoints.Count - 1 &&
                          _autoSegIdx + 1 < route.Segments.Count &&
                          route.Segments[_autoSegIdx + 1].Maneuver != null;
        if (isJumpTail)
            return;

        Vector3 curr = seg.Waypoints[_autoWpIdx];
        Vector3 next = seg.Waypoints[_autoWpIdx + 1];
        float dCurr = HorizontalDist(pos, curr);
        if (IsSharpCorner(seg, _autoWpIdx, pos, dCurr))
            return;

        Vector2 segXZ = new(next.X - curr.X, next.Z - curr.Z);
        float segLen = segXZ.Length();
        if (segLen <= 0.05f)
            return;

        Vector2 segDir = segXZ / segLen;
        if (segLen <= 0.50f)
        {
            if (MathF.Abs(next.Y - curr.Y) > 0.15f)
                return;
            if (_autoWpIdx > 0)
            {
                Vector3 prev = seg.Waypoints[_autoWpIdx - 1];
                Vector2 prevXZ = new(curr.X - prev.X, curr.Z - prev.Z);
                float prevLen = prevXZ.Length();
                if (prevLen > 1e-3f && Vector2.Dot(prevXZ / prevLen, segDir) < 0.85f)
                    return;
            }
        }
        Vector2 relXZ = new(pos.X - curr.X, pos.Z - curr.Z);
        float projLen = Vector2.Dot(relXZ, segDir);
        if (projLen <= 0f || projLen > segLen + 0.20f)
            return;

        float frac = Math.Clamp(projLen / segLen, 0f, 1f);
        Vector3 projPt = curr + (next - curr) * frac;
        bool wideLateralPass = projLen >= 0.08f &&
                               HorizontalDist(pos, next) < HorizontalDist(curr, next) + 0.15f &&
                               MathF.Abs(pos.Y - projPt.Y) <= 0.40f;
        float maxLat = wideLateralPass ? 0.42f : 0.30f;
        if (HorizontalDist(pos, projPt) <= maxLat && MathF.Abs(pos.Y - projPt.Y) <= 0.45f)
            _autoWpIdx++;
    }

    private static bool IsSharpCorner(RouteSegment seg, int wpIdx, Vector3 pos, float distXZ)
    {
        if (wpIdx + 1 >= seg.Waypoints.Count || distXZ <= 1e-4f)
            return false;

        Vector3 wp = seg.Waypoints[wpIdx];
        Vector3 nextWp = seg.Waypoints[wpIdx + 1];
        Vector2 v1 = new(wp.X - pos.X, wp.Z - pos.Z);
        Vector2 v2 = new(nextWp.X - wp.X, nextWp.Z - wp.Z);
        float len1 = v1.Length();
        float len2 = v2.Length();
        if (len1 <= 1e-4f || len2 <= 1e-4f)
            return false;

        Vector2 segDir = v2 / len2;
        Vector2 fromWp = new(pos.X - wp.X, pos.Z - wp.Z);
        float along = Vector2.Dot(fromWp, segDir);
        float lat = MathF.Abs(fromWp.X * segDir.Y - fromWp.Y * segDir.X);
        if (along >= 0.08f &&
            along <= len2 + 0.20f &&
            lat <= 0.42f &&
            MathF.Abs(nextWp.Y - pos.Y) <= 0.45f)
        {
            return false;
        }

        return Vector2.Dot(v1 / len1, segDir) < 0.15f;
    }

    private static float DistPointToSegmentXZ(Vector3 p, Vector3 a, Vector3 b)
    {
        float abx = b.X - a.X;
        float abz = b.Z - a.Z;
        float abLenSq = abx * abx + abz * abz;
        if (abLenSq <= 1e-8f)
            return HorizontalDist(p, b);
        float t = Math.Clamp(((p.X - a.X) * abx + (p.Z - a.Z) * abz) / abLenSq, 0f, 1f);
        float dx = p.X - (a.X + abx * t);
        float dz = p.Z - (a.Z + abz * t);
        return MathF.Sqrt(dx * dx + dz * dz);
    }

    private static Vector2 RotateXZ(Vector2 dir, float deg)
    {
        float rad = deg * (MathF.PI / 180f);
        float c = MathF.Cos(rad);
        float s = MathF.Sin(rad);
        return new Vector2(dir.X * c - dir.Y * s, dir.X * s + dir.Y * c);
    }

    private static void ComputeDownstreamWalkCorridorTarget(
        RouteSegment seg,
        int wpIdx,
        Vector3 playerPos,
        Vector2 immediateDir,
        out Vector2 corridorDir,
        out Vector3 lookTarget)
    {
        lookTarget = seg.Waypoints.Count > 0 ? seg.Waypoints[^1] : playerPos;
        for (int k = Math.Clamp(wpIdx, 0, Math.Max(0, seg.Waypoints.Count - 1)); k < seg.Waypoints.Count; k++)
        {
            Vector3 w = seg.Waypoints[k];
            if (HorizontalDist(playerPos, w) >= 1.35f)
            {
                lookTarget = w;
                break;
            }
        }
        float dLook = HorizontalDist(playerPos, lookTarget);
        corridorDir = dLook > 1e-4f
            ? new Vector2((lookTarget.X - playerPos.X) / dLook, (lookTarget.Z - playerPos.Z) / dLook)
            : immediateDir;
    }

    private static bool HasFourWayWalkableSupport(CollisionMesh mesh, Vector3 pos, float radius, float maxDropY)
    {
        float topY = pos.Y + 0.55f;
        float maxDist = maxDropY + 0.60f;
        float minAllowedY = pos.Y - maxDropY;
        ReadOnlySpan<Vector2> offsets =
        [
            Vector2.Zero,
            new(radius, 0f),
            new(-radius, 0f),
            new(0f, radius),
            new(0f, -radius)
        ];
        for (int i = 0; i < offsets.Length; i++)
        {
            if (!mesh.RaycastDown(pos.X + offsets[i].X, topY, pos.Z + offsets[i].Y, maxDist, out RaycastHit h, walkableOnly: true) ||
                h.Point.Y < minAllowedY)
            {
                return false;
            }
        }
        return true;
    }

    private static bool TryFindGroundedUphillUnsnagDir(
        CollisionMesh mesh,
        MovementProfile profile,
        Vector3 playerPos,
        Vector2 immediateDir,
        Vector2 corridorDir,
        Vector3 lookTarget,
        out Vector2 unsnagDir)
    {
        unsnagDir = Vector2.Zero;
        if (corridorDir.LengthSquared() < 1e-6f)
            return false;

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        const float dt = 1f / 60f;
        float startLookDist = HorizontalDist(playerPos, lookTarget);
        ReadOnlySpan<float> angles = [0f, 28f, -28f, 52f, -52f, 75f, -75f];

        for (int ai = 0; ai < angles.Length; ai++)
        {
            Vector2 candDir = RotateXZ(corridorDir, angles[ai]);
            if (Vector2.Dot(candDir, immediateDir) > 0.96f)
                continue;

            var s = CharacterState.CreateGrounded(playerPos);
            bool failed = false;
            for (int tick = 0; tick < 22; tick++)
            {
                sim.Step(ref s, new MoveCommand(candDir, SpeedMode.Run, PressJump: false), dt, mesh);
                if (s.Position.Y < playerPos.Y - 0.30f || s.State == JumpState.Falling)
                {
                    failed = true;
                    break;
                }
            }

            if (failed || s.State != JumpState.Grounded)
                continue;
            if (HorizontalDist(playerPos, s.Position) < 0.42f)
                continue;
            if (!HasFourWayWalkableSupport(mesh, s.Position, radius: 0.24f, maxDropY: 0.75f))
                continue;
            if (HorizontalDist(s.Position, lookTarget) > startLookDist - 0.20f)
                continue;

            unsnagDir = candDir;
            return true;
        }

        return false;
    }

    private bool TrySelectSafeWalkHop(
        RouteSegment seg,
        int wpIdx,
        LivePlayerSnapshot player,
        MovementProfile profile,
        Vector2 immediateDir,
        bool requireClimb,
        out Vector2 safeHopDir,
        out SpeedMode safeHopSpeed)
    {
        safeHopDir = Vector2.Zero;
        safeHopSpeed = SpeedMode.Walk;

        ComputeDownstreamWalkCorridorTarget(seg, wpIdx, player.Position, immediateDir, out Vector2 corridorDir, out Vector3 lookTarget);
        if (corridorDir.LengthSquared() < 1e-6f)
            return false;

        if (LiveCollisionMesh == null)
        {
            float dWp = wpIdx < seg.Waypoints.Count ? HorizontalDist(player.Position, seg.Waypoints[wpIdx]) : 0f;
            safeHopDir = (dWp < 1.15f && Vector2.Dot(immediateDir, corridorDir) < 0.82f) ? corridorDir : immediateDir;
            safeHopSpeed = SpeedMode.Walk;
            return safeHopDir.LengthSquared() > 1e-6f;
        }

        var candDirs = new List<Vector2>(6)
        {
            corridorDir,
            RotateXZ(corridorDir, 20f),
            RotateXZ(corridorDir, -20f),
            RotateXZ(corridorDir, 38f),
            RotateXZ(corridorDir, -38f)
        };
        float immDot = Vector2.Dot(immediateDir, corridorDir);
        if (immediateDir.LengthSquared() > 1e-6f && immDot >= 0.78f && immDot < 0.995f)
            candDirs.Add(immediateDir);

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
        const float dt = 1f / 60f;
        float startLookDist = HorizontalDist(player.Position, lookTarget);
        ReadOnlySpan<SpeedMode> hopSpeeds = [SpeedMode.Walk, SpeedMode.Run];

        for (int si = 0; si < hopSpeeds.Length; si++)
        {
            SpeedMode hopSpd = hopSpeeds[si];
            float maxInitSpd = CharacterPhysicsSimulator.GetSpeedValue(hopSpd, profile, hasSprint: false);

            for (int ci = 0; ci < candDirs.Count; ci++)
            {
                Vector2 candDir = candDirs[ci];
                var s = CharacterState.CreateGrounded(player.Position);
                if (player.SpeedXZ > 0.1f)
                {
                    float scale = MathF.Min(1f, maxInitSpd / player.SpeedXZ);
                    s.Velocity = new Vector3(player.Velocity.X * scale, 0f, player.Velocity.Z * scale);
                }

                bool fell = false;
                for (int tick = 0; tick < 56; tick++)
                {
                    bool keepMoving = tick == 0 || s.State != JumpState.Grounded || HorizontalDist(s.Position, lookTarget) > 0.24f;
                    var cmd = new MoveCommand(keepMoving ? candDir : Vector2.Zero, keepMoving ? hopSpd : SpeedMode.Stand, PressJump: tick == 0);
                    sim.Step(ref s, cmd, dt, LiveCollisionMesh);
                    if (s.Position.Y < player.Position.Y - 0.55f)
                    {
                        fell = true;
                        break;
                    }
                }

                if (fell || s.State != JumpState.Grounded || s.Position.Y < player.Position.Y - 0.35f)
                    continue;
                if (!HasFourWayWalkableSupport(LiveCollisionMesh, s.Position, radius: 0.28f, maxDropY: 0.75f))
                    continue;

                float endLookDist = HorizontalDist(s.Position, lookTarget);
                bool progressed = (requireClimb && s.Position.Y >= player.Position.Y + 0.18f && endLookDist <= startLookDist - 0.10f) ||
                                  (!requireClimb && endLookDist <= startLookDist - 0.35f && s.Position.Y >= player.Position.Y - 0.10f) ||
                                  (s.Position.Y >= player.Position.Y + 0.30f);
                if (progressed)
                {
                    safeHopDir = candDir;
                    safeHopSpeed = hopSpd;
                    return true;
                }
            }
        }

        return false;
    }
}
