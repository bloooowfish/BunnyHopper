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
    private void BindToRoute(PlannedRoute route, LiveCourseStateSnapshot course, Vector3 playerPos)
    {
        _trackedRoute = route;
        _trackedReplanCount = course.ReplanCount;
        _holdSprintExpirySegIdx = -1;
        ResetManeuverState();
        _fellDuringWalk = false;
        _stuckAnchorPos = playerPos;
        _stuckTimer = 0f;
        _frameHitchHoldTimer = 0f;
        _walkBlockTimer = 0f;
        _walkFlatBlockTimer = 0f;
        _walkSnagBypassTimer = 0f;
        _walkSnagBypassAttempts = 0;
        _layerMismatchTimer = 0f;

        if (route.Segments.Count == 0)
        {
            _autoSegIdx = 0;
            _autoWpIdx = 0;
            return;
        }

        int firstLegLimit;
        if (course.CurrentLegSpans.Count > 0)
        {
            firstLegLimit = Math.Min(route.Segments.Count, course.CurrentLegSpans[0].StartSegmentIndex + course.CurrentLegSpans[0].SegmentCount);
        }
        else
        {
            int anchorSeg = Math.Clamp(course.CurrentSegmentIndex, 0, Math.Max(0, route.Segments.Count - 1));
            firstLegLimit = Math.Min(route.Segments.Count, Math.Max(6, anchorSeg + 4));
        }

        int bestSeg = FindNearestSegmentEntryIndex(route.Segments, playerPos, firstLegLimit, out float bestDist);
        if (bestSeg < 0 || bestDist > 3.0f)
            bestSeg = FindNearestSegmentEntryIndex(route.Segments, playerPos, route.Segments.Count, out bestDist);

        if (bestSeg >= 0 && bestDist <= 3.5f)
        {
            _autoSegIdx = bestSeg;
            _autoWpIdx = FindBestWaypointIndex(route.Segments[bestSeg], playerPos, maxDeltaY: 1.35f, LiveCollisionMesh, course);
        }
        else
        {
            _autoSegIdx = Math.Clamp(course.CurrentSegmentIndex, 0, Math.Max(0, route.Segments.Count - 1));
            _autoWpIdx = FindBestWaypointIndex(route.Segments[_autoSegIdx], playerPos, maxDeltaY: 1.35f, LiveCollisionMesh, course);
        }

        if (_autoSegIdx > 0 &&
            route.Segments[_autoSegIdx] is { Kind: RouteSegmentKind.Walk, Waypoints.Count: >= 2 } boundWalk &&
            route.Segments[_autoSegIdx - 1] is { Kind: RouteSegmentKind.Jump or RouteSegmentKind.DropOff, Maneuver: { } prevLandM } &&
            HorizontalDist(prevLandM.LandingPoint, boundWalk.Waypoints[0]) >= 0.04f &&
            HorizontalDist(playerPos, boundWalk.Waypoints[0]) <= 0.45f &&
            !IsAlreadyDownstreamPastFlatWalkStart(boundWalk, playerPos, course))
        {
            _autoWpIdx = 0;
        }
    }

    private static int FindNearestSegmentEntryIndex(
        IReadOnlyList<RouteSegment> segments,
        Vector3 pos,
        int maxSegIdxExclusive,
        out float bestDist,
        float maxDeltaY = 1.35f)
    {
        int bestIdx = -1;
        bestDist = float.MaxValue;
        int limit = Math.Min(segments.Count, maxSegIdxExclusive);

        for (int s = 0; s < limit; s++)
        {
            float d = DistanceToSegmentEntry(segments[s], pos, maxDeltaY);
            if (d < bestDist)
            {
                bestDist = d;
                bestIdx = s;
            }
        }

        return bestIdx;
    }

    private static int FindBestWaypointIndex(
        RouteSegment seg,
        Vector3 pos,
        float maxDeltaY = 1.35f,
        CollisionMesh? collisionMesh = null,
        LiveCourseStateSnapshot? course = null)
    {
        if (seg.Kind != RouteSegmentKind.Walk || seg.Waypoints.Count == 0)
            return 0;

        int ClampBeforeUncollectedTrophy(int candIdx)
        {
            if (course == null || candIdx <= 0)
                return candIdx;

            for (int k = 0; k < candIdx; k++)
            {
                Vector3 wpK = seg.Waypoints[k];
                for (int ti = 0; ti < course.TrackedTrophies.Count; ti++)
                {
                    var t = course.TrackedTrophies[ti];
                    if (t.Collected)
                        continue;
                    if (HorizontalDist(wpK, t.Position) <= 1.25f &&
                        MathF.Abs(wpK.Y - t.Position.Y) <= 1.35f &&
                        HorizontalDist(pos, t.Position) > TrophyDwellStandRadiusXZ)
                    {
                        return k;
                    }
                }
            }
            return candIdx;
        }

        int searchEnd = seg.Waypoints.Count;
        int uturnApex = -1;
        for (int k = 1; k < seg.Waypoints.Count - 1; k++)
        {
            Vector2 inVec = Vector2.Zero;
            float inLen = 0f;
            for (int p = k - 1; p >= 0; p--)
            {
                inVec = new Vector2(seg.Waypoints[k].X - seg.Waypoints[p].X, seg.Waypoints[k].Z - seg.Waypoints[p].Z);
                inLen = inVec.Length();
                if (inLen >= 0.08f)
                    break;
            }

            Vector2 outVec = Vector2.Zero;
            float outLen = 0f;
            for (int q = k + 1; q < seg.Waypoints.Count; q++)
            {
                outVec = new Vector2(seg.Waypoints[q].X - seg.Waypoints[k].X, seg.Waypoints[q].Z - seg.Waypoints[k].Z);
                outLen = outVec.Length();
                if (outLen >= 0.08f)
                    break;
            }

            if (inLen >= 0.08f && outLen >= 0.08f && Vector2.Dot(inVec / inLen, outVec / outLen) < -0.35f)
            {
                uturnApex = k;
                break;
            }
        }

        if (uturnApex >= 0)
        {
            for (int i = 0; i <= uturnApex; i++)
            {
                if (MathF.Abs(seg.Waypoints[i].Y - pos.Y) <= maxDeltaY &&
                    HorizontalDist(pos, seg.Waypoints[i]) <= 1.60f)
                {
                    searchEnd = uturnApex + 1;
                    break;
                }
            }
        }

        int bestChordNext = -1;
        float bestChordLat = float.MaxValue;
        float maxChordProjDy = MathF.Min(maxDeltaY, 0.65f);
        for (int i = 0; i + 1 < searchEnd; i++)
        {
            Vector3 a = seg.Waypoints[i];
            Vector3 b = seg.Waypoints[i + 1];
            Vector2 abXZ = new(b.X - a.X, b.Z - a.Z);
            float lenXZ = abXZ.Length();
            if (lenXZ <= 0.08f)
                continue;

            Vector2 dirXZ = abXZ / lenXZ;
            Vector2 relXZ = new(pos.X - a.X, pos.Z - a.Z);
            float along = Vector2.Dot(relXZ, dirXZ);
            if (along < 0.08f || along > lenXZ + 0.20f)
                continue;

            float t = Math.Clamp(along / lenXZ, 0f, 1f);
            float projY = a.Y + (b.Y - a.Y) * t;
            if (MathF.Abs(projY - pos.Y) > maxChordProjDy || MathF.Abs(b.Y - pos.Y) > maxDeltaY)
                continue;

            float lat = MathF.Abs(relXZ.X * dirXZ.Y - relXZ.Y * dirXZ.X);
            bool onWalkableChord = lat <= 0.42f;
            bool asyncOriginForward = i == 0 &&
                                      along >= 0.25f &&
                                      lat <= 1.25f &&
                                      HorizontalDist(pos, b) < lenXZ &&
                                      MathF.Abs(b.Y - pos.Y) <= 0.55f &&
                                      HasContinuousWalkableFloor(collisionMesh, pos, b);
            if (!onWalkableChord && !asyncOriginForward)
                continue;

            if (bestChordNext < 0 || lat < bestChordLat - 0.05f || (MathF.Abs(lat - bestChordLat) <= 0.05f && i + 1 > bestChordNext))
            {
                bestChordLat = lat;
                bestChordNext = i + 1;
            }
        }

        if (bestChordNext >= 0)
            return ClampBeforeUncollectedTrophy(bestChordNext);

        int bestIdx = -1;
        float bestDist = float.MaxValue;
        for (int i = 0; i < searchEnd; i++)
        {
            if (MathF.Abs(seg.Waypoints[i].Y - pos.Y) > maxDeltaY)
                continue;
            float d = Vector3.Distance(pos, seg.Waypoints[i]);
            if (d < bestDist)
            {
                bestDist = d;
                bestIdx = i;
            }
        }

        if (bestIdx < 0)
        {
            bestIdx = 0;
            for (int i = 0; i < searchEnd; i++)
            {
                float d = Vector3.Distance(pos, seg.Waypoints[i]);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestIdx = i;
                }
            }
        }

        if (bestIdx + 1 < searchEnd &&
            MathF.Abs(seg.Waypoints[bestIdx + 1].Y - pos.Y) <= maxDeltaY)
        {
            Vector3 toNext = seg.Waypoints[bestIdx + 1] - seg.Waypoints[bestIdx];
            Vector3 fromCurr = pos - seg.Waypoints[bestIdx];
            Vector2 segDirXZ = new(toNext.X, toNext.Z);
            float segLenXZ = segDirXZ.Length();
            float dBestXZ = HorizontalDist(pos, seg.Waypoints[bestIdx]);
            if (segLenXZ > 1e-4f)
            {
                segDirXZ /= segLenXZ;
                Vector2 relXZ = new(fromCurr.X, fromCurr.Z);
                float along = Vector2.Dot(relXZ, segDirXZ);
                float lat = MathF.Abs(relXZ.X * segDirXZ.Y - relXZ.Y * segDirXZ.X);
                bool alignedOnChord = along > 0.05f && lat <= 0.08f;
                bool deadOnWp = dBestXZ <= 0.08f;
                if (deadOnWp || alignedOnChord)
                    bestIdx++;
            }
            else if (dBestXZ <= 0.25f)
            {
                bestIdx++;
            }
        }

        return ClampBeforeUncollectedTrophy(bestIdx);
    }

    private static bool HasContinuousWalkableFloor(CollisionMesh? mesh, Vector3 from, Vector3 to)
    {
        if (mesh == null)
            return MathF.Abs(to.Y - from.Y) <= 0.45f;

        float totalXZ = HorizontalDist(from, to);
        if (totalXZ <= 0.05f)
            return true;

        float checkDist = MathF.Min(totalXZ, 3.5f);
        int samples = Math.Max(2, (int)MathF.Ceiling(checkDist / 0.45f));
        for (int s = 1; s <= samples; s++)
        {
            float frac = (s / (float)samples) * (checkDist / totalXZ);
            Vector3 sample = Vector3.Lerp(from, to, frac);
            if (!mesh.RaycastDown(sample.X, sample.Y + 0.65f, sample.Z, 1.25f, out RaycastHit hit, walkableOnly: true) ||
                MathF.Abs(hit.Point.Y - sample.Y) > 0.55f)
            {
                return false;
            }
        }
        return true;
    }

    private static float DistanceToSegmentEntry(RouteSegment seg, Vector3 pos, float maxDeltaY = 1.35f)
    {
        if (seg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost)
        {
            if (seg.Waypoints.Count == 0)
                return float.MaxValue;
            if (seg.Waypoints.Count == 1)
                return MathF.Abs(seg.Waypoints[0].Y - pos.Y) <= maxDeltaY
                    ? Vector3.Distance(pos, seg.Waypoints[0])
                    : float.MaxValue;

            float best = float.MaxValue;
            for (int i = 0; i + 1 < seg.Waypoints.Count; i++)
            {
                Vector3 closest = ClosestPointOnSegment3D(pos, seg.Waypoints[i], seg.Waypoints[i + 1]);
                if (MathF.Abs(closest.Y - pos.Y) <= maxDeltaY)
                    best = MathF.Min(best, Vector3.Distance(pos, closest));
            }
            return best;
        }

        if (seg.Maneuver != null)
        {
            Vector3 closest = ClosestPointOnSegment3D(pos, seg.Maneuver.RunwayStart, seg.Maneuver.TakeoffPoint);
            return MathF.Abs(closest.Y - pos.Y) <= maxDeltaY
                ? Vector3.Distance(pos, closest)
                : float.MaxValue;
        }

        return float.MaxValue;
    }

    private static Vector3 ClosestPointOnSegment3D(Vector3 p, Vector3 a, Vector3 b) =>
        PolylineGeometry.ClosestPointOnSegment3D(p, a, b);

    private static float PointToSegmentDistance(Vector3 p, Vector3 a, Vector3 b) =>
        PolylineGeometry.PointToSegmentDistance3D(p, a, b);
}
