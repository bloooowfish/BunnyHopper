using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Runtime;

/// <summary>
/// Reconstructs ballistic, drop-off, and updraft trajectory polylines at runtime
/// from compact JumpEdge parameters when ArcPoints are omitted in packed caches.
/// </summary>
public static class TrajectoryArcSampler
{
    public static IReadOnlyList<Vector3> SampleManeuverArc(JumpEdge maneuver, int samples = 16)
    {
        if (maneuver.ArcPoints.Count >= 2)
            return maneuver.ArcPoints;

        int n = Math.Max(4, samples);
        var pts = new List<Vector3>(n + 1);

        if (maneuver.Kind == JumpEdgeKind.Updraft)
        {
            for (int s = 0; s <= n; s++)
                pts.Add(BallisticJumpPlanner.SampleUpdraftArc(maneuver.TakeoffPoint, maneuver.LandingPoint, (float)s / n));
            return pts;
        }

        float initialVy = maneuver.Kind == JumpEdgeKind.Jump ? FfxivPhysicsConstants.JumpInitialVelocity : 0f;
        float deltaY = maneuver.LandingPoint.Y - maneuver.TakeoffPoint.Y;
        float? tSolved = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(deltaY, initialVy);
        float horizDist = Vector2.Distance(
            new Vector2(maneuver.TakeoffPoint.X, maneuver.TakeoffPoint.Z),
            new Vector2(maneuver.LandingPoint.X, maneuver.LandingPoint.Z));
        float speed = MathF.Max(1.0f, CharacterPhysicsSimulator.GetSpeedValue(maneuver.Speed));
        float flightTime = MathF.Max(0.10f, tSolved ?? MathF.Max(0.25f, horizDist / speed));

        for (int s = 0; s <= n; s++)
        {
            float u = (float)s / n;
            float x = s == n ? maneuver.LandingPoint.X : maneuver.TakeoffPoint.X + (maneuver.LandingPoint.X - maneuver.TakeoffPoint.X) * u;
            float z = s == n ? maneuver.LandingPoint.Z : maneuver.TakeoffPoint.Z + (maneuver.LandingPoint.Z - maneuver.TakeoffPoint.Z) * u;
            float y = s == n
                ? maneuver.LandingPoint.Y
                : FfxivPhysicsConstants.ComputeAirY(maneuver.TakeoffPoint.Y, u * flightTime, initialVy);
            pts.Add(new Vector3(x, y, z));
        }

        return pts;
    }

    public static List<Vector3> SampleSegmentPolyline(RouteSegment segment, int arcSamples = 16)
    {
        if (segment.Kind == RouteSegmentKind.Walk || segment.Maneuver == null)
            return [.. segment.Waypoints];

        var arc = SampleManeuverArc(segment.Maneuver, arcSamples);
        var pts = new List<Vector3>(arc.Count + 1);
        if (Vector3.Distance(segment.Maneuver.RunwayStart, segment.Maneuver.TakeoffPoint) > 0.05f)
            pts.Add(segment.Maneuver.RunwayStart);
        pts.AddRange(arc);
        return pts;
    }
}
