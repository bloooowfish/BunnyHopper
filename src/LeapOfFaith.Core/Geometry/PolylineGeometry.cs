using System;
using System.Collections.Generic;
using System.Numerics;

namespace LeapOfFaith.Core.Geometry;

/// <summary>
/// Shared pure geometry, angle-wrapping, polyline projection, and heading-sector helpers
/// used across Control, Planning, Runtime, and Recorder layers without upward dependencies.
/// </summary>
public static class PolylineGeometry
{
    public static float HorizontalDist(Vector3 a, Vector3 b) =>
        MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));

    public static Vector2 HorizontalDir(Vector3 from, Vector3 to)
    {
        Vector2 delta = new(to.X - from.X, to.Z - from.Z);
        float len = delta.Length();
        return len > 1e-5f ? delta / len : Vector2.Zero;
    }

    public static float NormalizeAngleRad(float angle)
    {
        while (angle > MathF.PI)
            angle -= MathF.Tau;
        while (angle < -MathF.PI)
            angle += MathF.Tau;
        return angle;
    }

    public static Vector3 ClosestPointOnSegment3D(Vector3 p, Vector3 a, Vector3 b)
    {
        Vector3 ab = b - a;
        float lenSq = ab.LengthSquared();
        if (lenSq <= 1e-6f)
            return a;
        float t = Math.Clamp(Vector3.Dot(p - a, ab) / lenSq, 0f, 1f);
        return a + ab * t;
    }

    public static float PointToSegmentDistance3D(Vector3 p, Vector3 a, Vector3 b)
    {
        Vector3 ab = b - a;
        float lenSq = ab.LengthSquared();
        if (lenSq <= 1e-6f)
            return Vector3.Distance(p, a);
        float t = Math.Clamp(Vector3.Dot(p - a, ab) / lenSq, 0f, 1f);
        return Vector3.Distance(p, a + ab * t);
    }

    public static float DistanceToPolyline3D(IReadOnlyList<Vector3> pts, Vector3 pos)
    {
        if (pts.Count == 0)
            return float.MaxValue;
        if (pts.Count == 1)
            return Vector3.Distance(pos, pts[0]);

        float best = float.MaxValue;
        for (int i = 0; i + 1 < pts.Count; i++)
            best = MathF.Min(best, PointToSegmentDistance3D(pos, pts[i], pts[i + 1]));
        return best;
    }

    public static void TrimLeadingPolylineToPoint(List<Vector3> pts, Vector3 curPos, float maxDeltaY)
    {
        if (pts.Count <= 1)
            return;

        int bestIdx = -1;
        float bestDistSq = float.MaxValue;
        for (int i = 0; i < pts.Count; i++)
        {
            if (MathF.Abs(pts[i].Y - curPos.Y) > maxDeltaY)
                continue;
            float dSq = Vector3.DistanceSquared(pts[i], curPos);
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestIdx = i;
            }
        }

        if (bestIdx <= 0)
            return;

        // Keep one step forward when player is already past bestIdx along the polyline
        if (bestIdx + 1 < pts.Count)
        {
            Vector3 segDir = pts[bestIdx + 1] - pts[bestIdx];
            Vector3 fromBest = curPos - pts[bestIdx];
            if (segDir.X * fromBest.X + segDir.Z * fromBest.Z > 0f &&
                MathF.Abs(pts[bestIdx + 1].Y - curPos.Y) <= maxDeltaY)
            {
                bestIdx++;
            }
        }

        if (bestIdx > 0 && bestIdx < pts.Count)
            pts.RemoveRange(0, bestIdx);
    }

    public static int QuantizeSector(Vector2 unitDirXZ, int sectorCount)
    {
        float angle = MathF.Atan2(unitDirXZ.X, unitDirXZ.Y);
        if (angle < 0f)
            angle += MathF.Tau;
        return (int)MathF.Round(angle / (MathF.Tau / sectorCount)) % sectorCount;
    }

    public static int HeadingRadToQuadrant(float rad, int quadrantCount = 4)
    {
        float norm = rad % MathF.Tau;
        if (norm < 0f)
            norm += MathF.Tau;
        return ((int)MathF.Floor((norm + MathF.PI * 0.25f) / (MathF.PI * 0.5f))) % quadrantCount;
    }

    public static int ComputeHeadingQuadrant(Vector3 from, Vector3 to, int quadrantCount = 4)
    {
        float dx = to.X - from.X;
        float dz = to.Z - from.Z;
        if (dx * dx + dz * dz <= 1e-6f)
            return 0;
        return HeadingRadToQuadrant(MathF.Atan2(dx, dz), quadrantCount);
    }
}
