using System;
using System.Collections.Generic;
using System.Numerics;

namespace LeapOfFaith.Core.Geometry;

public static class PrimitiveMeshes
{
    public static Matrix4x4 CreateWorldMatrix(Vector3 translation, Vector3 rotationRadians, Vector3 scale) =>
        Matrix4x4.CreateScale(scale) *
        Matrix4x4.CreateRotationX(rotationRadians.X) *
        Matrix4x4.CreateRotationY(rotationRadians.Y) *
        Matrix4x4.CreateRotationZ(rotationRadians.Z) *
        Matrix4x4.CreateTranslation(translation);

    public static List<RawTriangle> CreateBoxFromBounds(Vector3 min, Vector3 max, ColliderMaterialFlags flags = ColliderMaterialFlags.None)
    {
        Vector3 v0 = new(min.X, min.Y, min.Z);
        Vector3 v1 = new(min.X, min.Y, max.Z);
        Vector3 v2 = new(max.X, min.Y, min.Z);
        Vector3 v3 = new(max.X, min.Y, max.Z);
        Vector3 v4 = new(min.X, max.Y, min.Z);
        Vector3 v5 = new(min.X, max.Y, max.Z);
        Vector3 v6 = new(max.X, max.Y, min.Z);
        Vector3 v7 = new(max.X, max.Y, max.Z);

        // Outward-facing CCW winding (verified against FFXIV PCB top face = +Y)
        return
        [
            // Bottom (-Y)
            new(v0, v2, v1, flags),
            new(v1, v2, v3, flags),
            // Top (+Y)
            new(v5, v7, v4, flags),
            new(v4, v7, v6, flags),
            // Left (-X)
            new(v0, v1, v4, flags),
            new(v4, v1, v5, flags),
            // Right (+X)
            new(v2, v6, v3, flags),
            new(v3, v6, v7, flags),
            // Front (-Z)
            new(v0, v4, v2, flags),
            new(v2, v4, v6, flags),
            // Back (+Z)
            new(v1, v3, v5, flags),
            new(v5, v3, v7, flags),
        ];
    }

    public static List<RawTriangle> CreateUnitBox(ColliderMaterialFlags flags = ColliderMaterialFlags.None) =>
        CreateBoxFromBounds(new Vector3(-1f, -1f, -1f), new Vector3(1f, 1f, 1f), flags);

    public static List<RawTriangle> CreateUnitCylinder(int segments = 12, ColliderMaterialFlags flags = ColliderMaterialFlags.None)
    {
        var tris = new List<RawTriangle>(segments * 4);
        var bottom = new Vector3[segments];
        var top = new Vector3[segments];
        float step = MathF.Tau / segments;
        for (int i = 0; i < segments; i++)
        {
            float a = i * step;
            float x = MathF.Sin(a);
            float z = MathF.Cos(a);
            bottom[i] = new Vector3(x, -1f, z);
            top[i] = new Vector3(x, 1f, z);
        }

        Vector3 bCenter = new(0f, -1f, 0f);
        Vector3 tCenter = new(0f, 1f, 0f);

        for (int i = 0; i < segments; i++)
        {
            int next = (i + 1) % segments;
            // Side quad (outward normals)
            tris.Add(new RawTriangle(bottom[i], bottom[next], top[i], flags));
            tris.Add(new RawTriangle(top[i], bottom[next], top[next], flags));
            // Top cap (+Y)
            tris.Add(new RawTriangle(top[i], top[next], tCenter, flags));
            // Bottom cap (-Y)
            tris.Add(new RawTriangle(bottom[next], bottom[i], bCenter, flags));
        }

        return tris;
    }

    public static List<RawTriangle> CreateUnitSphere(int segments = 12, ColliderMaterialFlags flags = ColliderMaterialFlags.None)
    {
        int rings = Math.Max(4, segments / 2);
        var tris = new List<RawTriangle>();
        for (int r = 0; r < rings; r++)
        {
            float phi0 = MathF.PI * r / rings - MathF.PI * 0.5f;
            float phi1 = MathF.PI * (r + 1) / rings - MathF.PI * 0.5f;
            float y0 = MathF.Sin(phi0);
            float r0 = MathF.Cos(phi0);
            float y1 = MathF.Sin(phi1);
            float r1 = MathF.Cos(phi1);

            for (int s = 0; s < segments; s++)
            {
                float t0 = MathF.Tau * s / segments;
                float t1 = MathF.Tau * (s + 1) / segments;
                Vector3 p00 = new(r0 * MathF.Sin(t0), y0, r0 * MathF.Cos(t0));
                Vector3 p10 = new(r0 * MathF.Sin(t1), y0, r0 * MathF.Cos(t1));
                Vector3 p01 = new(r1 * MathF.Sin(t0), y1, r1 * MathF.Cos(t0));
                Vector3 p11 = new(r1 * MathF.Sin(t1), y1, r1 * MathF.Cos(t1));

                if (r > 0)
                    tris.Add(new RawTriangle(p00, p10, p01, flags));
                if (r < rings - 1)
                    tris.Add(new RawTriangle(p01, p10, p11, flags));
            }
        }

        return tris;
    }

    public static List<RawTriangle> CreateUnitPlane(bool twoSided, ColliderMaterialFlags flags = ColliderMaterialFlags.None)
    {
        var f = twoSided ? flags | ColliderMaterialFlags.TwoSided : flags;
        Vector3 v0 = new(-1f, 1f, 0f);
        Vector3 v1 = new(-1f, -1f, 0f);
        Vector3 v2 = new(1f, -1f, 0f);
        Vector3 v3 = new(1f, 1f, 0f);
        return
        [
            new(v0, v1, v2, f),
            new(v0, v2, v3, f)
        ];
    }

    public static void AppendTransformed(
        IReadOnlyList<RawTriangle> localTriangles,
        Matrix4x4 world,
        ColliderMaterialFlags extraFlags,
        string sourceTag,
        List<CollisionTriangle> target)
    {
        bool flipWinding = world.GetDeterminant() < 0f;
        for (int i = 0; i < localTriangles.Count; i++)
        {
            RawTriangle raw = localTriangles[i];
            Vector3 a = Vector3.Transform(raw.V0, world);
            Vector3 b = Vector3.Transform(raw.V1, world);
            Vector3 c = Vector3.Transform(raw.V2, world);
            if (flipWinding)
                (b, c) = (c, b);

            var ct = new CollisionTriangle(a, b, c, raw.Flags | extraFlags, sourceTag);
            if (ct.Normal != Vector3.Zero)
                target.Add(ct);
        }
    }
}
