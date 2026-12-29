using System;
using System.Numerics;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Geometry;

[Flags]
public enum ColliderMaterialFlags : byte
{
    None = 0,
    FlyThrough = 1 << 0,
    Unlandable = 1 << 1,
    ForceUnwalkable = 1 << 2,
    TwoSided = 1 << 3
}

public readonly record struct RawTriangle(
    Vector3 V0,
    Vector3 V1,
    Vector3 V2,
    ColliderMaterialFlags Flags = ColliderMaterialFlags.None);

public readonly struct CollisionTriangle
{
    public readonly Vector3 V0;
    public readonly Vector3 V1;
    public readonly Vector3 V2;
    public readonly Vector3 Normal;
    public readonly Vector3 AabbMin;
    public readonly Vector3 AabbMax;
    public readonly ColliderMaterialFlags MaterialFlags;
    public readonly bool IsWalkable;
    public readonly string SourceTag;

    public CollisionTriangle(
        Vector3 v0,
        Vector3 v1,
        Vector3 v2,
        ColliderMaterialFlags materialFlags,
        string sourceTag = "")
    {
        V0 = v0;
        V1 = v1;
        V2 = v2;
        MaterialFlags = materialFlags;
        SourceTag = sourceTag;

        Vector3 cross = Vector3.Cross(v1 - v0, v2 - v0);
        float lenSq = cross.LengthSquared();
        Normal = lenSq > 1e-12f ? cross / MathF.Sqrt(lenSq) : Vector3.Zero;

        AabbMin = Vector3.Min(v0, Vector3.Min(v1, v2));
        AabbMax = Vector3.Max(v0, Vector3.Max(v1, v2));

        float normalY = (materialFlags & ColliderMaterialFlags.TwoSided) != 0
            ? MathF.Abs(Normal.Y)
            : Normal.Y;

        IsWalkable =
            (materialFlags & (ColliderMaterialFlags.FlyThrough | ColliderMaterialFlags.Unlandable | ColliderMaterialFlags.ForceUnwalkable)) == 0 &&
            normalY >= FfxivPhysicsConstants.MinWalkableNormalY;
    }

    public Vector3 Centroid => (V0 + V1 + V2) * (1.0f / 3.0f);

    public static ColliderMaterialFlags FromMaterialId(ulong mat)
    {
        ColliderMaterialFlags res = ColliderMaterialFlags.None;

        if ((mat & 0x100000UL) == 0x100000UL ||
            (mat & 0x1000000UL) == 0x1000000UL ||
            (mat & 0x800000UL) == 0x800000UL ||
            (mat & 0xB400UL) == 0xB400UL)
        {
            res |= ColliderMaterialFlags.FlyThrough;
        }

        if ((mat & 0x200000UL) != 0)
            res |= ColliderMaterialFlags.Unlandable;

        if ((mat & 0x2000000UL) != 0)
            res |= ColliderMaterialFlags.ForceUnwalkable;

        if ((mat & 0x1FUL) == 0x11UL)
            res |= ColliderMaterialFlags.Unlandable | ColliderMaterialFlags.ForceUnwalkable;

        return res;
    }
}
