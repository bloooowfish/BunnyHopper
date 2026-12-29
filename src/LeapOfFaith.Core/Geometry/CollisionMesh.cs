using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace LeapOfFaith.Core.Geometry;

public readonly record struct RaycastHit(
    float Distance,
    Vector3 Point,
    Vector3 Normal,
    bool IsWalkable,
    ColliderMaterialFlags Flags,
    int TriangleIndex);

public readonly record struct SphereHit(
    float Fraction,
    Vector3 CenterAtImpact,
    Vector3 ContactPoint,
    Vector3 Normal,
    bool IsWalkable,
    ColliderMaterialFlags Flags,
    int TriangleIndex);

/// <summary>
/// Flat AABB-BVH backed collision mesh using midpoint splits and leaf-contiguous unmanaged
/// triangle storage for fast raycasts, multi-layer vertical floor probing, and single-pass swept spheres.
/// </summary>
public sealed class CollisionMesh
{
    private const int LeafMaxTris = 6;

    private struct BvhNode
    {
        public Vector3 Min;
        public Vector3 Max;
        public int LeftOrStart;
        public int Right;
        public int Count; // > 0 => leaf
    }

    private readonly struct CompactTri
    {
        public readonly Vector3 V0;
        public readonly Vector3 V1;
        public readonly Vector3 V2;
        public readonly Vector3 Normal;
        public readonly Vector3 AabbMin;
        public readonly Vector3 AabbMax;
        public readonly ColliderMaterialFlags MaterialFlags;
        public readonly int OriginalIndex;
        public readonly bool IsWalkable;

        public CompactTri(in CollisionTriangle src, int originalIndex)
        {
            V0 = src.V0;
            V1 = src.V1;
            V2 = src.V2;
            Normal = src.Normal;
            AabbMin = src.AabbMin;
            AabbMax = src.AabbMax;
            MaterialFlags = src.MaterialFlags;
            OriginalIndex = originalIndex;
            IsWalkable = src.IsWalkable;
        }
    }

    private readonly CollisionTriangle[] _triangles;
    private readonly CompactTri[] _compactTris;
    private readonly BvhNode[] _nodes;
    private int _nodeCount;

    public IReadOnlyList<CollisionTriangle> Triangles => _triangles;
    public Vector3 BoundsMin { get; }
    public Vector3 BoundsMax { get; }

    public CollisionMesh(IReadOnlyList<CollisionTriangle> triangles)
    {
        _triangles = triangles is CollisionTriangle[] arr ? arr : [.. triangles];
        int n = _triangles.Length;
        if (n == 0)
        {
            _compactTris = [];
            _nodes = [];
            _nodeCount = 0;
            BoundsMin = Vector3.Zero;
            BoundsMax = Vector3.Zero;
            return;
        }

        var triIndices = new int[n];
        var centroids = new Vector3[n];
        for (int i = 0; i < n; i++)
        {
            triIndices[i] = i;
            centroids[i] = _triangles[i].Centroid;
        }

        _nodes = new BvhNode[Math.Max(1, n * 2)];
        _nodeCount = 0;
        BuildNode(0, n, triIndices, centroids);

        // Reorder pure-value CompactTri records into BVH leaf-contiguous order for cache locality.
        _compactTris = new CompactTri[n];
        for (int i = 0; i < n; i++)
        {
            int origIdx = triIndices[i];
            _compactTris[i] = new CompactTri(in _triangles[origIdx], origIdx);
        }

        BoundsMin = _nodes[0].Min;
        BoundsMax = _nodes[0].Max;
    }

    private int BuildNode(int start, int count, int[] triIndices, Vector3[] centroids)
    {
        int nodeIdx = _nodeCount++;
        Vector3 min = new(float.MaxValue);
        Vector3 max = new(float.MinValue);
        Vector3 cMin = new(float.MaxValue);
        Vector3 cMax = new(float.MinValue);

        for (int i = start; i < start + count; i++)
        {
            int ti = triIndices[i];
            ref readonly var tri = ref _triangles[ti];
            min = Vector3.Min(min, tri.AabbMin);
            max = Vector3.Max(max, tri.AabbMax);
            Vector3 c = centroids[ti];
            cMin = Vector3.Min(cMin, c);
            cMax = Vector3.Max(cMax, c);
        }

        _nodes[nodeIdx].Min = min;
        _nodes[nodeIdx].Max = max;

        if (count <= LeafMaxTris)
        {
            _nodes[nodeIdx].LeftOrStart = start;
            _nodes[nodeIdx].Right = -1;
            _nodes[nodeIdx].Count = count;
            return nodeIdx;
        }

        // Midpoint split keeps exact leaf tie-break parity with existing caches.
        Vector3 cExtent = cMax - cMin;
        int mid = start;
        int axis = cExtent.X >= cExtent.Y && cExtent.X >= cExtent.Z ? 0 : (cExtent.Y >= cExtent.Z ? 1 : 2);
        float split = 0.5f * (GetComponent(cMin, axis) + GetComponent(cMax, axis));
        for (int i = start; i < start + count; i++)
        {
            if (GetComponent(centroids[triIndices[i]], axis) < split)
            {
                (triIndices[i], triIndices[mid]) = (triIndices[mid], triIndices[i]);
                mid++;
            }
        }

        if (mid == start || mid == start + count)
            mid = start + count / 2;

        _nodes[nodeIdx].Count = 0;
        int left = BuildNode(start, mid - start, triIndices, centroids);
        int right = BuildNode(mid, start + count - mid, triIndices, centroids);
        _nodes[nodeIdx].LeftOrStart = left;
        _nodes[nodeIdx].Right = right;
        return nodeIdx;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float GetComponent(Vector3 v, int axis) => axis switch
    {
        0 => v.X,
        1 => v.Y,
        _ => v.Z
    };

    [SkipLocalsInit]
    public bool Raycast(
        Vector3 origin,
        Vector3 direction,
        float maxDistance,
        out RaycastHit hit,
        bool ignoreFlyThrough = true,
        bool walkableOnly = false,
        bool twoSided = false)
    {
        hit = default;
        if (_nodeCount == 0 || maxDistance <= 0f)
            return false;

        // Vertical +Y fast path (used by HasHeadroom on every ground simulation tick)
        if (MathF.Abs(direction.X) < 1e-6f && MathF.Abs(direction.Z) < 1e-6f && direction.Y > 0.999f)
            return RaycastUpFast(origin.X, origin.Y, origin.Z, maxDistance / direction.Y, out hit, ignoreFlyThrough, walkableOnly, twoSided);

        float dirLen = direction.Length();
        if (dirLen < 1e-8f)
            return false;
        Vector3 dir = direction / dirLen;

        if (MathF.Abs(dir.X) < 1e-6f && MathF.Abs(dir.Z) < 1e-6f && dir.Y < -0.999f)
            return RaycastDown(origin.X, origin.Y, origin.Z, maxDistance, out hit, walkableOnly, ignoreFlyThrough);

        Vector3 invDir = new(
            MathF.Abs(dir.X) > 1e-8f ? 1f / dir.X : 1e8f,
            MathF.Abs(dir.Y) > 1e-8f ? 1f / dir.Y : 1e8f,
            MathF.Abs(dir.Z) > 1e-8f ? 1f / dir.Z : 1e8f);

        float closest = maxDistance;
        bool found = false;
        Span<int> stack = stackalloc int[128];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0)
        {
            ref readonly var node = ref _nodes[stack[--sp]];
            if (!IntersectRayAabb(origin, invDir, closest, node.Min, node.Max))
                continue;

            if (node.Count > 0)
            {
                int end = node.LeftOrStart + node.Count;
                for (int i = node.LeftOrStart; i < end; i++)
                {
                    ref readonly var tri = ref _compactTris[i];
                    if (ignoreFlyThrough && (tri.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                        continue;
                    if (walkableOnly && !tri.IsWalkable)
                        continue;

                    bool allowBackface = twoSided || (tri.MaterialFlags & ColliderMaterialFlags.TwoSided) != 0;
                    if (IntersectRayTriangle(origin, dir, closest, in tri, allowBackface, out float t, out Vector3 n))
                    {
                        closest = t;
                        found = true;
                        hit = new RaycastHit(t, origin + dir * t, n, tri.IsWalkable, tri.MaterialFlags, tri.OriginalIndex);
                    }
                }
            }
            else if (sp + 2 <= stack.Length)
            {
                stack[sp++] = node.LeftOrStart;
                stack[sp++] = node.Right;
            }
        }

        return found;
    }

    [SkipLocalsInit]
    private bool RaycastUpFast(
        float x,
        float yStart,
        float z,
        float maxDistance,
        out RaycastHit hit,
        bool ignoreFlyThrough,
        bool walkableOnly,
        bool twoSided)
    {
        hit = default;
        float closest = maxDistance;
        float yMax = yStart + closest;
        bool found = false;

        Span<int> stack = stackalloc int[96];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0)
        {
            ref readonly var node = ref _nodes[stack[--sp]];
            if (x < node.Min.X - 1e-4f || x > node.Max.X + 1e-4f ||
                z < node.Min.Z - 1e-4f || z > node.Max.Z + 1e-4f ||
                node.Max.Y < yStart || node.Min.Y > yMax)
            {
                continue;
            }

            if (node.Count > 0)
            {
                int end = node.LeftOrStart + node.Count;
                for (int i = node.LeftOrStart; i < end; i++)
                {
                    ref readonly var tri = ref _compactTris[i];
                    if (ignoreFlyThrough && (tri.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                        continue;
                    if (walkableOnly && !tri.IsWalkable)
                        continue;
                    if (x < tri.AabbMin.X - 1e-4f || x > tri.AabbMax.X + 1e-4f ||
                        z < tri.AabbMin.Z - 1e-4f || z > tri.AabbMax.Z + 1e-4f ||
                        tri.AabbMax.Y < yStart || tri.AabbMin.Y > yMax)
                    {
                        continue;
                    }

                    bool allowBackface = twoSided || (tri.MaterialFlags & ColliderMaterialFlags.TwoSided) != 0;
                    if (!allowBackface && tri.Normal.Y >= -1e-6f)
                        continue;

                    float e1x = tri.V1.X - tri.V0.X;
                    float e1z = tri.V1.Z - tri.V0.Z;
                    float e2x = tri.V2.X - tri.V0.X;
                    float e2z = tri.V2.Z - tri.V0.Z;
                    float det = e1x * e2z - e2x * e1z;
                    if (MathF.Abs(det) < 1e-8f)
                        continue;

                    float invDet = 1f / det;
                    float tvx = x - tri.V0.X;
                    float tvz = z - tri.V0.Z;
                    float u = (tvx * e2z - tvz * e2x) * invDet;
                    if (u < -1e-5f || u > 1f + 1e-5f)
                        continue;

                    float v = (tvz * e1x - tvx * e1z) * invDet;
                    if (v < -1e-5f || u + v > 1f + 1e-5f)
                        continue;

                    float hitY = tri.V0.Y + u * (tri.V1.Y - tri.V0.Y) + v * (tri.V2.Y - tri.V0.Y);
                    float t = hitY - yStart;
                    if (t < 0f || t > closest)
                        continue;

                    closest = t;
                    yMax = hitY;
                    found = true;
                    Vector3 n = (allowBackface && tri.Normal.Y > 0f) ? -tri.Normal : tri.Normal;
                    hit = new RaycastHit(t, new Vector3(x, hitY, z), n, tri.IsWalkable, tri.MaterialFlags, tri.OriginalIndex);
                }
            }
            else if (sp + 2 <= stack.Length)
            {
                stack[sp++] = node.LeftOrStart;
                stack[sp++] = node.Right;
            }
        }

        return found;
    }

    [SkipLocalsInit]
    public bool RaycastDown(
        float x,
        float yStart,
        float z,
        float maxDistance,
        out RaycastHit hit,
        bool walkableOnly = false,
        bool ignoreFlyThrough = true)
    {
        hit = default;
        if (_nodeCount == 0 || maxDistance <= 0f)
            return false;

        float closest = maxDistance;
        float yMin = yStart - closest;
        bool found = false;

        Span<int> stack = stackalloc int[96];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0)
        {
            ref readonly var node = ref _nodes[stack[--sp]];
            if (x < node.Min.X - 1e-4f || x > node.Max.X + 1e-4f ||
                z < node.Min.Z - 1e-4f || z > node.Max.Z + 1e-4f ||
                node.Max.Y < yMin || node.Min.Y > yStart)
            {
                continue;
            }

            if (node.Count > 0)
            {
                int end = node.LeftOrStart + node.Count;
                for (int i = node.LeftOrStart; i < end; i++)
                {
                    ref readonly var tri = ref _compactTris[i];
                    if (ignoreFlyThrough && (tri.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                        continue;
                    if (walkableOnly && !tri.IsWalkable)
                        continue;
                    if (x < tri.AabbMin.X - 1e-4f || x > tri.AabbMax.X + 1e-4f ||
                        z < tri.AabbMin.Z - 1e-4f || z > tri.AabbMax.Z + 1e-4f ||
                        tri.AabbMax.Y < yMin || tri.AabbMin.Y > yStart)
                    {
                        continue;
                    }

                    bool allowBackface = (tri.MaterialFlags & ColliderMaterialFlags.TwoSided) != 0;
                    if (!allowBackface && tri.Normal.Y <= 1e-6f)
                        continue;

                    float e1x = tri.V1.X - tri.V0.X;
                    float e1z = tri.V1.Z - tri.V0.Z;
                    float e2x = tri.V2.X - tri.V0.X;
                    float e2z = tri.V2.Z - tri.V0.Z;
                    float det = e2x * e1z - e1x * e2z;
                    if (MathF.Abs(det) < 1e-8f)
                        continue;

                    float invDet = 1f / det;
                    float tvx = x - tri.V0.X;
                    float tvz = z - tri.V0.Z;
                    float u = (tvz * e2x - tvx * e2z) * invDet;
                    if (u < -1e-5f || u > 1f + 1e-5f)
                        continue;

                    float v = (tvx * e1z - tvz * e1x) * invDet;
                    if (v < -1e-5f || u + v > 1f + 1e-5f)
                        continue;

                    float hitY = tri.V0.Y + u * (tri.V1.Y - tri.V0.Y) + v * (tri.V2.Y - tri.V0.Y);
                    float t = yStart - hitY;
                    if (t < 0f || t > closest)
                        continue;

                    closest = t;
                    yMin = hitY;
                    found = true;
                    Vector3 n = (allowBackface && tri.Normal.Y < 0f) ? -tri.Normal : tri.Normal;
                    hit = new RaycastHit(t, new Vector3(x, hitY, z), n, tri.IsWalkable, tri.MaterialFlags, tri.OriginalIndex);
                }
            }
            else if (sp + 2 <= stack.Length)
            {
                stack[sp++] = node.LeftOrStart;
                stack[sp++] = node.Right;
            }
        }

        return found;
    }

    [SkipLocalsInit]
    public void QueryAllFloorIntersections(
        float x,
        float z,
        float yMax,
        float yMin,
        List<RaycastHit> results,
        bool walkableOnly = true,
        bool ignoreFlyThrough = true)
    {
        results.Clear();
        if (_nodeCount == 0 || yMax <= yMin)
            return;

        float maxDist = yMax - yMin;
        Span<int> stack = stackalloc int[96];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0)
        {
            ref readonly var node = ref _nodes[stack[--sp]];
            if (x < node.Min.X - 1e-4f || x > node.Max.X + 1e-4f ||
                z < node.Min.Z - 1e-4f || z > node.Max.Z + 1e-4f ||
                node.Max.Y < yMin || node.Min.Y > yMax)
            {
                continue;
            }

            if (node.Count > 0)
            {
                int end = node.LeftOrStart + node.Count;
                for (int i = node.LeftOrStart; i < end; i++)
                {
                    ref readonly var tri = ref _compactTris[i];
                    if (ignoreFlyThrough && (tri.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                        continue;
                    if (walkableOnly && !tri.IsWalkable)
                        continue;
                    if (x < tri.AabbMin.X - 1e-4f || x > tri.AabbMax.X + 1e-4f ||
                        z < tri.AabbMin.Z - 1e-4f || z > tri.AabbMax.Z + 1e-4f)
                    {
                        continue;
                    }

                    bool allowBackface = (tri.MaterialFlags & ColliderMaterialFlags.TwoSided) != 0;
                    if (!allowBackface && tri.Normal.Y <= 1e-6f)
                        continue;

                    float e1x = tri.V1.X - tri.V0.X;
                    float e1z = tri.V1.Z - tri.V0.Z;
                    float e2x = tri.V2.X - tri.V0.X;
                    float e2z = tri.V2.Z - tri.V0.Z;
                    float det = e2x * e1z - e1x * e2z;
                    if (MathF.Abs(det) < 1e-8f)
                        continue;

                    float invDet = 1f / det;
                    float tvx = x - tri.V0.X;
                    float tvz = z - tri.V0.Z;
                    float u = (tvz * e2x - tvx * e2z) * invDet;
                    if (u < -1e-5f || u > 1f + 1e-5f)
                        continue;

                    float v = (tvx * e1z - tvz * e1x) * invDet;
                    if (v < -1e-5f || u + v > 1f + 1e-5f)
                        continue;

                    float hitY = tri.V0.Y + u * (tri.V1.Y - tri.V0.Y) + v * (tri.V2.Y - tri.V0.Y);
                    float t = yMax - hitY;
                    if (t < 0f || t > maxDist)
                        continue;

                    Vector3 n = (allowBackface && tri.Normal.Y < 0f) ? -tri.Normal : tri.Normal;
                    results.Add(new RaycastHit(t, new Vector3(x, hitY, z), n, tri.IsWalkable, tri.MaterialFlags, tri.OriginalIndex));
                }
            }
            else if (sp + 2 <= stack.Length)
            {
                stack[sp++] = node.LeftOrStart;
                stack[sp++] = node.Right;
            }
        }

        if (results.Count > 1)
            results.Sort((a, b) => a.Distance.CompareTo(b.Distance));
    }

    [SkipLocalsInit]
    public bool CheckSphereOverlap(
        Vector3 center,
        float radius,
        out SphereHit hit,
        bool ignoreFlyThrough = true,
        bool walkableOnly = false,
        bool unwalkableOnly = false)
    {
        hit = default;
        if (_nodeCount == 0 || radius <= 0f)
            return false;

        Vector3 rVec = new(radius);
        Vector3 qMin = center - rVec;
        Vector3 qMax = center + rVec;
        float bestDistSq = radius * radius;
        bool found = false;

        Span<int> stack = stackalloc int[96];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0)
        {
            ref readonly var node = ref _nodes[stack[--sp]];
            if (!AabbOverlap(qMin, qMax, node.Min, node.Max) ||
                AabbDistanceSquared(center, node.Min, node.Max) > bestDistSq)
            {
                continue;
            }

            if (node.Count > 0)
            {
                int end = node.LeftOrStart + node.Count;
                for (int i = node.LeftOrStart; i < end; i++)
                {
                    ref readonly var tri = ref _compactTris[i];
                    if (ignoreFlyThrough && (tri.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                        continue;
                    if (walkableOnly && !tri.IsWalkable)
                        continue;
                    if (unwalkableOnly && tri.IsWalkable)
                        continue;
                    if (!AabbOverlap(qMin, qMax, tri.AabbMin, tri.AabbMax))
                        continue;

                    Vector3 closest = ClosestPointOnTriangle(center, tri.V0, tri.V1, tri.V2);
                    Vector3 diff = center - closest;
                    float distSq = diff.LengthSquared();
                    if (distSq <= bestDistSq)
                    {
                        bestDistSq = distSq;
                        found = true;
                        Vector3 n = distSq > 1e-10f ? diff / MathF.Sqrt(distSq) : tri.Normal;
                        if (Vector3.Dot(n, tri.Normal) < 0f && (tri.MaterialFlags & ColliderMaterialFlags.TwoSided) == 0)
                            n = tri.Normal;
                        hit = new SphereHit(0f, center, closest, n, tri.IsWalkable, tri.MaterialFlags, tri.OriginalIndex);
                    }
                }
            }
            else if (sp + 2 <= stack.Length)
            {
                stack[sp++] = node.LeftOrStart;
                stack[sp++] = node.Right;
            }
        }

        return found;
    }

    [SkipLocalsInit]
    public bool HasSphereOverlap(
        Vector3 center,
        float radius,
        bool ignoreFlyThrough = true,
        bool walkableOnly = false,
        bool unwalkableOnly = false)
    {
        if (_nodeCount == 0 || radius <= 0f)
            return false;

        float rSq = radius * radius;
        Vector3 rVec = new(radius);
        Vector3 qMin = center - rVec;
        Vector3 qMax = center + rVec;

        Span<int> stack = stackalloc int[96];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0)
        {
            ref readonly var node = ref _nodes[stack[--sp]];
            if (!AabbOverlap(qMin, qMax, node.Min, node.Max) ||
                AabbDistanceSquared(center, node.Min, node.Max) > rSq)
            {
                continue;
            }

            if (node.Count > 0)
            {
                int end = node.LeftOrStart + node.Count;
                for (int i = node.LeftOrStart; i < end; i++)
                {
                    ref readonly var tri = ref _compactTris[i];
                    if (ignoreFlyThrough && (tri.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                        continue;
                    if (walkableOnly && !tri.IsWalkable)
                        continue;
                    if (unwalkableOnly && tri.IsWalkable)
                        continue;
                    if (!AabbOverlap(qMin, qMax, tri.AabbMin, tri.AabbMax))
                        continue;

                    Vector3 closest = ClosestPointOnTriangle(center, tri.V0, tri.V1, tri.V2);
                    if ((center - closest).LengthSquared() <= rSq)
                        return true;
                }
            }
            else if (sp + 2 <= stack.Length)
            {
                stack[sp++] = node.LeftOrStart;
                stack[sp++] = node.Right;
            }
        }

        return false;
    }

    /// <summary>
    /// Single-BVH-traversal swept sphere: tests the combined segment AABB once against the BVH
    /// (exiting immediately in open air) and returns the mathematically identical earliest substep hit.
    /// </summary>
    [SkipLocalsInit]
    public bool SweepSphere(
        Vector3 start,
        Vector3 end,
        float radius,
        out SphereHit hit,
        bool ignoreFlyThrough = true,
        bool walkableOnly = false,
        bool skipStart = false)
    {
        hit = default;
        if (_nodeCount == 0 || radius <= 0f)
            return false;

        Vector3 delta = end - start;
        float dist = delta.Length();
        if (dist < 1e-6f)
            return !skipStart && CheckSphereOverlap(start, radius, out hit, ignoreFlyThrough, walkableOnly);

        float stepLen = MathF.Max(0.05f, radius * 0.45f);
        int steps = Math.Clamp((int)MathF.Ceiling(dist / stepLen), 1, 64);
        int startStep = skipStart ? 1 : 0;
        float rSq = radius * radius;
        Vector3 rVec = new(radius);

        Vector3 pFirst = startStep == 0 ? start : Vector3.Lerp(start, end, (float)startStep / steps);
        Vector3 segMin = Vector3.Min(pFirst, end) - rVec;
        Vector3 segMax = Vector3.Max(pFirst, end) + rVec;

        int bestStep = steps + 1;
        float bestDistSq = float.MaxValue;
        bool found = false;

        Span<int> stack = stackalloc int[96];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0)
        {
            ref readonly var node = ref _nodes[stack[--sp]];
            if (!AabbOverlap(segMin, segMax, node.Min, node.Max))
                continue;

            if (node.Count > 0)
            {
                int leafEnd = node.LeftOrStart + node.Count;
                for (int i = node.LeftOrStart; i < leafEnd; i++)
                {
                    ref readonly var tri = ref _compactTris[i];
                    if (ignoreFlyThrough && (tri.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                        continue;
                    if (walkableOnly && !tri.IsWalkable)
                        continue;
                    if (!AabbOverlap(segMin, segMax, tri.AabbMin, tri.AabbMax))
                        continue;

                    int stepLimit = found ? bestStep : steps;
                    for (int s = startStep; s <= stepLimit; s++)
                    {
                        Vector3 p = Vector3.Lerp(start, end, (float)s / steps);
                        if (AabbDistanceSquared(p, tri.AabbMin, tri.AabbMax) > rSq)
                            continue;

                        Vector3 closest = ClosestPointOnTriangle(p, tri.V0, tri.V1, tri.V2);
                        Vector3 diff = p - closest;
                        float distSq = diff.LengthSquared();
                        if (distSq > rSq)
                            continue;

                        if (s < bestStep || (s == bestStep && distSq <= bestDistSq))
                        {
                            bestStep = s;
                            bestDistSq = distSq;
                            found = true;
                            Vector3 n = distSq > 1e-10f ? diff / MathF.Sqrt(distSq) : tri.Normal;
                            if (Vector3.Dot(n, tri.Normal) < 0f && (tri.MaterialFlags & ColliderMaterialFlags.TwoSided) == 0)
                                n = tri.Normal;
                            hit = new SphereHit((float)s / steps, p, closest, n, tri.IsWalkable, tri.MaterialFlags, tri.OriginalIndex);

                            // Tighten swept AABB to [startStep..bestStep] so later-segment BVH subtrees are pruned.
                            Vector3 pBest = Vector3.Lerp(start, end, (float)bestStep / steps);
                            segMin = Vector3.Min(pFirst, pBest) - rVec;
                            segMax = Vector3.Max(pFirst, pBest) + rVec;
                            break;
                        }
                    }
                }
            }
            else if (sp + 2 <= stack.Length)
            {
                stack[sp++] = node.LeftOrStart;
                stack[sp++] = node.Right;
            }
        }

        return found;
    }

    [SkipLocalsInit]
    public bool HasLineOfSightCapsule(Vector3 a, Vector3 b, float radius, float heightOffset = 0.85f)
    {
        if (_nodeCount == 0 || radius <= 0f)
            return true;

        Vector3 p0 = new(a.X, a.Y + heightOffset, a.Z);
        Vector3 p1 = new(b.X, b.Y + heightOffset, b.Z);
        float dist = Vector3.Distance(p0, p1);
        if (dist < 1e-6f)
            return !HasSphereOverlap(p0, radius);

        float stepLen = MathF.Max(0.05f, radius * 0.45f);
        int steps = Math.Clamp((int)MathF.Ceiling(dist / stepLen), 1, 64);
        float rSq = radius * radius;
        Vector3 rVec = new(radius);
        Vector3 segMin = Vector3.Min(p0, p1) - rVec;
        Vector3 segMax = Vector3.Max(p0, p1) + rVec;

        Span<int> stack = stackalloc int[96];
        int sp = 0;
        stack[sp++] = 0;

        while (sp > 0)
        {
            ref readonly var node = ref _nodes[stack[--sp]];
            if (!AabbOverlap(segMin, segMax, node.Min, node.Max))
                continue;

            if (node.Count > 0)
            {
                int leafEnd = node.LeftOrStart + node.Count;
                for (int i = node.LeftOrStart; i < leafEnd; i++)
                {
                    ref readonly var tri = ref _compactTris[i];
                    if ((tri.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                        continue;
                    if (!AabbOverlap(segMin, segMax, tri.AabbMin, tri.AabbMax))
                        continue;

                    for (int s = 0; s <= steps; s++)
                    {
                        Vector3 p = Vector3.Lerp(p0, p1, (float)s / steps);
                        if (AabbDistanceSquared(p, tri.AabbMin, tri.AabbMax) > rSq)
                            continue;

                        Vector3 closest = ClosestPointOnTriangle(p, tri.V0, tri.V1, tri.V2);
                        if ((p - closest).LengthSquared() <= rSq)
                            return false;
                    }
                }
            }
            else if (sp + 2 <= stack.Length)
            {
                stack[sp++] = node.LeftOrStart;
                stack[sp++] = node.Right;
            }
        }

        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static float AabbDistanceSquared(Vector3 p, Vector3 min, Vector3 max)
    {
        float dx = p.X < min.X ? min.X - p.X : (p.X > max.X ? p.X - max.X : 0f);
        float dy = p.Y < min.Y ? min.Y - p.Y : (p.Y > max.Y ? p.Y - max.Y : 0f);
        float dz = p.Z < min.Z ? min.Z - p.Z : (p.Z > max.Z ? p.Z - max.Z : 0f);
        return dx * dx + dy * dy + dz * dz;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool AabbOverlap(Vector3 minA, Vector3 maxA, Vector3 minB, Vector3 maxB) =>
        minA.X <= maxB.X && maxA.X >= minB.X &&
        minA.Y <= maxB.Y && maxA.Y >= minB.Y &&
        minA.Z <= maxB.Z && maxA.Z >= minB.Z;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IntersectRayAabb(Vector3 origin, Vector3 invDir, float maxDist, Vector3 min, Vector3 max)
    {
        float t1 = (min.X - origin.X) * invDir.X;
        float t2 = (max.X - origin.X) * invDir.X;
        float tmin = MathF.Min(t1, t2);
        float tmax = MathF.Max(t1, t2);

        t1 = (min.Y - origin.Y) * invDir.Y;
        t2 = (max.Y - origin.Y) * invDir.Y;
        tmin = MathF.Max(tmin, MathF.Min(t1, t2));
        tmax = MathF.Min(tmax, MathF.Max(t1, t2));

        t1 = (min.Z - origin.Z) * invDir.Z;
        t2 = (max.Z - origin.Z) * invDir.Z;
        tmin = MathF.Max(tmin, MathF.Min(t1, t2));
        tmax = MathF.Min(tmax, MathF.Max(t1, t2));

        return tmax >= MathF.Max(0f, tmin) && tmin <= maxDist;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IntersectRayTriangle(
        Vector3 origin,
        Vector3 dir,
        float maxDist,
        in CompactTri tri,
        bool allowBackface,
        out float t,
        out Vector3 normal)
    {
        t = 0f;
        normal = tri.Normal;

        float nDotD = Vector3.Dot(tri.Normal, dir);
        if (!allowBackface && nDotD >= -1e-6f)
            return false;

        Vector3 e1 = tri.V1 - tri.V0;
        Vector3 e2 = tri.V2 - tri.V0;
        Vector3 pvec = Vector3.Cross(dir, e2);
        float det = Vector3.Dot(e1, pvec);
        if (MathF.Abs(det) < 1e-8f)
            return false;

        float invDet = 1f / det;
        Vector3 tvec = origin - tri.V0;
        float u = Vector3.Dot(tvec, pvec) * invDet;
        if (u < -1e-5f || u > 1f + 1e-5f)
            return false;

        Vector3 qvec = Vector3.Cross(tvec, e1);
        float v = Vector3.Dot(dir, qvec) * invDet;
        if (v < -1e-5f || u + v > 1f + 1e-5f)
            return false;

        t = Vector3.Dot(e2, qvec) * invDet;
        if (t < 0f || t > maxDist)
            return false;

        if (allowBackface && nDotD > 0f)
            normal = -tri.Normal;

        return true;
    }

    public static Vector3 ClosestPointOnTriangle(Vector3 p, Vector3 a, Vector3 b, Vector3 c)
    {
        Vector3 ab = b - a;
        Vector3 ac = c - a;
        Vector3 ap = p - a;

        float d1 = Vector3.Dot(ab, ap);
        float d2 = Vector3.Dot(ac, ap);
        if (d1 <= 0f && d2 <= 0f) return a;

        Vector3 bp = p - b;
        float d3 = Vector3.Dot(ab, bp);
        float d4 = Vector3.Dot(ac, bp);
        if (d3 >= 0f && d4 <= d3) return b;

        float vc = d1 * d4 - d3 * d2;
        if (vc <= 0f && d1 >= 0f && d3 <= 0f)
        {
            float v = d1 / (d1 - d3);
            return a + v * ab;
        }

        Vector3 cp = p - c;
        float d5 = Vector3.Dot(ab, cp);
        float d6 = Vector3.Dot(ac, cp);
        if (d6 >= 0f && d5 <= d6) return c;

        float vb = d5 * d2 - d1 * d6;
        if (vb <= 0f && d2 >= 0f && d6 <= 0f)
        {
            float w = d2 / (d2 - d6);
            return a + w * ac;
        }

        float va = d3 * d6 - d5 * d4;
        if (va <= 0f && (d4 - d3) >= 0f && (d5 - d6) >= 0f)
        {
            float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            return b + w * (c - b);
        }

        float denom = 1f / (va + vb + vc);
        float vFinal = vb * denom;
        float wFinal = vc * denom;
        return a + ab * vFinal + ac * wFinal;
    }
}
