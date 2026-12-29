using System;
using System.Collections.Generic;
using System.IO;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Text.Json;
using System.Text.Json.Serialization;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Geometry;

public enum MarkerKind
{
    Start,
    Goal,
    Trophy,
    UpdraftTrigger,
    UpdraftDestination
}

public sealed record CourseMarker(
    uint InstanceId,
    string Label,
    Vector3 Position,
    Vector3 Scale,
    MarkerKind Kind)
{
    public float RadiusXZ => MathF.Max(0.75f, MathF.Max(Scale.X, Scale.Z));
    public float HalfHeightY => MathF.Max(1.0f, Scale.Y);

    public bool ContainsPoint(Vector3 p, float extraRadius = 0f, float extraHeight = 0.5f)
    {
        float dx = p.X - Position.X;
        float dz = p.Z - Position.Z;
        float r = RadiusXZ + extraRadius;
        if (dx * dx + dz * dz > r * r)
            return false;

        return MathF.Abs(p.Y - Position.Y) <= HalfHeightY + extraHeight;
    }
}

public sealed record UpdraftPad(
    string Label,
    Vector3 TriggerPosition,
    float TriggerRadius,
    Vector3 DestinationPosition,
    float FlightSeconds = 2.5f,
    float CyclePeriodSeconds = 0f);

public sealed record SpeedBoostPad(
    string Label,
    Vector3 TriggerPosition,
    float TriggerRadius,
    uint StatusId = FfxivPhysicsConstants.MoonsporeStatusId,
    float BoostSpeed = FfxivPhysicsConstants.MoonsporeSpeed,
    float DurationSeconds = FfxivPhysicsConstants.MoonsporeDurationSec,
    float CyclePeriodSeconds = FfxivPhysicsConstants.MushroomCyclePeriodSec);

public sealed class CourseCorridorMask
{
    private readonly bool[] _cells;

    public float OriginX { get; }
    public float OriginZ { get; }
    public float CellSize { get; }
    public int Width { get; }
    public int Height { get; }
    public int ActiveCellCount { get; }

    private CourseCorridorMask(float originX, float originZ, float cellSize, int width, int height, bool[] cells, int activeCellCount)
    {
        OriginX = originX;
        OriginZ = originZ;
        CellSize = cellSize;
        Width = width;
        Height = height;
        _cells = cells;
        ActiveCellCount = activeCellCount;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool Contains(float x, float z)
    {
        int gx = (int)MathF.Floor((x - OriginX) / CellSize);
        int gz = (int)MathF.Floor((z - OriginZ) / CellSize);
        return gx >= 0 && gx < Width && gz >= 0 && gz < Height && _cells[gz * Width + gx];
    }

    public static CourseCorridorMask BuildFromCourseSeeds(
        Vector3 boundsMin,
        Vector3 boundsMax,
        IReadOnlyList<CollisionTriangle> triangles,
        string authoredSourcePrefix,
        Vector3 startPos,
        CourseMarker goal,
        IReadOnlyList<CourseMarker> trophies,
        IReadOnlyList<UpdraftPad> updrafts,
        float cellSize = 2.0f,
        float corridorRadiusXZ = 15.5f)
    {
        float originX = MathF.Floor(boundsMin.X / cellSize) * cellSize - cellSize;
        float originZ = MathF.Floor(boundsMin.Z / cellSize) * cellSize - cellSize;
        int width = Math.Max(1, (int)MathF.Ceiling((boundsMax.X - originX) / cellSize) + 2);
        int height = Math.Max(1, (int)MathF.Ceiling((boundsMax.Z - originZ) / cellSize) + 2);
        var seeds = new bool[width * height];
        int seedCount = 0;

        void MarkPoint(float x, float z)
        {
            int gx = (int)MathF.Floor((x - originX) / cellSize);
            int gz = (int)MathF.Floor((z - originZ) / cellSize);
            if (gx >= 0 && gx < width && gz >= 0 && gz < height)
            {
                int idx = gz * width + gx;
                if (!seeds[idx])
                {
                    seeds[idx] = true;
                    seedCount++;
                }
            }
        }

        if (!string.IsNullOrEmpty(authoredSourcePrefix))
        {
            for (int i = 0; i < triangles.Count; i++)
            {
                ref readonly var tri = ref GetTriangleRef(triangles, i);
                if (!tri.IsWalkable || !tri.SourceTag.StartsWith(authoredSourcePrefix, StringComparison.OrdinalIgnoreCase))
                    continue;

                int x0 = Math.Clamp((int)MathF.Floor((tri.AabbMin.X - originX) / cellSize), 0, width - 1);
                int x1 = Math.Clamp((int)MathF.Floor((tri.AabbMax.X - originX) / cellSize), 0, width - 1);
                int z0 = Math.Clamp((int)MathF.Floor((tri.AabbMin.Z - originZ) / cellSize), 0, height - 1);
                int z1 = Math.Clamp((int)MathF.Floor((tri.AabbMax.Z - originZ) / cellSize), 0, height - 1);
                if ((x1 - x0 + 1) * (z1 - z0 + 1) <= 128)
                {
                    for (int gz = z0; gz <= z1; gz++)
                    {
                        int row = gz * width;
                        for (int gx = x0; gx <= x1; gx++)
                        {
                            int idx = row + gx;
                            if (!seeds[idx])
                            {
                                seeds[idx] = true;
                                seedCount++;
                            }
                        }
                    }
                }
                else
                {
                    var c = tri.Centroid;
                    MarkPoint(c.X, c.Z);
                    MarkPoint(tri.V0.X, tri.V0.Z);
                    MarkPoint(tri.V1.X, tri.V1.Z);
                    MarkPoint(tri.V2.X, tri.V2.Z);
                    MarkPoint(0.5f * (tri.V0.X + tri.V1.X), 0.5f * (tri.V0.Z + tri.V1.Z));
                    MarkPoint(0.5f * (tri.V1.X + tri.V2.X), 0.5f * (tri.V1.Z + tri.V2.Z));
                    MarkPoint(0.5f * (tri.V2.X + tri.V0.X), 0.5f * (tri.V2.Z + tri.V0.Z));
                }
            }
        }

        MarkPoint(startPos.X, startPos.Z);
        MarkPoint(goal.Position.X, goal.Position.Z);
        for (int i = 0; i < trophies.Count; i++)
            MarkPoint(trophies[i].Position.X, trophies[i].Position.Z);
        for (int i = 0; i < updrafts.Count; i++)
        {
            MarkPoint(updrafts[i].TriggerPosition.X, updrafts[i].TriggerPosition.Z);
            MarkPoint(updrafts[i].DestinationPosition.X, updrafts[i].DestinationPosition.Z);
        }

        var mask = new bool[width * height];
        int activeCount = 0;
        if (seedCount == 0)
        {
            Array.Fill(mask, true);
            activeCount = mask.Length;
            return new CourseCorridorMask(originX, originZ, cellSize, width, height, mask, activeCount);
        }

        int rCells = (int)MathF.Ceiling(corridorRadiusXZ / cellSize);
        float rSq = corridorRadiusXZ * corridorRadiusXZ;
        var offsets = new List<(int dx, int dz)>();
        for (int dz = -rCells; dz <= rCells; dz++)
        {
            float dzWorld = dz * cellSize;
            for (int dx = -rCells; dx <= rCells; dx++)
            {
                float dxWorld = dx * cellSize;
                if (dxWorld * dxWorld + dzWorld * dzWorld <= rSq)
                    offsets.Add((dx, dz));
            }
        }

        for (int gz = 0; gz < height; gz++)
        {
            int row = gz * width;
            for (int gx = 0; gx < width; gx++)
            {
                if (!seeds[row + gx])
                    continue;

                for (int oi = 0; oi < offsets.Count; oi++)
                {
                    int tx = gx + offsets[oi].dx;
                    int tz = gz + offsets[oi].dz;
                    if (tx >= 0 && tx < width && tz >= 0 && tz < height)
                    {
                        int mIdx = tz * width + tx;
                        if (!mask[mIdx])
                        {
                            mask[mIdx] = true;
                            activeCount++;
                        }
                    }
                }
            }
        }

        return new CourseCorridorMask(originX, originZ, cellSize, width, height, mask, activeCount);
    }

    private static ref readonly CollisionTriangle GetTriangleRef(IReadOnlyList<CollisionTriangle> triangles, int index)
    {
        if (triangles is CollisionTriangle[] arr)
            return ref arr[index];
        if (triangles is List<CollisionTriangle> list)
            return ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(list)[index];
        throw new NotSupportedException($"Unsupported triangle collection type: {triangles.GetType().Name}");
    }
}

public sealed class StageGeometryIndex
{
    private const int MaxCellsPerTriangle = 64;

    private readonly struct TriAabb
    {
        public readonly Vector3 Min;
        public readonly Vector3 Max;

        public TriAabb(Vector3 min, Vector3 max)
        {
            Min = min;
            Max = max;
        }
    }

    private sealed class GridCell
    {
        public float MinY;
        public float MaxY;
        public TriAabb[] Tris = [];
    }

    private readonly float _invCellSizeXZ;
    private readonly Vector3 _globalMin;
    private readonly Vector3 _globalMax;
    private readonly Dictionary<long, GridCell> _cells;
    private readonly TriAabb[] _largeTris;

    public int TriangleCount { get; }

    public StageGeometryIndex(IReadOnlyList<CollisionTriangle> stageTriangles, float cellSizeXZ = 4.0f)
    {
        TriangleCount = stageTriangles.Count;
        float clampedCell = MathF.Max(0.25f, cellSizeXZ);
        _invCellSizeXZ = 1.0f / clampedCell;

        if (TriangleCount == 0)
        {
            _globalMin = Vector3.Zero;
            _globalMax = Vector3.Zero;
            _cells = new Dictionary<long, GridCell>();
            _largeTris = [];
            return;
        }

        Vector3 globalMin = new(float.MaxValue);
        Vector3 globalMax = new(float.MinValue);
        var builders = new Dictionary<long, (float MinY, float MaxY, List<TriAabb> Tris)>();
        var largeTris = new List<TriAabb>();

        for (int i = 0; i < TriangleCount; i++)
        {
            var t = stageTriangles[i];
            var box = new TriAabb(t.AabbMin, t.AabbMax);
            globalMin = Vector3.Min(globalMin, t.AabbMin);
            globalMax = Vector3.Max(globalMax, t.AabbMax);

            int x0 = (int)MathF.Floor(t.AabbMin.X * _invCellSizeXZ);
            int x1 = (int)MathF.Floor(t.AabbMax.X * _invCellSizeXZ);
            int z0 = (int)MathF.Floor(t.AabbMin.Z * _invCellSizeXZ);
            int z1 = (int)MathF.Floor(t.AabbMax.Z * _invCellSizeXZ);

            long spanX = (long)x1 - x0 + 1;
            long spanZ = (long)z1 - z0 + 1;
            if (spanX * spanZ > MaxCellsPerTriangle)
            {
                largeTris.Add(box);
                continue;
            }

            for (int gz = z0; gz <= z1; gz++)
            {
                for (int gx = x0; gx <= x1; gx++)
                {
                    long key = PackKey(gx, gz);
                    if (builders.TryGetValue(key, out var entry))
                    {
                        entry.Tris.Add(box);
                        if (t.AabbMin.Y < entry.MinY) entry.MinY = t.AabbMin.Y;
                        if (t.AabbMax.Y > entry.MaxY) entry.MaxY = t.AabbMax.Y;
                        builders[key] = entry;
                    }
                    else
                    {
                        builders[key] = (t.AabbMin.Y, t.AabbMax.Y, [box]);
                    }
                }
            }
        }

        _globalMin = globalMin;
        _globalMax = globalMax;
        _largeTris = largeTris.Count > 0 ? largeTris.ToArray() : [];
        _cells = new Dictionary<long, GridCell>(builders.Count);
        foreach (var (key, entry) in builders)
        {
            _cells[key] = new GridCell
            {
                MinY = entry.MinY,
                MaxY = entry.MaxY,
                Tris = entry.Tris.ToArray()
            };
        }
    }

    public bool IntersectsAabb(Vector3 min, Vector3 max)
    {
        if (TriangleCount == 0)
            return false;

        if (max.X < _globalMin.X || min.X > _globalMax.X ||
            max.Y < _globalMin.Y || min.Y > _globalMax.Y ||
            max.Z < _globalMin.Z || min.Z > _globalMax.Z)
        {
            return false;
        }

        var large = _largeTris;
        for (int i = 0; i < large.Length; i++)
        {
            ref readonly var b = ref large[i];
            if (max.X >= b.Min.X && min.X <= b.Max.X &&
                max.Y >= b.Min.Y && min.Y <= b.Max.Y &&
                max.Z >= b.Min.Z && min.Z <= b.Max.Z)
            {
                return true;
            }
        }

        int x0 = (int)MathF.Floor(min.X * _invCellSizeXZ);
        int x1 = (int)MathF.Floor(max.X * _invCellSizeXZ);
        int z0 = (int)MathF.Floor(min.Z * _invCellSizeXZ);
        int z1 = (int)MathF.Floor(max.Z * _invCellSizeXZ);

        for (int gz = z0; gz <= z1; gz++)
        {
            for (int gx = x0; gx <= x1; gx++)
            {
                if (!_cells.TryGetValue(PackKey(gx, gz), out var cell))
                    continue;
                if (max.Y < cell.MinY || min.Y > cell.MaxY)
                    continue;

                var tris = cell.Tris;
                for (int i = 0; i < tris.Length; i++)
                {
                    ref readonly var b = ref tris[i];
                    if (max.X >= b.Min.X && min.X <= b.Max.X &&
                        max.Y >= b.Min.Y && min.Y <= b.Max.Y &&
                        max.Z >= b.Min.Z && min.Z <= b.Max.Z)
                    {
                        return true;
                    }
                }
            }
        }

        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static long PackKey(int cx, int cz) =>
        ((long)cx << 32) | (uint)cz;
}

public sealed class CourseScene
{
    public required string Name { get; init; }
    public required uint TerritoryId { get; init; }
    public required string VariantCode { get; init; }
    public required Vector3 StartPosition { get; init; }
    public required CourseMarker Goal { get; init; }
    public required List<CourseMarker> Trophies { get; init; }
    public List<UpdraftPad> Updrafts { get; init; } = [];
    public List<SpeedBoostPad> SpeedBoosts { get; init; } = [];
    public required Vector3 ActiveBoundsMin { get; init; }
    public required Vector3 ActiveBoundsMax { get; init; }
    public required CollisionMesh Collision { get; init; }
    public CourseCorridorMask? CorridorMask { get; init; }
    public StageGeometryIndex? StageGeometry { get; init; }
    public string? SharedRouteKey { get; init; }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool IsWithinPlayableCorridor(float x, float z) =>
        CorridorMask == null || CorridorMask.Contains(x, z);

    public CourseMetadataDto ToMetadataDto() => new(
        Name,
        TerritoryId,
        VariantCode,
        [StartPosition.X, StartPosition.Y, StartPosition.Z],
        CourseMarkerDto.From(Goal),
        Trophies.ConvertAll(CourseMarkerDto.From),
        Updrafts.ConvertAll(u => new UpdraftPadDto(
            u.Label,
            [u.TriggerPosition.X, u.TriggerPosition.Y, u.TriggerPosition.Z],
            u.TriggerRadius,
            [u.DestinationPosition.X, u.DestinationPosition.Y, u.DestinationPosition.Z],
            u.FlightSeconds,
            u.CyclePeriodSeconds)),
        [ActiveBoundsMin.X, ActiveBoundsMin.Y, ActiveBoundsMin.Z],
        [ActiveBoundsMax.X, ActiveBoundsMax.Y, ActiveBoundsMax.Z],
        Collision.Triangles.Count,
        SpeedBoosts.ConvertAll(b => new SpeedBoostPadDto(
            b.Label,
            [b.TriggerPosition.X, b.TriggerPosition.Y, b.TriggerPosition.Z],
            b.TriggerRadius,
            b.StatusId,
            b.BoostSpeed,
            b.DurationSeconds,
            b.CyclePeriodSeconds)));

    public void SaveMetadataJson(string path)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        string json = JsonSerializer.Serialize(ToMetadataDto(), JsonOpts);
        File.WriteAllText(path, json);
    }

    private static readonly JsonSerializerOptions JsonOpts = new()
    {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() }
    };
}

public sealed record CourseMarkerDto(uint InstanceId, string Label, float[] Position, float[] Scale, MarkerKind Kind)
{
    public static CourseMarkerDto From(CourseMarker m) => new(
        m.InstanceId,
        m.Label,
        [m.Position.X, m.Position.Y, m.Position.Z],
        [m.Scale.X, m.Scale.Y, m.Scale.Z],
        m.Kind);
}

public sealed record UpdraftPadDto(
    string Label,
    float[] TriggerPosition,
    float TriggerRadius,
    float[] DestinationPosition,
    float FlightSeconds,
    float CyclePeriodSeconds = 0f);

public sealed record SpeedBoostPadDto(
    string Label,
    float[] TriggerPosition,
    float TriggerRadius,
    uint StatusId,
    float BoostSpeed,
    float DurationSeconds,
    float CyclePeriodSeconds);

public sealed record CourseMetadataDto(
    string Name,
    uint TerritoryId,
    string VariantCode,
    float[] StartPosition,
    CourseMarkerDto Goal,
    List<CourseMarkerDto> Trophies,
    List<UpdraftPadDto> Updrafts,
    float[] ActiveBoundsMin,
    float[] ActiveBoundsMax,
    int TriangleCount,
    List<SpeedBoostPadDto>? SpeedBoosts = null);
