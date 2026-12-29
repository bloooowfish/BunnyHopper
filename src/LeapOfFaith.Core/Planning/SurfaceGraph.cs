using System;
using System.Collections.Generic;
using System.Numerics;

namespace LeapOfFaith.Core.Planning;

public sealed class WalkNode
{
    public int Id { get; init; }
    public Vector3 Position { get; init; }
    public int PlatformId { get; set; } = -1;
    public bool IsBoundary { get; set; }
    public bool IsAnchor { get; set; }
    public bool IsNarrowBeam { get; set; }
    public bool IsWallHugging { get; set; }
    public bool IsGoalZone { get; set; }
}

public readonly record struct WalkEdge(int ToNodeId, float Cost);

public sealed class SurfaceGraph
{
    private const float CellSize = 0.50f;
    private const float AnchorCellSize = 2.0f;
    private readonly Dictionary<long, List<int>> _spatialGrid = new();
    private readonly Dictionary<long, List<int>> _anchorGrid = new();

    public List<WalkNode> Nodes { get; } = [];
    public List<List<WalkEdge>> WalkAdjacency { get; } = [];
    public List<List<WalkEdge>> VisibilityAdjacency { get; } = [];
    public object VisibilitySync { get; } = new();
    public bool VisibilityChordsBuilt { get; set; }
    public List<int> AnchorNodeIds { get; } = [];
    public Dictionary<int, List<int>> PlatformNodes { get; } = new();
    public Dictionary<int, List<int>> PlatformAnchors { get; } = new();

    public int AddNode(Vector3 position, bool isNarrowBeam = false, bool isGoalZone = false)
    {
        int id = Nodes.Count;
        var node = new WalkNode
        {
            Id = id,
            Position = position,
            IsNarrowBeam = isNarrowBeam,
            IsGoalZone = isGoalZone
        };
        Nodes.Add(node);
        WalkAdjacency.Add([]);
        VisibilityAdjacency.Add([]);

        long key = PackCell(position, CellSize);
        if (!_spatialGrid.TryGetValue(key, out var list))
        {
            list = [];
            _spatialGrid[key] = list;
        }
        list.Add(id);
        return id;
    }

    public void RegisterAnchor(int nodeId)
    {
        var node = Nodes[nodeId];
        if (node.IsAnchor)
            return;

        node.IsAnchor = true;
        AnchorNodeIds.Add(nodeId);

        long key = PackCell(node.Position, AnchorCellSize);
        if (!_anchorGrid.TryGetValue(key, out var list))
        {
            list = [];
            _anchorGrid[key] = list;
        }
        list.Add(nodeId);
    }

    public void AddWalkEdge(int from, int to, float cost)
    {
        WalkAdjacency[from].Add(new WalkEdge(to, cost));
    }

    public void QueryNearbyNodes(Vector3 pos, float radiusXZ, List<int> results)
    {
        results.Clear();
        int rCells = (int)MathF.Ceiling(radiusXZ / CellSize);
        int cx0 = (int)MathF.Floor(pos.X / CellSize);
        int cz0 = (int)MathF.Floor(pos.Z / CellSize);
        float rSq = radiusXZ * radiusXZ;

        for (int dx = -rCells; dx <= rCells; dx++)
        {
            for (int dz = -rCells; dz <= rCells; dz++)
            {
                if (!_spatialGrid.TryGetValue(PackKey(cx0 + dx, cz0 + dz), out var bucket))
                    continue;

                foreach (int id in bucket)
                {
                    Vector3 p = Nodes[id].Position;
                    float ddx = p.X - pos.X;
                    float ddz = p.Z - pos.Z;
                    if (ddx * ddx + ddz * ddz <= rSq)
                        results.Add(id);
                }
            }
        }
    }

    public void QueryNearbyAnchors(Vector3 pos, float radiusXZ, List<int> results)
    {
        results.Clear();
        int rCells = (int)MathF.Ceiling(radiusXZ / AnchorCellSize);
        int cx0 = (int)MathF.Floor(pos.X / AnchorCellSize);
        int cz0 = (int)MathF.Floor(pos.Z / AnchorCellSize);
        float rSq = radiusXZ * radiusXZ;

        for (int dx = -rCells; dx <= rCells; dx++)
        {
            for (int dz = -rCells; dz <= rCells; dz++)
            {
                if (!_anchorGrid.TryGetValue(PackKey(cx0 + dx, cz0 + dz), out var bucket))
                    continue;

                foreach (int id in bucket)
                {
                    Vector3 p = Nodes[id].Position;
                    float ddx = p.X - pos.X;
                    float ddz = p.Z - pos.Z;
                    if (ddx * ddx + ddz * ddz <= rSq)
                        results.Add(id);
                }
            }
        }
    }

    public int FindNearestNode(Vector3 pos, float maxRadiusXZ = 3.0f, float maxDeltaY = 2.5f, int? requiredPlatformId = null, bool excludeGoal = false)
    {
        int rCells = (int)MathF.Ceiling(maxRadiusXZ / CellSize);
        int cx0 = (int)MathF.Floor(pos.X / CellSize);
        int cz0 = (int)MathF.Floor(pos.Z / CellSize);
        float rSq = maxRadiusXZ * maxRadiusXZ;

        int bestId = -1;
        float bestDistSq = float.MaxValue;

        for (int dx = -rCells; dx <= rCells; dx++)
        {
            for (int dz = -rCells; dz <= rCells; dz++)
            {
                if (!_spatialGrid.TryGetValue(PackKey(cx0 + dx, cz0 + dz), out var bucket))
                    continue;

                foreach (int id in bucket)
                {
                    var node = Nodes[id];
                    if (requiredPlatformId.HasValue && node.PlatformId != requiredPlatformId.Value)
                        continue;
                    if (excludeGoal && node.IsGoalZone)
                        continue;
                    if (MathF.Abs(node.Position.Y - pos.Y) > maxDeltaY)
                        continue;

                    float ddx = node.Position.X - pos.X;
                    float ddz = node.Position.Z - pos.Z;
                    if (ddx * ddx + ddz * ddz > rSq)
                        continue;

                    float dSq = Vector3.DistanceSquared(node.Position, pos);
                    if (dSq < bestDistSq)
                    {
                        bestDistSq = dSq;
                        bestId = id;
                    }
                }
            }
        }

        return bestId;
    }

    private static long PackCell(Vector3 pos, float cellSize) =>
        PackKey((int)MathF.Floor(pos.X / cellSize), (int)MathF.Floor(pos.Z / cellSize));

    private static long PackKey(int cx, int cz) =>
        ((long)cx << 32) | (uint)cz;
}
