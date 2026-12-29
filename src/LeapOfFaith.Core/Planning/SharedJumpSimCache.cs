using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Planning;

/// <summary>
/// Thread-safe cache of jump simulation outcomes across stage variants (R-1, R-2, R-3)
/// that share identical base terrain geometry for the same (Map, Route, Profile).
/// </summary>
public sealed class SharedJumpSimCache
{
    private readonly record struct CacheKey(
        int Ax,
        int Ay,
        int Az,
        int Bx,
        int By,
        int Bz,
        byte Flags);

    private sealed class CachedJumpTemplate
    {
        public required JumpEdgeKind Kind { get; init; }
        public required SpeedMode Speed { get; init; }
        public required Vector3 RunwayStart { get; init; }
        public required Vector3 TakeoffPoint { get; init; }
        public required Vector3 LandingPoint { get; init; }
        public required float HeadingRad { get; init; }
        public required float Cost { get; init; }
        public required Vector3[] ArcPoints { get; init; }
        public required bool StandDuringStartup { get; init; }
        public required bool SupportsRolling { get; init; }
        public required bool RequiresPrecisionAlign { get; init; }
        public required float PhysicalSeconds { get; init; }
        public required float GuideCost { get; init; }
        public required float FailureProbability { get; init; }
        public required float TargetLiftoffSpeed { get; init; }
        public required float MinLiftoffSpeed { get; init; }
        public required float MaxLiftoffSpeed { get; init; }
        public required float FlightTimeNom { get; init; }
        public required float LandMarginFront { get; init; }
        public required float LandMarginBack { get; init; }
        public required float SafeLateralHalfWidth { get; init; }
        public required Vector3 LipOrigin { get; init; }
        public required float OrigFromNodeToRunwayDist { get; init; }
    }

    private sealed record CacheEntry(
        CachedJumpTemplate? Template,
        float FailedUpToCutoff,
        bool EvaluatedYawSweep);

    private readonly ConcurrentDictionary<CacheKey, CacheEntry> _entries = new();
    private long _positiveHitCount;
    private long _negativeHitCount;
    private long _missCount;

    public long PositiveHitCount => Interlocked.Read(ref _positiveHitCount);
    public long NegativeHitCount => Interlocked.Read(ref _negativeHitCount);
    public long MissCount => Interlocked.Read(ref _missCount);

    public bool IsEligibleFixedTerrainPair(CourseScene scene, WalkNode a, WalkNode b)
    {
        if (scene.StageGeometry == null || a.IsGoalZone || b.IsGoalZone)
            return false;

        Vector3 min = Vector3.Min(a.Position, b.Position) - new Vector3(3.5f, 2.5f, 3.5f);
        Vector3 max = Vector3.Max(a.Position, b.Position) + new Vector3(3.5f, 4.8f, 3.5f);

        if (scene.StageGeometry.IntersectsAabb(min, max))
            return false;

        if (min.X <= scene.ActiveBoundsMin.X + 0.5f ||
            min.Z <= scene.ActiveBoundsMin.Z + 0.5f ||
            max.X >= scene.ActiveBoundsMax.X - 0.5f ||
            max.Z >= scene.ActiveBoundsMax.Z - 0.5f ||
            min.Y <= scene.ActiveBoundsMin.Y + 0.5f)
        {
            return false;
        }

        if (scene.Goal.ContainsPoint(a.Position, extraRadius: 3.5f, extraHeight: 3.5f) ||
            scene.Goal.ContainsPoint(b.Position, extraRadius: 3.5f, extraHeight: 3.5f))
        {
            return false;
        }

        float cx = 0.5f * (min.X + max.X);
        float cz = 0.5f * (min.Z + max.Z);
        if (!scene.IsWithinPlayableCorridor(min.X, min.Z) ||
            !scene.IsWithinPlayableCorridor(min.X, max.Z) ||
            !scene.IsWithinPlayableCorridor(max.X, min.Z) ||
            !scene.IsWithinPlayableCorridor(max.X, max.Z) ||
            !scene.IsWithinPlayableCorridor(cx, cz))
        {
            return false;
        }

        return true;
    }

    public bool TryLookup(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        JumpPlannerOptions options,
        float maxAcceptableCost,
        bool allowYawSweep,
        out JumpEdge? cachedEdge)
    {
        var key = BuildKey(graph, a, b);
        if (!_entries.TryGetValue(key, out var entry))
        {
            Interlocked.Increment(ref _missCount);
            cachedEdge = null;
            return false;
        }

        if (entry.Template is { } t)
        {
            int fromNodeId = graph.FindNearestNode(
                t.RunwayStart,
                maxRadiusXZ: 0.48f,
                maxDeltaY: 0.48f,
                requiredPlatformId: a.PlatformId);
            if (fromNodeId < 0 || graph.Nodes[fromNodeId].IsGoalZone)
                fromNodeId = a.Id;

            int toNodeId = graph.FindNearestNode(
                t.LandingPoint,
                maxRadiusXZ: 0.25f,
                maxDeltaY: 0.30f,
                requiredPlatformId: b.PlatformId);
            if (toNodeId < 0 || graph.Nodes[toNodeId].IsGoalZone != b.IsGoalZone)
            {
                Interlocked.Increment(ref _missCount);
                cachedEdge = null;
                return false;
            }

            float approachSpd = t.Speed == SpeedMode.Moonspore
                ? FfxivPhysicsConstants.MoonsporeSpeed
                : CharacterPhysicsSimulator.GetBaseCruiseSpeed(options.Profile);
            float walkApproachDelta =
                (Vector3.Distance(graph.Nodes[fromNodeId].Position, t.RunwayStart) - t.OrigFromNodeToRunwayDist) /
                approachSpd;

            float cost = MathF.Max(0.0f, t.Cost + walkApproachDelta);
            float guideCost = MathF.Max(0.0f, t.GuideCost + walkApproachDelta);
            float physicalSeconds = MathF.Max(0.05f, t.PhysicalSeconds + walkApproachDelta);

            if (cost >= maxAcceptableCost)
            {
                Interlocked.Increment(ref _negativeHitCount);
                cachedEdge = null;
                return true;
            }

            cachedEdge = new JumpEdge
            {
                FromNodeId = fromNodeId,
                ToNodeId = toNodeId,
                Kind = t.Kind,
                Speed = t.Speed,
                RunwayStart = t.RunwayStart,
                TakeoffPoint = t.TakeoffPoint,
                LandingPoint = t.LandingPoint,
                HeadingRad = t.HeadingRad,
                Cost = cost,
                ArcPoints = new List<Vector3>(t.ArcPoints),
                StandDuringStartup = t.StandDuringStartup,
                SupportsRolling = t.SupportsRolling,
                RequiresPrecisionAlign = t.RequiresPrecisionAlign,
                PhysicalSeconds = physicalSeconds,
                GuideCost = guideCost,
                FailureProbability = t.FailureProbability,
                TargetLiftoffSpeed = t.TargetLiftoffSpeed,
                MinLiftoffSpeed = t.MinLiftoffSpeed,
                MaxLiftoffSpeed = t.MaxLiftoffSpeed,
                FlightTimeNom = t.FlightTimeNom,
                LandMarginFront = t.LandMarginFront,
                LandMarginBack = t.LandMarginBack,
                SafeLateralHalfWidth = t.SafeLateralHalfWidth,
                LipOrigin = t.LipOrigin
            };
            Interlocked.Increment(ref _positiveHitCount);
            return true;
        }

        if (entry.FailedUpToCutoff >= maxAcceptableCost - 1e-4f && (entry.EvaluatedYawSweep || !allowYawSweep))
        {
            Interlocked.Increment(ref _negativeHitCount);
            cachedEdge = null;
            return true;
        }

        Interlocked.Increment(ref _missCount);
        cachedEdge = null;
        return false;
    }

    public void StoreResult(
        CourseScene scene,
        SurfaceGraph graph,
        WalkNode a,
        WalkNode b,
        float evaluatedCutoff,
        bool allowYawSweep,
        JumpEdge? resultEdge)
    {
        var key = BuildKey(graph, a, b);
        if (resultEdge != null)
        {
            var template = new CachedJumpTemplate
            {
                Kind = resultEdge.Kind,
                Speed = resultEdge.Speed,
                RunwayStart = resultEdge.RunwayStart,
                TakeoffPoint = resultEdge.TakeoffPoint,
                LandingPoint = resultEdge.LandingPoint,
                HeadingRad = resultEdge.HeadingRad,
                Cost = resultEdge.Cost,
                ArcPoints = resultEdge.ArcPoints.Count > 0 ? resultEdge.ArcPoints.ToArray() : [],
                StandDuringStartup = resultEdge.StandDuringStartup,
                SupportsRolling = resultEdge.SupportsRolling,
                RequiresPrecisionAlign = resultEdge.RequiresPrecisionAlign,
                PhysicalSeconds = resultEdge.PhysicalSeconds,
                GuideCost = resultEdge.GuideCost,
                FailureProbability = resultEdge.FailureProbability,
                TargetLiftoffSpeed = resultEdge.TargetLiftoffSpeed,
                MinLiftoffSpeed = resultEdge.MinLiftoffSpeed,
                MaxLiftoffSpeed = resultEdge.MaxLiftoffSpeed,
                FlightTimeNom = resultEdge.FlightTimeNom,
                LandMarginFront = resultEdge.LandMarginFront,
                LandMarginBack = resultEdge.LandMarginBack,
                SafeLateralHalfWidth = resultEdge.SafeLateralHalfWidth,
                LipOrigin = resultEdge.LipOrigin,
                OrigFromNodeToRunwayDist = Vector3.Distance(
                    graph.Nodes[resultEdge.FromNodeId].Position,
                    resultEdge.RunwayStart)
            };

            _entries.AddOrUpdate(
                key,
                static (_, tpl) => new CacheEntry(tpl, 0f, false),
                static (_, existing, tpl) =>
                    existing.Template == null || tpl.Cost < existing.Template.Cost
                        ? new CacheEntry(tpl, 0f, false)
                        : existing,
                template);
            return;
        }

        _entries.AddOrUpdate(
            key,
            static (_, args) => new CacheEntry(null, args.Cutoff, args.YawSweep),
            static (_, existing, args) =>
                existing.Template != null
                    ? existing
                    : new CacheEntry(
                        null,
                        MathF.Max(existing.FailedUpToCutoff, args.Cutoff),
                        existing.EvaluatedYawSweep || args.YawSweep),
            (Cutoff: evaluatedCutoff, YawSweep: allowYawSweep));
    }

    private static CacheKey BuildKey(SurfaceGraph graph, WalkNode a, WalkNode b)
    {
        int fromPlatCount = graph.PlatformNodes.TryGetValue(a.PlatformId, out var fromList) ? fromList.Count : 0;
        int toPlatCount = graph.PlatformNodes.TryGetValue(b.PlatformId, out var toList) ? toList.Count : 0;
        bool samePlatform = a.PlatformId == b.PlatformId;
        bool smallFrom = fromPlatCount <= 42;
        bool tightGeom = a.IsNarrowBeam || b.IsNarrowBeam || fromPlatCount <= 35 || toPlatCount <= 35;

        byte flags = 0;
        if (a.IsBoundary) flags |= 1 << 0;
        if (a.IsNarrowBeam) flags |= 1 << 1;
        if (b.IsNarrowBeam) flags |= 1 << 2;
        if (samePlatform) flags |= 1 << 3;
        if (smallFrom) flags |= 1 << 4;
        if (tightGeom) flags |= 1 << 5;

        return new CacheKey(
            QuantizeCm(a.Position.X),
            QuantizeCm(a.Position.Y),
            QuantizeCm(a.Position.Z),
            QuantizeCm(b.Position.X),
            QuantizeCm(b.Position.Y),
            QuantizeCm(b.Position.Z),
            flags);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int QuantizeCm(float value) => (int)MathF.Round(value * 100f);
}
