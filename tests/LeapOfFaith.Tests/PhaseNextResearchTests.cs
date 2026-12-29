using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Reflection;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class PhaseNextResearchTests
{
    private static List<List<JumpEdge>> CreateEmptyAdj(SurfaceGraph graph)
    {
        var adj = new List<List<JumpEdge>>(graph.Nodes.Count);
        for (int i = 0; i < graph.Nodes.Count; i++)
            adj.Add([]);
        return adj;
    }

    private static void AddBox(
        List<CollisionTriangle> tris,
        Vector3 min,
        Vector3 max,
        string label)
    {
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(min, max),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            label,
            tris);
    }

    [Fact]
    public void DS34_StageGeometryIndex_And_SharedJumpSimCache_IsolatesStageOverlaysAndReusesFixedTerrain()
    {
        // Empty stage index returns false cleanly
        var emptyIdx = new StageGeometryIndex([]);
        Assert.Equal(0, emptyIdx.TriangleCount);
        Assert.False(emptyIdx.IntersectsAabb(new Vector3(-10f, -10f, -10f), new Vector3(10f, 10f, 10f)));

        // Fixed terrain shared by variant A and variant B:
        //   PlatA:       X [-2, 2],    Y [-1, 0],    Z [-2, 2]
        //   PlatB:       X [3.6, 6.8], Y [-1, 0],    Z [-2, 2]     (feasible Jog jump -> positive cache hit)
        //   PlatTooHigh: X [-2, 2],    Y [0.5, 1.55], Z [5.45, 7.6] (passes candidate filter, fails physics sim -> negative cache hit)
        //   PlatStage:   X [12, 16],   Y [-1, 0],    Z [-2, 2]     (overlapped by stage overlay)
        var fixedTris = new List<CollisionTriangle>();
        AddBox(fixedTris, new(-2f, -1f, -2f), new(2f, 0f, 2f), "PlatA");
        AddBox(fixedTris, new(3.6f, -1f, -2f), new(6.8f, 0f, 2f), "PlatB");
        AddBox(fixedTris, new(-2f, 0.5f, 5.45f), new(2f, 1.55f, 7.6f), "PlatTooHigh");
        AddBox(fixedTris, new(12f, -1f, -2f), new(16f, 0f, 2f), "PlatStage");
        AddBox(fixedTris, new(17.5f, -1f, -2f), new(20.5f, 0f, 2f), "PlatStageTarget");
        AddBox(fixedTris, new(28f, -1f, 18f), new(32f, 0f, 22f), "PlatGoal");

        var stageTrisA = new List<CollisionTriangle>();
        AddBox(stageTrisA, new(16.4f, -1f, -1f), new(17.0f, 2.5f, 1f), "StageBlockerA");

        var stageTrisB = new List<CollisionTriangle>();
        AddBox(stageTrisB, new(16.4f, -1f, -1f), new(17.0f, 2.5f, 1f), "StageBlockerB");

        var allTrisA = new List<CollisionTriangle>(fixedTris);
        allTrisA.AddRange(stageTrisA);
        var allTrisB = new List<CollisionTriangle>(fixedTris);
        allTrisB.AddRange(stageTrisB);

        var stageIdxA = new StageGeometryIndex(stageTrisA, cellSizeXZ: 4.0f);
        var stageIdxB = new StageGeometryIndex(stageTrisB, cellSizeXZ: 4.0f);
        Assert.Equal(stageTrisA.Count, stageIdxA.TriangleCount);
        Assert.True(stageIdxA.IntersectsAabb(new Vector3(15.5f, -0.5f, -2f), new Vector3(18f, 2f, 2f)));
        Assert.False(stageIdxA.IntersectsAabb(new Vector3(-5f, -2f, -5f), new Vector3(8f, 5f, 8f)));

        CourseScene MakeScene(string variant, List<CollisionTriangle> allTris, StageGeometryIndex stageIdx) => new()
        {
            Name = "DS34_SharedCache",
            TerritoryId = 899,
            VariantCode = variant,
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(30f, 0f, 20f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-20f, -15f, -20f),
            ActiveBoundsMax = new Vector3(40f, 20f, 40f),
            Collision = new CollisionMesh(allTris),
            StageGeometry = stageIdx,
            SharedRouteKey = "synth:1"
        };

        var sceneA = MakeScene("1-1", allTrisA, stageIdxA);
        var sceneB = MakeScene("1-2", allTrisB, stageIdxB);

        var graphA = SurfaceGraphBuilder.Build(sceneA, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        var graphB = SurfaceGraphBuilder.Build(sceneB, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));

        int nodeA = graphA.FindNearestNode(new Vector3(0f, 0f, 0f), 1.5f, 1.0f);
        int nodeB = graphA.FindNearestNode(new Vector3(4.5f, 0f, 0f), 1.5f, 1.0f);
        int nodeStage = graphA.FindNearestNode(new Vector3(14f, 0f, 0f), 1.5f, 1.0f);
        int nodeStageDst = graphA.FindNearestNode(new Vector3(19f, 0f, 0f), 1.5f, 1.0f);
        Assert.True(nodeA >= 0 && nodeB >= 0 && nodeStage >= 0 && nodeStageDst >= 0);

        var cache = new SharedJumpSimCache();
        Assert.True(cache.IsEligibleFixedTerrainPair(sceneA, graphA.Nodes[nodeA], graphA.Nodes[nodeB]));
        Assert.False(cache.IsEligibleFixedTerrainPair(sceneA, graphA.Nodes[nodeStage], graphA.Nodes[nodeStageDst]));

        // Also check Goal exclusion in IsEligibleFixedTerrainPair
        int goalNode = graphA.FindNearestNode(new Vector3(30f, 0f, 20f), 1.0f, 1.0f);
        Assert.True(goalNode >= 0);
        Assert.False(cache.IsEligibleFixedTerrainPair(sceneA, graphA.Nodes[nodeA], graphA.Nodes[goalNode]));

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var cachedOpts = new JumpPlannerOptions(Profile: MovementProfile.Jog, SharedCache: cache, EnableConditionalSprintSkips: false);
        var uncachedOpts = new JumpPlannerOptions(Profile: MovementProfile.Jog, SharedCache: null, EnableConditionalSprintSkips: false);

        // Cold run on variant 1-1 populates both positive (PlatA -> PlatB) and negative (PlatA -> PlatBlocked) entries
        int pidA1 = graphA.Nodes[nodeA].PlatformId;
        var adjA = CreateEmptyAdj(graphA);
        BallisticJumpPlanner.ExpandFromPlatform(sceneA, graphA, adjA, pidA1, sim, cachedOpts);
        Assert.True(cache.MissCount > 0, "Expected cold cache run to record misses.");

        long posBeforeB = cache.PositiveHitCount;
        long negBeforeB = cache.NegativeHitCount;

        // Warm run on variant 1-2 must record positive AND negative cache hits
        int nodeBStart = graphB.FindNearestNode(new Vector3(0f, 0f, 0f), 1.5f, 1.0f);
        int pidA2 = graphB.Nodes[nodeBStart].PlatformId;
        var adjB = CreateEmptyAdj(graphB);
        BallisticJumpPlanner.ExpandFromPlatform(sceneB, graphB, adjB, pidA2, sim, cachedOpts);

        Assert.True(cache.PositiveHitCount > posBeforeB,
            $"Expected positive cache hits on variant 1-2 (before={posBeforeB}, after={cache.PositiveHitCount}).");
        Assert.True(cache.NegativeHitCount > negBeforeB,
            $"Expected negative cache hits on variant 1-2 (before={negBeforeB}, after={cache.NegativeHitCount}).");

        // Reachability equivalence vs uncached run on variant 1-2
        var adjBUncached = CreateEmptyAdj(graphB);
        BallisticJumpPlanner.ExpandFromPlatform(sceneB, graphB, adjBUncached, pidA2, sim, uncachedOpts);

        var cachedTargets = graphB.PlatformNodes[pidA2]
            .SelectMany(n => adjB[n])
            .Select(e => graphB.Nodes[e.ToNodeId].PlatformId)
            .Distinct()
            .OrderBy(p => p)
            .ToList();
        var uncachedTargets = graphB.PlatformNodes[pidA2]
            .SelectMany(n => adjBUncached[n])
            .Select(e => graphB.Nodes[e.ToNodeId].PlatformId)
            .Distinct()
            .OrderBy(p => p)
            .ToList();

        Assert.Equal(uncachedTargets, cachedTargets);
        Assert.NotEmpty(cachedTargets);
    }

    [Fact]
    public void DS35_HorizontalWalkCostNormalization_VisibilityChords_AndSlopedSubdivision()
    {
        // Wide lower slab -> smooth walkable ramp (+3.0y over 12.0y XZ, slope 0.25) -> wide upper slab
        var tris = new List<CollisionTriangle>();
        AddBox(tris, new(-5f, -1f, -3f), new(5f, 0f, 2f), "LowSlab");
        var r0 = new Vector3(-5f, 0f, 2f);
        var r1 = new Vector3(5f, 0f, 2f);
        var r2 = new Vector3(5f, 3f, 14f);
        var r3 = new Vector3(-5f, 3f, 14f);
        tris.Add(new CollisionTriangle(r0, r2, r1, ColliderMaterialFlags.None, "WideRamp"));
        tris.Add(new CollisionTriangle(r0, r3, r2, ColliderMaterialFlags.None, "WideRamp"));
        AddBox(tris, new(-5f, 2f, 14f), new(5f, 3f, 19f), "HighSlab");

        var startPos = new Vector3(-3.2f, 0f, -1.0f);
        var goalPos = new Vector3(3.2f, 3f, 17.0f);
        var scene = new CourseScene
        {
            Name = "DS35_SlopeVisibility",
            TerritoryId = 899,
            VariantCode = "ds35",
            StartPosition = startPos,
            Goal = new CourseMarker(1, "Goal", goalPos, new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-8f, -4f, -6f),
            ActiveBoundsMax = new Vector3(8f, 8f, 22f),
            Collision = new CollisionMesh(tris)
        };

        float baseSpeed = CharacterPhysicsSimulator.GetBaseCruiseSpeed(MovementProfile.Jog);
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));

        // Phase 2-A: every local walk edge is normalized to horizontal dXZ / baseSpeed and capped at 1.25x
        int checkedEdges = 0;
        for (int u = 0; u < graph.Nodes.Count; u++)
        {
            Vector3 pu = graph.Nodes[u].Position;
            foreach (var we in graph.WalkAdjacency[u])
            {
                Vector3 pv = graph.Nodes[we.ToNodeId].Position;
                float dXZ = MathF.Max(MathF.Sqrt((pv.X - pu.X) * (pv.X - pu.X) + (pv.Z - pu.Z) * (pv.Z - pu.Z)), 0.04f);
                float minBaseCost = dXZ / baseSpeed;
                float maxCappedCost = 1.25f * minBaseCost;
                Assert.True(we.Cost >= minBaseCost - 1e-4f,
                    $"Walk edge {u}->{we.ToNodeId} cost {we.Cost:F4} < horizontal base {minBaseCost:F4}.");
                Assert.True(we.Cost <= maxCappedCost + 1e-3f,
                    $"Walk edge {u}->{we.ToNodeId} cost {we.Cost:F4} > 1.25x cap {maxCappedCost:F4}.");
                checkedEdges++;
            }
        }
        Assert.True(checkedEdges > 0);

        // Phase 2-B: EnsureAnyAngleVisibilityChords builds long straight diagonal chords and is idempotent
        var jumpAdj = CreateEmptyAdj(graph);
        RouteSolver.EnsureAnyAngleVisibilityChords(scene, graph, jumpAdj, MovementProfile.Jog);
        Assert.True(graph.VisibilityChordsBuilt);

        int totalChordsFirst = graph.VisibilityAdjacency.Sum(list => list.Count);
        float maxChordDxz = 0f;
        for (int u = 0; u < graph.Nodes.Count; u++)
        {
            Vector3 pu = graph.Nodes[u].Position;
            foreach (var ve in graph.VisibilityAdjacency[u])
            {
                Vector3 pv = graph.Nodes[ve.ToNodeId].Position;
                float dXZ = MathF.Sqrt((pv.X - pu.X) * (pv.X - pu.X) + (pv.Z - pu.Z) * (pv.Z - pu.Z));
                if (dXZ > maxChordDxz)
                    maxChordDxz = dXZ;
            }
        }
        Assert.True(totalChordsFirst > 0, "Expected visibility chords across wide/sloped slab.");
        Assert.True(maxChordDxz >= 3.0f, $"Expected long diagonal visibility chord (>= 3.0y), got {maxChordDxz:F2}y.");

        // Second call must be idempotent
        RouteSolver.EnsureAnyAngleVisibilityChords(scene, graph, jumpAdj, MovementProfile.Jog);
        Assert.Equal(totalChordsFirst, graph.VisibilityAdjacency.Sum(list => list.Count));

        // Solve diagonal route and confirm horizontal time parity and sloped waypoint subdivision
        var route = RouteSolver.Solve(scene, graph, jumpAdj, MovementProfile.Jog);
        Assert.True(route.GoalReachable);

        float straightDxz = Vector2.Distance(new Vector2(startPos.X, startPos.Z), new Vector2(goalPos.X, goalPos.Z));
        float idealHorizSec = straightDxz / baseSpeed;
        Assert.True(route.TotalEstimatedSeconds <= idealHorizSec * 1.18f,
            $"Expected near-straight horizontal diagonal cost (ideal={idealHorizSec:F2}s), got {route.TotalEstimatedSeconds:F2}s.");

        // Any 2-point sloped chord must have been subdivided so consecutive waypoints stay far below LiveAutoPilot maxAllowedDy (1.50y)
        var walkSeg = route.Segments.First(s => s.Kind == RouteSegmentKind.Walk);
        Assert.True(walkSeg.Waypoints.Count >= 4,
            $"Expected sloped diagonal route to include terrain-snapped intermediate waypoints, got {walkSeg.Waypoints.Count}.");
        for (int i = 0; i + 1 < walkSeg.Waypoints.Count; i++)
        {
            float dyStep = MathF.Abs(walkSeg.Waypoints[i + 1].Y - walkSeg.Waypoints[i].Y);
            Assert.True(dyStep <= 0.75f,
                $"Sloped chord step dY={dyStep:F3} exceeded smooth ramp subdivision limit (0.750).");
        }
    }

    [Fact]
    public void DS36_MultiRayBoundaryDropOffDiscovery_FindsUnanchoredWideLowerSlab_AndRanksByFreeFall()
    {
        // High launch ledge (Y = 5.0) dropping straight down onto a very wide lower deck (Y = 0.0)
        // where interior nodes near the landing spot are stripped of IsAnchor so discovery relies on multi-ray scanning.
        var tris = new List<CollisionTriangle>();
        AddBox(tris, new(-2f, 4f, -2f), new(2f, 5f, 2f), "HighLedge");
        AddBox(tris, new(-6f, -1f, 3.6f), new(6f, 0f, 15.6f), "LowerWideDeck");

        var scene = new CourseScene
        {
            Name = "DS36_DropOffMultiRay",
            TerritoryId = 899,
            VariantCode = "ds36",
            StartPosition = new Vector3(0f, 5f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 0f, 14.2f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-10f, -4f, -6f),
            ActiveBoundsMax = new Vector3(10f, 10f, 20f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        int highNode = graph.FindNearestNode(new Vector3(0f, 5f, 0f), 1.5f, 1.0f);
        int lowNode = graph.FindNearestNode(new Vector3(0f, 0f, 6.0f), 2.0f, 1.0f);
        Assert.True(highNode >= 0 && lowNode >= 0);

        int highPid = graph.Nodes[highNode].PlatformId;
        int lowPid = graph.Nodes[lowNode].PlatformId;
        Assert.NotEqual(highPid, lowPid);

        // Strip IsAnchor flags on the landing side of LowerWideDeck to simulate missing aligned interior anchors
        foreach (int nid in graph.PlatformNodes[lowPid])
        {
            var n = graph.Nodes[nid];
            if (n.Position.Z < 9.5f)
                n.IsAnchor = false;
        }
        if (graph.PlatformAnchors.TryGetValue(lowPid, out var lowAnchors))
            lowAnchors.RemoveAll(nid => !graph.Nodes[nid].IsAnchor);

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var adj = CreateEmptyAdj(graph);
        var opts = new JumpPlannerOptions(Profile: MovementProfile.Jog, EnableConditionalSprintSkips: false);
        BallisticJumpPlanner.ExpandFromPlatform(scene, graph, adj, highPid, sim, opts);

        var edgesToLow = graph.PlatformNodes[highPid]
            .SelectMany(nid => adj[nid])
            .Where(e => graph.Nodes[e.ToNodeId].PlatformId == lowPid)
            .OrderBy(e => e.Cost)
            .ToList();

        Assert.NotEmpty(edgesToLow);
        var dropEdges = edgesToLow.Where(e => e.Kind == JumpEdgeKind.DropOff).ToList();
        Assert.NotEmpty(dropEdges);

        float? freeFallSec = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(-5.0f, initialVy: 0f);
        float? jumpArcSec = FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(-5.0f);
        Assert.True(freeFallSec.HasValue && jumpArcSec.HasValue);
        Assert.True(freeFallSec.Value < jumpArcSec.Value - 0.35f);

        var best = edgesToLow[0];
        Assert.Equal(JumpEdgeKind.DropOff, best.Kind);
        Assert.True(best.PhysicalSeconds < jumpArcSec.Value + 0.10f,
            $"Expected Rolling DropOff physical duration ({best.PhysicalSeconds:F2}s) to beat upward jump arc ({jumpArcSec.Value:F2}s).");
    }

    [Fact]
    public void DS37_ContinuousJumpRiskModel_FallRecoverySeconds_DifferentiatesTerraceVsAbyss()
    {
        // 1. Low continuous terrace: PlatA -> PlatB gap sits 2.0y above a shared floor connected to PlatA
        //    so all 3 mid-gap rays hit nodes on a.PlatformId / b.PlatformId (samePlatHits == 3 -> <= 5.5s).
        var tris = new List<CollisionTriangle>();
        AddBox(tris, new(-3f, -2.5f, -3f), new(3f, -2.0f, 10f), "SharedTerraceFloor");
        // Low ramp step connecting PlatA top surface directly to SharedTerraceFloor so they share PlatformId
        AddBox(tris, new(-2f, -2.0f, -2f), new(2f, 0f, 2f), "TerraceLedgeA");
        var stepR0 = new Vector3(-2f, -2.0f, -6f);
        var stepR1 = new Vector3(2f, -2.0f, -6f);
        var stepR2 = new Vector3(2f, 0f, -2f);
        var stepR3 = new Vector3(-2f, 0f, -2f);
        tris.Add(new CollisionTriangle(stepR0, stepR2, stepR1, ColliderMaterialFlags.None, "TerraceRamp"));
        tris.Add(new CollisionTriangle(stepR0, stepR3, stepR2, ColliderMaterialFlags.None, "TerraceRamp"));
        AddBox(tris, new(-3f, -2.5f, -7f), new(3f, -2.0f, -3f), "TerraceFloorBack");
        AddBox(tris, new(-2f, -2.0f, 4.6f), new(2f, 0f, 8.6f), "TerraceLedgeB");

        // 2. High canopy abyss far from StartPosition with pure void underneath (0 hits -> >= 45.0s)
        AddBox(tris, new(58f, 39f, 58f), new(62f, 40f, 62f), "CanopyA");
        AddBox(tris, new(64.6f, 39f, 58f), new(68.6f, 40f, 62f), "CanopyB");

        var scene = new CourseScene
        {
            Name = "DS37_FallRecovery",
            TerritoryId = 899,
            VariantCode = "ds37",
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(66.6f, 40f, 60f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-10f, -10f, -10f),
            ActiveBoundsMax = new Vector3(75f, 50f, 75f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));

        int tA = graph.FindNearestNode(new Vector3(0f, 0f, 1.8f), 1.0f, 1.0f);
        int tB = graph.FindNearestNode(new Vector3(0f, 0f, 4.9f), 1.0f, 1.0f);
        int cA = graph.FindNearestNode(new Vector3(61.8f, 40f, 60f), 1.0f, 1.0f);
        int cB = graph.FindNearestNode(new Vector3(64.9f, 40f, 60f), 1.0f, 1.0f);
        Assert.True(tA >= 0 && tB >= 0 && cA >= 0 && cB >= 0);

        float tLow = ContinuousJumpRiskModel.EstimateFallRecoverySeconds(
            scene, graph, graph.Nodes[tA], graph.Nodes[tB],
            new Vector3(0f, 0f, 2.0f), new Vector3(0f, 0f, 4.6f));
        float tAbyss = ContinuousJumpRiskModel.EstimateFallRecoverySeconds(
            scene, graph, graph.Nodes[cA], graph.Nodes[cB],
            new Vector3(62.0f, 40f, 60f), new Vector3(64.6f, 40f, 60f));

        Assert.True(tLow <= 5.5f, $"Expected low continuous terrace recovery <= 5.5s, got {tLow:F2}s.");
        Assert.True(tAbyss >= 45.0f, $"Expected high canopy abyss recovery >= 45.0s, got {tAbyss:F2}s.");

        // EvaluateExpectedCosts differentiates risk cap & expected penalty cleanly while leaving GuideCost unchanged
        var (pFailNull, autoNull, guideNull) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            SpeedMode.Jog, 6.0f, 0.65f, 0.68f,
            marginFront: 0.14f, marginBack: 0.14f, marginLat: 0.18f,
            physicalSeconds: 0.85f, supportsRolling: false, isDropOff: false,
            profile: MovementProfile.Jog, courseProgressFraction: 0.5f,
            estimatedRecoverySeconds: null);

        var (pFailLow, autoLow, guideLow) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            SpeedMode.Jog, 6.0f, 0.65f, 0.68f,
            marginFront: 0.14f, marginBack: 0.14f, marginLat: 0.18f,
            physicalSeconds: 0.85f, supportsRolling: false, isDropOff: false,
            profile: MovementProfile.Jog, courseProgressFraction: 0.5f,
            estimatedRecoverySeconds: tLow);

        var (pFailAbyss, autoAbyss, guideAbyss) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            SpeedMode.Jog, 6.0f, 0.65f, 0.68f,
            marginFront: 0.14f, marginBack: 0.14f, marginLat: 0.18f,
            physicalSeconds: 0.85f, supportsRolling: false, isDropOff: false,
            profile: MovementProfile.Jog, courseProgressFraction: 0.5f,
            estimatedRecoverySeconds: tAbyss);

        Assert.Equal(pFailNull, pFailLow, 5);
        Assert.Equal(pFailNull, pFailAbyss, 5);
        Assert.Equal(guideNull, guideLow, 4);
        Assert.Equal(guideNull, guideAbyss, 4);
        Assert.True(autoLow < autoNull, $"Expected terrace recovery ({autoLow:F2}s) < default ({autoNull:F2}s).");
        Assert.True(autoAbyss > autoLow + 1.0f,
            $"Expected abyss expected cost ({autoAbyss:F2}s) to exceed terrace ({autoLow:F2}s) by > 1.0s (pFail={pFailAbyss:F4}).");
    }

    [Fact]
    public void DS38_ConditionalSprintSkip_PortalGraphStateSearch_AndSprintAdvisor()
    {
        // Baseline Jog stepping-stone route: Start (0,0,0) -> Mid1 (3,0,4) -> Mid2 (-3,0,8) -> Goal (0,0,12)
        // Each Jog jump ~1.55s -> 3 * 1.55s = 4.65s total.
        // Conditional Sprint skip: Start (0,0,0) -> Goal (0,0,12) directly (Cost = 1.65s, saves ~3.00s > 1.20s!).
        static JumpEdge MakeEdge(int from, int to, SpeedMode mode, Vector3 rw, Vector3 toPt, Vector3 land, float cost, float phys, float vNom, float vMin, float vMax)
        {
            Vector2 d = new(land.X - rw.X, land.Z - rw.Z);
            float h = MathF.Atan2(d.X, d.Y);
            return new JumpEdge
            {
                FromNodeId = from,
                ToNodeId = to,
                Kind = JumpEdgeKind.Jump,
                Speed = mode,
                RunwayStart = rw,
                TakeoffPoint = toPt,
                LipOrigin = toPt,
                LandingPoint = land,
                HeadingRad = h,
                Cost = cost,
                PhysicalSeconds = phys,
                FailureProbability = 0.001f,
                TargetLiftoffSpeed = vNom,
                MinLiftoffSpeed = vMin,
                MaxLiftoffSpeed = vMax,
                FlightTimeNom = 0.693f,
                LandMarginFront = 0.50f,
                LandMarginBack = 0.50f,
                SafeLateralHalfWidth = 0.60f
            };
        }

        var jogStep1 = MakeEdge(0, 1, SpeedMode.Jog, new(0f, 0f, 0f), new(0.3f, 0f, 0.4f), new(3f, 0f, 4f), 1.55f, 1.45f, 6.2f, 5.2f, 7.2f);
        var jogStep2 = MakeEdge(1, 2, SpeedMode.Jog, new(3f, 0f, 4f), new(2.4f, 0f, 4.4f), new(-3f, 0f, 8f), 1.55f, 1.45f, 6.2f, 5.2f, 7.2f);
        var jogStep3 = MakeEdge(2, 3, SpeedMode.Jog, new(-3f, 0f, 8f), new(-2.7f, 0f, 8.4f), new(0f, 0f, 12f), 1.55f, 1.45f, 6.2f, 5.2f, 7.2f);
        var sprintSkip = MakeEdge(0, 3, SpeedMode.Sprint, new(0f, 0f, 0f), new(0f, 0f, 1.0f), new(0f, 0f, 6.2f), 1.65f, 1.50f, 7.8f, 7.1f, 7.8f);

        var table = new MacroPoiTable
        {
            Name = "DS38_SprintSkip",
            TerritoryId = 899,
            VariantCode = "ds38",
            Profile = MovementProfile.Jog,
            StartPosition = [0f, 0f, 0f],
            GoalPosition = [0f, 0f, 12f],
            GoalScale = [1f, 1f, 1f],
            GoalFloorPosition = [0f, 0f, 12f],
            UpdraftCount = 0,
            Slots = [],
            Metrics = new MacroBakeMetrics(20, 10, 20, 4, 4, 4, 0, 0, true, 5),
            Legs =
            [
                new MacroPoiLeg(0, 1, 4.65f,
                [
                    MacroSegmentData.FromRouteSegment(new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jogStep1, EstimatedSeconds = 1.55f }),
                    MacroSegmentData.FromRouteSegment(new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jogStep2, EstimatedSeconds = 1.55f }),
                    MacroSegmentData.FromRouteSegment(new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = jogStep3, EstimatedSeconds = 1.55f })
                ])
            ],
            RecoveryNodes =
            [
                new RecoveryPlatformNode(0, [0f, 0f, 0f], 1.5f, -0.2f, 0.2f, 0),
                new RecoveryPlatformNode(1, [3f, 0f, 4f], 1.5f, -0.2f, 0.2f, -1),
                new RecoveryPlatformNode(2, [-3f, 0f, 8f], 1.5f, -0.2f, 0.2f, -1),
                new RecoveryPlatformNode(3, [0f, 0f, 6.2f], 1.5f, -0.2f, 0.2f, -1),
                new RecoveryPlatformNode(4, [0f, 0f, 12f], 1.5f, -0.2f, 0.2f, 1)
            ],
            RecoveryEdges =
            [
                new RecoveryPlatformEdge(0, 1, 1.55f, MacroJumpData.FromJumpEdge(jogStep1)),
                new RecoveryPlatformEdge(1, 2, 1.55f, MacroJumpData.FromJumpEdge(jogStep2)),
                new RecoveryPlatformEdge(2, 4, 1.55f, MacroJumpData.FromJumpEdge(jogStep3)),
                new RecoveryPlatformEdge(0, 3, 1.65f, MacroJumpData.FromJumpEdge(sprintSkip)),
                new RecoveryPlatformEdge(3, 4, 0.74f, null, [[0f, 0f, 6.2f], [0f, 0f, 12f]])
            ]
        };

        var portalGraph = table.GetOrBuildPortalGraph();

        // 1. With HasJog = true, CanUseSprint = true, AllowAutonomousSprint = true -> picks Sprint skip!
        var sprintReadyTimeline = new PlayerSpeedTimeline(
            HasJog: true,
            HasSprint: false,
            SprintRemainingSec: 0f,
            CanUseSprint: true,
            SprintCooldownRemainingSec: 0f,
            AllowAutonomousSprint: true);
        bool okSprint = portalGraph.TrySolveDynamicRoute(
            Vector3.Zero, 0f, [], in sprintReadyTimeline, null,
            out var sprintRoute, out _, out _);
        Assert.True(okSprint && sprintRoute.GoalReachable);
        Assert.Contains(sprintRoute.Segments, s => s.Maneuver is { Speed: SpeedMode.Sprint });

        // 2. With CanUseSprint = false (on cooldown) -> falls back cleanly to Jog stepping stones!
        var sprintCdTimeline = new PlayerSpeedTimeline(
            HasJog: true,
            HasSprint: false,
            SprintRemainingSec: 0f,
            CanUseSprint: false,
            SprintCooldownRemainingSec: 50f,
            AllowAutonomousSprint: true);
        bool okJog = portalGraph.TrySolveDynamicRoute(
            Vector3.Zero, 0f, [], in sprintCdTimeline, null,
            out var jogRoute, out _, out _);
        Assert.True(okJog && jogRoute.GoalReachable);
        Assert.DoesNotContain(jogRoute.Segments, s => s.Maneuver is { Speed: SpeedMode.Sprint });
        Assert.True(sprintRoute.TotalEstimatedSeconds + 1.0f < jogRoute.TotalEstimatedSeconds,
            $"Expected Sprint skip route ({sprintRoute.TotalEstimatedSeconds:F2}s) to beat Jog stones ({jogRoute.TotalEstimatedSeconds:F2}s) by > 1.0s.");

        // 3. AutonomousSprintAdvisor Priority 1.5 checks
        var jogWithSprintReady = new LivePlayerSnapshot(
            1.0f, new Vector3(0f, 0f, 0.5f), 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false,
            JumpState.Grounded, SprintRemainingSec: 0f, CanUseSprint: true, SprintCooldownRemainingSec: 0f);
        Assert.True(AutonomousSprintAdvisor.ShouldTriggerAutonomousSprint(
            in jogWithSprintReady, sprintRoute, activeSegIdx: 0, activeWpIdx: 0, enableAutonomousSprint: true));

        var routeWithShortPrefixWalk = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new(0f, 0f, 0f), new(0f, 0f, 2.5f)], EstimatedSeconds = 0.35f },
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = sprintSkip, EstimatedSeconds = 1.65f }
            ],
            TotalEstimatedSeconds = 2.00f
        };
        Assert.True(AutonomousSprintAdvisor.ShouldTriggerAutonomousSprint(
            in jogWithSprintReady, routeWithShortPrefixWalk, activeSegIdx: 0, activeWpIdx: 0, enableAutonomousSprint: true));

        var jogWithSprintCd = jogWithSprintReady with { CanUseSprint = false, SprintCooldownRemainingSec = 30f };
        Assert.False(AutonomousSprintAdvisor.ShouldTriggerAutonomousSprint(
            in jogWithSprintCd, routeWithShortPrefixWalk, activeSegIdx: 0, activeWpIdx: 0, enableAutonomousSprint: true));

        var farWalkPlayer = jogWithSprintReady with { Position = new Vector3(0f, 0f, -3.0f) };
        var routeWithMidPrefixWalk = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new(0f, 0f, -3.0f), new(0f, 0f, 2.5f)], EstimatedSeconds = 0.76f },
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = sprintSkip, EstimatedSeconds = 1.65f }
            ],
            TotalEstimatedSeconds = 2.41f
        };
        Assert.False(AutonomousSprintAdvisor.ShouldTriggerAutonomousSprint(
            in farWalkPlayer, routeWithMidPrefixWalk, activeSegIdx: 0, activeWpIdx: 0, enableAutonomousSprint: true));
    }

    private static string FindRepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "LeapOfFaithResearch.sln")))
                return dir.FullName;
            dir = dir.Parent;
        }
        throw new DirectoryNotFoundException("Could not locate LeapOfFaithResearch.sln above test output directory.");
    }

    [Fact]
    public void DS39_NymEntryLaunchPad_UsesWindTriggerCentroid_AndIgnoresDecorativeProp2010950()
    {
        var nymPropPos = new Vector3(6.96f, 141.00f, 2.36f);
        var nymWindTriggerPos = new Vector3(5.45f, 141.15f, 5.65f);
        var nymSpawnPos = new Vector3(-2.48f, 141.00f, -3.61f);

        // Decorative prop BaseId 2010950 is still recognized as a non-trophy launch-pad object
        Assert.True(LeapOfFaithProtocolConstants.IsEntryLaunchPadObject(899u, 2010950u, nymPropPos));

        // IsOnEntrySpawnIsland must ignore observed prop position for T899 and resolve to wind EventRange centroid
        Assert.True(LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(899u, nymSpawnPos, nymPropPos, out Vector3 nymResolved));
        Assert.Equal(nymWindTriggerPos, nymResolved);

        // LiveCourseController.SyncVisibleObjects must not latch decorative prop position into EntryLaunchPadPosition
        string repoRoot = FindRepoRoot();
        string cachePath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (File.Exists(cachePath))
        {
            var repo = RuntimeCacheRepository.LoadFromArchive(cachePath);
            var ctrl = new LiveCourseController(repo);
            ctrl.EnterTerritory(899u, 0f);
            ctrl.SyncVisibleObjects(
                [new LiveObjectSnapshot(0x40001001u, 2010950u, nymPropPos)],
                0.5f);
            var snap = ctrl.GetSnapshot();
            Assert.Null(snap.EntryLaunchPadPosition);
            Assert.Empty(snap.TrackedTrophies);
            Assert.True(LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(899u, nymSpawnPos, snap.EntryLaunchPadPosition, out Vector3 ctrlResolved));
            Assert.Equal(nymWindTriggerPos, ctrlResolved);
        }

        // T792 (Belah'dia) and T1098 (Sylphstep) must still honor observed launch-pad positions
        var belahdiaObserved = new Vector3(-65.30f, -59.75f, -56.10f);
        var belahdiaSpawn = new Vector3(-71.76f, -59.90f, -53.49f);
        Assert.True(LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(792u, belahdiaSpawn, belahdiaObserved, out Vector3 t792Resolved));
        Assert.Equal(belahdiaObserved, t792Resolved);

        var sylphObserved = new Vector3(0.25f, 28.65f, 6.20f);
        var sylphSpawn = new Vector3(-0.28f, 28.50f, 25.36f);
        Assert.True(LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(1098u, sylphSpawn, sylphObserved, out Vector3 t1098Resolved));
        Assert.Equal(sylphObserved, t1098Resolved);
    }

    [Fact]
    public void DS40_GoalExitPostYesHold_And_PassThroughTrophyWalkGlide_PreservesTerminalStand()
    {
        // 1. Post-Yes hold suppresses duplicate Goal interact for 4.50s after confirmation
        Assert.True(LeapOfFaithProtocolConstants.ShouldHoldAfterGoalExitConfirm(true, 0.00f));
        Assert.True(LeapOfFaithProtocolConstants.ShouldHoldAfterGoalExitConfirm(true, 4.49f));
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterGoalExitConfirm(true, 4.50f));
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterGoalExitConfirm(true, 6.00f));
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterGoalExitConfirm(true, -0.05f));
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterGoalExitConfirm(false, 1.00f));
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterGoalExitConfirm(true, 2.00f, holdWindowSec: 1.50f));

        static LiveCourseStateSnapshot MakeCourse(PlannedRoute route, Vector3 trophyPos) => new(
            LiveCoursePhase.Active, 899u, "Nym", "1-3", true, 0.1f, MovementProfile.Jog,
            true, false, 10.0f, 10, 2, 2, 1, 50, 50, 40f, 0, 0,
            Vector3.Zero, new Vector3(20f, 0f, 0f), true, false, 0f,
            route, [],
            [
                new TrackedTrophySlot(0x40004001u, 2009590u, "Bronze", 1, trophyPos, PlannedVisitOrder: 1,
                    CurrentlyInAoi: true, Collected: false, ConfirmedByPacket: false, ServerSlotIndex: 1,
                    DiscoveredTimeSec: 1.0f, CollectedTimeSec: null, CloseDwellSeconds: 0f)
            ],
            [], null, "DS40");

        static LivePlayerSnapshot MakePlayer(float t, Vector3 pos) => new(
            t, pos, 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);

        var trophyPos = new Vector3(0f, 0f, 0f);

        // 2. Pass-through trophy with >= 2.5y co-planar walk ahead glides forward in Walk, then holds Stand past 1.30y
        var passThroughRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new(-1.0f, 0f, 0f), new(0.0f, 0f, 0f), new(1.0f, 0f, 0f), new(2.0f, 0f, 0f), new(3.5f, 0f, 0f)],
                    EstimatedSeconds = 0.65f
                }
            ]
        };
        var apGlide = new LiveAutoPilotController();
        apGlide.Options = apGlide.Options with { UseClosedLoopDriver = true, WaitForTrophyAck = true };
        apGlide.StartContinuous();

        var glideCourse = MakeCourse(passThroughRoute, trophyPos);
        // Calibrated v0.3.0.0: immediate Stand inside 0.38y flushes Tx op=466 instead of 333ms tunneling glide
        var oGlideStart = apGlide.Tick(glideCourse, MakePlayer(10.0f, new Vector3(-0.10f, 0f, 0f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, oGlideStart.SubState);
        Assert.Equal(SpeedMode.Stand, oGlideStart.DesiredSpeed);

        var oGlideHold = apGlide.Tick(glideCourse, MakePlayer(10.05f, new Vector3(0.42f, 0f, 0f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, oGlideHold.SubState);
        Assert.Equal(SpeedMode.Stand, oGlideHold.DesiredSpeed);

        // 3. Terminal trophy (no co-planar walk ahead) holds Stand immediately inside 0.22y
        var terminalRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new(-1.0f, 0f, 0f), new(0.0f, 0f, 0f)],
                    EstimatedSeconds = 0.15f
                }
            ]
        };
        var apTerm = new LiveAutoPilotController();
        apTerm.Options = apTerm.Options with { UseClosedLoopDriver = true, WaitForTrophyAck = true };
        apTerm.StartContinuous();

        var oTerm = apTerm.Tick(MakeCourse(terminalRoute, trophyPos), MakePlayer(10.0f, new Vector3(-0.10f, 0f, 0f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, oTerm.SubState);
        Assert.Equal(SpeedMode.Stand, oTerm.DesiredSpeed);

        // 4. Pre-jump trophy (< 1.80y walk before Jump) also holds Stand immediately inside 0.22y
        var preJumpEdge = new JumpEdge
        {
            FromNodeId = 0, ToNodeId = 1, Kind = JumpEdgeKind.Jump, Speed = SpeedMode.Jog,
            RunwayStart = new(0.8f, 0f, 0f), TakeoffPoint = new(1.0f, 0f, 0f),
            LipOrigin = new(1.0f, 0f, 0f), LandingPoint = new(4.0f, 0f, 0f),
            HeadingRad = MathF.PI * 0.5f, Cost = 1.0f, PhysicalSeconds = 0.8f,
            TargetLiftoffSpeed = 6.5f, MinLiftoffSpeed = 5.5f, MaxLiftoffSpeed = 7.2f,
            FlightTimeNom = 0.693f, LandMarginFront = 0.5f, LandMarginBack = 0.5f, SafeLateralHalfWidth = 0.5f
        };
        var preJumpRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Walk, Waypoints = [new(-1.0f, 0f, 0f), new(0.0f, 0f, 0f), new(0.8f, 0f, 0f)], EstimatedSeconds = 0.25f },
                new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = preJumpEdge, EstimatedSeconds = 0.8f }
            ]
        };
        var apPreJump = new LiveAutoPilotController();
        apPreJump.Options = apPreJump.Options with { UseClosedLoopDriver = true, WaitForTrophyAck = true };
        apPreJump.StartContinuous();

        var oPreJump = apPreJump.Tick(MakeCourse(preJumpRoute, trophyPos), MakePlayer(10.0f, new Vector3(-0.10f, 0f, 0f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.TrophyDwell, oPreJump.SubState);
        Assert.Equal(SpeedMode.Stand, oPreJump.DesiredSpeed);
    }

    [Fact]
    public void DS41_ClosedLoopDriver_WideMarginNearCruiseNoDoubleClutch_AndSteppedUphillTouchdownSnap()
    {
        static JumpEdge MakeJogEdge(float marginBack, float marginFront, float targetSpeed, float maxSpeed) => new()
        {
            FromNodeId = 10,
            ToNodeId = 20,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -2.0f),
            TakeoffPoint = new Vector3(0f, 0f, -0.08f),
            LipOrigin = new Vector3(0f, 0f, 0.0f),
            LandingPoint = new Vector3(0f, 0f, 4.50f),
            HeadingRad = 0f,
            Cost = 1.1f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = targetSpeed,
            MinLiftoffSpeed = 5.60f,
            MaxLiftoffSpeed = maxSpeed,
            FlightTimeNom = 0.693f,
            LandMarginFront = marginFront,
            LandMarginBack = marginBack,
            SafeLateralHalfWidth = 0.60f
        };

        static KinematicObservation MakeObs(Vector3 pos, float speedZ, JumpState js) => new(
            pos,
            new Vector2(0f, speedZ),
            0f,
            js,
            MovementProfile.Jog,
            1f / 60f,
            1f / 60f,
            IsLegacyMoveMode: true,
            HasSprintBuff: false,
            HasMoonsporeBuff: false);

        // 1. Wide-margin near-cruise Jog jump (Target=6.50, Max=6.60, LandMarginBack=0.92) at 7.20 y/s:
        //    must trigger JumpTriggered directly with zero BrakingEnvelope (Walk) frames.
        var wideContract = MakeJogEdge(marginBack: 0.92f, marginFront: 0.60f, targetSpeed: 6.50f, maxSpeed: 6.60f).ToContract(0, 1);
        var stateWide = default(ManeuverDriverState);
        int brakeFrames = 0;
        bool jumped = false;
        float z = -1.0f;
        for (int i = 0; i < 30; i++)
        {
            var res = ClosedLoopManeuverDriver.Step(in wideContract, MakeObs(new Vector3(0f, 0f, z), 7.20f, JumpState.Grounded), ref stateWide);
            if (res.Status == ManeuverDriverStatus.BrakingEnvelope || res.Command.Speed == SpeedMode.Walk)
                brakeFrames++;
            if (res.Status == ManeuverDriverStatus.JumpTriggered || res.Command.PressJump)
            {
                jumped = true;
                break;
            }
            z += 7.20f / 60f;
        }
        Assert.Equal(0, brakeFrames);
        Assert.True(jumped, "Expected wide-margin near-cruise Jog jump to trigger JumpTriggered without double-clutch braking.");

        // 2. Tight-pillar Jog jump (LandMarginBack=0.20) at 7.20 y/s must still brake in BrakingEnvelope.
        var tightContract = MakeJogEdge(marginBack: 0.20f, marginFront: 0.55f, targetSpeed: 6.50f, maxSpeed: 6.60f).ToContract(0, 2);
        var stateTight = default(ManeuverDriverState);
        var tightRes = ClosedLoopManeuverDriver.Step(in tightContract, MakeObs(new Vector3(0f, 0f, -0.60f), 7.20f, JumpState.Grounded), ref stateTight);
        Assert.Equal(ManeuverDriverStatus.BrakingEnvelope, tightRes.Status);
        Assert.Equal(SpeedMode.Walk, tightRes.Command.Speed);

        // 3. Stepped uphill landing (+0.91y above nominal LandingPoint, past gap dLip <= -0.45f, LandMarginFront >= 0.45f)
        //    must complete cleanly without RequestReplan.
        var stateLand = default(ManeuverDriverState);
        stateLand.LeftGround = true;
        var uphillLandObs = MakeObs(new Vector3(0f, 0.91f, 4.50f), 6.20f, JumpState.Grounded);
        var uphillRes = ClosedLoopManeuverDriver.Step(in wideContract, in uphillLandObs, ref stateLand);
        Assert.Equal(ManeuverDriverStatus.Completed, uphillRes.Status);
    }

    [Fact]
    public void DS42_BevelledCliffRollingDropOff_And_LocalZoneConditionalSprintSkipDiscovery()
    {
        // 1. Bevelled cliff lip: 1.0y sloped bevel (dY = -0.45y) before a -3.5y drop onto a lower deck
        var dropTris = new List<CollisionTriangle>();
        AddBox(dropTris, new(-2f, 4f, -2f), new(2f, 5f, 2f), "HighLedge");
        var b0 = new Vector3(-2f, 5.00f, 2.0f);
        var b1 = new Vector3(2f, 5.00f, 2.0f);
        var b2 = new Vector3(2f, 4.55f, 3.0f);
        var b3 = new Vector3(-2f, 4.55f, 3.0f);
        dropTris.Add(new CollisionTriangle(b0, b2, b1, ColliderMaterialFlags.None, "BevelLip"));
        dropTris.Add(new CollisionTriangle(b0, b3, b2, ColliderMaterialFlags.None, "BevelLip"));
        AddBox(dropTris, new(-6f, 0.5f, 4.5f), new(6f, 1.5f, 12.5f), "LowerDeck");

        var dropScene = new CourseScene
        {
            Name = "DS42_BevelDropOff",
            TerritoryId = 899,
            VariantCode = "ds42a",
            StartPosition = new Vector3(0f, 5f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 1.5f, 11.0f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-10f, -2f, -6f),
            ActiveBoundsMax = new Vector3(10f, 10f, 18f),
            Collision = new CollisionMesh(dropTris)
        };
        var dropGraph = SurfaceGraphBuilder.Build(dropScene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        int highNid = dropGraph.FindNearestNode(new Vector3(0f, 5f, 1.5f), 1.5f, 1.0f);
        int lowNid = dropGraph.FindNearestNode(new Vector3(0f, 1.5f, 6.5f), 2.0f, 1.0f);
        Assert.True(highNid >= 0 && lowNid >= 0);
        int highPid = dropGraph.Nodes[highNid].PlatformId;
        int lowPid = dropGraph.Nodes[lowNid].PlatformId;
        Assert.NotEqual(highPid, lowPid);

        // Strip near-edge anchors on LowerDeck so discovery exercises the bevel-aware 12-azimuth scanner
        foreach (int nid in dropGraph.PlatformNodes[lowPid])
        {
            if (dropGraph.Nodes[nid].Position.Z < 9.5f)
                dropGraph.Nodes[nid].IsAnchor = false;
        }
        if (dropGraph.PlatformAnchors.TryGetValue(lowPid, out var lowAnchors))
            lowAnchors.RemoveAll(nid => !dropGraph.Nodes[nid].IsAnchor);

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var dropAdj = CreateEmptyAdj(dropGraph);
        BallisticJumpPlanner.ExpandFromPlatform(dropScene, dropGraph, dropAdj, highPid, sim,
            new JumpPlannerOptions(Profile: MovementProfile.Jog, EnableConditionalSprintSkips: false));

        var dropEdges = dropGraph.PlatformNodes[highPid]
            .SelectMany(nid => dropAdj[nid])
            .Where(e => dropGraph.Nodes[e.ToNodeId].PlatformId == lowPid && e.Kind == JumpEdgeKind.DropOff)
            .ToList();
        Assert.NotEmpty(dropEdges);

        // 2. Local-zone conditional Sprint skip discovery:
        //    Two wide platforms connected via a short ~3.5y Jog gap on the left (X=-11..-6)
        //    AND a long ~7.55y chasm drop (-3.5y deltaY) on the right (X=4..9, >10y away).
        //    At dY=-3.5y (tJump~0.941s + 0.0664s startup): Jog reaches ~7.25y (misses 7.55y),
        //    Sprint reaches ~7.86y (lands past lip). Even though (FromPid, ToPid) already
        //    has Jog edges on the left, Sprint skip discovery must emit a SpeedMode.Sprint edge
        //    across the right-hand chasm.
        var skipTris = new List<CollisionTriangle>();
        // PlatA: unified upper platform (Y=3.5) with back spine bridging left wing and right wing
        AddBox(skipTris, new(-11f, 2.5f, -5f), new(9f, 3.5f, -2.5f), "PlatA_Spine");
        AddBox(skipTris, new(-11f, 2.5f, -2.5f), new(-6f, 3.5f, 0.5f), "PlatA_LeftWing");
        AddBox(skipTris, new(4f, 2.5f, -2.5f), new(9f, 3.5f, 0.0f), "PlatA_RightWing");

        // PlatB: unified lower platform (Y=0.0) with back spine bridging left wing (3.5y gap) and right wing (7.35y gap)
        AddBox(skipTris, new(-11f, -1f, 10.5f), new(9f, 0f, 13.5f), "PlatB_Spine");
        AddBox(skipTris, new(-11f, -1f, 4.0f), new(-6f, 0f, 10.5f), "PlatB_LeftWing");
        AddBox(skipTris, new(4f, -1f, 7.55f), new(9f, 0f, 10.5f), "PlatB_RightWing");

        var skipScene = new CourseScene
        {
            Name = "DS42_LocalSprintSkip",
            TerritoryId = 899,
            VariantCode = "ds42b",
            StartPosition = new Vector3(6.5f, 3.5f, -3.5f),
            Goal = new CourseMarker(1, "Goal", new Vector3(6.5f, 0f, 12.0f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-16f, -5f, -10f),
            ActiveBoundsMax = new Vector3(14f, 9f, 18f),
            Collision = new CollisionMesh(skipTris)
        };
        var skipGraph = SurfaceGraphBuilder.Build(skipScene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        int leftANid = skipGraph.FindNearestNode(new Vector3(-8.5f, 3.5f, -0.5f), 1.5f, 1.0f);
        int leftBNid = skipGraph.FindNearestNode(new Vector3(-8.5f, 0f, 5.5f), 1.5f, 1.0f);
        int rightANid = skipGraph.FindNearestNode(new Vector3(6.5f, 3.5f, -0.8f), 1.5f, 1.0f);
        int rightBNid = skipGraph.FindNearestNode(new Vector3(6.5f, 0f, 8.4f), 1.5f, 1.0f);
        Assert.True(leftANid >= 0 && leftBNid >= 0 && rightANid >= 0 && rightBNid >= 0);

        int platAId = skipGraph.Nodes[leftANid].PlatformId;
        int platBId = skipGraph.Nodes[leftBNid].PlatformId;
        Assert.Equal(platAId, skipGraph.Nodes[rightANid].PlatformId);
        Assert.Equal(platBId, skipGraph.Nodes[rightBNid].PlatformId);
        Assert.NotEqual(platAId, platBId);

        var skipAdj = BallisticJumpPlanner.BuildJumpAdjacency(
            skipScene, skipGraph, sim,
            new JumpPlannerOptions(Profile: MovementProfile.Jog, EnableConditionalSprintSkips: true));

        var jogEdgesBetween = skipGraph.PlatformNodes[platAId]
            .SelectMany(nid => skipAdj[nid])
            .Where(e => skipGraph.Nodes[e.ToNodeId].PlatformId == platBId && e.Speed == SpeedMode.Jog)
            .ToList();
        var sprintEdgesBetween = skipGraph.PlatformNodes[platAId]
            .SelectMany(nid => skipAdj[nid])
            .Where(e => skipGraph.Nodes[e.ToNodeId].PlatformId == platBId && e.Speed == SpeedMode.Sprint)
            .ToList();

        Assert.NotEmpty(jogEdgesBetween);
        Assert.NotEmpty(sprintEdgesBetween);
    }

    [Fact]
    public void DS43_SupportsRolling_NoFalseBackEdgeRejection_And_DropOffLeadInWaypoint()
    {
        // 1. 0.90y-deep upper ledge dropping -2.5y onto a wide lower deck.
        //    Tracing 1.00y + 0.35y = 1.35y back from the lip would miss the ledge, while startPos
        //    itself already sits >= 0.50y behind the lip and provides valid rolling runway.
        var tris = new List<CollisionTriangle>();
        AddBox(tris, new(-2.5f, 1.5f, 0.0f), new(2.5f, 2.5f, 0.90f), "NarrowUpperLedge");
        AddBox(tris, new(-6.0f, -1.0f, 1.5f), new(6.0f, 0.0f, 11.0f), "WideLowerDeck");

        var scene = new CourseScene
        {
            Name = "DS43_NarrowLedgeDropOff",
            TerritoryId = 899,
            VariantCode = "ds43",
            StartPosition = new Vector3(0f, 2.5f, 0.25f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 0f, 9.5f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-8f, -3f, -2f),
            ActiveBoundsMax = new Vector3(8f, 6f, 14f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        int highNid = graph.FindNearestNode(new Vector3(0f, 2.5f, 0.45f), 1.5f, 1.0f);
        int lowNid = graph.FindNearestNode(new Vector3(0f, 0f, 4.5f), 2.0f, 1.0f);
        Assert.True(highNid >= 0 && lowNid >= 0);

        int highPid = graph.Nodes[highNid].PlatformId;
        int lowPid = graph.Nodes[lowNid].PlatformId;
        Assert.NotEqual(highPid, lowPid);

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var adj = CreateEmptyAdj(graph);
        BallisticJumpPlanner.ExpandFromPlatform(scene, graph, adj, highPid, sim,
            new JumpPlannerOptions(Profile: MovementProfile.Jog, EnableConditionalSprintSkips: false));

        var dropEdges = graph.PlatformNodes[highPid]
            .SelectMany(nid => adj[nid])
            .Where(e => graph.Nodes[e.ToNodeId].PlatformId == lowPid && e.Kind == JumpEdgeKind.DropOff)
            .ToList();
        Assert.NotEmpty(dropEdges);
        Assert.Contains(dropEdges, e => e.SupportsRolling);

        // 2. RouteSolver.InsertRollingLeadInWaypoints inserts a collinear lead-in waypoint
        //    along -jumpDir before an angled DropOff maneuver.
        var leadTris = new List<CollisionTriangle>();
        AddBox(leadTris, new(-4.0f, -1.0f, -4.0f), new(4.0f, 0.0f, 4.0f), "LeadSlab");
        AddBox(leadTris, new(-4.0f, -3.5f, 4.5f), new(4.0f, -2.5f, 9.5f), "LeadLower");
        var leadScene = new CourseScene
        {
            Name = "DS43_DropOffLeadIn",
            TerritoryId = 899,
            VariantCode = "ds43b",
            StartPosition = new Vector3(-2.0f, 0f, -1.5f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, -2.5f, 8.0f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-6f, -5f, -6f),
            ActiveBoundsMax = new Vector3(6f, 4f, 12f),
            Collision = new CollisionMesh(leadTris)
        };
        var leadGraph = SurfaceGraphBuilder.Build(leadScene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));

        var dropEdge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.DropOff,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, 0.0f),
            TakeoffPoint = new Vector3(0f, 0f, 0.55f),
            LipOrigin = new Vector3(0f, 0f, 0.55f),
            LandingPoint = new Vector3(0f, -2.5f, 4.0f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.80f,
            TargetLiftoffSpeed = 7.20f,
            MinLiftoffSpeed = 6.00f,
            MaxLiftoffSpeed = 7.80f,
            FlightTimeNom = 0.50f,
            LandMarginFront = 0.80f,
            LandMarginBack = 0.80f,
            SafeLateralHalfWidth = 0.80f,
            SupportsRolling = true,
            RequiresPrecisionAlign = true,
            StandDuringStartup = false
        };

        var segments = new List<RouteSegment>
        {
            new()
            {
                Kind = RouteSegmentKind.Walk,
                Waypoints = [new Vector3(-2.0f, 0f, -1.5f), new Vector3(0.0f, 0f, 0.0f)],
                EstimatedSeconds = 0.35f
            },
            new()
            {
                Kind = RouteSegmentKind.DropOff,
                Maneuver = dropEdge,
                EstimatedSeconds = 0.80f
            }
        };

        RouteSolver.InsertRollingLeadInWaypoints(segments, leadGraph, leadScene.Collision, avoidGoal: null);

        Assert.Equal(3, segments[0].Waypoints.Count);
        Vector3 inserted = segments[0].Waypoints[1];
        Assert.InRange(inserted.X, -0.05f, 0.05f);
        Assert.InRange(inserted.Z, -0.80f, -0.45f);
    }

    [Fact]
    public void DS45_NonRollingDeepJumpSettleCost_PrefersStraightWalkPlusRollingDropOff()
    {
        const float jumpPhys = 1.20f;
        var (pFailDeep, autoDeep, _) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            SpeedMode.Jog,
            targetLiftoffSpeed: 6.8f,
            requiredRunwayLen: 0.55f,
            flightTimeNom: 1.00f,
            marginFront: 2.0f,
            marginBack: 2.0f,
            marginLat: 2.0f,
            physicalSeconds: jumpPhys,
            supportsRolling: false,
            isDropOff: false,
            profile: MovementProfile.Jog,
            courseProgressFraction: 0.5f,
            estimatedRecoverySeconds: 18.0f);

        Assert.True(pFailDeep < 0.001f);
        Assert.True(autoDeep - jumpPhys >= 0.33f,
            $"Expected non-rolling deep jump settle overhead >= 0.33s (old 0.08s + >=0.25s), got {autoDeep - jumpPhys:F4}s.");

        // A slightly longer raw walk + Rolling DropOff (+0.15s physical) must strictly beat the early non-rolling deep jump detour.
        const float walkPlusDropPhys = 1.35f;
        var (_, autoRollingDrop, _) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            SpeedMode.Jog,
            targetLiftoffSpeed: 7.2f,
            requiredRunwayLen: 0.55f,
            flightTimeNom: 0.70f,
            marginFront: 2.0f,
            marginBack: 2.0f,
            marginLat: 2.0f,
            physicalSeconds: walkPlusDropPhys,
            supportsRolling: true,
            isDropOff: true,
            profile: MovementProfile.Jog,
            courseProgressFraction: 0.5f,
            estimatedRecoverySeconds: 18.0f);

        Assert.True(autoRollingDrop < autoDeep,
            $"Expected walk+Rolling DropOff ({autoRollingDrop:F3}s) < non-rolling deep jump ({autoDeep:F3}s).");
    }

    [Fact]
    public void DS46_MountainClimbingResultConstants_And_ShouldHoldAfterResultExitClick()
    {
        Assert.Equal("MountainClimbingResult", LeapOfFaithProtocolConstants.MountainClimbingResultAddonName);
        Assert.Equal(49u, LeapOfFaithProtocolConstants.MountainClimbingResultExitNodeId);

        const float windowSec = 4.50f;
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterResultExitClick(false, 0.00f, windowSec));
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterResultExitClick(false, 1.00f, windowSec));
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterResultExitClick(true, -0.01f, windowSec));
        Assert.True(LeapOfFaithProtocolConstants.ShouldHoldAfterResultExitClick(true, 0.00f, windowSec));
        Assert.True(LeapOfFaithProtocolConstants.ShouldHoldAfterResultExitClick(true, 2.25f, windowSec));
        Assert.True(LeapOfFaithProtocolConstants.ShouldHoldAfterResultExitClick(true, windowSec, windowSec));
        Assert.False(LeapOfFaithProtocolConstants.ShouldHoldAfterResultExitClick(true, windowSec + 0.01f, windowSec));
    }

    [Fact]
    public void DS47_ClosedLoopDriver_WalkableLipGuard_NeverWalksAcrossTakeoffPointWithoutJumping()
    {
        // WalkableTakeoffPoint is 0.50y upstream of airborne LipOrigin (174224 35.87s & 220008 7.90s regression guard).
        var edge = new JumpEdge
        {
            FromNodeId = 10,
            ToNodeId = 20,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -2.0f),
            TakeoffPoint = new Vector3(0f, 0f, -0.50f),
            LipOrigin = new Vector3(0f, 0f, 0.0f),
            LandingPoint = new Vector3(0f, 0f, 4.50f),
            HeadingRad = 0f,
            Cost = 1.1f,
            PhysicalSeconds = 0.9f,
            TargetLiftoffSpeed = 6.20f,
            MinLiftoffSpeed = 5.60f,
            MaxLiftoffSpeed = 6.30f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.55f,
            LandMarginBack = 0.20f,
            SafeLateralHalfWidth = 0.55f
        };

        var contract = edge.ToContract(0, 1);
        Assert.Equal(edge.TakeoffPoint, contract.WalkableTakeoffPoint);

        const float dt = 1f / 60f;
        float z = -1.20f;
        float speedZ = 7.20f;
        var state = default(ManeuverDriverState);
        bool sawBrakeOrJump = false;

        for (int i = 0; i < 40; i++)
        {
            var obs = new KinematicObservation(
                new Vector3(0f, 0f, z),
                new Vector2(0f, speedZ),
                0f,
                JumpState.Grounded,
                MovementProfile.Jog,
                dt,
                dt,
                IsLegacyMoveMode: true,
                HasSprintBuff: false,
                HasMoonsporeBuff: false);

            var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref state);
            if (res.Status is ManeuverDriverStatus.BrakingEnvelope or ManeuverDriverStatus.JumpTriggered)
                sawBrakeOrJump = true;

            float dTakeoff = contract.WalkableTakeoffPoint.Z - z;
            float nextStep = speedZ * dt + 0.5f * FfxivPhysicsConstants.GroundAcceleration * dt * dt;
            if (!res.Command.PressJump && dTakeoff <= nextStep + 0.025f)
            {
                Assert.True(
                    res.Command.Speed == SpeedMode.Stand,
                    $"Frame {i}: unsafe non-Stand output ({res.Command.Speed}, status={res.Status}) crossing WalkableTakeoffPoint (z={z:F3}, dTakeoff={dTakeoff:F3}, v={speedZ:F2}).");
            }

            if (res.Command.PressJump || res.Status == ManeuverDriverStatus.AbortedNeedReplan)
                break;

            float targetSpd = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(
                res.Command.Speed, MovementProfile.Jog, hasSprintBuff: false, hasMoonsporeBuff: false);
            float accel = res.Command.Speed == SpeedMode.Walk
                ? FfxivPhysicsConstants.WalkGroundAcceleration
                : FfxivPhysicsConstants.GroundAcceleration;
            if (speedZ < targetSpd)
                speedZ = MathF.Min(targetSpd, speedZ + accel * dt);
            else if (speedZ > targetSpd)
                speedZ = targetSpd;

            z += speedZ * dt;
        }

        Assert.True(sawBrakeOrJump, "Expected fast approach into tight envelope to trigger BrakingEnvelope or JumpTriggered.");
    }

    [Fact]
    public void DS48_ClosedLoopDriver_ShortPillarZeroSpeedStart_NoPrematureAbort()
    {
        // Short pillar rwLen = 0.05y starting from v = 0 at RunwayStart (belahdia 3-1 regression guard).
        var edge = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -0.05f),
            TakeoffPoint = new Vector3(0f, 0f, 0.00f),
            LipOrigin = new Vector3(0f, 0f, 0.00f),
            LandingPoint = new Vector3(0f, 0f, 2.50f),
            HeadingRad = 0f,
            Cost = 0.9f,
            PhysicalSeconds = 0.75f,
            TargetLiftoffSpeed = 2.50f,
            MinLiftoffSpeed = 1.80f,
            MaxLiftoffSpeed = 4.00f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.50f,
            LandMarginBack = 0.50f,
            SafeLateralHalfWidth = 0.50f
        };

        var contract = edge.ToContract(0, 1);
        const float dt = 1f / 60f;
        float z = -0.05f;
        float speedZ = 0.0f;
        var state = default(ManeuverDriverState);
        bool jumped = false;

        for (int i = 0; i < 30; i++)
        {
            var obs = new KinematicObservation(
                new Vector3(0f, 0f, z),
                new Vector2(0f, speedZ),
                0f,
                JumpState.Grounded,
                MovementProfile.Jog,
                dt,
                dt,
                IsLegacyMoveMode: true,
                HasSprintBuff: false,
                HasMoonsporeBuff: false);

            var res = ClosedLoopManeuverDriver.Step(in contract, in obs, ref state);
            Assert.NotEqual(ManeuverDriverStatus.AbortedNeedReplan, res.Status);
            if (res.Command.PressJump || res.Status == ManeuverDriverStatus.JumpTriggered)
            {
                jumped = true;
                break;
            }

            float targetSpd = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(
                res.Command.Speed, MovementProfile.Jog, hasSprintBuff: false, hasMoonsporeBuff: false);
            float accel = res.Command.Speed == SpeedMode.Walk
                ? FfxivPhysicsConstants.WalkGroundAcceleration
                : FfxivPhysicsConstants.GroundAcceleration;
            if (speedZ < targetSpd)
                speedZ = MathF.Min(targetSpd, speedZ + accel * dt);
            else if (speedZ > targetSpd)
                speedZ = targetSpd;

            z += speedZ * dt;
        }

        Assert.True(jumped, "Expected short pillar (rwLen=0.05y) from v=0 to accelerate cleanly and trigger jump without premature abort.");
    }

    [Fact]
    public void DS49_LiveAutoPilot_ApproachUpdraftDeadzone_StandsWithin012y()
    {
        var updraftPos = new Vector3(10.0f, 0.0f, 10.0f);
        var destPos = new Vector3(10.0f, 15.0f, 30.0f);
        var updraftEdge = new JumpEdge
        {
            FromNodeId = 0,
            ToNodeId = 1,
            Kind = JumpEdgeKind.Updraft,
            Speed = SpeedMode.Stand,
            RunwayStart = updraftPos,
            TakeoffPoint = updraftPos,
            LipOrigin = updraftPos,
            LandingPoint = destPos,
            HeadingRad = 0f,
            Cost = 2.0f,
            PhysicalSeconds = 2.0f,
            FlightTimeNom = 2.0f,
            LandMarginFront = 1.0f,
            LandMarginBack = 1.0f,
            SafeLateralHalfWidth = 1.0f
        };

        var route = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment { Kind = RouteSegmentKind.Updraft, Maneuver = updraftEdge, EstimatedSeconds = 2.0f }
            ]
        };

        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 1098u, "Sylphstep", "1-2", true, 0.1f, MovementProfile.Jog,
            true, false, 10.0f, 0, 0, 0, 1, 50, 50, 2.0f, 0, 0,
            Vector3.Zero, destPos, true, false, 0f,
            route, [], [], [], null, "DS49");

        static LivePlayerSnapshot MakePlayer(float t, Vector3 pos) => new(
            t, pos, 0f, Vector3.Zero, 0f, false, false,
            HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded);

        var ap = new LiveAutoPilotController();
        ap.StartContinuous();

        // Inside deadzone (dXZ = 0.094y <= 0.12f)
        var outInside = ap.Tick(course, MakePlayer(10.0f, new Vector3(10.08f, 0f, 10.05f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.ApproachUpdraft, outInside.SubState);
        Assert.Equal(SpeedMode.Stand, outInside.DesiredSpeed);
        Assert.Equal(Vector2.Zero, outInside.DesiredDirXZ);

        // Exact boundary (dXZ = 0.12f)
        var outBoundary = ap.Tick(course, MakePlayer(10.02f, new Vector3(10.12f, 0f, 10.00f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.ApproachUpdraft, outBoundary.SubState);
        Assert.Equal(SpeedMode.Stand, outBoundary.DesiredSpeed);
        Assert.Equal(Vector2.Zero, outBoundary.DesiredDirXZ);

        // Hysteresis v0.3.0.0: enter Stand at <= 0.45y, stay Stand up to 0.80y, resume approach > 0.80y
        var outHoldHysteresis = ap.Tick(course, MakePlayer(10.04f, new Vector3(10.50f, 0f, 10.00f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.ApproachUpdraft, outHoldHysteresis.SubState);
        Assert.Equal(SpeedMode.Stand, outHoldHysteresis.DesiredSpeed);

        var outOutside = ap.Tick(course, MakePlayer(10.06f, new Vector3(10.95f, 0f, 10.00f)), 1f / 60f);
        Assert.Equal(AutoPilotSubState.ApproachUpdraft, outOutside.SubState);
        Assert.NotEqual(SpeedMode.Stand, outOutside.DesiredSpeed);
        Assert.True(outOutside.DesiredDirXZ.X < -0.9f);
    }

    [Fact]
    public void DS50_UncollectedTrophyExcludedFromPoiReplan_And_UTurnApexBlocksWaypointSkip()
    {
        // Part 1: LiveCourseController.FindNearestDiscoveredPoiIndex must never return an uncollected trophy as fromPoi.
        string repoRoot = FindRepoRoot();
        string cachePath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (File.Exists(cachePath))
        {
            var repo = RuntimeCacheRepository.LoadFromArchive(cachePath);
            var table = repo.GetTable(899u, "1-3", MovementProfile.Jog);
            Assert.NotNull(table);
            Assert.NotEmpty(table!.Slots);

            // Pick a slot well away from StartPosition so POI 0 doesn't mask it
            int farSlotIdx = -1;
            for (int i = 0; i < table.Slots.Count; i++)
            {
                var s = table.Slots[i];
                if (s.IsReachable && Vector3.Distance(s.PositionVec, table.StartVec) > 10.0f)
                {
                    farSlotIdx = i;
                    break;
                }
            }
            Assert.True(farSlotIdx >= 0, "Expected at least one reachable trophy slot > 10y from start in nym 1-3.");
            Vector3 slotPos = table.Slots[farSlotIdx].PositionVec;

            var ctrl = new LiveCourseController(repo);
            ctrl.EnterTerritory(899u, 0f);
            // Spawn all slots so MatchVariant resolves deterministically to nym 1-3
            var objs = new List<LiveObjectSnapshot>(table.Slots.Count);
            for (int i = 0; i < table.Slots.Count; i++)
                objs.Add(new LiveObjectSnapshot(0x40005000u + (uint)i, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, table.Slots[i].PositionVec));
            ctrl.SyncVisibleObjects(objs, 1.0f);

            // Place player directly on the uncollected far trophy
            ctrl.UpdatePlayer(new LivePlayerSnapshot(
                1.5f, slotPos, 0f, Vector3.Zero, 0f, false, false,
                HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded));

            var findPoiMethod = typeof(LiveCourseController).GetMethod(
                "FindNearestDiscoveredPoiIndex",
                BindingFlags.Instance | BindingFlags.NonPublic);
            Assert.NotNull(findPoiMethod);

            int poiWhileUncollected = (int)findPoiMethod!.Invoke(ctrl, [4.2f, 1.15f])!;
            Assert.NotEqual(farSlotIdx + 1, poiWhileUncollected);
            Assert.Equal(-1, poiWhileUncollected);

            // After dwell marks the trophy collected, it must become eligible as fromPoi (slotIndex + 1)
            for (int tick = 1; tick <= 5; tick++)
            {
                ctrl.UpdatePlayer(new LivePlayerSnapshot(
                    1.5f + tick * 0.15f, slotPos, 0f, Vector3.Zero, 0f, false, false,
                    HasJog: true, HasSprint: false, HasMoonspore: false, 0f, false, false, JumpState.Grounded));
            }
            int poiAfterCollected = (int)findPoiMethod.Invoke(ctrl, [4.2f, 1.15f])!;
            Assert.Equal(farSlotIdx + 1, poiAfterCollected);
        }

        // Part 2: LiveAutoPilotController.FindBestWaypointIndex must not skip across a U-turn apex onto the return leg.
        var findWpMethod = typeof(LiveAutoPilotController).GetMethod(
            "FindBestWaypointIndex",
            BindingFlags.Static | BindingFlags.NonPublic);
        Assert.NotNull(findWpMethod);

        var uturnSeg = new RouteSegment
        {
            Kind = RouteSegmentKind.Walk,
            Waypoints =
            [
                new Vector3(0.0f, 0f, 0.0f),
                new Vector3(0.0f, 0f, 2.0f),
                new Vector3(0.25f, 0f, 4.0f), // U-turn apex (index 2)
                new Vector3(0.50f, 0f, 2.0f), // return leg (index 3)
                new Vector3(0.50f, 0f, 0.0f)  // return leg (index 4)
            ],
            EstimatedSeconds = 1.2f
        };

        // Player sits closer in 3D to return-leg wp[3] (0.50,0,2.0) than outbound wp[1] (0.0,0,2.0),
        // yet is within 1.60y XZ of outbound waypoints 0..2.
        int bestWp = (int)findWpMethod!.Invoke(null, [uturnSeg, new Vector3(0.40f, 0f, 2.0f), 1.35f, null, null])!;
        Assert.InRange(bestWp, 0, 2);
    }

    [Fact]
    public void DS51_RouteSolver_CanWalkStraightSafe_RejectsSharpBoulderStep_AcceptsSmoothRamp()
    {
        // 1. Sharp +0.36y vertical boulder step (174224 74s regression guard) must be rejected.
        var stepTris = new List<CollisionTriangle>();
        AddBox(stepTris, new(-3f, -1f, -2f), new(3f, 0.00f, 2.0f), "LowFloor");
        AddBox(stepTris, new(-3f, -1f, 2.0f), new(3f, 0.36f, 6.0f), "BoulderStep");

        var stepScene = new CourseScene
        {
            Name = "DS51_SharpStep",
            TerritoryId = 899,
            VariantCode = "ds51a",
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 0.36f, 5f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-6f, -3f, -4f),
            ActiveBoundsMax = new Vector3(6f, 4f, 8f),
            Collision = new CollisionMesh(stepTris)
        };
        var stepGraph = SurfaceGraphBuilder.Build(stepScene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        Assert.False(RouteSolver.CanWalkStraightSafe(
            new Vector3(0f, 0.00f, 0.0f),
            new Vector3(0f, 0.36f, 4.0f),
            stepScene.Collision,
            stepGraph,
            avoidGoal: null));

        // 2. Smooth ramp rising +0.36y over 3.0y (slope 0.12) must be accepted.
        var rampTris = new List<CollisionTriangle>();
        AddBox(rampTris, new(-3f, -1f, -2f), new(3f, 0.00f, 2.0f), "RampLow");
        var r0 = new Vector3(-3f, 0.00f, 2.0f);
        var r1 = new Vector3(3f, 0.00f, 2.0f);
        var r2 = new Vector3(3f, 0.36f, 5.0f);
        var r3 = new Vector3(-3f, 0.36f, 5.0f);
        rampTris.Add(new CollisionTriangle(r0, r2, r1, ColliderMaterialFlags.None, "SmoothRamp"));
        rampTris.Add(new CollisionTriangle(r0, r3, r2, ColliderMaterialFlags.None, "SmoothRamp"));
        AddBox(rampTris, new(-3f, -1f, 5.0f), new(3f, 0.36f, 8.0f), "RampHigh");

        var rampScene = new CourseScene
        {
            Name = "DS51_SmoothRamp",
            TerritoryId = 899,
            VariantCode = "ds51b",
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 0.36f, 7f), new Vector3(0.8f, 1f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-6f, -3f, -4f),
            ActiveBoundsMax = new Vector3(6f, 4f, 10f),
            Collision = new CollisionMesh(rampTris)
        };
        var rampGraph = SurfaceGraphBuilder.Build(rampScene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        Assert.True(RouteSolver.CanWalkStraightSafe(
            new Vector3(0f, 0.00f, 0.0f),
            new Vector3(0f, 0.36f, 6.0f),
            rampScene.Collision,
            rampGraph,
            avoidGoal: null));
    }

    [Fact]
    public void DS52_ClosedLoopDriver_ZeroSpeedNoDeadlockAtTakeoff_AndWalkShortRunwayNoOscillationAbort()
    {
        // (a) Short pillar (rwLen = 0.05y) with explicit WalkableTakeoffPoint at vParallel = 0.00 must NOT deadlock
        //     in holdWalk / InBrakingLatch returning Stand forever (174224 28.6s & 220008 33.7s regression guard).
        var shortEdge = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -0.05f),
            TakeoffPoint = new Vector3(0f, 0f, 0.00f),
            LipOrigin = new Vector3(0f, 0f, 0.00f),
            LandingPoint = new Vector3(0f, 0f, 2.50f),
            HeadingRad = 0f,
            Cost = 0.9f,
            PhysicalSeconds = 0.75f,
            TargetLiftoffSpeed = 2.50f,
            MinLiftoffSpeed = 1.80f,
            MaxLiftoffSpeed = 4.00f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.50f,
            LandMarginBack = 0.50f,
            SafeLateralHalfWidth = 0.50f
        };
        var shortContract = shortEdge.ToContract(0, 1);
        const float dt = 1f / 60f;
        float zA = -0.03f;
        float vA = 0.0f;
        var stateA = new ManeuverDriverState { InBrakingLatch = true, ApproachAlignedLatch = true };
        bool jumpedA = false;
        int standFramesA = 0;

        for (int i = 0; i < 30; i++)
        {
            var obs = new KinematicObservation(
                new Vector3(0f, 0f, zA),
                new Vector2(0f, vA),
                0f,
                JumpState.Grounded,
                MovementProfile.Jog,
                dt,
                dt,
                IsLegacyMoveMode: true,
                HasSprintBuff: false,
                HasMoonsporeBuff: false);
            var res = ClosedLoopManeuverDriver.Step(in shortContract, in obs, ref stateA);
            Assert.NotEqual(ManeuverDriverStatus.AbortedNeedReplan, res.Status);
            if (res.Command.PressJump || res.Status == ManeuverDriverStatus.JumpTriggered)
            {
                jumpedA = true;
                break;
            }
            if (res.Command.Speed == SpeedMode.Stand)
                standFramesA++;
            float targetSpd = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(res.Command.Speed, MovementProfile.Jog, false, false);
            float accel = res.Command.Speed == SpeedMode.Walk ? FfxivPhysicsConstants.WalkGroundAcceleration : FfxivPhysicsConstants.GroundAcceleration;
            vA = vA < targetSpd ? MathF.Min(targetSpd, vA + accel * dt) : targetSpd;
            zA += vA * dt;
        }
        Assert.True(jumpedA, $"Expected short pillar at v=0 near WalkableTakeoffPoint to recover to JumpTriggered (standFrames={standFramesA}, z={zA:F3}, v={vA:F2}).");
        Assert.Equal(0, standFramesA);

        // (b) Mode == SpeedMode.Walk, rwLen = 0, v = [0.69, 1.00, 1.82] starting 0.16y upstream walks smoothly to
        //     TakeoffPoint, stops at most once, and fires JumpTriggered without BrakeOscillationCount >= 3 abort (T1098 66.4s).
        var walkEdge = new JumpEdge
        {
            FromNodeId = 3,
            ToNodeId = 4,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Walk,
            RunwayStart = new Vector3(0f, 0f, 0.00f),
            TakeoffPoint = new Vector3(0f, 0f, 0.00f),
            LipOrigin = new Vector3(0f, 0f, 0.00f),
            LandingPoint = new Vector3(0f, 0f, 0.70f),
            HeadingRad = 0f,
            Cost = 0.8f,
            PhysicalSeconds = 0.75f,
            TargetLiftoffSpeed = 1.00f,
            MinLiftoffSpeed = 0.69f,
            MaxLiftoffSpeed = 1.82f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.35f,
            LandMarginBack = 0.35f,
            SafeLateralHalfWidth = 0.45f
        };
        var walkContract = walkEdge.ToContract(0, 2);
        float zB = -0.16f;
        float vB = 0.0f;
        var stateB = default(ManeuverDriverState);
        bool jumpedB = false;
        int stopTransitionsB = 0;
        bool prevStandB = false;

        for (int i = 0; i < 60; i++)
        {
            var obs = new KinematicObservation(
                new Vector3(0f, 0f, zB),
                new Vector2(0f, vB),
                0f,
                JumpState.Grounded,
                MovementProfile.Jog,
                dt,
                dt,
                IsLegacyMoveMode: true,
                HasSprintBuff: false,
                HasMoonsporeBuff: false);
            var res = ClosedLoopManeuverDriver.Step(in walkContract, in obs, ref stateB);
            Assert.NotEqual(ManeuverDriverStatus.AbortedNeedReplan, res.Status);
            if (res.Command.PressJump || res.Status == ManeuverDriverStatus.JumpTriggered)
            {
                jumpedB = true;
                break;
            }
            bool isStand = res.Command.Speed == SpeedMode.Stand;
            if (isStand && !prevStandB)
                stopTransitionsB++;
            prevStandB = isStand;

            float targetSpd = ClosedLoopManeuverDriver.ResolveEffectiveClientSpeed(res.Command.Speed, MovementProfile.Jog, false, false);
            vB = vB < targetSpd ? MathF.Min(targetSpd, vB + FfxivPhysicsConstants.WalkGroundAcceleration * dt) : targetSpd;
            zB += vB * dt;
        }

        Assert.True(jumpedB, $"Expected Walk short-runway jump from -0.16y to fire JumpTriggered (stops={stopTransitionsB}, osc={stateB.BrakeOscillationCount}, z={zB:F3}, v={vB:F2}).");
        Assert.True(stateB.BrakeOscillationCount < 3, $"Expected BrakeOscillationCount < 3, got {stateB.BrakeOscillationCount}.");
        Assert.True(stopTransitionsB <= 1, $"Expected at most 1 stop before Walk takeoff, got {stopTransitionsB}.");
    }

    [Fact]
    public void DS53_LateralAlignClampedToRunway_MoonsporeDropOffNoUnsafeWalkBrake_AndLongRampChordHeightCheck()
    {
        // (a) Short pillar (rwLen=0.20y, tkLip=0.45y, explicit WalkableTakeoffPoint):
        //     InLateralAlignLatch must aim inside [ApproachAnchor, WalkableTakeoffPoint], NOT backward behind ApproachAnchor.
        var alignEdge = new JumpEdge
        {
            FromNodeId = 1,
            ToNodeId = 2,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -0.65f),
            TakeoffPoint = new Vector3(0f, 0f, -0.45f),
            LipOrigin = new Vector3(0f, 0f, 0.00f),
            LandingPoint = new Vector3(0f, 0f, 4.00f),
            HeadingRad = 0f,
            Cost = 1.0f,
            PhysicalSeconds = 0.85f,
            TargetLiftoffSpeed = 6.20f,
            MinLiftoffSpeed = 5.40f,
            MaxLiftoffSpeed = 7.00f,
            FlightTimeNom = 0.693f,
            LandMarginFront = 0.50f,
            LandMarginBack = 0.50f,
            SafeLateralHalfWidth = 0.25f
        };
        var alignContract = alignEdge.ToContract(0, 1);
        var alignState = new ManeuverDriverState { ApproachAlignedLatch = true };
        // Player at z=-0.65 (at ApproachAnchor), laterally offset x=0.28 (> lateralGate=0.1875)
        var alignObs = new KinematicObservation(
            new Vector3(0.28f, 0f, -0.65f),
            new Vector2(0f, 0f),
            0f,
            JumpState.Grounded,
            MovementProfile.Jog,
            1f / 60f,
            1f / 60f,
            IsLegacyMoveMode: true,
            HasSprintBuff: false,
            HasMoonsporeBuff: false);
        var alignRes = ClosedLoopManeuverDriver.Step(in alignContract, in alignObs, ref alignState);
        Assert.True(alignState.InLateralAlignLatch, "Expected lateral align latch to engage when offset past lateralGate.");
        Assert.Equal(ManeuverDriverStatus.Approaching, alignRes.Status);
        // Must steer forward (+Z >= 0) or strictly lateral into [ApproachAnchor, WalkableTakeoffPoint], NEVER backward (-Z)!
        Assert.True(alignRes.Command.DesiredDirXZ.Y >= -0.01f,
            $"Expected lateral align target inside [ApproachAnchor, WalkableTakeoffPoint] (dirZ >= 0), got dir={alignRes.Command.DesiredDirXZ}.");

        // (b) DropOff (vMin=6.89, vMax=7.20) under Moonspore (11.90 y/s) must NOT slam SpeedMode.Walk (2.88) at dLip <= 0.35f.
        var dropEdge = new JumpEdge
        {
            FromNodeId = 3,
            ToNodeId = 4,
            Kind = JumpEdgeKind.DropOff,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(0f, 0f, -2.0f),
            TakeoffPoint = new Vector3(0f, 0f, 0.0f),
            LipOrigin = new Vector3(0f, 0f, 0.0f),
            LandingPoint = new Vector3(0f, -4.0f, 5.5f),
            HeadingRad = 0f,
            Cost = 0.9f,
            PhysicalSeconds = 0.7f,
            TargetLiftoffSpeed = 7.05f,
            MinLiftoffSpeed = 6.89f,
            MaxLiftoffSpeed = 7.20f,
            FlightTimeNom = 0.78f,
            LandMarginFront = 0.45f,
            LandMarginBack = 0.45f,
            SafeLateralHalfWidth = 0.50f
        };
        var dropContract = dropEdge.ToContract(0, 2);
        var dropState = default(ManeuverDriverState);
        var moonObs = new KinematicObservation(
            new Vector3(0f, 0f, -0.30f), // dLip = 0.30f <= 0.35f
            new Vector2(0f, 11.90f),
            0f,
            JumpState.Grounded,
            MovementProfile.Jog,
            1f / 60f,
            1f / 60f,
            IsLegacyMoveMode: true,
            HasSprintBuff: false,
            HasMoonsporeBuff: true);
        var dropRes = ClosedLoopManeuverDriver.Step(in dropContract, in moonObs, ref dropState);
        Assert.NotEqual(SpeedMode.Walk, dropRes.Command.Speed);

        // (c) TryEvaluateWalkSegment on a long 13.0y, +6.0y smoothed ramp must NOT fire false Walk height mismatch replan
        //     when walking mid-chord (belahdia 3-1 S8 regression guard).
        var rampRoute = new PlannedRoute
        {
            GoalReachable = true,
            Segments =
            [
                new RouteSegment
                {
                    Kind = RouteSegmentKind.Walk,
                    Waypoints = [new Vector3(0f, 0.0f, 0.0f), new Vector3(0f, 6.0f, 13.0f), new Vector3(0f, 6.0f, 15.0f)],
                    EstimatedSeconds = 2.1f
                }
            ]
        };
        var course = new LiveCourseStateSnapshot(
            LiveCoursePhase.Active, 792u, "Belahdia", "3-1", true, 0.1f, MovementProfile.Jog,
            true, false, 1.0f, 0, 0, 0, 1, 50, 50, 2.1f, 0, 0,
            new Vector3(0f, 0f, 0f), new Vector3(0f, 6f, 15f), true, false, 0f,
            rampRoute, [], [], [], null, "DS53");
        var ap = new LiveAutoPilotController();
        ap.StartContinuous();
        // Tick 1 at start (advances _autoWpIdx from 0 -> 1 because player is at wp[0])
        var o1 = ap.Tick(course, new LivePlayerSnapshot(1.00f, new Vector3(0f, 0.0f, 0.0f), 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded), 1f / 60f);
        Assert.False(o1.RequestReplan);
        Assert.Equal(1, o1.ActiveWaypointIndex);
        // Tick 2 halfway up the 13y, +6y ramp (player Y = 3.0y, dY to wp[1] = 3.0y > maxAllowedDy, but chord expectedY = 3.0y -> effectiveDy = 0.0y!)
        var o2 = ap.Tick(course, new LivePlayerSnapshot(1.02f, new Vector3(0f, 3.0f, 6.5f), 0f, new Vector3(0f, 0f, 6.5f), 6.5f, false, false, true, false, false, 0f, false, false, JumpState.Grounded), 1f / 60f);
        Assert.False(o2.RequestReplan, $"Expected no false Walk height mismatch on mid-chord ramp (status='{o2.StatusText}').");
    }
}
