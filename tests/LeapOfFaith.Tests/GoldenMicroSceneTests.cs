using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Extractor;
using Xunit;

namespace LeapOfFaith.Tests;

[Trait("Category", "GoldenMicroScene")]
public sealed class GoldenMicroSceneTests
{
    private const string SqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";

    private static CourseScene? TryLoadRealScene(LeapMapKind mapKind, string mapKey, string variantCode)
    {
        if (Directory.Exists(SqPackPath))
            return new SqPackCourseExtractor(SqPackPath).Extract(mapKind, variantCode);

        string? scenesDir = ScenePoolLoader.TryFindScenesDirectory();
        if (!string.IsNullOrEmpty(scenesDir))
            return ScenePoolLoader.LoadVariantScene(scenesDir, mapKey, variantCode);

        return null;
    }

    private static List<List<JumpEdge>> CreateEmptyAdj(SurfaceGraph graph)
    {
        var adj = new List<List<JumpEdge>>(graph.Nodes.Count);
        for (int i = 0; i < graph.Nodes.Count; i++)
            adj.Add([]);
        return adj;
    }

    private static int FindPlatformNear(SurfaceGraph graph, Vector3 pos, float radiusXZ = 1.5f, float deltaY = 1.5f)
    {
        int nodeId = graph.FindNearestNode(pos, maxRadiusXZ: radiusXZ, maxDeltaY: deltaY);
        Assert.True(nodeId >= 0, $"Expected walkable node near {pos}.");
        int pid = graph.Nodes[nodeId].PlatformId;
        Assert.True(pid >= 0, $"Expected valid platform ID for node {nodeId} near {pos}.");
        return pid;
    }

    private static RecordedFrame? FindFirstTouchdownFrame(IReadOnlyList<RecordedFrame> frames)
    {
        bool airborne = false;
        for (int i = 0; i < frames.Count; i++)
        {
            var f = frames[i];
            if (f.State is JumpState.Ascending or JumpState.Falling)
                airborne = true;
            else if (airborne && f.State is JumpState.Landing or JumpState.Grounded)
                return f;
        }
        return null;
    }

    [Fact]
    public void GM02_Nym22_Case2_BaselineTopology_P288_P384_P400_Exists()
    {
        var scene = TryLoadRealScene(LeapMapKind.Nym, "nym", "2-2");
        if (scene == null)
            return;
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));

        int p288 = FindPlatformNear(graph, new Vector3(78.95f, 149.70f, 136.78f), radiusXZ: 2.0f, deltaY: 2.0f);
        int p384 = FindPlatformNear(graph, new Vector3(82.69f, 150.71f, 137.15f), radiusXZ: 2.0f, deltaY: 2.0f);

        var adj = CreateEmptyAdj(graph);
        var opts = new JumpPlannerOptions(Profile: MovementProfile.Jog);
        BallisticJumpPlanner.ExpandFromPlatform(scene, graph, adj, p288, sim, opts);

        var edges = graph.PlatformNodes[p288]
            .SelectMany(nid => adj[nid])
            .Where(e => graph.Nodes[e.ToNodeId].PlatformId == p384 && e.Speed != SpeedMode.Sprint)
            .OrderBy(e => e.Cost)
            .ToList();

        Assert.NotEmpty(edges);
        Assert.True(edges[0].Cost <= 1.65f, $"Case 2 regression: expected p288->p384 cost <= 1.65s, got {edges[0].Cost:F2}s (pFail={edges[0].FailureProbability:F4}).");

        int p400 = FindPlatformNear(graph, new Vector3(84.80f, 152.30f, 137.40f), radiusXZ: 2.2f, deltaY: 2.0f);
        Assert.NotEqual(p384, p400);
        BallisticJumpPlanner.ExpandFromPlatform(scene, graph, adj, p384, sim, opts);

        // Anchor the micro goal on the real p400 deck. The old fixed marker (85.20, 152.30, 137.80) sat ~1.5y off
        // the p400 slab (X 83.25..84.17, Z 135.60..136.76), so no p400 node fell inside it and the solver only saw
        // the real nym 2-2 Goal-zone nodes (flagged IsGoalZone by the full-scene graph), which are unreachable
        // through this 2-platform adjacency.
        var p400Nodes = graph.PlatformNodes[p400];
        Vector3 p400Center = p400Nodes.Select(i => graph.Nodes[i].Position).Aggregate(Vector3.Zero, (a, b) => a + b) / p400Nodes.Count;
        var microChainScene = new CourseScene
        {
            Name = scene.Name,
            TerritoryId = scene.TerritoryId,
            VariantCode = scene.VariantCode,
            StartPosition = new Vector3(78.60f, 149.10f, 135.80f),
            Goal = new CourseMarker(999, "Case2Top", p400Center, new Vector3(0.6f, 1.0f, 0.6f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = scene.ActiveBoundsMin,
            ActiveBoundsMax = scene.ActiveBoundsMax,
            Collision = scene.Collision
        };
        var chainRoute = RouteSolver.Solve(microChainScene, graph, adj, MovementProfile.Jog);
        Assert.True(chainRoute.GoalReachable, "Expected continuous route across p288 -> p384 -> p400.");
        var jumps = chainRoute.Segments.Where(s => s.Kind == RouteSegmentKind.Jump && s.Maneuver != null).Select(s => s.Maneuver!).ToList();
        Assert.Equal(2, jumps.Count);
        Assert.Equal(p288, graph.Nodes[jumps[0].FromNodeId].PlatformId);
        Assert.Equal(p384, graph.Nodes[jumps[0].ToNodeId].PlatformId);
        Assert.Equal(p384, graph.Nodes[jumps[1].FromNodeId].PlatformId);
        Assert.Equal(p400, graph.Nodes[jumps[1].ToNodeId].PlatformId);

        // Zigzag suppression check. p400 lies ~90 deg to the side of the p288 -> p384 approach axis, so every real
        // chain turns ~90+ deg; a fixed "< 85 deg between jump headings" bound is only satisfiable by chains that hide
        // a backwards walk on p384 between the jumps (e.g. land heading east, walk 0.6y west, jump ESE), which is a
        // worse zigzag. Instead measure the full heading change along jump1 -> (walk leg) -> jump2 for every feasible
        // chain and require the solver to pick (near) the geometric minimum, and never a sharper chain than the
        // raw-cost-cheapest one (which uses the 0.84s Jog -174 deg reversal edge).
        var j1Edges = graph.PlatformNodes[p288]
            .SelectMany(nid => adj[nid])
            .Where(e => graph.Nodes[e.ToNodeId].PlatformId == p384 &&
                        e.Speed != SpeedMode.Sprint &&
                        e.FailureProbability <= ContinuousJumpRiskModel.AutoPilotMaxFailureProb &&
                        e.Cost <= 10.0f)
            .ToList();
        var j2Edges = graph.PlatformNodes[p384]
            .SelectMany(nid => adj[nid])
            .Where(e => graph.Nodes[e.ToNodeId].PlatformId == p400 &&
                        e.Speed != SpeedMode.Sprint &&
                        e.FailureProbability <= ContinuousJumpRiskModel.AutoPilotMaxFailureProb &&
                        e.Cost <= 10.0f)
            .ToList();
        Assert.NotEmpty(j1Edges);
        Assert.NotEmpty(j2Edges);
        float jogCruise = CharacterPhysicsSimulator.GetBaseCruiseSpeed(MovementProfile.Jog);
        float minPathTurn = float.PositiveInfinity;
        float rawCheapestCost = float.PositiveInfinity;
        float rawCheapestPathTurn = 0f;
        foreach (var a in j1Edges)
        {
            foreach (var b in j2Edges)
            {
                float pathTurn = ComputeChainHeadingChangeDeg(a, b, out float walkLen);
                minPathTurn = MathF.Min(minPathTurn, pathTurn);
                float rawCost = a.Cost + b.Cost + walkLen / jogCruise;
                if (rawCost < rawCheapestCost)
                {
                    rawCheapestCost = rawCost;
                    rawCheapestPathTurn = pathTurn;
                }
            }
        }

        float chosenPathTurn = ComputeChainHeadingChangeDeg(jumps[0], jumps[1], out _);
        float jumpTurnDeg = HeadingDeltaDeg(jumps[0].HeadingRad, jumps[1].HeadingRad);
        Assert.True(chosenPathTurn <= minPathTurn + 12.0f,
            $"Case 2 zigzag regression: chosen chain heading change {chosenPathTurn:F1} deg (jump-to-jump {jumpTurnDeg:F1} deg) exceeds geometric minimum {minPathTurn:F1} deg + 12.");
        Assert.True(chosenPathTurn <= rawCheapestPathTurn + 0.5f,
            $"Case 2 zigzag regression: chosen chain ({chosenPathTurn:F1} deg) is sharper than the raw-cost-cheapest chain ({rawCheapestPathTurn:F1} deg).");
        Assert.True(jumpTurnDeg < 105.0f, $"Case 2 zigzag regression: p288->p384->p400 jump turn angle was {jumpTurnDeg:F1} deg (expected < 105 deg).");
    }

    private static float HeadingDeltaDeg(float headingA, float headingB)
    {
        Vector2 a = new(MathF.Sin(headingA), MathF.Cos(headingA));
        Vector2 b = new(MathF.Sin(headingB), MathF.Cos(headingB));
        return AngleDeg(a, b);
    }

    private static float AngleDeg(Vector2 a, Vector2 b) =>
        MathF.Acos(Math.Clamp(Vector2.Dot(Vector2.Normalize(a), Vector2.Normalize(b)), -1f, 1f)) * (180f / MathF.PI);

    /// <summary>
    /// Total XZ heading change along jump1 -> walk(landing -> next runway start) -> jump2. Walk legs shorter than
    /// 0.30y are treated as a direct jump-to-jump transition.
    /// </summary>
    private static float ComputeChainHeadingChangeDeg(JumpEdge first, JumpEdge second, out float walkLenXZ)
    {
        Vector2 d1 = new(MathF.Sin(first.HeadingRad), MathF.Cos(first.HeadingRad));
        Vector2 d2 = new(MathF.Sin(second.HeadingRad), MathF.Cos(second.HeadingRad));
        Vector2 walk = new(second.RunwayStart.X - first.LandingPoint.X, second.RunwayStart.Z - first.LandingPoint.Z);
        walkLenXZ = walk.Length();
        if (walkLenXZ <= 0.30f)
            return AngleDeg(d1, d2);
        return AngleDeg(d1, walk) + AngleDeg(walk, d2);
    }

    [Fact]
    public void GM03_Belahdia31_SpiralTower_139To145_BuildsValidJogOrWalkEdge()
    {
        var scene = TryLoadRealScene(LeapMapKind.Belahdia, "belahdia", "3-1");
        if (scene == null)
            return;
        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));

        int p139 = FindPlatformNear(graph, new Vector3(4.80f, -53.18f, -70.50f), radiusXZ: 1.5f, deltaY: 1.0f);
        int p145 = FindPlatformNear(graph, new Vector3(5.10f, -51.43f, -69.60f), radiusXZ: 1.5f, deltaY: 1.0f);
        Assert.NotEqual(p139, p145);

        var adj = CreateEmptyAdj(graph);
        var opts = new JumpPlannerOptions(Profile: MovementProfile.Jog);
        BallisticJumpPlanner.ExpandFromPlatform(scene, graph, adj, p139, sim, opts);

        var validEdges = graph.PlatformNodes[p139]
            .SelectMany(nid => adj[nid])
            .Where(e => graph.Nodes[e.ToNodeId].PlatformId == p145 && e.Speed != SpeedMode.Sprint)
            .ToList();

        Assert.NotEmpty(validEdges);
    }

    [Fact]
    public void GM06_ContinuousJumpRiskModel_WindowAndCostProperties()
    {
        Assert.InRange(ContinuousJumpRiskModel.NormalCdf(0f), 0.499f, 0.501f);
        Assert.InRange(ContinuousJumpRiskModel.NormalCdf(3f), 0.998f, 0.9999f);
        Assert.InRange(ContinuousJumpRiskModel.NormalCdf(-3f), 0.0001f, 0.002f);

        // Wide slab partial ramp should have tiny failure probability (< 1%)
        var (wideFail, wideAuto, wideGuide) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            SpeedMode.Jog, 4.1f, 0.08f, 0.67f,
            marginFront: 0.55f, marginBack: 0.55f, marginLat: 0.55f,
            physicalSeconds: 0.84f, supportsRolling: false, isDropOff: false);
        Assert.True(wideFail < 0.01f, $"Expected wide slab P_fail < 0.01, got {wideFail:F5}");
        Assert.True(wideAuto < 1.35f, $"Expected wide slab AutoCost < 1.35s, got {wideAuto:F2}s");

        // Narrow pillar partial ramp should have higher risk and AutoCost >= GuideCost
        var (narrowFail, narrowAuto, narrowGuide) = ContinuousJumpRiskModel.EvaluateExpectedCosts(
            SpeedMode.Jog, 4.1f, 0.08f, 0.67f,
            marginFront: 0.14f, marginBack: 0.14f, marginLat: 0.18f,
            physicalSeconds: 0.84f, supportsRolling: false, isDropOff: false);
        Assert.True(narrowFail > wideFail * 10f);
        Assert.True(narrowAuto > narrowGuide);
        Assert.True(wideGuide > 0f);

        // Verify analytical window selects Walk for short gap and Jog for mid-velocity gap
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(2f, 0f, 0f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "Start", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 1.0f), new(2f, 0f, 2.2f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "ShortTarget", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, 2.5f), new(2f, 0f, 4.1f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "MidTarget", tris);
        var scene = new CourseScene
        {
            Name = "RiskModelSynth",
            TerritoryId = 0,
            VariantCode = "rm",
            StartPosition = new Vector3(0f, 0f, -0.5f),
            Goal = new CourseMarker(1, "G", new Vector3(0f, 0f, 3.2f), new Vector3(1f, 1f, 1f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-3f, -2f, -3f),
            ActiveBoundsMax = new Vector3(3f, 2f, 5f),
            Collision = new CollisionMesh(tris)
        };
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(UseRealistic758Clearance: true));
        int pidShort = FindPlatformNear(graph, new Vector3(0f, 0f, 1.6f), 1.5f, 1.0f);
        int pidMid = FindPlatformNear(graph, new Vector3(0f, 0f, 3.3f), 1.5f, 1.0f);

        var envShort = ContinuousJumpRiskModel.SolveInverseBallisticWindow(
            scene.Collision, graph, new Vector3(0f, 0f, 0f), Vector2.UnitY, new Vector3(0f, 0f, 1.6f), pidShort, MovementProfile.Jog);
        Assert.True(envShort.IsValid);
        Assert.Equal(SpeedMode.Walk, envShort.SelectedMode);
        Assert.True(envShort.StartupAdvance > 0f && envShort.RequiredRunwayLen >= 0f);

        var envMid = ContinuousJumpRiskModel.SolveInverseBallisticWindow(
            scene.Collision, graph, new Vector3(0f, 0f, 0f), Vector2.UnitY, new Vector3(0f, 0f, 3.3f), pidMid, MovementProfile.Jog);
        Assert.True(envMid.IsValid);
        Assert.Equal(SpeedMode.Jog, envMid.SelectedMode);
        Assert.True(envMid.TargetLiftoffSpeed > FfxivPhysicsConstants.JogWalkSpeed);
    }

    [Fact]
    public void GM07_RuntimeCachePack_V3_PreservesContractMetadata()
    {
        var edge = new JumpEdge
        {
            FromNodeId = 10,
            ToNodeId = 22,
            Kind = JumpEdgeKind.Jump,
            Speed = SpeedMode.Jog,
            RunwayStart = new Vector3(1f, 2f, 3f),
            TakeoffPoint = new Vector3(1.5f, 2f, 3.2f),
            LandingPoint = new Vector3(4.2f, 2.2f, 3.9f),
            HeadingRad = 1.25f,
            Cost = 1.42f,
            GuideCost = 1.31f,
            FailureProbability = 0.0042f,
            TargetLiftoffSpeed = 4.08f,
            MinLiftoffSpeed = 3.65f,
            MaxLiftoffSpeed = 4.52f,
            FlightTimeNom = 0.673f,
            LandMarginFront = 0.44f,
            LandMarginBack = 0.51f,
            SafeLateralHalfWidth = 0.48f,
            LipOrigin = new Vector3(1.75f, 2.01f, 3.26f),
            PhysicalSeconds = 0.84f,
            SupportsRolling = false,
            RequiresPrecisionAlign = true
        };
        var table = new MacroPoiTable
        {
            Name = "ContractV3Test",
            TerritoryId = 899,
            VariantCode = "v3t",
            Profile = MovementProfile.Jog,
            StartPosition = [1f, 2f, 3f],
            GoalPosition = [4f, 2f, 4f],
            GoalScale = [1f, 1f, 1f],
            GoalFloorPosition = [4f, 2f, 4f],
            UpdraftCount = 0,
            Metrics = new MacroBakeMetrics(10, 5, 20, 2, 4, 1, 1, 1, true, 12),
            Slots = [],
            Legs = [new MacroPoiLeg(0, 1, 1.42f, [MacroSegmentData.FromRouteSegment(new RouteSegment { Kind = RouteSegmentKind.Jump, Maneuver = edge, EstimatedSeconds = 1.42f })])]
        };

        string tmpPath = Path.Combine(Path.GetTempPath(), $"lof_v3_test_{Guid.NewGuid():N}.bin");
        try
        {
            RuntimeCachePack.PackTables([table], tmpPath);
            var archive = RuntimeCacheArchive.LoadFromFile(tmpPath);
            var decoded = archive.LoadTable(899, "v3t", MovementProfile.Jog);
            Assert.NotNull(decoded);
            var jm = decoded!.Legs[0].Segments[0].Maneuver!.ToJumpEdge();

            Assert.Equal(1.42f, jm.Cost, 3);
            Assert.Equal(1.31f, jm.GuideCost, 3);
            Assert.Equal(0.0042f, jm.FailureProbability, 4);
            Assert.Equal(4.08f, jm.TargetLiftoffSpeed, 3);
            Assert.Equal(3.65f, jm.MinLiftoffSpeed, 3);
            Assert.Equal(4.52f, jm.MaxLiftoffSpeed, 3);
            Assert.Equal(0.673f, jm.FlightTimeNom, 3);
            Assert.Equal(0.44f, jm.LandMarginFront, 3);
            Assert.Equal(0.51f, jm.LandMarginBack, 3);
            Assert.Equal(0.48f, jm.SafeLateralHalfWidth, 3);
            Assert.Equal(new Vector3(1.75f, 2.01f, 3.26f), jm.LipOrigin);
        }
        finally
        {
            if (File.Exists(tmpPath))
                File.Delete(tmpPath);
        }
    }
}
