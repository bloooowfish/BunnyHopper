using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using LeapOfFaith.Core.Capture;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Extractor;

namespace LeapOfFaith.Tests;

public class GimmickFlightAndOptimizationTests
{
    [Fact]
    public void SurfaceGraph_AnchorSpatialGrid_MatchesFullScan()
    {
        var scene = SyntheticCourseFactory.CreateShowcaseCourse();
        var graph = SurfaceGraphBuilder.Build(scene);

        var gridResults = new List<int>();
        Vector3[] probes =
        [
            scene.StartPosition,
            scene.Goal.Position,
            new Vector3(0f, 1.0f, 12f),
            new Vector3(4.5f, 1.5f, 18f)
        ];
        float[] radii = [2.5f, 7.0f, 11.5f];

        foreach (var center in probes)
        {
            foreach (float radius in radii)
            {
                graph.QueryNearbyAnchors(center, radius, gridResults);
                var actual = new HashSet<int>(gridResults);

                float rSq = radius * radius;
                var expected = new HashSet<int>();
                foreach (int anchorId in graph.AnchorNodeIds)
                {
                    Vector3 p = graph.Nodes[anchorId].Position;
                    float dx = p.X - center.X;
                    float dz = p.Z - center.Z;
                    if (dx * dx + dz * dz <= rSq)
                        expected.Add(anchorId);
                }

                Assert.Equal(expected.Count, gridResults.Count);
                Assert.True(expected.SetEquals(actual));
            }
        }
    }

    [Fact]
    public void BallisticJumpPlanner_FlatContinuousFloor_DoesNotGenerateBunnyHopJump()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-5f, -1f, -2f), new(5f, 0f, 2f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "FlatDeck", tris);
        // Gentle low walkable step (+0.30y <= MaxStepHeight) with no gap
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(1.5f, -1f, -2f), new(5f, 0.30f, 2f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "LowStepDeck", tris);

        var scene = new CourseScene
        {
            Name = "FlatFloorNoBunnyHopTest",
            TerritoryId = 0,
            VariantCode = "flatfloor",
            StartPosition = new Vector3(-4f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(4f, 0.30f, 0f), new Vector3(0.8f, 1.2f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-6f, -2f, -3f),
            ActiveBoundsMax = new Vector3(6f, 3f, 3f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene);
        var sim = new CharacterPhysicsSimulator();
        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim);

        var flatBunnyHops = jumpAdj
            .SelectMany(list => list)
            .Where(e =>
                e.Kind == JumpEdgeKind.Jump &&
                !graph.Nodes[e.ToNodeId].IsGoalZone &&
                MathF.Abs(e.LandingPoint.Y - e.RunwayStart.Y) <= 0.55f)
            .ToList();

        Assert.Empty(flatBunnyHops);
    }

    [Fact]
    public void BallisticJumpPlanner_SurroundingArenaToCenterPad_GeneratesEdgesOnOppositeSides()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-12f, -1f, -12f), new(12f, 0f, 12f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "OuterArena", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.8f, 0f, -1.8f), new(1.8f, 1.35f, 1.8f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "CenterDome", tris);

        var scene = new CourseScene
        {
            Name = "PerimeterCoverageTest",
            TerritoryId = 0,
            VariantCode = "perimeter",
            StartPosition = new Vector3(-10f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 1.35f, 0f), new Vector3(0.6f, 1.2f, 0.6f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-13f, -2f, -13f),
            ActiveBoundsMax = new Vector3(13f, 5f, 13f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene);
        var sim = new CharacterPhysicsSimulator();
        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim);

        var incomingToCenter = jumpAdj
            .SelectMany(list => list)
            .Where(e => e.Kind == JumpEdgeKind.Jump &&
                        e.LandingPoint.Y > 1.15f &&
                        MathF.Abs(e.LandingPoint.X) <= 2.0f &&
                        MathF.Abs(e.LandingPoint.Z) <= 2.0f &&
                        e.RunwayStart.Y < 0.25f)
            .ToList();

        Assert.Contains(incomingToCenter, e => e.RunwayStart.X < -2.2f && e.Cost <= 2.6f);
        Assert.Contains(incomingToCenter, e => e.RunwayStart.X > 2.2f && e.Cost <= 2.6f);
        Assert.Contains(incomingToCenter, e => e.RunwayStart.Z < -2.2f && e.Cost <= 2.6f);
        Assert.Contains(incomingToCenter, e => e.RunwayStart.Z > 2.2f && e.Cost <= 2.6f);
    }

    [Fact]
    public void BallisticJumpPlanner_SmallPadToLargeDeck_CoversMultipleLandingDirections()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1f, -1f, -1f), new(1f, 1.4f, 1f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "SmallPad", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(3.5f, -1f, -6f), new(7.5f, 0f, 6f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "WideLowerDeck", tris);

        var scene = new CourseScene
        {
            Name = "SmallPadToLargeDeckTest",
            TerritoryId = 0,
            VariantCode = "smalltolarge",
            StartPosition = new Vector3(0f, 1.4f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(5.5f, 0f, 4.5f), new Vector3(0.8f, 1.2f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-2f, -2f, -7f),
            ActiveBoundsMax = new Vector3(8.5f, 4f, 7f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene);
        var sim = new CharacterPhysicsSimulator();
        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim);

        var crossEdges = jumpAdj
            .SelectMany(list => list)
            .Where(e => e.RunwayStart.Y > 1.2f && e.LandingPoint.Y < 0.25f && e.Cost <= 3.0f)
            .ToList();

        Assert.Contains(crossEdges, e => e.LandingPoint.Z < -2.0f);
        Assert.Contains(crossEdges, e => e.LandingPoint.Z > 2.0f);
    }

    [Fact]
    public void BallisticJumpPlanner_MidHeightDropOff_GeneratesDropOffBeyond2Point4Yalms()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, -1f, -2f), new(0f, 3.0f, 2f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "UpperPad", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(2.6f, -1f, -2f), new(8f, 0f, 2f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "LowerPad", tris);

        var scene = new CourseScene
        {
            Name = "MidHeightDropOffTest",
            TerritoryId = 0,
            VariantCode = "middrop",
            StartPosition = new Vector3(-1f, 3.0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(6.5f, 0f, 0f), new Vector3(0.8f, 1.2f, 0.8f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-3f, -2f, -3f),
            ActiveBoundsMax = new Vector3(9f, 5f, 3f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene);
        var sim = new CharacterPhysicsSimulator();
        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim);

        var dropOffEdges = jumpAdj
            .SelectMany(list => list)
            .Where(e =>
            {
                float dXZ = new Vector2(e.LandingPoint.X - e.RunwayStart.X, e.LandingPoint.Z - e.RunwayStart.Z).Length();
                float dy = e.LandingPoint.Y - e.RunwayStart.Y;
                return e.Kind == JumpEdgeKind.DropOff &&
                       dXZ > 2.4f &&
                       dy < -0.65f &&
                       dy > -3.5f;
            })
            .ToList();

        Assert.NotEmpty(dropOffEdges);
    }

    [Fact]
    public void SurfaceGraph_HiddenStepAboveMaxStepHeight_RejectsTrapWalkEdge()
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1f, -2f), new(1.5f, 0f, 0.02f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "LowerDeck", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1f, 0.02f), new(1.5f, -0.08f, 0.26f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "HiddenPocket", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1f, 0.26f), new(1.5f, 0.44f, 2f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "UpperDeck", tris);

        var scene = new CourseScene
        {
            Name = "HiddenStepTrapTest",
            TerritoryId = 0,
            VariantCode = "hiddenstep",
            StartPosition = new Vector3(0f, 0f, -1f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 0.44f, 1.2f), new Vector3(0.6f, 1.2f, 0.6f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-2f, -2f, -2.5f),
            ActiveBoundsMax = new Vector3(2f, 3f, 2.5f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene);

        bool hasTrapEdge = false;
        for (int u = 0; u < graph.Nodes.Count; u++)
        {
            var nu = graph.Nodes[u];
            if (nu.Position.Z > 0.03f || nu.Position.Y < -0.02f)
                continue;

            foreach (var e in graph.WalkAdjacency[u])
            {
                var nv = graph.Nodes[e.ToNodeId];
                if (nv.Position.Z >= 0.25f && nv.Position.Y >= 0.40f)
                {
                    hasTrapEdge = true;
                    break;
                }
            }
            if (hasTrapEdge)
                break;
        }

        Assert.False(hasTrapEdge, "Walk edge should not bridge across a hidden >MaxStepHeight pocket.");
    }

    [Fact]
    public void CharacterPhysics_ShortNearWalkableBevel_StepsUpCleanly()
    {
        var tris = new List<CollisionTriangle>();
        // Lower 45-deg walkable ramp: Z=-2..0, Y=-2..0
        AppendSlopedQuad(
            new(-2f, -2f, -2f), new(2f, -2f, -2f),
            new(2f, 0f, 0f), new(-2f, 0f, 0f),
            "LowerRamp", tris);
        // Short 0.20y near-walkable ~56-deg bevel sliver: Z=0..0.20, Y=0..0.30 (normY ~ 0.555, dy=0.30 <= MaxStepHeight)
        AppendSlopedQuad(
            new(-2f, 0f, 0f), new(2f, 0f, 0f),
            new(2f, 0.30f, 0.20f), new(-2f, 0.30f, 0.20f),
            "BevelSliver", tris);
        // Upper 45-deg walkable ramp: Z=0.20..2.20, Y=0.30..2.30
        AppendSlopedQuad(
            new(-2f, 0.30f, 0.20f), new(2f, 0.30f, 0.20f),
            new(2f, 2.30f, 2.20f), new(-2f, 2.30f, 2.20f),
            "UpperRamp", tris);
        // Landing deck at top: Z=2.20..3.50, Y=2.30
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2f, 1.30f, 2.20f), new(2f, 2.30f, 3.50f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "TopDeck", tris);

        var mesh = new CollisionMesh(tris);
        var scene = new CourseScene
        {
            Name = "ShortBevelClimbTest",
            TerritoryId = 0,
            VariantCode = "shortbevel",
            StartPosition = new Vector3(0f, -0.8f, -0.8f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 2.30f, 3.0f), new Vector3(0.7f, 1.2f, 0.7f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-2.5f, -3f, -2.5f),
            ActiveBoundsMax = new Vector3(2.5f, 4f, 4f),
            Collision = mesh
        };

        var graph = SurfaceGraphBuilder.Build(scene);
        int startNode = graph.FindNearestNode(scene.StartPosition, maxRadiusXZ: 0.8f, maxDeltaY: 0.8f);
        int topNode = graph.FindNearestNode(scene.Goal.Position, maxRadiusXZ: 0.8f, maxDeltaY: 0.8f);
        Assert.True(startNode >= 0 && topNode >= 0);
        Assert.Equal(graph.Nodes[startNode].PlatformId, graph.Nodes[topNode].PlatformId);

        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, -0.60f, -0.60f));
        for (int i = 0; i < 30; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Jog, PressJump: false), 1f / 60f, mesh);
            Assert.Equal(JumpState.Grounded, s.State);
        }

        Assert.True(s.Position.Z > 1.0f && s.Position.Y > 1.0f, $"Expected smooth climb across short bevel sliver, got {s.Position}");
    }

    [Fact]
    public void SurfaceGraph_SteepWalkableRampAndStairStep_ConnectWhileRejectingVerticalCliff()
    {
        var tris = new List<CollisionTriangle>();

        // 1. Diagonal ~53.5-deg walkable ramp (Normal.Y ~ 0.595 > 0.572) whose diagonal steps exceed MaxStepHeight (0.51y)
        float diagLen = 3.0f;
        float topY = diagLen * MathF.Tan(53.5f * MathF.PI / 180f);
        Vector3 rampAxis = Vector3.Normalize(new Vector3(1f, 0f, 1f));
        Vector3 rampPerp = new(rampAxis.Z, 0f, -rampAxis.X);
        Vector3 rBase = new(-6.0f, 0f, -1.0f);
        Vector3 rLow = rBase - rampAxis * 1.2f;
        Vector3 rEnd = rBase + rampAxis * diagLen + Vector3.UnitY * topY;
        Vector3 rHigh = rEnd + rampAxis * 1.2f;
        float halfW = 0.65f;
        AppendSlopedQuad(
            rLow - rampPerp * halfW,
            rLow + rampPerp * halfW,
            rBase + rampPerp * halfW,
            rBase - rampPerp * halfW,
            "RampBottomDeck",
            tris);
        AppendSlopedQuad(
            rBase - rampPerp * halfW,
            rBase + rampPerp * halfW,
            rEnd + rampPerp * halfW,
            rEnd - rampPerp * halfW,
            "DiagonalSteepRamp",
            tris);
        AppendSlopedQuad(
            rEnd - rampPerp * halfW,
            rEnd + rampPerp * halfW,
            rHigh + rampPerp * halfW,
            rHigh - rampPerp * halfW,
            "RampTopDeck",
            tris);

        // 2. Crisp 0.45y stair step whose riser at Z=0.34 falls before t=0.20 between Z=0.30 and Z=0.60
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1.0f, -1.5f), new(1.5f, 0f, 0.34f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "StairLower", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1.0f, 0.34f), new(1.5f, 0.45f, 2.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "StairUpper", tris);

        // 3. Unsteppable 0.62y vertical cliff (> MaxStepHeight)
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(3.0f, -1.0f, -1.5f), new(5.5f, 0f, 0.45f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "CliffLower", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(3.0f, -1.0f, 0.45f), new(5.5f, 0.62f, 2.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "CliffUpper", tris);

        var scene = new CourseScene
        {
            Name = "SteepRampAndStairTest",
            TerritoryId = 0,
            VariantCode = "steepramp",
            StartPosition = new Vector3(rBase.X - 0.4f, 0f, rBase.Z - 0.4f),
            Goal = new CourseMarker(1, "Goal", new Vector3(rEnd.X + 0.4f, topY, rEnd.Z + 0.4f), new Vector3(0.7f, 1.2f, 0.7f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-8f, -2f, -3f),
            ActiveBoundsMax = new Vector3(6.5f, topY + 2f, 4f),
            Collision = new CollisionMesh(tris)
        };

        var graph = SurfaceGraphBuilder.Build(scene);

        int rampStart = graph.FindNearestNode(scene.StartPosition, maxRadiusXZ: 0.8f, maxDeltaY: 0.6f);
        int rampTop = graph.FindNearestNode(scene.Goal.Position, maxRadiusXZ: 0.8f, maxDeltaY: 0.6f);
        Assert.True(rampStart >= 0 && rampTop >= 0);
        Assert.Equal(graph.Nodes[rampStart].PlatformId, graph.Nodes[rampTop].PlatformId);

        int stairLow = graph.FindNearestNode(new Vector3(0f, 0f, 0.0f), maxRadiusXZ: 0.6f, maxDeltaY: 0.3f);
        int stairHigh = graph.FindNearestNode(new Vector3(0f, 0.45f, 0.9f), maxRadiusXZ: 0.6f, maxDeltaY: 0.3f);
        Assert.True(stairLow >= 0 && stairHigh >= 0);
        Assert.Equal(graph.Nodes[stairLow].PlatformId, graph.Nodes[stairHigh].PlatformId);

        int cliffLow = graph.FindNearestNode(new Vector3(4.2f, 0f, 0.0f), maxRadiusXZ: 0.6f, maxDeltaY: 0.3f);
        int cliffHigh = graph.FindNearestNode(new Vector3(4.2f, 0.62f, 1.0f), maxRadiusXZ: 0.6f, maxDeltaY: 0.3f);
        Assert.True(cliffLow >= 0 && cliffHigh >= 0);
        Assert.NotEqual(graph.Nodes[cliffLow].PlatformId, graph.Nodes[cliffHigh].PlatformId);
    }

    [Fact]
    public void RedMushroomFlightSeconds_MatchesEmpiricalSylphstepCaptures()
    {
        float t12 = FfxivPhysicsConstants.EstimateRedMushroomFlightSeconds(
            new Vector3(-7.0f, 12.371f, -95.0f),
            new Vector3(24.838f, 45.622f, -103.141f));
        float t23 = FfxivPhysicsConstants.EstimateRedMushroomFlightSeconds(
            new Vector3(97.1f, 32.88f, -101.2f),
            new Vector3(107.45f, 76.05f, -143.38f));

        Assert.InRange(t12, 2.55f, 2.66f);
        Assert.InRange(t23, 2.74f, 2.85f);
    }

    [Fact]
    public void CaptureAnalyzer_ParsesMoonsporeStatusServerTrophyAckAndGimmickClock()
    {
        string tmpDir = Path.Combine(Path.GetTempPath(), $"lof_cap_test_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpDir);
        try
        {
            static string BuildIpcHex(uint d0, uint d1, uint d2, uint d3)
            {
                byte[] buf = new byte[32];
                BitConverter.TryWriteBytes(buf.AsSpan(16, 4), d0);
                BitConverter.TryWriteBytes(buf.AsSpan(20, 4), d1);
                BitConverter.TryWriteBytes(buf.AsSpan(24, 4), d2);
                BitConverter.TryWriteBytes(buf.AsSpan(28, 4), d3);
                return Convert.ToHexString(buf);
            }

            File.WriteAllText(Path.Combine(tmpDir, "meta.json"),
                JsonSerializer.Serialize(new CaptureSessionMeta { SessionId = "test_cap", TerritoryId = 1098 }, CaptureJson.DefaultOptions));

            var frames = new[]
            {
                new TelemetryFrame(10.0f, 10000, 0f, 0f, 0f, 0f, 0f, 0f, 11.9f, 11.9f, false, false, true, false, false, false, JumpState.Grounded, 0, [3512u]),
                new TelemetryFrame(10.5f, 10500, 0f, 0f, 5.9f, 0f, 0f, 0f, 11.9f, 11.9f, false, false, true, false, false, false, JumpState.Grounded, 0),
                new TelemetryFrame(11.0f, 11000, 0f, 0.2f, 11.0f, 0f, 0f, 8f, 11.9f, 11.9f, true, false, true, false, false, false, JumpState.Ascending, 0),
                new TelemetryFrame(11.2f, 11200, 0f, 1.9f, 13.4f, 0f, 0f, 2f, 11.9f, 11.9f, true, false, true, false, false, false, JumpState.Ascending, 0),
                new TelemetryFrame(11.6f, 11600, 0f, 0.1f, 18.2f, 0f, 0f, -6f, 11.9f, 11.9f, true, false, true, false, false, false, JumpState.Falling, 0),
                new TelemetryFrame(12.5f, 12500, 10.1f, 0f, 10.1f, 0f, 0f, 0f, 11.9f, 11.9f, false, false, true, false, false, false, JumpState.Grounded, 0),
                new TelemetryFrame(14.0f, 14000, 10.1f, 0f, 10.1f, 0f, 0f, 0f, 0f, 0f, false, false, true, false, false, false, JumpState.Grounded, 0, [])
            };
            File.WriteAllLines(Path.Combine(tmpDir, "telemetry.jsonl"),
                frames.Select(f => JsonSerializer.Serialize(f, CaptureJson.DefaultOptions)));

            var objEvents = new[]
            {
                new WorldObjectEvent(0.5f, 500, "Spawn", 0x4000129Fu, 2009590u, 2009590u, "EventObj", "", 10.0f, 0.0f, 10.0f, 100.0f, 0.0f, false, 0, 0, 2048),
                new WorldObjectEvent(1.0f, 1000, "StateChanged", 0x4000129Fu, 2009590u, 2009590u, "EventObj", "", 10.0f, 0.0f, 10.0f, 100.0f, 0.0f, false, 0, 0, 0),
                new WorldObjectEvent(12.0f, 12000, "ProximityEnter", 0x4000129Fu, 2009590u, 2009590u, "EventObj", "", 10.0f, 0.0f, 10.0f, 2.4f, 0.0f, false, 0, 0, 0)
            };
            File.WriteAllLines(Path.Combine(tmpDir, "objects.jsonl"),
                objEvents.Select(o => JsonSerializer.Serialize(o, CaptureJson.DefaultOptions)));

            var packets = new[]
            {
                new CapturedPacketEntry(5.00f, 5000, "Rx", 3, 0x014E, 0x1000u, 0x1000u, 0, 1, false, 32, BuildIpcHex(0x80040027u, 0x00080004u, 3u, 0u)),
                new CapturedPacketEntry(12.50f, 12500, "Rx", 3, 0x034E, 0x1000u, 0x1000u, 0, 2, false, 56, BuildIpcHex(0x006Du, 0x80040027u, 0u, 7u)),
                new CapturedPacketEntry(15.07f, 15070, "Rx", 3, 0x014E, 0x1000u, 0x1000u, 0, 3, false, 32, BuildIpcHex(0x80040027u, 0x00080004u, 3u, 0u)),
                new CapturedPacketEntry(25.14f, 25140, "Rx", 3, 0x014E, 0x1000u, 0x1000u, 0, 4, false, 32, BuildIpcHex(0x80040027u, 0x00080004u, 3u, 0u)),
                new CapturedPacketEntry(35.21f, 35210, "Rx", 3, 0x014E, 0x1000u, 0x1000u, 0, 5, false, 32, BuildIpcHex(0x80040027u, 0x00080004u, 3u, 0u))
            };
            File.WriteAllLines(Path.Combine(tmpDir, "packets.jsonl"),
                packets.Select(p => JsonSerializer.Serialize(p, CaptureJson.DefaultOptions)));

            var report = CaptureAnalyzer.Analyze(tmpDir);

            Assert.Contains(report.JumpArcs, a => a.Regime == "Moonspore");
            var boost = Assert.Single(report.StatusBoosts);
            Assert.Equal(3512u, boost.StatusId);
            Assert.Equal(1, boost.JumpCount);
            Assert.InRange(boost.MedianGroundSpeedXZ, 11.8f, 12.0f);

            Assert.Empty(report.TrophyAcks); // 100y away initial RenderFlags toggle must not count as collection
            var sAck = Assert.Single(report.ServerTrophyAcks);
            Assert.Equal(7, sAck.SlotIndex);
            Assert.Equal(0x4000129Fu, sAck.EntityId);
            Assert.Equal(500, sAck.AckLatencyMs);

            var clock = Assert.Single(report.GimmickClocks);
            Assert.Equal(3u, clock.Param2);
            Assert.Equal(4, clock.Count);
            Assert.InRange(clock.AvgPeriodSec, 10.05f, 10.09f);
        }
        finally
        {
            if (Directory.Exists(tmpDir))
                Directory.Delete(tmpDir, recursive: true);
        }
    }

    private static CourseScene CreateTwoPlatformUpdraftScene(float flightSeconds)
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.5f, -1f, -6f), new(2.5f, 0f, 3.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "StartPad", tris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-5f, 9f, 19f), new(5f, 10f, 30f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "DestPad", tris);

        var updraft = new UpdraftPad(
            "LaunchPad",
            new Vector3(0f, 0f, 2.5f),
            1.5f,
            new Vector3(0f, 10f, 22f),
            FlightSeconds: flightSeconds);

        return new CourseScene
        {
            Name = "UpdraftGimmickTest",
            TerritoryId = 0,
            VariantCode = "gimmick",
            StartPosition = new Vector3(0f, 0f, -4.5f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 10f, 28f), new Vector3(1.1f, 1.5f, 1.1f), MarkerKind.Goal),
            Trophies = [],
            Updrafts = [updraft],
            ActiveBoundsMin = new Vector3(-7f, -2f, -8f),
            ActiveBoundsMax = new Vector3(7f, 24f, 32f),
            Collision = new CollisionMesh(tris)
        };
    }

    private static void AppendSlopedQuad(
        Vector3 p0,
        Vector3 p1,
        Vector3 p2,
        Vector3 p3,
        string tag,
        List<CollisionTriangle> dst)
    {
        dst.Add(new CollisionTriangle(p0, p2, p1, ColliderMaterialFlags.None, tag));
        dst.Add(new CollisionTriangle(p0, p3, p2, ColliderMaterialFlags.None, tag));
    }

    [Fact]
    public void StepAirborne_ThinIntermediatePlank_BlocksShinPhaseThroughAndPlannerRejects()
    {
        var tris = new List<CollisionTriangle>();
        // Takeoff platform: Y = 0
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1f, -2.5f), new(1.5f, 0f, 1.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "StartPad", tris);
        // Thin 0.14y plank floating mid-jump in front of takeoff (+Z) at Y = 1.36..1.50
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.0f, 1.36f, 2.5f), new(2.0f, 1.50f, 3.6f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "ThinPlank", tris);
        // Far landing platform past the plank at Y = 0.40
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.0f, -1f, 4.9f), new(2.0f, 0.40f, 7.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "GoalPad", tris);

        var scene = new CourseScene
        {
            Name = "ThinPlankTunnelTest",
            TerritoryId = 0,
            VariantCode = "plank",
            StartPosition = new Vector3(0f, 0f, -1.5f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, 0.40f, 6.2f), new Vector3(1.1f, 1.5f, 1.1f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-5f, -4f, -5f),
            ActiveBoundsMax = new Vector3(5f, 10f, 10f),
            Collision = new CollisionMesh(tris)
        };

        var sim = new CharacterPhysicsSimulator();
        var s = CharacterState.CreateGrounded(new Vector3(0f, 0f, 0.9f), yawRad: 0f);
        bool sawHit = false;
        const float dt = 1f / 60f;
        for (int i = 0; i < 90; i++)
        {
            sim.Step(ref s, new MoveCommand(Vector2.UnitY, SpeedMode.Sprint, PressJump: i == 0), dt, scene.Collision);
            if (s.HitObstacleInAir)
                sawHit = true;
            if (i > 10 && s.State == JumpState.Grounded)
                break;
        }

        Assert.True(sawHit, "Ascending Sprint jump across thin plank should detect full-capsule/shin collision.");
        Assert.True(s.Position.Z < 3.6f, $"Character should be blocked before phasing past the thin plank (Z={s.Position.Z:F2}).");

        // Now raise plank just above max jump height (1.85..1.99y) so arcing over is physically impossible,
        // confirming planner rejects any direct edge attempting to pass under/through the plank.
        var plannerTris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.5f, -1f, -2.5f), new(1.5f, 0f, 1.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "StartPad", plannerTris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.5f, 1.85f, 2.3f), new(2.5f, 1.99f, 3.6f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "OverheadPlank", plannerTris);
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.0f, -1f, 4.9f), new(2.0f, 0.40f, 7.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "GoalPad", plannerTris);
        var plannerScene = new CourseScene
        {
            Name = "ThinPlankTunnelTest2",
            TerritoryId = 0,
            VariantCode = "plank2",
            StartPosition = scene.StartPosition,
            Goal = scene.Goal,
            Trophies = [],
            ActiveBoundsMin = scene.ActiveBoundsMin,
            ActiveBoundsMax = scene.ActiveBoundsMax,
            Collision = new CollisionMesh(plannerTris)
        };

        var graph = SurfaceGraphBuilder.Build(plannerScene);
        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(plannerScene, graph, sim);
        int startPid = graph.Nodes[graph.FindNearestNode(plannerScene.StartPosition)].PlatformId;
        int goalPid = graph.Nodes[graph.FindNearestNode(plannerScene.Goal.Position)].PlatformId;
        bool hasDirectPhaseThroughEdge = jumpAdj.SelectMany(list => list).Any(e =>
            graph.Nodes[e.FromNodeId].PlatformId == startPid &&
            graph.Nodes[e.ToNodeId].PlatformId == goalPid);
        Assert.False(hasDirectPhaseThroughEdge, "Planner must reject any direct jump phasing through the thin intermediate plank.");
    }

    [Fact]
    public void StepAirborne_WallCornerGraze_NoBankShotRicochetAndPlannerRejects()
    {
        var tris = new List<CollisionTriangle>();
        // Narrow start corridor: X in [-0.45, 0.45], Z in [-2, 1.5]
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.45f, -1f, -2f), new(0.45f, 0f, 1.5f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "StartCorridor", tris);
        // Tall blocker on left preventing direct shot to side alcove: X in [-2.5, -0.45], Z in [-0.5, 2.2]
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.5f, -1f, -0.5f), new(-0.45f, 5f, 2.2f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "LeftBlocker", tris);
        // Front pillar whose left corner sits at (-0.25, 2.2): grazing toward (+0.2, +0.98) hits its corner
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-0.25f, -1f, 2.2f), new(2.5f, 5f, 4.8f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "FrontPillar", tris);
        // Secluded alcove pad to the left of FrontPillar: X in [-3.0, -1.6], Z in [2.6, 4.6]
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-3.0f, -1f, 2.6f), new(-1.6f, 0f, 4.6f)),
            Matrix4x4.Identity, ColliderMaterialFlags.None, "SideAlcove", tris);

        var scene = new CourseScene
        {
            Name = "WallBankShotTest",
            TerritoryId = 0,
            VariantCode = "bankshot",
            StartPosition = new Vector3(0f, 0f, 0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(-2.3f, 0f, 3.6f), new Vector3(0.9f, 1.5f, 0.9f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-5f, -4f, -4f),
            ActiveBoundsMax = new Vector3(5f, 10f, 7f),
            Collision = new CollisionMesh(tris)
        };

        var sim = new CharacterPhysicsSimulator();
        var jumpDir = Vector2.Normalize(new Vector2(-0.15f, 0.988f));
        var s = CharacterState.CreateGrounded(new Vector3(-0.05f, 0f, 0.9f));
        bool sawHit = false;
        const float dt = 1f / 60f;
        for (int i = 0; i < 90; i++)
        {
            sim.Step(ref s, new MoveCommand(jumpDir, SpeedMode.Jog, PressJump: i == 0), dt, scene.Collision);
            if (s.HitObstacleInAir)
                sawHit = true;
            if (i > 10 && s.State == JumpState.Grounded)
                break;
        }

        Assert.True(sawHit, "Grazing pillar corner mid-air must flag HitObstacleInAir.");
        Assert.False(scene.Goal.ContainsPoint(s.Position, extraRadius: 0.2f), "Corner graze must not deflect sideways into secluded goal.");

        var graph = SurfaceGraphBuilder.Build(scene);
        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim);
        int startPid = graph.Nodes[graph.FindNearestNode(scene.StartPosition)].PlatformId;
        int goalPid = graph.Nodes[graph.FindNearestNode(scene.Goal.Position)].PlatformId;
        Assert.NotEqual(startPid, goalPid);
        bool hasBankEdge = jumpAdj.SelectMany(list => list).Any(e =>
            graph.Nodes[e.FromNodeId].PlatformId == startPid &&
            graph.Nodes[e.ToNodeId].PlatformId == goalPid);
        Assert.False(hasBankEdge, "Planner must reject wall-deflection bank-shot jumps.");
    }
}
