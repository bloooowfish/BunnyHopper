using System.IO;
using System.Linq;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Extractor;

namespace LeapOfFaith.Tests;

public class RealCourseIntegrationTests
{
    private const string SqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";

    [Fact]
    public void ExtractBelahdia11_ProducesWalkableFootholdsAndJumpGraph()
    {
        if (!Directory.Exists(SqPackPath))
            return;

        var extractor = new SqPackCourseExtractor(SqPackPath);
        var scene = extractor.Extract(LeapMapKind.Belahdia, "1-1");

        Assert.Equal(792u, scene.TerritoryId);
        Assert.Equal(16, scene.Trophies.Count);
        Assert.True(scene.Collision.Triangles.Count > 1000);
        Assert.True(scene.Collision.Triangles.Count(t => t.IsWalkable) > 200);

        var graph = SurfaceGraphBuilder.Build(scene);
        Assert.True(graph.Nodes.Count > 200);
        Assert.True(graph.PlatformNodes.Count >= 2);

        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, new CharacterPhysicsSimulator());
        Assert.True(jumpAdj.Sum(l => l.Count) > 5);
    }
}

public class RealCourseNymIntegrationTests
{
    private const string SqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";

    [Fact]
    public void ExtractNym11_ProducesWalkableFootholdsAndUpdrafts()
    {
        if (!Directory.Exists(SqPackPath))
            return;

        var extractor = new SqPackCourseExtractor(SqPackPath);
        var scene = extractor.Extract(LeapMapKind.Nym, "1-1");

        Assert.Equal(899u, scene.TerritoryId);
        Assert.Equal(16, scene.Trophies.Count);
        Assert.True(scene.Updrafts.Count >= 1);
        Assert.True(scene.Collision.Triangles.Count > 1000);
        Assert.True(scene.Collision.Triangles.Count(t => t.IsWalkable) > 200);

        var graph = SurfaceGraphBuilder.Build(scene);
        Assert.True(graph.Nodes.Count > 200);
    }
}

public class RealCourseSylphstepIntegrationTests
{
    private const string SqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";

    [Fact]
    public void ExtractSylphstep12_ProducesWalkableFootholdsAndUpdrafts()
    {
        if (!Directory.Exists(SqPackPath))
            return;

        var extractor = new SqPackCourseExtractor(SqPackPath);
        var scene = extractor.Extract(LeapMapKind.Sylphstep, "1-2");

        Assert.Equal(1098u, scene.TerritoryId);
        Assert.Equal(16, scene.Trophies.Count);
        Assert.Equal(3, scene.Updrafts.Count);
        var redMushrooms = scene.Updrafts.Where(u => u.Label.StartsWith("Red Mushroom")).ToList();
        Assert.Equal(2, redMushrooms.Count);
        Assert.All(redMushrooms, u =>
        {
            Assert.True(u.TriggerPosition.X < 0f, $"Expected Red Mushroom dome on X<0 side, got {u.TriggerPosition}");
            Assert.True(u.TriggerPosition.Y > 12.0f, $"Expected trigger snapped to dome cap Y>12, got {u.TriggerPosition}");
        });
        Assert.True(scene.Collision.Triangles.Count > 1000);
        Assert.True(scene.Collision.Triangles.Count(t => t.IsWalkable) > 200);

        var graph = SurfaceGraphBuilder.Build(scene);
        Assert.True(graph.Nodes.Count > 200);
    }
}
