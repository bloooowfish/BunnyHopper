using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Geometry;

namespace LeapOfFaith.Core.Planning;

/// <summary>
/// Builds deterministic synthetic 3D platforming courses for physics validation,
/// showcase visualization, and fall-recovery testing.
/// </summary>
public static class SyntheticCourseFactory
{
    public static CourseScene CreateShowcaseCourse()
    {
        var tris = new List<CollisionTriangle>();

        static void AddBox(List<CollisionTriangle> target, Vector3 min, Vector3 max, string tag)
        {
            var raw = PrimitiveMeshes.CreateBoxFromBounds(min, max);
            PrimitiveMeshes.AppendTransformed(raw, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, target);
        }

        // Platform 0: Start pad (-2..2, Y=0, -2..2)
        AddBox(tris, new(-2f, -1f, -2f), new(2f, 0f, 2f), "StartPad");
        // Small step-up block (0.45y <= 0.51y MaxStepHeight)
        AddBox(tris, new(-1.2f, 0f, 2f), new(1.2f, 0.45f, 4.0f), "StepUpPad");

        // Platform 1: After 2.6y flat gap (Z=6.6..10.6, Y=0.45)
        AddBox(tris, new(-1.8f, -0.55f, 6.6f), new(1.8f, 0.45f, 10.6f), "MidPad1");

        // Dead-end side branch to Trophy 1 (right side, X=4.2..7.2, Y=1.25 -> requires +0.80y jump + backtrack!)
        AddBox(tris, new(4.2f, 0.25f, 7.2f), new(7.2f, 1.25f, 10.0f), "Trophy1Branch");

        // Platform 2: Elevated platform ahead (Z=13.4..17.4, Y=1.45 -> +1.00y jump)
        AddBox(tris, new(-2.0f, 0.45f, 13.4f), new(2.0f, 1.45f, 17.4f), "HighPad2");

        // Low ceiling overhang over part of HighPad2 (blocks jumping straight up at X < -0.5)
        AddBox(tris, new(-2.0f, 2.75f, 14.5f), new(-0.6f, 3.25f, 16.5f), "Overhang");

        // Narrow beam (0.44y wide, like Belah'dia w1eg_a1_arf12!) bridging HighPad2 -> SideTrophy2
        AddBox(tris, new(-0.22f, 1.15f, 17.4f), new(0.22f, 1.45f, 22.4f), "NarrowBeam");

        // Platform 3: After narrow beam (Z=22.4..26.0, Y=1.45) — holds Trophy 2 & Goal nearby on a separate raised goal pad
        AddBox(tris, new(-1.8f, 0.45f, 22.4f), new(1.8f, 1.45f, 26.0f), "BeamEndPad");

        // Trophy 3 lower drop-off & recovery pad to the left (X=-5.0..-2.6, Y=0.0, Z=21..25)
        // Plus stepped stones back up to Goal pad so visiting Trophy 3 doesn't strand the player
        AddBox(tris, new(-5.2f, -1.0f, 21.5f), new(-2.6f, 0.0f, 25.5f), "LowerTrophy3Pad");
        AddBox(tris, new(-5.0f, -0.2f, 27.6f), new(-2.6f, 0.8f, 30.2f), "RecoveryStep1");

        // Goal Pad: Z=28.4..32.4, Y=1.65 (reachable from BeamEndPad or RecoveryStep1)
        AddBox(tris, new(-1.8f, 0.65f, 28.4f), new(1.8f, 1.65f, 32.4f), "GoalPad");

        // Steep unwalkable decorative wall (> 60 deg) next to MidPad1
        var steepRaw = PrimitiveMeshes.CreateBoxFromBounds(new(-1f, -1f, -1f), new(1f, 1f, 1f));
        var steepMat = PrimitiveMeshes.CreateWorldMatrix(new(-3.2f, 1.5f, 8.6f), new(0f, 0f, 1.15f), new(0.6f, 2.5f, 1.6f));
        PrimitiveMeshes.AppendTransformed(steepRaw, steepMat, ColliderMaterialFlags.None, "SteepWall", tris);

        var start = new Vector3(0f, 0f, 0f);
        var goal = new CourseMarker(9001, "Goal", new Vector3(0f, 1.65f, 30.6f), new Vector3(1.2f, 1.5f, 1.2f), MarkerKind.Goal);
        var trophies = new List<CourseMarker>
        {
            new(9101, "Trophy 1 (Branch)", new Vector3(5.8f, 1.65f, 8.6f), new Vector3(0.75f, 1.2f, 0.75f), MarkerKind.Trophy),
            new(9102, "Trophy 2 (BeamEnd)", new Vector3(0.0f, 1.85f, 24.4f), new Vector3(0.75f, 1.2f, 0.75f), MarkerKind.Trophy),
            new(9103, "Trophy 3 (LowerDrop)", new Vector3(-3.9f, 0.40f, 23.5f), new Vector3(0.75f, 1.2f, 0.75f), MarkerKind.Trophy),
        };

        return new CourseScene
        {
            Name = "Synthetic Showcase Course",
            TerritoryId = 0,
            VariantCode = "synth-1",
            StartPosition = start,
            Goal = goal,
            Trophies = trophies,
            ActiveBoundsMin = new Vector3(-7.0f, -2.5f, -3.5f),
            ActiveBoundsMax = new Vector3(8.5f, 5.0f, 34.0f),
            Collision = new CollisionMesh(tris)
        };
    }

    public static CourseScene CreateFlatGapCourse(float gapWidth, float targetDeltaY)
    {
        var tris = new List<CollisionTriangle>();
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.5f, -1f, -3.5f), new(2.5f, 0f, 1.5f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "StartPad",
            tris);

        float destStartZ = 1.5f + gapWidth;
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.5f, targetDeltaY - 1f, destStartZ), new(2.5f, targetDeltaY, destStartZ + 4.5f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "DestPad",
            tris);

        return new CourseScene
        {
            Name = "Synthetic Gap Test",
            TerritoryId = 0,
            VariantCode = "gap",
            StartPosition = new Vector3(0f, 0f, -1.0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, targetDeltaY, destStartZ + 2.5f), new Vector3(1.1f, 1.5f, 1.1f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-3.5f, -2.5f, -4.5f),
            ActiveBoundsMax = new Vector3(3.5f, 4.0f, destStartZ + 5.5f),
            Collision = new CollisionMesh(tris)
        };
    }
}
