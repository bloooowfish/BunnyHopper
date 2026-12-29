using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using Lumina;
using Lumina.Data.Files;
using Lumina.Data.Parsing.Layer;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Extractor;

public enum LeapMapKind
{
    Belahdia,
    Nym,
    Sylphstep
}

/// <summary>
/// Extracts static course collision geometry, Start/Goal markers, Updrafts, and candidate Trophy volumes
/// directly from local FFXIV SqPack files via Lumina 7.0.
/// </summary>
public sealed class SqPackCourseExtractor
{
    private const uint GoalEObjBaseId = 2009601;
    private const uint SylphstepEntryPadBaseId = 2013311;

    private readonly GameData _gameData;
    private readonly Dictionary<string, List<RawTriangle>> _pcbCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<string, (Vector3 Min, Vector3 Max)> _mdlBoundsCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<string, SgbFile?> _sgbCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<string, LgbFile> _lgbCache = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<(LeapMapKind Map, int Route), List<CollisionTriangle>> _routeBaseTriangleCache = new();
    private readonly object _cacheLock = new();

    private static readonly List<RawTriangle> UnitBox = PrimitiveMeshes.CreateUnitBox();
    private static readonly List<RawTriangle> UnitCylinder = PrimitiveMeshes.CreateUnitCylinder(12);
    private static readonly List<RawTriangle> UnitSphere = PrimitiveMeshes.CreateUnitSphere(12);
    private static readonly List<RawTriangle> UnitPlaneSingle = PrimitiveMeshes.CreateUnitPlane(twoSided: false);
    private static readonly List<RawTriangle> UnitPlaneDouble = PrimitiveMeshes.CreateUnitPlane(twoSided: true);

    public SqPackCourseExtractor(string sqpackPath)
    {
        if (!Directory.Exists(sqpackPath))
            throw new DirectoryNotFoundException($"SqPack directory not found: {sqpackPath}");

        _gameData = new GameData(sqpackPath);
    }

    private SqPackCourseExtractor(GameData gameData, bool _)
    {
        _gameData = gameData ?? throw new ArgumentNullException(nameof(gameData));
    }

    public static SqPackCourseExtractor FromGameData(GameData gameData) =>
        new(gameData, true);

    public CourseScene Extract(LeapMapKind mapKind, string variantCode)
    {
        (int route, int stage) = ParseVariant(variantCode);
        return mapKind switch
        {
            LeapMapKind.Belahdia => ExtractBelahdia(route, stage, variantCode),
            LeapMapKind.Nym => ExtractNym(route, stage, variantCode),
            LeapMapKind.Sylphstep => ExtractSylphstep(route, stage, variantCode),
            _ => throw new ArgumentOutOfRangeException(nameof(mapKind))
        };
    }

    private static (int route, int stage) ParseVariant(string variant)
    {
        string[] parts = variant.Split('-', StringSplitOptions.TrimEntries);
        if (parts.Length != 2 ||
            !int.TryParse(parts[0], out int r) || r is < 1 or > 3 ||
            !int.TryParse(parts[1], out int s) || s is < 1 or > 3)
        {
            throw new ArgumentException($"Invalid variant '{variant}'. Expected format 'R-S' with R,S in 1..3 (e.g. '1-1').");
        }
        return (r, s);
    }

    private CourseScene ExtractBelahdia(int route, int stage, string variantCode)
    {
        const string levelPrefix = "bg/ffxiv/wil_w1/evt/w1eg/level";
        const string listPcbPath = "bg/ffxiv/wil_w1/evt/w1eg/collision/list.pcb";
        const string terrainDir = "bg/ffxiv/wil_w1/evt/w1eg/collision";

        var bgLgb = GetCachedLgb($"{levelPrefix}/bg.lgb");
        var planLgb = GetCachedLgb($"{levelPrefix}/planmap.lgb");

        string baseLayer = $"w1eg_foothold_base{route}";
        string stageLayer = $"w1eg_foothold_{route}-{stage}";
        string lvdLayer = $"LVD_course{route}-{stage}";

        var sharedBgLayers = bgLgb.Layers.Where(l =>
            l.LayerSetReferencedList.ReferencedType == LayerSetReferencedType.All ||
            string.Equals(l.Name, baseLayer, StringComparison.OrdinalIgnoreCase)).ToList();
        var stageBgLayers = bgLgb.Layers.Where(l =>
            string.Equals(l.Name, stageLayer, StringComparison.OrdinalIgnoreCase)).ToList();

        var sharedPlanLayers = planLgb.Layers.Where(l =>
            string.Equals(l.Name, "PlanMap_001", StringComparison.OrdinalIgnoreCase) ||
            string.Equals(l.Name, "PlanMap_002", StringComparison.OrdinalIgnoreCase)).ToList();
        var stagePlanLayers = planLgb.Layers.Where(l =>
            string.Equals(l.Name, lvdLayer, StringComparison.OrdinalIgnoreCase)).ToList();
        var planLayers = sharedPlanLayers.Concat(stagePlanLayers).ToList();

        var markers = CollectMarkers(planLayers, lvdLayer, out Vector3 startPos, out CourseMarker goal, out var trophies, out var updrafts, out var footholdHints);
        AddFootholdHints(sharedBgLayers.Where(l => string.Equals(l.Name, baseLayer, StringComparison.OrdinalIgnoreCase)).Concat(stageBgLayers), footholdHints);

        ComputeBounds(startPos, goal, trophies, updrafts, footholdHints, padXZ: 15f, padY: 12f, out Vector3 bMin, out Vector3 bMax);

        var baseTriangles = GetOrBuildRouteBaseTriangles(LeapMapKind.Belahdia, route, listPcbPath, terrainDir, sharedBgLayers, sharedPlanLayers);
        var filtered = FilterTrianglesToBounds(baseTriangles, bMin, bMax);
        var stageTriangles = new List<CollisionTriangle>(4096);
        foreach (var layer in stageBgLayers)
            AppendLayerColliders(layer, Matrix4x4.Identity, stageTriangles, depth: 0);
        foreach (var layer in stagePlanLayers)
            AppendLayerColliders(layer, Matrix4x4.Identity, stageTriangles, depth: 0);
        var filteredStage = FilterTrianglesToBounds(stageTriangles, bMin, bMax);
        filtered.AddRange(filteredStage);

        return new CourseScene
        {
            Name = "The Fall of Belah'dia",
            TerritoryId = 792,
            VariantCode = variantCode,
            StartPosition = startPos,
            Goal = goal,
            Trophies = trophies,
            Updrafts = updrafts,
            ActiveBoundsMin = bMin,
            ActiveBoundsMax = bMax,
            Collision = new CollisionMesh(filtered),
            CorridorMask = CourseCorridorMask.BuildFromCourseSeeds(bMin, bMax, filtered, "w1eg_foothold_", startPos, goal, trophies, updrafts),
            StageGeometry = new StageGeometryIndex(filteredStage),
            SharedRouteKey = $"belahdia:{route}"
        };
    }

    private CourseScene ExtractNym(int route, int stage, string variantCode)
    {
        const string levelPrefix = "bg/ffxiv/sea_s1/evt/s1e8/level";
        const string listPcbPath = "bg/ffxiv/sea_s1/evt/s1e8/collision/list.pcb";
        const string terrainDir = "bg/ffxiv/sea_s1/evt/s1e8/collision";

        var bgLgb = GetCachedLgb($"{levelPrefix}/bg.lgb");
        var planLgb = GetCachedLgb($"{levelPrefix}/planmap.lgb");

        string baseLayer = $"s1e8_a0_course0{route}_base";
        string stageLayer = $"s1e8_a0_course0{route}_0{stage}";
        string lvdLayer = $"LVD_course_{route}-{stage}";

        var sharedBgLayers = bgLgb.Layers.Where(l =>
            l.LayerSetReferencedList.ReferencedType == LayerSetReferencedType.All ||
            string.Equals(l.Name, baseLayer, StringComparison.OrdinalIgnoreCase)).ToList();
        var stageBgLayers = bgLgb.Layers.Where(l =>
            string.Equals(l.Name, stageLayer, StringComparison.OrdinalIgnoreCase)).ToList();

        var sharedPlanLayers = planLgb.Layers.Where(l =>
            string.Equals(l.Name, "LVD_zone_02", StringComparison.OrdinalIgnoreCase)).ToList();
        var stagePlanLayers = planLgb.Layers.Where(l =>
            string.Equals(l.Name, lvdLayer, StringComparison.OrdinalIgnoreCase)).ToList();
        var planLayers = sharedPlanLayers.Concat(stagePlanLayers).ToList();

        _ = CollectMarkers(planLayers, lvdLayer, out Vector3 startPos, out CourseMarker goal, out var trophies, out var updrafts, out var footholdHints);
        AddFootholdHints(sharedBgLayers.Where(l => string.Equals(l.Name, baseLayer, StringComparison.OrdinalIgnoreCase)).Concat(stageBgLayers), footholdHints);

        ComputeBounds(startPos, goal, trophies, updrafts, footholdHints, padXZ: 15f, padY: 12f, out Vector3 bMin, out Vector3 bMax);

        var baseTriangles = GetOrBuildRouteBaseTriangles(LeapMapKind.Nym, route, listPcbPath, terrainDir, sharedBgLayers, sharedPlanLayers);
        var filtered = FilterTrianglesToBounds(baseTriangles, bMin, bMax);
        var stageTriangles = new List<CollisionTriangle>(8192);
        foreach (var layer in stageBgLayers)
            AppendLayerColliders(layer, Matrix4x4.Identity, stageTriangles, depth: 0);
        foreach (var layer in stagePlanLayers)
            AppendLayerColliders(layer, Matrix4x4.Identity, stageTriangles, depth: 0);
        var filteredStage = FilterTrianglesToBounds(stageTriangles, bMin, bMax);
        filtered.AddRange(filteredStage);

        return new CourseScene
        {
            Name = "The Falling City of Nym",
            TerritoryId = 899,
            VariantCode = variantCode,
            StartPosition = startPos,
            Goal = goal,
            Trophies = trophies,
            Updrafts = updrafts,
            ActiveBoundsMin = bMin,
            ActiveBoundsMax = bMax,
            Collision = new CollisionMesh(filtered),
            CorridorMask = CourseCorridorMask.BuildFromCourseSeeds(bMin, bMax, filtered, "s1e8_a0_course0", startPos, goal, trophies, updrafts),
            StageGeometry = new StageGeometryIndex(filteredStage),
            SharedRouteKey = $"nym:{route}"
        };
    }

    private CourseScene ExtractSylphstep(int route, int stage, string variantCode)
    {
        const string levelPrefix = "bg/ffxiv/fst_f1/evt/f1eb/level";
        const string listPcbPath = "bg/ffxiv/fst_f1/evt/f1eb/collision/list.pcb";
        const string terrainDir = "bg/ffxiv/fst_f1/evt/f1eb/collision";

        var bgLgb = GetCachedLgb($"{levelPrefix}/bg.lgb");
        var planLgb = GetCachedLgb($"{levelPrefix}/planmap.lgb");

        string baseLayer = $"f1eb_a0_course0{route}_base";
        string stageLayer = $"f1eb_a0_course0{route}_0{stage}";
        string kazariLayer = $"f1eb_kazari_{route}";
        string p3Layer = $"f1eb_p3_{route}";
        string lvdLayer = $"LVD_course0{route}-{stage}";

        var sharedBgLayers = bgLgb.Layers.Where(l =>
            l.LayerSetReferencedList.ReferencedType == LayerSetReferencedType.All ||
            string.Equals(l.Name, baseLayer, StringComparison.OrdinalIgnoreCase) ||
            string.Equals(l.Name, kazariLayer, StringComparison.OrdinalIgnoreCase) ||
            string.Equals(l.Name, p3Layer, StringComparison.OrdinalIgnoreCase)).ToList();
        var stageBgLayers = bgLgb.Layers.Where(l =>
            string.Equals(l.Name, stageLayer, StringComparison.OrdinalIgnoreCase)).ToList();

        var sharedPlanLayers = planLgb.Layers.Where(l =>
            string.Equals(l.Name, "LVD_zone_02", StringComparison.OrdinalIgnoreCase)).ToList();
        var stagePlanLayers = planLgb.Layers.Where(l =>
            string.Equals(l.Name, lvdLayer, StringComparison.OrdinalIgnoreCase)).ToList();
        var planLayers = sharedPlanLayers.Concat(stagePlanLayers).ToList();

        _ = CollectMarkers(planLayers, lvdLayer, out Vector3 landingStartPos, out CourseMarker goal, out var trophies, out var updrafts, out var footholdHints);

        // Only red01 dome mushrooms are sky-launch pads to the canopy PopRange; blu01 stumps are floor Moonspore speed-boosts.
        var courseLayer = planLayers.FirstOrDefault(l => string.Equals(l.Name, lvdLayer, StringComparison.OrdinalIgnoreCase));
        var speedBoosts = new List<SpeedBoostPad>();
        if (courseLayer.InstanceObjects != null)
        {
            var redBouncePositions = new List<Vector3>();
            var blueBoostPositions = new List<Vector3>();
            foreach (var obj in courseLayer.InstanceObjects)
            {
                if (obj.AssetType == LayerEntryType.SharedGroup &&
                    obj.Object is LayerCommon.SharedGroupInstanceObject sg &&
                    !string.IsNullOrEmpty(sg.AssetPath))
                {
                    if (sg.AssetPath.Contains("red01", StringComparison.OrdinalIgnoreCase))
                        redBouncePositions.Add(ToVec3(obj.Transform.Translation));
                    else if (sg.AssetPath.Contains("blu01", StringComparison.OrdinalIgnoreCase))
                        blueBoostPositions.Add(ToVec3(obj.Transform.Translation));
                }
            }

            if (redBouncePositions.Count > 0 || blueBoostPositions.Count > 0)
            {
                var filteredUpdrafts = new List<UpdraftPad>(redBouncePositions.Count);
                foreach (var u in updrafts)
                {
                    bool isRed = false;
                    for (int r = 0; r < redBouncePositions.Count; r++)
                    {
                        Vector3 rp = redBouncePositions[r];
                        float dx = u.TriggerPosition.X - rp.X;
                        float dz = u.TriggerPosition.Z - rp.Z;
                        if (dx * dx + dz * dz <= 6.25f)
                        {
                            isRed = true;
                            break;
                        }
                    }

                    if (isRed)
                    {
                        filteredUpdrafts.Add(u with
                        {
                            Label = $"Red Mushroom #{filteredUpdrafts.Count + 1}",
                            CyclePeriodSeconds = FfxivPhysicsConstants.MushroomCyclePeriodSec
                        });
                        continue;
                    }

                    for (int b = 0; b < blueBoostPositions.Count; b++)
                    {
                        Vector3 bp = blueBoostPositions[b];
                        float dx = u.TriggerPosition.X - bp.X;
                        float dz = u.TriggerPosition.Z - bp.Z;
                        if (dx * dx + dz * dz <= 6.25f)
                        {
                            speedBoosts.Add(new SpeedBoostPad(
                                $"Blue Mushroom #{speedBoosts.Count + 1}",
                                u.TriggerPosition,
                                u.TriggerRadius));
                            footholdHints.Add(u.TriggerPosition);
                            break;
                        }
                    }
                }
                if (redBouncePositions.Count > 0)
                    updrafts = filteredUpdrafts;
            }
        }

        // Sylphstep entry deck (LVD_zone_02): EventObject 2013311 launch pad -> PopRange landingStartPos
        var zoneLayer = planLayers.FirstOrDefault(l => string.Equals(l.Name, "LVD_zone_02", StringComparison.OrdinalIgnoreCase));
        Vector3 startPos = landingStartPos;
        if (zoneLayer.InstanceObjects != null)
        {
            Vector3? entryPadObjPos = null;
            var zoneRanges = new List<(Vector3 pos, Vector3 scale)>();
            foreach (var obj in zoneLayer.InstanceObjects)
            {
                Vector3 pos = ToVec3(obj.Transform.Translation);
                Vector3 scale = ToVec3(obj.Transform.Scale);
                if (obj.AssetType == LayerEntryType.EventObject && obj.Object is LayerCommon.EventInstanceObject eo && eo.ParentData.BaseId == SylphstepEntryPadBaseId)
                    entryPadObjPos = pos;
                else if (obj.AssetType == LayerEntryType.EventRange)
                    zoneRanges.Add((pos, scale));
            }

            if (entryPadObjPos is { } padObj)
            {
                Vector3 entryPadPos = padObj;
                float entryPadRadius = 3.0f;
                float bestDist = float.MaxValue;
                foreach (var r in zoneRanges)
                {
                    float d = Vector3.Distance(r.pos, padObj);
                    if (d < bestDist && d <= 3.0f)
                    {
                        bestDist = d;
                        entryPadPos = r.pos;
                        entryPadRadius = r.scale.X;
                    }
                }

                Vector3 entryDeckStart = new(0f, 28.50f, 23.0f);
                updrafts.Insert(0, new UpdraftPad("Entry Launch", entryPadPos, entryPadRadius, landingStartPos, FlightSeconds: 2.21f));
                footholdHints.Add(entryDeckStart);
                footholdHints.Add(entryPadPos);
                footholdHints.Add(landingStartPos);
                startPos = entryDeckStart;
            }
        }

        AddFootholdHints(sharedBgLayers.Where(l => string.Equals(l.Name, baseLayer, StringComparison.OrdinalIgnoreCase)).Concat(stageBgLayers), footholdHints);

        ComputeBounds(startPos, goal, trophies, updrafts, footholdHints, padXZ: 15f, padY: 12f, out Vector3 bMin, out Vector3 bMax);

        var baseTriangles = GetOrBuildRouteBaseTriangles(LeapMapKind.Sylphstep, route, listPcbPath, terrainDir, sharedBgLayers, sharedPlanLayers);
        var filtered = FilterTrianglesToBounds(baseTriangles, bMin, bMax);
        var stageTriangles = new List<CollisionTriangle>(8192);
        foreach (var layer in stageBgLayers)
            AppendLayerColliders(layer, Matrix4x4.Identity, stageTriangles, depth: 0);
        foreach (var layer in stagePlanLayers)
            AppendLayerColliders(layer, Matrix4x4.Identity, stageTriangles, depth: 0);
        var filteredStage = FilterTrianglesToBounds(stageTriangles, bMin, bMax);
        filtered.AddRange(filteredStage);
        var collision = new CollisionMesh(filtered);

        // Snap mid-course red mushroom trigger points from arena floor up onto the walkable red dome cap
        for (int i = 0; i < updrafts.Count; i++)
        {
            var u = updrafts[i];
            if (!u.Label.StartsWith("Red Mushroom", StringComparison.Ordinal))
                continue;

            Vector3 trig = u.TriggerPosition;
            if (collision.RaycastDown(trig.X, trig.Y + 6.0f, trig.Z, 8.0f, out RaycastHit domeHit, walkableOnly: true))
                trig = domeHit.Point;

            updrafts[i] = u with
            {
                TriggerPosition = trig,
                FlightSeconds = FfxivPhysicsConstants.EstimateRedMushroomFlightSeconds(trig, u.DestinationPosition)
            };
        }

        return new CourseScene
        {
            Name = "The Sylphstep",
            TerritoryId = 1098,
            VariantCode = variantCode,
            StartPosition = startPos,
            Goal = goal,
            Trophies = trophies,
            Updrafts = updrafts,
            SpeedBoosts = speedBoosts,
            ActiveBoundsMin = bMin,
            ActiveBoundsMax = bMax,
            Collision = collision,
            CorridorMask = CourseCorridorMask.BuildFromCourseSeeds(bMin, bMax, filtered, "f1eb_a0_course0", startPos, goal, trophies, updrafts),
            StageGeometry = new StageGeometryIndex(filteredStage),
            SharedRouteKey = $"sylphstep:{route}"
        };
    }

    private static int CollectMarkers(
        List<LayerCommon.Layer> planLayers,
        string courseLvdLayerName,
        out Vector3 startPos,
        out CourseMarker goal,
        out List<CourseMarker> trophies,
        out List<UpdraftPad> updrafts,
        out List<Vector3> hints)
    {
        var popStarts = new List<Vector3>();
        var goalEObjs = new List<Vector3>();
        var allEventRanges = new List<(uint id, Vector3 pos, Vector3 scale, string layer)>();
        var coursePopRanges = new List<(uint id, Vector3 pos, Vector3 scale)>();
        hints = [];

        foreach (var layer in planLayers)
        {
            bool isCourseLvd = string.Equals(layer.Name, courseLvdLayerName, StringComparison.OrdinalIgnoreCase);
            foreach (var obj in layer.InstanceObjects)
            {
                Vector3 pos = ToVec3(obj.Transform.Translation);
                Vector3 scale = ToVec3(obj.Transform.Scale);

                if (obj.AssetType == LayerEntryType.PopRange && obj.Object is LayerCommon.PopRangeInstanceObject pop && pop.PopType == PopType.PC)
                {
                    if (isCourseLvd)
                        coursePopRanges.Add((obj.InstanceId, pos, scale));
                    else
                        popStarts.Add(pos);
                }
                else if (obj.AssetType == LayerEntryType.EventObject && obj.Object is LayerCommon.EventInstanceObject eo && eo.ParentData.BaseId == GoalEObjBaseId)
                {
                    if (pos.Y > -200f)
                        goalEObjs.Add(pos);
                }
                else if (obj.AssetType == LayerEntryType.EventRange)
                {
                    allEventRanges.Add((obj.InstanceId, pos, scale, layer.Name));
                }
            }
        }

        startPos = popStarts.Count > 0 ? popStarts[0] : Vector3.Zero;

        // Goal: EventRange closest to Goal EventObject
        Vector3 goalPos = goalEObjs.Count > 0 ? goalEObjs[0] : Vector3.Zero;
        CourseMarker? matchedGoal = null;
        float bestGoalDist = float.MaxValue;
        foreach (var er in allEventRanges)
        {
            if (string.Equals(er.layer, courseLvdLayerName, StringComparison.OrdinalIgnoreCase))
                continue;
            float d = Vector3.Distance(er.pos, goalPos);
            if (d < bestGoalDist && d < 5.0f)
            {
                bestGoalDist = d;
                matchedGoal = new CourseMarker(er.id, "Goal", er.pos, er.scale, MarkerKind.Goal);
            }
        }
        goal = matchedGoal ?? new CourseMarker(0, "Goal", goalPos, new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal);

        // Candidate trophies & updraft triggers in courseLvdLayerName
        trophies = [];
        var updraftTriggers = new List<(uint id, Vector3 pos, Vector3 scale)>();
        foreach (var er in allEventRanges)
        {
            if (!string.Equals(er.layer, courseLvdLayerName, StringComparison.OrdinalIgnoreCase))
                continue;

            // In Nym, scale >= 1.2 in LVD_course_* paired with PopRange are Updraft pads; 0.5..0.7 are Trophies
            if (er.scale.X >= 1.15f && coursePopRanges.Count > 0)
            {
                updraftTriggers.Add((er.id, er.pos, er.scale));
            }
            else
            {
                trophies.Add(new CourseMarker(
                    er.id,
                    $"Trophy #{trophies.Count + 1}",
                    er.pos,
                    er.scale,
                    MarkerKind.Trophy));
                hints.Add(er.pos);
            }
        }

        // Pair Nym updraft triggers with course PopRange destinations (strictly upward 1-to-1 min-total-distance matching)
        updrafts = PairUpdrafts(updraftTriggers, coursePopRanges, hints);

        hints.Add(startPos);
        hints.Add(goal.Position);
        return trophies.Count;
    }

    private static List<UpdraftPad> PairUpdrafts(
        List<(uint id, Vector3 pos, Vector3 scale)> triggers,
        List<(uint id, Vector3 pos, Vector3 scale)> pops,
        List<Vector3> hints)
    {
        var result = new List<UpdraftPad>(triggers.Count);
        if (triggers.Count == 0 || pops.Count == 0)
            return result;

        // Nym LVD_course layers author trigger EventRanges and destination PopRanges in strictly matched InstanceId order.
        if (triggers.Count == pops.Count)
        {
            var sortedTriggers = triggers.OrderBy(t => t.id).ToList();
            var sortedPops = pops.OrderBy(p => p.id).ToList();
            for (int i = 0; i < sortedTriggers.Count; i++)
            {
                var trig = sortedTriggers[i];
                var dest = sortedPops[i];
                result.Add(new UpdraftPad(
                    $"Updraft #{result.Count + 1}",
                    trig.pos,
                    trig.scale.X,
                    dest.pos,
                    FlightSeconds: FfxivPhysicsConstants.EstimateRedMushroomFlightSeconds(trig.pos, dest.pos)));
                hints.Add(trig.pos);
                hints.Add(dest.pos);
            }
            return result;
        }

        // Sylphstep (and any many-to-one launch pad courses): multiple triggers share fewer PopRange destinations
        if (triggers.Count > pops.Count)
        {
            foreach (var trig in triggers)
            {
                int bestIdx = -1;
                float bestDist = float.MaxValue;
                for (int j = 0; j < pops.Count; j++)
                {
                    if (pops[j].pos.Y <= trig.pos.Y + 0.5f)
                        continue;
                    float d = Vector3.Distance(trig.pos, pops[j].pos);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        bestIdx = j;
                    }
                }

                if (bestIdx < 0)
                {
                    for (int j = 0; j < pops.Count; j++)
                    {
                        float d = Vector3.Distance(trig.pos, pops[j].pos);
                        if (d < bestDist)
                        {
                            bestDist = d;
                            bestIdx = j;
                        }
                    }
                }

                if (bestIdx >= 0)
                {
                    var dest = pops[bestIdx];
                    result.Add(new UpdraftPad($"Updraft #{result.Count + 1}", trig.pos, trig.scale.X, dest.pos, FlightSeconds: 2.62f));
                    hints.Add(trig.pos);
                    hints.Add(dest.pos);
                }
            }
            return result;
        }

        int n = triggers.Count;
        int m = pops.Count;
        var current = new int[n];
        var best = new int[n];
        Array.Fill(best, -1);
        var used = new bool[m];
        float bestTotalDist = float.MaxValue;

        void Search(int idx, float accDist, bool requireUpward)
        {
            if (accDist >= bestTotalDist)
                return;
            if (idx == n)
            {
                bestTotalDist = accDist;
                Array.Copy(current, best, n);
                return;
            }

            for (int j = 0; j < m; j++)
            {
                if (used[j])
                    continue;
                if (requireUpward && pops[j].pos.Y <= triggers[idx].pos.Y + 0.5f)
                    continue;

                used[j] = true;
                current[idx] = j;
                Search(idx + 1, accDist + Vector3.Distance(triggers[idx].pos, pops[j].pos), requireUpward);
                used[j] = false;
            }
        }

        if (n <= 8)
            Search(0, 0f, requireUpward: true);

        if (best[0] < 0)
        {
            bestTotalDist = float.MaxValue;
            Array.Clear(used);
            if (n <= 8)
                Search(0, 0f, requireUpward: false);
        }

        if (best[0] >= 0)
        {
            for (int i = 0; i < n; i++)
            {
                var trig = triggers[i];
                var dest = pops[best[i]];
                result.Add(new UpdraftPad($"Updraft #{result.Count + 1}", trig.pos, trig.scale.X, dest.pos));
                hints.Add(trig.pos);
                hints.Add(dest.pos);
            }
        }
        else
        {
            var greedyUsed = new HashSet<int>();
            foreach (var trig in triggers)
            {
                int bestIdx = -1;
                float bestDist = float.MaxValue;
                for (int j = 0; j < m; j++)
                {
                    if (greedyUsed.Contains(j)) continue;
                    float d = Vector3.Distance(trig.pos, pops[j].pos);
                    if (d < bestDist) { bestDist = d; bestIdx = j; }
                }
                if (bestIdx >= 0)
                {
                    greedyUsed.Add(bestIdx);
                    var dest = pops[bestIdx];
                    result.Add(new UpdraftPad($"Updraft #{result.Count + 1}", trig.pos, trig.scale.X, dest.pos));
                    hints.Add(trig.pos);
                    hints.Add(dest.pos);
                }
            }
        }

        return result;
    }

    private static void AddFootholdHints(IEnumerable<LayerCommon.Layer> footholdLayers, List<Vector3> hints)
    {
        foreach (var layer in footholdLayers)
        {
            foreach (var obj in layer.InstanceObjects)
            {
                hints.Add(ToVec3(obj.Transform.Translation));
            }
        }
    }

    private static void ComputeBounds(
        Vector3 startPos,
        CourseMarker goal,
        List<CourseMarker> trophies,
        List<UpdraftPad> updrafts,
        List<Vector3> hints,
        float padXZ,
        float padY,
        out Vector3 min,
        out Vector3 max)
    {
        Vector3 bMin = startPos;
        Vector3 bMax = startPos;

        void Expand(Vector3 p)
        {
            bMin = Vector3.Min(bMin, p);
            bMax = Vector3.Max(bMax, p);
        }

        Expand(goal.Position);
        foreach (var t in trophies) Expand(t.Position);
        foreach (var u in updrafts) { Expand(u.TriggerPosition); Expand(u.DestinationPosition); }
        float markerMinY = bMin.Y;
        float markerMaxY = bMax.Y;
        foreach (var h in hints)
        {
            if (h.Y < markerMinY - 35.0f || h.Y > markerMaxY + 35.0f)
                continue;
            Expand(h);
        }

        min = bMin - new Vector3(padXZ, padY, padXZ);
        max = bMax + new Vector3(padXZ, padY, padXZ);
    }

    private void AppendTerrainListPcb(
        string listPcbPath,
        string terrainDir,
        Vector3 activeMin,
        Vector3 activeMax,
        List<CollisionTriangle> target)
    {
        var listFile = _gameData.GetFile(listPcbPath);
        if (listFile == null)
            return;

        var entries = PcbParser.ParseStreamedList(listFile.Data);
        foreach (var entry in entries)
        {
            if (entry.BoundsMax.X < activeMin.X || entry.BoundsMin.X > activeMax.X ||
                entry.BoundsMax.Z < activeMin.Z || entry.BoundsMin.Z > activeMax.Z)
            {
                continue;
            }

            string tilePath = $"{terrainDir}/tr{entry.MeshId:D4}.pcb";
            var raw = LoadPcbCached(tilePath);
            if (raw.Count > 0)
            {
                PrimitiveMeshes.AppendTransformed(raw, Matrix4x4.Identity, ColliderMaterialFlags.None, $"tr{entry.MeshId:D4}", target);
            }
        }
    }

    private void AppendLayerColliders(
        LayerCommon.Layer layer,
        Matrix4x4 parentWorld,
        List<CollisionTriangle> target,
        int depth)
    {
        if (depth > 6)
            return;

        foreach (var obj in layer.InstanceObjects)
        {
            Matrix4x4 localWorld = PrimitiveMeshes.CreateWorldMatrix(
                ToVec3(obj.Transform.Translation),
                ToVec3(obj.Transform.Rotation),
                ToVec3(obj.Transform.Scale));
            Matrix4x4 world = localWorld * parentWorld;

            switch (obj.AssetType)
            {
                case LayerEntryType.BG when obj.Object is LayerCommon.BGInstanceObject bg:
                {
                    if (bg.CollisionType == ModelCollisionType.Replace && !string.IsNullOrEmpty(bg.CollisionAssetPath))
                    {
                        var raw = LoadPcbCached(bg.CollisionAssetPath);
                        if (raw.Count > 0)
                        {
                            if (bg.CollisionAssetPath.EndsWith("w1eg_a1_arf03.pcb", StringComparison.OrdinalIgnoreCase))
                                AppendBelahdiaStatueColliders(raw, world, layer.Name, target);
                            else
                                PrimitiveMeshes.AppendTransformed(raw, world, ColliderMaterialFlags.None, layer.Name, target);
                        }
                    }
                    else if (bg.CollisionType == ModelCollisionType.Box && !string.IsNullOrEmpty(bg.AssetPath))
                    {
                        if (TryGetModelBounds(bg.AssetPath, out var mMin, out var mMax))
                        {
                            var box = PrimitiveMeshes.CreateBoxFromBounds(mMin, mMax);
                            PrimitiveMeshes.AppendTransformed(box, world, ColliderMaterialFlags.None, layer.Name, target);
                        }
                    }
                    break;
                }

                case LayerEntryType.CollisionBox when obj.Object is LayerCommon.CollisionBoxInstanceObject cb:
                {
                    if (cb.ParentData.Enabled == 0)
                        break;

                    if (!string.IsNullOrEmpty(cb.CollisionAssetPath) &&
                        cb.CollisionAssetPath.EndsWith(".pcb", StringComparison.OrdinalIgnoreCase) &&
                        _gameData.FileExists(cb.CollisionAssetPath))
                    {
                        var raw = LoadPcbCached(cb.CollisionAssetPath);
                        if (raw.Count > 0)
                            PrimitiveMeshes.AppendTransformed(raw, world, ColliderMaterialFlags.None, layer.Name, target);
                    }
                    else
                    {
                        IReadOnlyList<RawTriangle>? prim = cb.ParentData.TriggerBoxShape switch
                        {
                            TriggerBoxShape.TriggerBoxShapeBox => UnitBox,
                            TriggerBoxShape.TriggerBoxShapeCylinder => UnitCylinder,
                            TriggerBoxShape.TriggerBoxShapeSphere => UnitSphere,
                            TriggerBoxShape.TriggerBoxShapeBoard => UnitPlaneSingle,
                            TriggerBoxShape.TriggerBoxShapeBoardBothSides => UnitPlaneDouble,
                            _ => null
                        };
                        if (prim != null)
                            PrimitiveMeshes.AppendTransformed(prim, world, ColliderMaterialFlags.None, layer.Name, target);
                    }
                    break;
                }

                case LayerEntryType.SharedGroup when obj.Object is LayerCommon.SharedGroupInstanceObject sg:
                {
                    if (string.IsNullOrEmpty(sg.AssetPath))
                        break;

                    var sgb = LoadSgbCached(sg.AssetPath);
                    if (sgb == null)
                        break;

                    foreach (var lg in sgb.LayerGroups)
                    {
                        foreach (var subLayer in lg.Layers)
                            AppendLayerColliders(subLayer, world, target, depth + 1);
                    }
                    break;
                }
            }
        }
    }

    private static void AppendBelahdiaStatueColliders(
        IReadOnlyList<RawTriangle> localTriangles,
        Matrix4x4 world,
        string sourceTag,
        List<CollisionTriangle> target)
    {
        bool flipWinding = world.GetDeterminant() < 0f;
        var goalPalmCenterXZ = new Vector2(-8.3312f, -86.0889f);
        for (int i = 0; i < localTriangles.Count; i++)
        {
            RawTriangle raw = localTriangles[i];
            Vector3 a = Vector3.Transform(raw.V0, world);
            Vector3 b = Vector3.Transform(raw.V1, world);
            Vector3 c = Vector3.Transform(raw.V2, world);
            if (flipWinding)
                (b, c) = (c, b);

            Vector3 centroid = (a + b + c) / 3f;
            bool isGoalPalm = Vector2.Distance(new Vector2(centroid.X, centroid.Z), goalPalmCenterXZ) <= 4.60f &&
                              centroid.Y >= -53.20f &&
                              centroid.Y <= -50.40f;
            ColliderMaterialFlags flags = isGoalPalm
                ? raw.Flags
                : raw.Flags | ColliderMaterialFlags.ForceUnwalkable;

            var ct = new CollisionTriangle(a, b, c, flags, sourceTag);
            if (ct.Normal != Vector3.Zero)
                target.Add(ct);
        }
    }

    private LgbFile GetCachedLgb(string path)
    {
        lock (_cacheLock)
        {
            if (_lgbCache.TryGetValue(path, out var cached))
                return cached;

            var file = _gameData.GetFile<LgbFile>(path)
                       ?? throw new InvalidDataException($"Missing LGB file: {path}");
            _lgbCache[path] = file;
            return file;
        }
    }

    private List<CollisionTriangle> GetOrBuildRouteBaseTriangles(
        LeapMapKind map,
        int route,
        string listPcbPath,
        string terrainDir,
        IEnumerable<LayerCommon.Layer> sharedBgLayers,
        IEnumerable<LayerCommon.Layer> sharedPlanLayers)
    {
        lock (_cacheLock)
        {
            var key = (map, route);
            if (_routeBaseTriangleCache.TryGetValue(key, out var cached))
                return cached;

            var triangles = new List<CollisionTriangle>(65536);
            AppendTerrainListPcb(listPcbPath, terrainDir, new Vector3(-1e5f), new Vector3(1e5f), triangles);
            foreach (var layer in sharedBgLayers)
                AppendLayerColliders(layer, Matrix4x4.Identity, triangles, depth: 0);
            foreach (var layer in sharedPlanLayers)
                AppendLayerColliders(layer, Matrix4x4.Identity, triangles, depth: 0);

            _routeBaseTriangleCache[key] = triangles;
            return triangles;
        }
    }

    private List<RawTriangle> LoadPcbCached(string path)
    {
        if (_pcbCache.TryGetValue(path, out var cached))
            return cached;

        var file = _gameData.FileExists(path) ? _gameData.GetFile(path) : null;
        var parsed = file != null ? PcbParser.ParseMeshPcb(file.Data) : [];
        _pcbCache[path] = parsed;
        return parsed;
    }

    private bool TryGetModelBounds(string mdlPath, out Vector3 min, out Vector3 max)
    {
        if (_mdlBoundsCache.TryGetValue(mdlPath, out var cached))
        {
            min = cached.Min;
            max = cached.Max;
            return true;
        }

        if (_gameData.FileExists(mdlPath))
        {
            var mdl = _gameData.GetFile<MdlFile>(mdlPath);
            if (mdl != null)
            {
                var mbb = mdl.ModelBoundingBoxes;
                var mMin = new Vector3(mbb.Min[0], mbb.Min[1], mbb.Min[2]);
                var mMax = new Vector3(mbb.Max[0], mbb.Max[1], mbb.Max[2]);
                if (mMax.X > mMin.X + 1e-4f && mMax.Y > mMin.Y + 1e-4f && mMax.Z > mMin.Z + 1e-4f)
                {
                    min = mMin;
                    max = mMax;
                }
                else
                {
                    var bb = mdl.BoundingBoxes;
                    min = new Vector3(bb.Min[0], bb.Min[1], bb.Min[2]);
                    max = new Vector3(bb.Max[0], bb.Max[1], bb.Max[2]);
                }
                _mdlBoundsCache[mdlPath] = (min, max);
                return true;
            }
        }

        min = default;
        max = default;
        return false;
    }

    private SgbFile? LoadSgbCached(string path)
    {
        if (_sgbCache.TryGetValue(path, out var cached))
            return cached;

        var sgb = _gameData.FileExists(path) ? _gameData.GetFile<SgbFile>(path) : null;
        _sgbCache[path] = sgb;
        return sgb;
    }

    private static List<CollisionTriangle> FilterTrianglesToBounds(List<CollisionTriangle> all, Vector3 bMin, Vector3 bMax)
    {
        var result = new List<CollisionTriangle>(all.Count / 2 + 128);
        foreach (var t in all)
        {
            if (t.AabbMax.X >= bMin.X && t.AabbMin.X <= bMax.X &&
                t.AabbMax.Y >= bMin.Y && t.AabbMin.Y <= bMax.Y &&
                t.AabbMax.Z >= bMin.Z && t.AabbMin.Z <= bMax.Z)
            {
                result.Add(t);
            }
        }
        return result;
    }

    private static Vector3 ToVec3(Lumina.Data.Parsing.Common.Vector3 v) => new(v.X, v.Y, v.Z);
}
