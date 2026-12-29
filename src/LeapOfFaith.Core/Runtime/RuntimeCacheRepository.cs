using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Runtime;

public sealed record VariantCandidateScore(
    string VariantCode,
    int MatchedCount,
    int TotalInputCount,
    float MeanError,
    List<int> MatchedSlotIndices);

public sealed record VariantMatchResult(
    uint TerritoryId,
    string VariantCode,
    int MatchedCount,
    int TotalInputCount,
    float MeanError,
    int SecondBestMatchedCount,
    float SecondBestMeanError,
    int Margin,
    bool IsConfident,
    List<int> MatchedSlotIndices,
    IReadOnlyList<VariantCandidateScore> RankedCandidates);

/// <summary>
/// Runtime index over either a packed binary RuntimeCacheArchive or a directory of *.poi.json files.
/// Provides fast variant disambiguation and (TerritoryId, VariantCode, MovementProfile) table retrieval.
/// </summary>
public sealed class RuntimeCacheRepository
{
    private readonly RuntimeCacheArchive? _archive;
    private readonly Dictionary<(uint TerritoryId, string VariantCode, MovementProfile Profile), MacroPoiTable> _tables = new();
    private readonly Dictionary<uint, List<VariantIndexEntry>> _variantsByTerritory = new();
    private readonly object _loadLock = new();

    private sealed record VariantIndexEntry(
        uint TerritoryId,
        string VariantCode,
        IReadOnlyList<MacroPoiSlot> Slots,
        Vector3 StartPosition,
        Vector3 GoalFloorPosition);

    public int VariantCount { get; }
    public int TableCount { get; }
    public string SourceDescription { get; }

    private RuntimeCacheRepository(
        RuntimeCacheArchive? archive,
        Dictionary<(uint, string, MovementProfile), MacroPoiTable>? jsonTables,
        Dictionary<uint, List<VariantIndexEntry>> variantsByTerritory,
        int tableCount,
        string sourceDescription)
    {
        _archive = archive;
        if (jsonTables != null)
        {
            foreach (var kv in jsonTables)
                _tables[kv.Key] = kv.Value;
        }
        _variantsByTerritory = variantsByTerritory;
        TableCount = tableCount;
        SourceDescription = sourceDescription;
        VariantCount = variantsByTerritory.Values.Sum(v => v.Count);
    }

    public static RuntimeCacheRepository LoadFromArchive(string archivePath)
    {
        var archive = RuntimeCacheArchive.LoadFromFile(archivePath);
        var byTerritory = new Dictionary<uint, List<VariantIndexEntry>>();

        foreach (var grp in archive.Entries.GroupBy(e => (e.TerritoryId, e.VariantCode)))
        {
            var canonical = grp.FirstOrDefault(e => e.Profile == MovementProfile.Jog) ?? grp.First();
            if (!byTerritory.TryGetValue(canonical.TerritoryId, out var list))
            {
                list = [];
                byTerritory[canonical.TerritoryId] = list;
            }
            list.Add(new VariantIndexEntry(
                canonical.TerritoryId,
                canonical.VariantCode,
                canonical.Slots,
                canonical.StartPosition,
                canonical.GoalFloorPosition));
        }

        foreach (var list in byTerritory.Values)
            list.Sort((a, b) => string.Compare(a.VariantCode, b.VariantCode, StringComparison.OrdinalIgnoreCase));

        return new RuntimeCacheRepository(archive, null, byTerritory, archive.Entries.Count, Path.GetFullPath(archivePath));
    }

    public static RuntimeCacheRepository LoadFromJsonDirectory(string cacheDir)
    {
        if (!Directory.Exists(cacheDir))
            throw new DirectoryNotFoundException($"Cache directory not found: {cacheDir}");

        var tables = new Dictionary<(uint, string, MovementProfile), MacroPoiTable>();
        foreach (string path in Directory.GetFiles(cacheDir, "*.poi.json", SearchOption.TopDirectoryOnly)
                     .OrderBy(Path.GetFileName, StringComparer.OrdinalIgnoreCase))
        {
            var tbl = MacroPoiTable.LoadJson(path);
            tables[(tbl.TerritoryId, tbl.VariantCode, tbl.Profile)] = tbl;
        }

        var byTerritory = new Dictionary<uint, List<VariantIndexEntry>>();
        foreach (var grp in tables.Values.GroupBy(t => (t.TerritoryId, t.VariantCode)))
        {
            var canonical = grp.FirstOrDefault(t => t.Profile == MovementProfile.Jog) ?? grp.First();
            if (!byTerritory.TryGetValue(canonical.TerritoryId, out var list))
            {
                list = [];
                byTerritory[canonical.TerritoryId] = list;
            }
            list.Add(new VariantIndexEntry(
                canonical.TerritoryId,
                canonical.VariantCode,
                canonical.Slots,
                canonical.StartVec,
                canonical.GoalFloorVec));
        }

        foreach (var list in byTerritory.Values)
            list.Sort((a, b) => string.Compare(a.VariantCode, b.VariantCode, StringComparison.OrdinalIgnoreCase));

        return new RuntimeCacheRepository(null, tables, byTerritory, tables.Count, Path.GetFullPath(cacheDir));
    }

    public static RuntimeCacheRepository FromTables(IEnumerable<MacroPoiTable> tables, string sourceDescription = "InMemory")
    {
        ArgumentNullException.ThrowIfNull(tables);

        var map = new Dictionary<(uint, string, MovementProfile), MacroPoiTable>();
        foreach (var tbl in tables)
        {
            if (tbl == null)
                continue;
            tbl.EnsureIndex();
            map[(tbl.TerritoryId, tbl.VariantCode, tbl.Profile)] = tbl;
        }

        var byTerritory = new Dictionary<uint, List<VariantIndexEntry>>();
        foreach (var grp in map.Values.GroupBy(t => (t.TerritoryId, t.VariantCode)))
        {
            var canonical = grp.FirstOrDefault(t => t.Profile == MovementProfile.Jog) ?? grp.First();
            if (!byTerritory.TryGetValue(canonical.TerritoryId, out var list))
            {
                list = [];
                byTerritory[canonical.TerritoryId] = list;
            }
            list.Add(new VariantIndexEntry(
                canonical.TerritoryId,
                canonical.VariantCode,
                canonical.Slots,
                canonical.StartVec,
                canonical.GoalFloorVec));
        }

        foreach (var list in byTerritory.Values)
            list.Sort((a, b) => string.Compare(a.VariantCode, b.VariantCode, StringComparison.OrdinalIgnoreCase));

        return new RuntimeCacheRepository(null, map, byTerritory, map.Count, sourceDescription);
    }

    public static RuntimeCacheRepository LoadAuto(string pathOrDir)
    {
        if (File.Exists(pathOrDir))
            return LoadFromArchive(pathOrDir);

        if (Directory.Exists(pathOrDir))
        {
            string defaultBin = Path.Combine(pathOrDir, "leap_runtime_cache.bin");
            if (File.Exists(defaultBin))
                return LoadFromArchive(defaultBin);
            return LoadFromJsonDirectory(pathOrDir);
        }

        throw new FileNotFoundException($"Runtime cache archive or directory not found: '{pathOrDir}'.");
    }

    public bool HasTerritory(uint territoryId) =>
        _variantsByTerritory.TryGetValue(territoryId, out var list) && list.Count > 0;

    public IReadOnlyList<string> GetVariantCodes(uint territoryId) =>
        _variantsByTerritory.TryGetValue(territoryId, out var list)
            ? list.Select(v => v.VariantCode).ToList()
            : Array.Empty<string>();

    public MacroPoiTable? GetTable(uint territoryId, string variantCode, MovementProfile profile)
    {
        var key = (territoryId, variantCode, profile);
        lock (_loadLock)
        {
            if (_tables.TryGetValue(key, out var cached))
                return cached;

            if (_archive != null)
            {
                var loaded = _archive.LoadTable(territoryId, variantCode, profile);
                if (loaded != null)
                {
                    _tables[key] = loaded;
                    return loaded;
                }
            }
        }

        return null;
    }

    public VariantMatchResult? MatchVariant(
        uint territoryId,
        IReadOnlyList<Vector3> spawnedTrophyPositions,
        float maxSnapDistance = 1.25f,
        int minRequiredMatches = 3)
    {
        if (spawnedTrophyPositions.Count == 0 ||
            !_variantsByTerritory.TryGetValue(territoryId, out var variants) ||
            variants.Count == 0)
        {
            return null;
        }

        var candidates = new List<VariantCandidateScore>(variants.Count);
        foreach (var v in variants)
        {
            int matchedCount = 0;
            float sumErr = 0f;
            var usedSlots = new HashSet<int>();
            var matchedSlots = new List<int>();

            foreach (var pos in spawnedTrophyPositions)
            {
                int bestSlot = -1;
                float bestDist = float.MaxValue;
                for (int s = 0; s < v.Slots.Count; s++)
                {
                    if (usedSlots.Contains(s))
                        continue;
                    float d = Vector3.Distance(pos, v.Slots[s].PositionVec);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        bestSlot = s;
                    }
                }

                if (bestSlot >= 0 && bestDist <= maxSnapDistance)
                {
                    usedSlots.Add(bestSlot);
                    matchedSlots.Add(bestSlot);
                    matchedCount++;
                    sumErr += bestDist;
                }
            }

            if (matchedCount > 0)
            {
                matchedSlots.Sort();
                candidates.Add(new VariantCandidateScore(
                    v.VariantCode,
                    matchedCount,
                    spawnedTrophyPositions.Count,
                    sumErr / matchedCount,
                    matchedSlots));
            }
        }

        if (candidates.Count == 0)
            return null;

        candidates.Sort((a, b) =>
        {
            int cmp = b.MatchedCount.CompareTo(a.MatchedCount);
            if (cmp != 0)
                return cmp;
            cmp = a.MeanError.CompareTo(b.MeanError);
            if (cmp != 0)
                return cmp;
            return string.Compare(a.VariantCode, b.VariantCode, StringComparison.OrdinalIgnoreCase);
        });

        var best = candidates[0];
        var second = candidates.Count > 1 ? candidates[1] : null;
        int secondCount = second?.MatchedCount ?? 0;
        float secondErr = second?.MeanError ?? float.PositiveInfinity;
        int margin = best.MatchedCount - secondCount;

        bool isConfident =
            best.MatchedCount >= minRequiredMatches &&
            best.MeanError <= maxSnapDistance &&
            best.MatchedCount >= spawnedTrophyPositions.Count - 1 &&
            (candidates.Count == 1 ||
             margin >= 1 ||
             (margin == 0 && secondErr - best.MeanError >= 0.25f) ||
             (best.MatchedCount >= 5 && best.MeanError <= 0.35f));

        return new VariantMatchResult(
            territoryId,
            best.VariantCode,
            best.MatchedCount,
            best.TotalInputCount,
            best.MeanError,
            secondCount,
            secondErr,
            margin,
            isConfident,
            best.MatchedSlotIndices,
            candidates);
    }
}
