using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Core.V3;

public readonly record struct VariantStageProbeResult(bool ExpectHit, float ExpectedFloorY);

public sealed record VariantProbeEntry(
    string VariantCode,
    float[] StartPosition,
    float[] GoalPosition,
    List<float[]> CandidateTrophySlots,
    List<VariantStageProbeResult> ProbeExpectations);

public sealed record TerritoryProbeTable(
    uint TerritoryId,
    string MapSlug,
    List<float[]> ProbeOrigins,
    List<VariantProbeEntry> Variants);

public sealed record VariantProbeCandidateScore(
    string VariantCode,
    int MatchedTrophies,
    int MatchedProbes,
    int MismatchedProbes,
    int TotalScore,
    float TrophyMeanError,
    List<int> MatchedSlotIndices);

public sealed record VariantProbeMatch(
    uint TerritoryId,
    string VariantCode,
    bool IsConfident,
    int MatchedTrophies,
    int MatchedProbes,
    int MismatchedProbes,
    int Margin,
    float TrophyMeanError,
    List<int> MatchedSlotIndices,
    IReadOnlyList<VariantProbeCandidateScore> RankedCandidates);

/// <summary>
/// Tiny bundled signature catalog (~5-15 KB JSON for all 27 variants) for Tier-1 Zero-Bake.
/// Disambiguates active course variant (1-1..3-3) at t &lt; 0.05s via near-spawn BGCollisionModule
/// raycast probes even when distant trophies have not yet entered the 105y server AOI.
/// </summary>
public sealed class VariantStageProbeCatalog
{
    public const int SchemaVersion = 1;
    public const float ProbeOriginOffsetY = 0.80f;
    public const float ProbeMaxDistY = 1.60f;
    public const float FloorMatchToleranceY = 0.24f;

    public int Version { get; set; } = SchemaVersion;
    public List<TerritoryProbeTable> Territories { get; set; } = [];

    private static readonly JsonSerializerOptions CompactJson = new()
    {
        WriteIndented = false
    };

    public void SaveJson(string path)
    {
        string? dir = Path.GetDirectoryName(Path.GetFullPath(path));
        if (!string.IsNullOrEmpty(dir))
            Directory.CreateDirectory(dir);
        File.WriteAllText(path, JsonSerializer.Serialize(this, CompactJson));
    }

    public static VariantStageProbeCatalog LoadJson(string path)
    {
        string json = File.ReadAllText(path);
        return JsonSerializer.Deserialize<VariantStageProbeCatalog>(json, CompactJson)
               ?? throw new InvalidDataException($"Failed to parse VariantStageProbeCatalog from '{path}'.");
    }

    public static VariantStageProbeCatalog LoadJsonStream(Stream stream)
    {
        return JsonSerializer.Deserialize<VariantStageProbeCatalog>(stream, CompactJson)
               ?? throw new InvalidDataException("Failed to parse VariantStageProbeCatalog from stream.");
    }

    public TerritoryProbeTable? GetTerritory(uint territoryId) =>
        Territories.FirstOrDefault(t => t.TerritoryId == territoryId);

    public static TerritoryProbeTable BuildTerritoryTable(
        uint territoryId,
        string mapSlug,
        IReadOnlyList<CourseScene> variantScenes,
        float maxProbeDistXZ = 95.0f,
        int maxProbes = 12)
    {
        if (variantScenes.Count == 0)
            throw new ArgumentException("variantScenes must be non-empty.", nameof(variantScenes));

        // Gather anchor origins where the player is guaranteed to have loaded BGCollision early
        var anchorOrigins = new List<Vector3>();
        if (LeapOfFaithProtocolConstants.TryGetEntryLaunchPadSpec(territoryId, out var padSpec))
            anchorOrigins.Add(padSpec.SpawnOrigin);

        foreach (var sc in variantScenes)
        {
            if (anchorOrigins.All(a => HorizontalDist(a, sc.StartPosition) > 8.0f))
                anchorOrigins.Add(sc.StartPosition);
            if (sc.Updrafts.Count > 0)
            {
                Vector3 dest = sc.Updrafts[0].DestinationPosition;
                if (anchorOrigins.All(a => HorizontalDist(a, dest) > 8.0f))
                    anchorOrigins.Add(dest);
            }
        }

        // Deduplicate candidate XZ probe locations on a 1.5y grid
        var gridSeen = new HashSet<(int, int, int)>();
        var candidates = new List<Vector3>(1024);
        const float cellXZ = 1.50f;
        const float cellY = 1.50f;

        foreach (var sc in variantScenes)
        {
            var tris = sc.Collision.Triangles;
            for (int ti = 0; ti < tris.Count; ti++)
            {
                var tri = tris[ti];
                if (!tri.IsWalkable)
                    continue;

                Vector3 c = tri.Centroid;
                bool inRange = false;
                for (int ai = 0; ai < anchorOrigins.Count; ai++)
                {
                    if (HorizontalDist(anchorOrigins[ai], c) <= maxProbeDistXZ)
                    {
                        inRange = true;
                        break;
                    }
                }
                if (!inRange)
                    continue;

                // Prioritize dynamic/variant-authored triangles when available by checking centroid raycast
                var key = (
                    (int)MathF.Round(c.X / cellXZ),
                    (int)MathF.Round(c.Y / cellY),
                    (int)MathF.Round(c.Z / cellXZ));
                if (!gridSeen.Add(key))
                    continue;

                candidates.Add(new Vector3(c.X, c.Y + ProbeOriginOffsetY, c.Z));
            }
        }

        // Evaluate signature across all variants and keep discriminative origins only
        int vCount = variantScenes.Count;
        var discCandidates = new List<(Vector3 Origin, VariantStageProbeResult[] Sig, float MinAnchorDist)>();
        for (int ci = 0; ci < candidates.Count; ci++)
        {
            Vector3 origin = candidates[ci];
            var sig = new VariantStageProbeResult[vCount];
            bool allSame = true;

            for (int vi = 0; vi < vCount; vi++)
            {
                bool hit = variantScenes[vi].Collision.RaycastDown(
                    origin.X, origin.Y, origin.Z, ProbeMaxDistY, out RaycastHit rh, walkableOnly: true);
                sig[vi] = new VariantStageProbeResult(hit, hit ? rh.Point.Y : 0f);
                if (vi > 0 && !ResultsMatch(sig[0], sig[vi]))
                    allSame = false;
            }

            if (allSame)
                continue;

            float minDist = anchorOrigins.Min(a => HorizontalDist(a, origin));
            discCandidates.Add((origin, sig, minDist));
        }

        // Greedy set-cover picking probes maximizing pairwise separation (then preferring closer origins)
        var separated = new bool[vCount, vCount];
        var chosen = new List<(Vector3 Origin, VariantStageProbeResult[] Sig)>();
        var used = new bool[discCandidates.Count];

        while (chosen.Count < maxProbes)
        {
            int bestIdx = -1;
            int bestGain = 0;
            float bestDist = float.MaxValue;

            for (int ci = 0; ci < discCandidates.Count; ci++)
            {
                if (used[ci])
                    continue;

                var cand = discCandidates[ci];
                if (chosen.Any(ch => HorizontalDist(ch.Origin, cand.Origin) < 2.0f && MathF.Abs(ch.Origin.Y - cand.Origin.Y) < 2.0f))
                    continue;

                int gain = 0;
                for (int i = 0; i < vCount; i++)
                {
                    for (int j = i + 1; j < vCount; j++)
                    {
                        if (!separated[i, j] && !ResultsMatch(cand.Sig[i], cand.Sig[j]))
                            gain++;
                    }
                }

                if (gain > bestGain || (gain == bestGain && gain > 0 && cand.MinAnchorDist < bestDist))
                {
                    bestGain = gain;
                    bestIdx = ci;
                    bestDist = cand.MinAnchorDist;
                }
            }

            if (bestIdx < 0)
                break;

            used[bestIdx] = true;
            var picked = discCandidates[bestIdx];
            chosen.Add((picked.Origin, picked.Sig));
            for (int i = 0; i < vCount; i++)
            {
                for (int j = i + 1; j < vCount; j++)
                {
                    if (!ResultsMatch(picked.Sig[i], picked.Sig[j]))
                        separated[i, j] = true;
                }
            }

            // Continue adding up to maxProbes for redundancy once all pairs are separated? Stop early if >= 8 probes and 100% separated.
            bool allSeparated = true;
            for (int i = 0; i < vCount && allSeparated; i++)
                for (int j = i + 1; j < vCount; j++)
                    if (!separated[i, j]) { allSeparated = false; break; }
            if (allSeparated && chosen.Count >= 8)
                break;
        }

        // Fallback: if some pairs remain unseparated after >= 2.0y filter, relax to 0.5y once
        var originsArr = chosen.Select(c => new[] { Round3(c.Origin.X), Round3(c.Origin.Y), Round3(c.Origin.Z) }).ToList();
        var entries = new List<VariantProbeEntry>(vCount);
        for (int vi = 0; vi < vCount; vi++)
        {
            var sc = variantScenes[vi];
            var expectations = new List<VariantStageProbeResult>(chosen.Count);
            for (int pi = 0; pi < chosen.Count; pi++)
            {
                var r = chosen[pi].Sig[vi];
                expectations.Add(new VariantStageProbeResult(r.ExpectHit, r.ExpectHit ? Round3(r.ExpectedFloorY) : 0f));
            }
            entries.Add(new VariantProbeEntry(
                sc.VariantCode,
                [Round3(sc.StartPosition.X), Round3(sc.StartPosition.Y), Round3(sc.StartPosition.Z)],
                [Round3(sc.Goal.Position.X), Round3(sc.Goal.Position.Y), Round3(sc.Goal.Position.Z)],
                sc.Trophies.Select(t => new[] { Round3(t.Position.X), Round3(t.Position.Y), Round3(t.Position.Z) }).ToList(),
                expectations));
        }

        return new TerritoryProbeTable(territoryId, mapSlug, originsArr, entries);
    }

    public static (int SeparatedPairs, int TotalPairs) MeasurePairwiseSeparation(TerritoryProbeTable table)
    {
        int n = table.Variants.Count;
        int total = 0, sep = 0;
        for (int i = 0; i < n; i++)
        {
            for (int j = i + 1; j < n; j++)
            {
                total++;
                bool diff = false;
                for (int p = 0; p < table.ProbeOrigins.Count; p++)
                {
                    if (!ResultsMatch(table.Variants[i].ProbeExpectations[p], table.Variants[j].ProbeExpectations[p]))
                    {
                        diff = true;
                        break;
                    }
                }
                if (diff) sep++;
            }
        }
        return (sep, total);
    }

    public VariantProbeMatch? DisambiguateVariant(
        uint territoryId,
        IReadOnlyList<Vector3> visibleTrophies,
        Func<Vector3, (bool Hit, float FloorY)>? liveRaycastProbe,
        float maxTrophySnapDist = 1.25f)
    {
        var table = GetTerritory(territoryId);
        if (table == null || table.Variants.Count == 0)
            return null;

        // Evaluate each live probe once
        var liveResults = new VariantStageProbeResult?[table.ProbeOrigins.Count];
        if (liveRaycastProbe != null)
        {
            for (int p = 0; p < table.ProbeOrigins.Count; p++)
            {
                var o = table.ProbeOrigins[p];
                var (hit, fy) = liveRaycastProbe(new Vector3(o[0], o[1], o[2]));
                liveResults[p] = new VariantStageProbeResult(hit, fy);
            }
        }

        var ranked = new List<VariantProbeCandidateScore>(table.Variants.Count);
        foreach (var v in table.Variants)
        {
            int matchedTr = 0;
            float errSum = 0f;
            var usedSlots = new HashSet<int>();
            var matchedSlots = new List<int>();

            for (int ti = 0; ti < visibleTrophies.Count; ti++)
            {
                Vector3 tp = visibleTrophies[ti];
                int bestSlot = -1;
                float bestD = float.MaxValue;
                for (int si = 0; si < v.CandidateTrophySlots.Count; si++)
                {
                    if (usedSlots.Contains(si))
                        continue;
                    var sp = v.CandidateTrophySlots[si];
                    float d = Vector3.Distance(tp, new Vector3(sp[0], sp[1], sp[2]));
                    if (d < bestD)
                    {
                        bestD = d;
                        bestSlot = si;
                    }
                }
                if (bestSlot >= 0 && bestD <= maxTrophySnapDist)
                {
                    usedSlots.Add(bestSlot);
                    matchedSlots.Add(bestSlot);
                    matchedTr++;
                    errSum += bestD;
                }
            }
            matchedSlots.Sort();

            int matchedPr = 0;
            int mismatchedPr = 0;
            if (liveRaycastProbe != null)
            {
                for (int p = 0; p < liveResults.Length; p++)
                {
                    if (!liveResults[p].HasValue)
                        continue;
                    if (ResultsMatch(liveResults[p]!.Value, v.ProbeExpectations[p]))
                        matchedPr++;
                    else
                        mismatchedPr++;
                }
            }

            int score = matchedTr * 100 + matchedPr * 25 - mismatchedPr * 35;
            ranked.Add(new VariantProbeCandidateScore(
                v.VariantCode,
                matchedTr,
                matchedPr,
                mismatchedPr,
                score,
                matchedTr > 0 ? errSum / matchedTr : float.PositiveInfinity,
                matchedSlots));
        }

        ranked.Sort((a, b) =>
        {
            int cmp = b.TotalScore.CompareTo(a.TotalScore);
            if (cmp != 0) return cmp;
            cmp = b.MatchedTrophies.CompareTo(a.MatchedTrophies);
            if (cmp != 0) return cmp;
            cmp = a.TrophyMeanError.CompareTo(b.TrophyMeanError);
            if (cmp != 0) return cmp;
            return string.Compare(a.VariantCode, b.VariantCode, StringComparison.OrdinalIgnoreCase);
        });

        var best = ranked[0];
        var second = ranked.Count > 1 ? ranked[1] : null;
        int margin = second != null ? best.TotalScore - second.TotalScore : best.TotalScore;

        bool confident =
            (best.MatchedProbes > 0 && best.MismatchedProbes == 0 && margin >= 25) ||
            (best.MatchedTrophies >= 3 && margin >= 100) ||
            (best.MatchedTrophies >= 1 && best.MatchedProbes >= 2 && margin >= 50) ||
            (second == null && (best.MatchedProbes > 0 || best.MatchedTrophies > 0));

        return new VariantProbeMatch(
            territoryId,
            best.VariantCode,
            confident,
            best.MatchedTrophies,
            best.MatchedProbes,
            best.MismatchedProbes,
            margin,
            best.TrophyMeanError,
            best.MatchedSlotIndices,
            ranked);
    }

    public static bool ResultsMatch(VariantStageProbeResult a, VariantStageProbeResult b) =>
        a.ExpectHit == b.ExpectHit && (!a.ExpectHit || MathF.Abs(a.ExpectedFloorY - b.ExpectedFloorY) <= FloorMatchToleranceY);

    private static float HorizontalDist(Vector3 a, Vector3 b) =>
        MathF.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Z - b.Z) * (a.Z - b.Z));

    private static float Round3(float v) => MathF.Round(v, 3);
}
