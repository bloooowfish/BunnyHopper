using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Numerics;
using System.Text.Json;

namespace LeapOfFaith.Core.Geometry;

/// <summary>
/// Reconstructs full lossless CourseScene instances directly from packaged *_all9.meta.json
/// and *_all9.tris.bin.gz pools (&lt;9fBHH 41-byte records), allowing unit tests and offline tools
/// to run against all 27 real course meshes without a local FFXIV SqPack installation.
/// </summary>
public static class ScenePoolLoader
{
    public const int BinaryRecordSizeBytes = 41;

    public static string? TryFindScenesDirectory(string? startDirectory = null)
    {
        string? cur = string.IsNullOrWhiteSpace(startDirectory)
            ? Directory.GetCurrentDirectory()
            : Path.GetFullPath(startDirectory);

        for (int depth = 0; depth < 8 && !string.IsNullOrEmpty(cur); depth++)
        {
            string candidate = Path.Combine(cur, "data", "scenes");
            if (File.Exists(Path.Combine(candidate, "nym_all9.meta.json")) &&
                File.Exists(Path.Combine(candidate, "nym_all9.tris.bin.gz")))
            {
                return candidate;
            }
            cur = Path.GetDirectoryName(cur);
        }

        cur = AppContext.BaseDirectory;
        for (int depth = 0; depth < 10 && !string.IsNullOrEmpty(cur); depth++)
        {
            string candidate = Path.Combine(cur, "data", "scenes");
            if (File.Exists(Path.Combine(candidate, "nym_all9.meta.json")) &&
                File.Exists(Path.Combine(candidate, "nym_all9.tris.bin.gz")))
            {
                return candidate;
            }
            cur = Path.GetDirectoryName(cur);
        }

        return null;
    }

    public static CourseScene LoadVariantScene(string scenesDir, string mapKey, string variantCode)
    {
        string normMap = NormalizeMapKey(mapKey);
        string metaPath = Path.Combine(scenesDir, $"{normMap}_all9.meta.json");
        string binPath = Path.Combine(scenesDir, $"{normMap}_all9.tris.bin.gz");

        if (!File.Exists(metaPath))
            throw new FileNotFoundException($"Scene pool metadata not found: {metaPath}", metaPath);
        if (!File.Exists(binPath))
            throw new FileNotFoundException($"Scene pool triangle archive not found: {binPath}", binPath);

        using var doc = JsonDocument.Parse(File.ReadAllBytes(metaPath));
        var root = doc.RootElement;
        uint territoryId = root.GetProperty("territoryId").GetUInt32();
        int poolTriCount = root.GetProperty("uniqueTriangleCount").GetInt32();
        string[] tags = root.GetProperty("sourceTags")
            .EnumerateArray()
            .Select(e => e.GetString() ?? string.Empty)
            .ToArray();

        JsonElement? targetVariant = null;
        int variantIdx = -1;
        foreach (var el in root.GetProperty("variantScenes").EnumerateArray())
        {
            if (string.Equals(el.GetProperty("variantCode").GetString(), variantCode, StringComparison.OrdinalIgnoreCase))
            {
                targetVariant = el;
                variantIdx = el.GetProperty("variantIndex").GetInt32();
                break;
            }
        }

        if (!targetVariant.HasValue || variantIdx < 0)
            throw new InvalidOperationException($"Variant '{variantCode}' not found in '{metaPath}'.");

        var vs = targetVariant.Value;
        int expectedUnique = vs.TryGetProperty("uniqueTriangleCount", out var uProp) ? uProp.GetInt32() : 32768;
        int bitMask = 1 << variantIdx;

        var tris = new List<CollisionTriangle>(expectedUnique);
        using (var fs = File.OpenRead(binPath))
        using (var gz = new GZipStream(fs, CompressionMode.Decompress))
        using (var br = new BinaryReader(gz))
        {
            for (int i = 0; i < poolTriCount; i++)
            {
                var v0 = new Vector3(br.ReadSingle(), br.ReadSingle(), br.ReadSingle());
                var v1 = new Vector3(br.ReadSingle(), br.ReadSingle(), br.ReadSingle());
                var v2 = new Vector3(br.ReadSingle(), br.ReadSingle(), br.ReadSingle());
                var flags = (ColliderMaterialFlags)br.ReadByte();
                ushort tagIdx = br.ReadUInt16();
                ushort mask = br.ReadUInt16();
                if ((mask & bitMask) != 0)
                {
                    string tag = tagIdx < tags.Length ? tags[tagIdx] : string.Empty;
                    tris.Add(new CollisionTriangle(v0, v1, v2, flags, tag));
                }
            }
        }

        var goal = ReadMarker(vs.GetProperty("goal"), MarkerKind.Goal);
        var trophies = new List<CourseMarker>();
        if (vs.TryGetProperty("trophies", out var trArr))
        {
            foreach (var tEl in trArr.EnumerateArray())
                trophies.Add(ReadMarker(tEl, MarkerKind.Trophy));
        }

        var updrafts = new List<UpdraftPad>();
        if (vs.TryGetProperty("updrafts", out var upArr))
        {
            foreach (var uEl in upArr.EnumerateArray())
            {
                updrafts.Add(new UpdraftPad(
                    uEl.GetProperty("label").GetString() ?? "Updraft",
                    ReadVec3(uEl.GetProperty("triggerPosition")),
                    uEl.GetProperty("triggerRadius").GetSingle(),
                    ReadVec3(uEl.GetProperty("destinationPosition")),
                    uEl.TryGetProperty("flightSeconds", out var fsEl) ? fsEl.GetSingle() : 2.5f,
                    uEl.TryGetProperty("cyclePeriodSeconds", out var cpEl) ? cpEl.GetSingle() : 0f));
            }
        }

        var speedBoosts = new List<SpeedBoostPad>();
        if (vs.TryGetProperty("speedBoosts", out var sbArr))
        {
            foreach (var sEl in sbArr.EnumerateArray())
            {
                speedBoosts.Add(new SpeedBoostPad(
                    sEl.GetProperty("label").GetString() ?? "SpeedBoost",
                    ReadVec3(sEl.GetProperty("triggerPosition")),
                    sEl.GetProperty("triggerRadius").GetSingle(),
                    sEl.TryGetProperty("statusId", out var stEl) ? stEl.GetUInt32() : 3512u,
                    sEl.TryGetProperty("boostSpeed", out var bsEl) ? bsEl.GetSingle() : 11.9f,
                    sEl.TryGetProperty("durationSeconds", out var dsEl) ? dsEl.GetSingle() : 15.0f,
                    sEl.TryGetProperty("cyclePeriodSeconds", out var scEl) ? scEl.GetSingle() : 10.07f));
            }
        }

        return new CourseScene
        {
            Name = vs.GetProperty("name").GetString() ?? normMap,
            TerritoryId = territoryId,
            VariantCode = vs.GetProperty("variantCode").GetString() ?? variantCode,
            StartPosition = ReadVec3(vs.GetProperty("startPosition")),
            Goal = goal,
            Trophies = trophies,
            Updrafts = updrafts,
            SpeedBoosts = speedBoosts,
            ActiveBoundsMin = ReadVec3(vs.GetProperty("activeBoundsMin")),
            ActiveBoundsMax = ReadVec3(vs.GetProperty("activeBoundsMax")),
            Collision = new CollisionMesh(tris)
        };
    }

    private static string NormalizeMapKey(string mapKey)
    {
        string lower = mapKey.Trim().ToLowerInvariant();
        if (lower.Contains("belahdia") || lower == "792")
            return "belahdia";
        if (lower.Contains("nym") || lower == "899")
            return "nym";
        if (lower.Contains("sylph") || lower == "1098")
            return "sylphstep";
        return lower;
    }

    private static CourseMarker ReadMarker(JsonElement el, MarkerKind fallbackKind)
    {
        uint inst = el.TryGetProperty("instanceId", out var idEl) ? idEl.GetUInt32() : 0u;
        string label = el.TryGetProperty("label", out var lbEl) ? (lbEl.GetString() ?? fallbackKind.ToString()) : fallbackKind.ToString();
        Vector3 pos = ReadVec3(el.GetProperty("position"));
        Vector3 scale = el.TryGetProperty("scale", out var scEl) ? ReadVec3(scEl) : new Vector3(0.5f, 0.5f, 0.5f);
        MarkerKind kind = fallbackKind;
        if (el.TryGetProperty("kind", out var kEl) && kEl.ValueKind == JsonValueKind.String &&
            Enum.TryParse<MarkerKind>(kEl.GetString(), ignoreCase: true, out var parsedKind))
        {
            kind = parsedKind;
        }
        return new CourseMarker(inst, label, pos, scale, kind);
    }

    private static Vector3 ReadVec3(JsonElement arr) =>
        new(arr[0].GetSingle(), arr[1].GetSingle(), arr[2].GetSingle());
}
