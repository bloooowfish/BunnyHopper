using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Numerics;
using System.Text;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Runtime;

public sealed record RuntimeCacheEntrySummary(
    string Name,
    uint TerritoryId,
    string VariantCode,
    MovementProfile Profile,
    Vector3 StartPosition,
    Vector3 GoalPosition,
    Vector3 GoalScale,
    Vector3 GoalFloorPosition,
    int UpdraftCount,
    MacroBakeMetrics Metrics,
    IReadOnlyList<MacroPoiSlot> Slots,
    long ChunkOffset,
    int CompressedLength,
    int UncompressedLength);

public sealed record RuntimeCachePackStats(
    int TableCount,
    long SourceJsonBytes,
    long PackedBytes,
    long ElapsedMs,
    string OutputPath);

/// <summary>
/// Indexed binary runtime archive containing all baked Leap of Faith variants and movement profiles.
/// Holds the packed bytes in memory and decompresses individual MacroPoiTable leg chunks lazily.
/// </summary>
public sealed class RuntimeCacheArchive
{
    internal const uint Magic = 0x52464F4Cu; // "LOFR"
    internal const ushort FormatVersion = 5;

    private readonly byte[] _archiveBytes;
    private readonly ushort _formatVersion;
    private readonly Dictionary<(uint TerritoryId, string VariantCode, MovementProfile Profile), RuntimeCacheEntrySummary> _index;
    private readonly Dictionary<(uint TerritoryId, string VariantCode, MovementProfile Profile), MacroPoiTable> _decodedTables = new();
    private readonly Dictionary<uint, List<RuntimeCacheEntrySummary>> _byTerritory = new();
    private readonly object _decodeLock = new();

    public IReadOnlyList<RuntimeCacheEntrySummary> Entries { get; }
    public bool KeepsUpdraftArcPoints { get; }
    public int ArchiveByteCount => _archiveBytes.Length;

    private RuntimeCacheArchive(byte[] archiveBytes, ushort formatVersion, bool keepsUpdraftArcPoints, List<RuntimeCacheEntrySummary> entries)
    {
        _archiveBytes = archiveBytes;
        _formatVersion = formatVersion;
        KeepsUpdraftArcPoints = keepsUpdraftArcPoints;
        Entries = entries;
        _index = new Dictionary<(uint, string, MovementProfile), RuntimeCacheEntrySummary>(entries.Count);

        foreach (var e in entries)
        {
            _index[(e.TerritoryId, e.VariantCode, e.Profile)] = e;
            if (!_byTerritory.TryGetValue(e.TerritoryId, out var list))
            {
                list = [];
                _byTerritory[e.TerritoryId] = list;
            }
            list.Add(e);
        }
    }

    public static RuntimeCacheArchive LoadFromFile(string archivePath)
    {
        if (!File.Exists(archivePath))
            throw new FileNotFoundException($"Runtime cache archive not found: {archivePath}", archivePath);

        byte[] bytes = File.ReadAllBytes(archivePath);
        return LoadFromBytes(bytes);
    }

    public static RuntimeCacheArchive LoadFromBytes(byte[] archiveBytes)
    {
        using var ms = new MemoryStream(archiveBytes, writable: false);
        using var br = new BinaryReader(ms, Encoding.UTF8, leaveOpen: true);

        uint magic = br.ReadUInt32();
        if (magic != Magic)
            throw new InvalidDataException($"Invalid runtime cache magic 0x{magic:X8} (expected 0x{Magic:X8}).");

        ushort version = br.ReadUInt16();
        if (version is < 1 or > FormatVersion)
            throw new InvalidDataException($"Unsupported runtime cache version {version} (expected 1..{FormatVersion}).");

        ushort flags = br.ReadUInt16();
        bool keepsUpdraftArcs = (flags & 1) != 0;
        int entryCount = br.ReadInt32();
        long directoryOffset = br.ReadInt64();

        if (directoryOffset < 20 || directoryOffset >= archiveBytes.Length)
            throw new InvalidDataException($"Invalid directory offset {directoryOffset}.");

        ms.Position = directoryOffset;
        var entries = new List<RuntimeCacheEntrySummary>(entryCount);
        for (int i = 0; i < entryCount; i++)
            entries.Add(ReadEntrySummary(br));

        return new RuntimeCacheArchive(archiveBytes, version, keepsUpdraftArcs, entries);
    }

    public IReadOnlyList<RuntimeCacheEntrySummary> GetEntriesForTerritory(uint territoryId) =>
        _byTerritory.TryGetValue(territoryId, out var list) ? list : Array.Empty<RuntimeCacheEntrySummary>();

    public bool TryGetSummary(uint territoryId, string variantCode, MovementProfile profile, out RuntimeCacheEntrySummary? summary) =>
        _index.TryGetValue((territoryId, variantCode, profile), out summary);

    public MacroPoiTable? LoadTable(uint territoryId, string variantCode, MovementProfile profile)
    {
        var key = (territoryId, variantCode, profile);
        lock (_decodeLock)
        {
            if (_decodedTables.TryGetValue(key, out var cached))
                return cached;

            if (!_index.TryGetValue(key, out var summary))
                return null;

            var (legs, recNodes, recEdges) = DecodeTableChunk(summary);
            var table = new MacroPoiTable
            {
                Name = summary.Name,
                TerritoryId = summary.TerritoryId,
                VariantCode = summary.VariantCode,
                Profile = summary.Profile,
                StartPosition = [summary.StartPosition.X, summary.StartPosition.Y, summary.StartPosition.Z],
                GoalPosition = [summary.GoalPosition.X, summary.GoalPosition.Y, summary.GoalPosition.Z],
                GoalScale = [summary.GoalScale.X, summary.GoalScale.Y, summary.GoalScale.Z],
                GoalFloorPosition = [summary.GoalFloorPosition.X, summary.GoalFloorPosition.Y, summary.GoalFloorPosition.Z],
                UpdraftCount = summary.UpdraftCount,
                Slots = summary.Slots.ToList(),
                Legs = legs,
                Metrics = summary.Metrics,
                RecoveryNodes = recNodes,
                RecoveryEdges = recEdges
            };
            table.EnsureIndex();

            _decodedTables[key] = table;
            return table;
        }
    }

    private (List<MacroPoiLeg> Legs, List<RecoveryPlatformNode> RecNodes, List<RecoveryPlatformEdge> RecEdges) DecodeTableChunk(RuntimeCacheEntrySummary summary)
    {
        using var compStream = new MemoryStream(_archiveBytes, (int)summary.ChunkOffset, summary.CompressedLength, writable: false);
        using var brotli = new BrotliStream(compStream, CompressionMode.Decompress, leaveOpen: false);
        using var decompMs = new MemoryStream(summary.UncompressedLength);
        brotli.CopyTo(decompMs);
        decompMs.Position = 0;

        using var br = new BinaryReader(decompMs, Encoding.UTF8, leaveOpen: true);
        int legCount = br.Read7BitEncodedInt();
        var legs = new List<MacroPoiLeg>(legCount);
        for (int l = 0; l < legCount; l++)
        {
            int fromPoi = br.Read7BitEncodedInt();
            int toPoi = br.Read7BitEncodedInt();
            float estSec = br.ReadSingle();
            int segCount = br.Read7BitEncodedInt();
            var segs = new List<MacroSegmentData>(segCount);

            for (int s = 0; s < segCount; s++)
            {
                var kind = (RouteSegmentKind)br.ReadByte();
                float segEst = br.ReadSingle();
                int wpCount = br.Read7BitEncodedInt();
                var waypoints = new List<float[]>(wpCount);
                for (int w = 0; w < wpCount; w++)
                    waypoints.Add([br.ReadSingle(), br.ReadSingle(), br.ReadSingle()]);

                bool hasManeuver = br.ReadBoolean();
                MacroJumpData? maneuver = null;
                if (hasManeuver)
                {
                    maneuver = ReadMacroJumpData(br, _formatVersion);
                }

                segs.Add(new MacroSegmentData(kind, waypoints, maneuver, segEst));
            }

            legs.Add(new MacroPoiLeg(fromPoi, toPoi, estSec, segs));
        }

        var recNodes = new List<RecoveryPlatformNode>();
        var recEdges = new List<RecoveryPlatformEdge>();
        if (_formatVersion >= 4)
        {
            int rnCount = br.Read7BitEncodedInt();
            recNodes = new List<RecoveryPlatformNode>(rnCount);
            for (int i = 0; i < rnCount; i++)
            {
                int pid = br.Read7BitEncodedInt();
                float[] center = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle()];
                float rXZ = br.ReadSingle();
                float minY = br.ReadSingle();
                float maxY = br.ReadSingle();
                int nearestPoi = br.Read7BitEncodedInt();
                recNodes.Add(new RecoveryPlatformNode(pid, center, rXZ, minY, maxY, nearestPoi));
            }

            int reCount = br.Read7BitEncodedInt();
            recEdges = new List<RecoveryPlatformEdge>(reCount);
            for (int i = 0; i < reCount; i++)
            {
                int fPid = br.Read7BitEncodedInt();
                int tPid = br.Read7BitEncodedInt();
                float cost = br.ReadSingle();
                if (_formatVersion >= 5)
                {
                    byte eFlags = br.ReadByte();
                    MacroJumpData? jump = (eFlags & 1) != 0 ? ReadMacroJumpData(br, _formatVersion) : null;
                    List<float[]>? walkWps = null;
                    if ((eFlags & 2) != 0)
                    {
                        int wpCount = br.Read7BitEncodedInt();
                        walkWps = new List<float[]>(wpCount);
                        for (int w = 0; w < wpCount; w++)
                            walkWps.Add([br.ReadSingle(), br.ReadSingle(), br.ReadSingle()]);
                    }
                    recEdges.Add(new RecoveryPlatformEdge(fPid, tPid, cost, jump, walkWps));
                }
                else
                {
                    var jump = ReadMacroJumpData(br, _formatVersion);
                    recEdges.Add(new RecoveryPlatformEdge(fPid, tPid, cost, jump));
                }
            }
        }

        return (legs, recNodes, recEdges);
    }

    private static MacroJumpData ReadMacroJumpData(BinaryReader br, ushort formatVersion)
    {
        int fromNode = br.Read7BitEncodedInt();
        int toNode = br.Read7BitEncodedInt();
        var jKind = (JumpEdgeKind)br.ReadByte();
        var speed = (SpeedMode)br.ReadByte();
        byte mFlags = br.ReadByte();
        bool standDuringStartup = (mFlags & 1) != 0;
        bool hasArc = (mFlags & 2) != 0;
        bool supportsRolling = (mFlags & 4) != 0;
        bool requiresPrecisionAlign = (mFlags & 8) != 0;
        bool hasLipOrigin = (mFlags & 16) != 0;

        float[] runway = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle()];
        float[] takeoff = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle()];
        float[] landing = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle()];
        float heading = br.ReadSingle();
        float cost = br.ReadSingle();
        float physicalSeconds = formatVersion >= 2 ? br.ReadSingle() : 0f;

        float guideCost = 0f;
        float failProb = 0f;
        float targetLiftoffSpd = 0f;
        float minLiftoffSpd = 0f;
        float maxLiftoffSpd = 0f;
        float flightTimeNom = 0f;
        float marginFront = 0f;
        float marginBack = 0f;
        float safeLatHalf = 0f;
        float[]? lipOrigin = null;
        if (formatVersion >= 3)
        {
            guideCost = br.ReadSingle();
            failProb = br.ReadSingle();
            targetLiftoffSpd = br.ReadSingle();
            minLiftoffSpd = br.ReadSingle();
            maxLiftoffSpd = br.ReadSingle();
            flightTimeNom = br.ReadSingle();
            marginFront = br.ReadSingle();
            marginBack = br.ReadSingle();
            safeLatHalf = br.ReadSingle();
            if (hasLipOrigin)
                lipOrigin = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle()];
        }

        List<float[]> arcPts;
        if (hasArc)
        {
            int arcCount = br.Read7BitEncodedInt();
            arcPts = new List<float[]>(arcCount);
            for (int a = 0; a < arcCount; a++)
                arcPts.Add([br.ReadSingle(), br.ReadSingle(), br.ReadSingle()]);
        }
        else
        {
            arcPts = [];
        }

        return new MacroJumpData(
            fromNode,
            toNode,
            jKind,
            speed,
            runway,
            takeoff,
            landing,
            heading,
            cost,
            arcPts,
            standDuringStartup,
            supportsRolling,
            requiresPrecisionAlign,
            physicalSeconds,
            guideCost,
            failProb,
            targetLiftoffSpd,
            minLiftoffSpd,
            maxLiftoffSpd,
            flightTimeNom,
            marginFront,
            marginBack,
            safeLatHalf,
            lipOrigin);
    }

    private static RuntimeCacheEntrySummary ReadEntrySummary(BinaryReader br)
    {
        string name = br.ReadString();
        uint territoryId = br.ReadUInt32();
        string variantCode = br.ReadString();
        var profile = (MovementProfile)br.ReadByte();
        var startPos = ReadVector3(br);
        var goalPos = ReadVector3(br);
        var goalScale = ReadVector3(br);
        var goalFloor = ReadVector3(br);
        int updraftCount = br.Read7BitEncodedInt();

        var metrics = new MacroBakeMetrics(
            br.Read7BitEncodedInt(),
            br.Read7BitEncodedInt(),
            br.Read7BitEncodedInt(),
            br.Read7BitEncodedInt(),
            br.Read7BitEncodedInt(),
            br.Read7BitEncodedInt(),
            br.Read7BitEncodedInt(),
            br.Read7BitEncodedInt(),
            br.ReadBoolean(),
            br.Read7BitEncodedInt64());

        int slotCount = br.Read7BitEncodedInt();
        var slots = new List<MacroPoiSlot>(slotCount);
        for (int i = 0; i < slotCount; i++)
        {
            int slotIdx = br.Read7BitEncodedInt();
            uint instId = br.ReadUInt32();
            string label = br.ReadString();
            float[] pos = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle()];
            float[] scale = [br.ReadSingle(), br.ReadSingle(), br.ReadSingle()];
            bool hasFloor = br.ReadBoolean();
            bool fromStart = br.ReadBoolean();
            bool toGoal = br.ReadBoolean();
            string reason = br.ReadString();
            slots.Add(new MacroPoiSlot(slotIdx, instId, label, pos, scale, hasFloor, fromStart, toGoal, reason));
        }

        long chunkOffset = br.ReadInt64();
        int compLen = br.ReadInt32();
        int uncompLen = br.ReadInt32();

        return new RuntimeCacheEntrySummary(
            name,
            territoryId,
            variantCode,
            profile,
            startPos,
            goalPos,
            goalScale,
            goalFloor,
            updraftCount,
            metrics,
            slots,
            chunkOffset,
            compLen,
            uncompLen);
    }

    private static Vector3 ReadVector3(BinaryReader br) =>
        new(br.ReadSingle(), br.ReadSingle(), br.ReadSingle());
}

/// <summary>
/// Packs baked MacroPoiTable JSON files into a compact, indexed, per-table Brotli-compressed archive.
/// Strips non-updraft JumpEdge.ArcPoints (reconstructed on demand by TrajectoryArcSampler).
/// </summary>
public static class RuntimeCachePack
{
    public static RuntimeCachePackStats PackFromDirectory(
        string cacheDir,
        string outputPath,
        bool keepUpdraftArcPoints = true,
        MovementProfile? profileFilter = null)
    {
        if (!Directory.Exists(cacheDir))
            throw new DirectoryNotFoundException($"Cache directory not found: {cacheDir}");

        string[] files = Directory.GetFiles(cacheDir, "*.poi.json", SearchOption.TopDirectoryOnly)
            .OrderBy(Path.GetFileName, StringComparer.OrdinalIgnoreCase)
            .ToArray();

        if (files.Length == 0)
            throw new InvalidOperationException($"No *.poi.json files found in '{cacheDir}'.");

        long srcBytes = 0;
        var tables = new List<MacroPoiTable>(files.Length);
        foreach (string f in files)
        {
            if (profileFilter == MovementProfile.Jog &&
                Path.GetFileName(f).EndsWith("_run.poi.json", StringComparison.OrdinalIgnoreCase))
            {
                continue;
            }

            var tbl = MacroPoiTable.LoadJson(f);
            if (profileFilter.HasValue && tbl.Profile != profileFilter.Value)
                continue;

            srcBytes += new FileInfo(f).Length;
            tables.Add(tbl);
        }

        if (tables.Count == 0)
            throw new InvalidOperationException($"No matching *.poi.json tables found in '{cacheDir}' (filter={profileFilter?.ToString() ?? "All"}).");

        return PackTablesCore(tables, srcBytes, outputPath, keepUpdraftArcPoints);
    }

    public static RuntimeCachePackStats PackTables(
        IReadOnlyList<MacroPoiTable> tables,
        string outputPath,
        bool keepUpdraftArcPoints = true) =>
        PackTablesCore(tables, 0, outputPath, keepUpdraftArcPoints);

    private static RuntimeCachePackStats PackTablesCore(
        IReadOnlyList<MacroPoiTable> tables,
        long sourceJsonBytes,
        string outputPath,
        bool keepUpdraftArcPoints)
    {
        var sw = Stopwatch.StartNew();
        string fullOut = Path.GetFullPath(outputPath);
        string? dir = Path.GetDirectoryName(fullOut);
        if (!string.IsNullOrEmpty(dir))
            Directory.CreateDirectory(dir);

        var orderedTables = tables
            .OrderBy(t => t.TerritoryId)
            .ThenBy(t => t.VariantCode, StringComparer.OrdinalIgnoreCase)
            .ThenBy(t => (int)t.Profile)
            .ToList();

        var summaries = new List<RuntimeCacheEntrySummary>(orderedTables.Count);

        using (var fs = new FileStream(fullOut, FileMode.Create, FileAccess.Write, FileShare.None))
        using (var bw = new BinaryWriter(fs, Encoding.UTF8, leaveOpen: true))
        {
            bw.Write(RuntimeCacheArchive.Magic);
            bw.Write(RuntimeCacheArchive.FormatVersion);
            bw.Write((ushort)(keepUpdraftArcPoints ? 1 : 0));
            bw.Write(orderedTables.Count);
            long dirOffsetPos = fs.Position;
            bw.Write(0L); // placeholder for directoryOffset

            foreach (var tbl in orderedTables)
            {
                byte[] uncompressed = SerializeTableChunk(tbl, keepUpdraftArcPoints);
                byte[] compressed;
                using (var compMs = new MemoryStream())
                {
                    using (var brotli = new BrotliStream(compMs, CompressionLevel.Optimal, leaveOpen: true))
                        brotli.Write(uncompressed, 0, uncompressed.Length);
                    compressed = compMs.ToArray();
                }

                long chunkOffset = fs.Position;
                fs.Write(compressed, 0, compressed.Length);

                summaries.Add(new RuntimeCacheEntrySummary(
                    tbl.Name,
                    tbl.TerritoryId,
                    tbl.VariantCode,
                    tbl.Profile,
                    tbl.StartVec,
                    tbl.GoalVec,
                    new Vector3(tbl.GoalScale[0], tbl.GoalScale[1], tbl.GoalScale[2]),
                    tbl.GoalFloorVec,
                    tbl.UpdraftCount,
                    tbl.Metrics,
                    tbl.Slots,
                    chunkOffset,
                    compressed.Length,
                    uncompressed.Length));
            }

            long directoryOffset = fs.Position;
            foreach (var entry in summaries)
                WriteEntrySummary(bw, entry);

            bw.Flush();
            fs.Position = dirOffsetPos;
            bw.Write(directoryOffset);
            fs.Flush();
        }

        long packedBytes = new FileInfo(fullOut).Length;
        return new RuntimeCachePackStats(orderedTables.Count, sourceJsonBytes, packedBytes, sw.ElapsedMilliseconds, fullOut);
    }

    private static byte[] SerializeTableChunk(MacroPoiTable tbl, bool keepUpdraftArcPoints)
    {
        var legs = tbl.Legs;
        using var ms = new MemoryStream(65536);
        using var bw = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true);

        bw.Write7BitEncodedInt(legs.Count);
        for (int l = 0; l < legs.Count; l++)
        {
            var leg = legs[l];
            bw.Write7BitEncodedInt(leg.FromPoi);
            bw.Write7BitEncodedInt(leg.ToPoi);
            bw.Write(leg.EstimatedSeconds);
            bw.Write7BitEncodedInt(leg.Segments.Count);

            for (int s = 0; s < leg.Segments.Count; s++)
            {
                var seg = leg.Segments[s];
                bw.Write((byte)seg.Kind);
                bw.Write(seg.EstimatedSeconds);
                bw.Write7BitEncodedInt(seg.Waypoints.Count);
                for (int w = 0; w < seg.Waypoints.Count; w++)
                    WriteFloatTriple(bw, seg.Waypoints[w]);

                if (seg.Maneuver == null)
                {
                    bw.Write(false);
                    continue;
                }

                bw.Write(true);
                WriteMacroJumpData(bw, seg.Maneuver, keepUpdraftArcPoints);
            }
        }

        var recNodes = tbl.RecoveryNodes ?? [];
        bw.Write7BitEncodedInt(recNodes.Count);
        for (int i = 0; i < recNodes.Count; i++)
        {
            var rn = recNodes[i];
            bw.Write7BitEncodedInt(rn.PlatformId);
            WriteFloatTriple(bw, rn.Center);
            bw.Write(rn.RadiusXZ);
            bw.Write(rn.MinY);
            bw.Write(rn.MaxY);
            bw.Write7BitEncodedInt(rn.NearestPoi);
        }

        var recEdges = tbl.RecoveryEdges ?? [];
        bw.Write7BitEncodedInt(recEdges.Count);
        for (int i = 0; i < recEdges.Count; i++)
        {
            var re = recEdges[i];
            bw.Write7BitEncodedInt(re.FromPlatformId);
            bw.Write7BitEncodedInt(re.ToPlatformId);
            bw.Write(re.Cost);
            bool hasJump = re.Jump != null;
            bool hasWalk = re.WalkWaypoints != null && re.WalkWaypoints.Count >= 2;
            byte eFlags = (byte)((hasJump ? 1 : 0) | (hasWalk ? 2 : 0));
            bw.Write(eFlags);
            if (hasJump)
                WriteMacroJumpData(bw, re.Jump!, keepUpdraftArcPoints);
            if (hasWalk)
            {
                bw.Write7BitEncodedInt(re.WalkWaypoints!.Count);
                for (int w = 0; w < re.WalkWaypoints.Count; w++)
                    WriteFloatTriple(bw, re.WalkWaypoints[w]);
            }
        }

        bw.Flush();
        return ms.ToArray();
    }

    private static void WriteMacroJumpData(BinaryWriter bw, MacroJumpData m, bool keepUpdraftArcPoints)
    {
        bool writeArc = keepUpdraftArcPoints && m.Kind == JumpEdgeKind.Updraft && m.ArcPoints.Count > 0;
        bool hasLipOrigin = m.LipOrigin != null && m.LipOrigin.Length == 3;
        byte flags = (byte)(
            (m.StandDuringStartup ? 1 : 0) |
            (writeArc ? 2 : 0) |
            (m.SupportsRolling ? 4 : 0) |
            (m.RequiresPrecisionAlign ? 8 : 0) |
            (hasLipOrigin ? 16 : 0));

        bw.Write7BitEncodedInt(m.FromNodeId);
        bw.Write7BitEncodedInt(m.ToNodeId);
        bw.Write((byte)m.Kind);
        bw.Write((byte)m.Speed);
        bw.Write(flags);
        WriteFloatTriple(bw, m.RunwayStart);
        WriteFloatTriple(bw, m.TakeoffPoint);
        WriteFloatTriple(bw, m.LandingPoint);
        bw.Write(m.HeadingRad);
        bw.Write(m.Cost);
        bw.Write(m.PhysicalSeconds);
        bw.Write(m.GuideCost);
        bw.Write(m.FailureProbability);
        bw.Write(m.TargetLiftoffSpeed);
        bw.Write(m.MinLiftoffSpeed);
        bw.Write(m.MaxLiftoffSpeed);
        bw.Write(m.FlightTimeNom);
        bw.Write(m.LandMarginFront);
        bw.Write(m.LandMarginBack);
        bw.Write(m.SafeLateralHalfWidth);
        if (hasLipOrigin)
            WriteFloatTriple(bw, m.LipOrigin!);

        if (writeArc)
        {
            bw.Write7BitEncodedInt(m.ArcPoints.Count);
            for (int a = 0; a < m.ArcPoints.Count; a++)
                WriteFloatTriple(bw, m.ArcPoints[a]);
        }
    }

    private static void WriteEntrySummary(BinaryWriter bw, RuntimeCacheEntrySummary entry)
    {
        bw.Write(entry.Name);
        bw.Write(entry.TerritoryId);
        bw.Write(entry.VariantCode);
        bw.Write((byte)entry.Profile);
        WriteVector3(bw, entry.StartPosition);
        WriteVector3(bw, entry.GoalPosition);
        WriteVector3(bw, entry.GoalScale);
        WriteVector3(bw, entry.GoalFloorPosition);
        bw.Write7BitEncodedInt(entry.UpdraftCount);

        var m = entry.Metrics;
        bw.Write7BitEncodedInt(m.TotalTriangles);
        bw.Write7BitEncodedInt(m.WalkableTriangles);
        bw.Write7BitEncodedInt(m.SurfaceNodes);
        bw.Write7BitEncodedInt(m.Platforms);
        bw.Write7BitEncodedInt(m.Anchors);
        bw.Write7BitEncodedInt(m.JumpEdges);
        bw.Write7BitEncodedInt(m.ReachableTrophies);
        bw.Write7BitEncodedInt(m.TotalTrophies);
        bw.Write(m.GoalReachable);
        bw.Write7BitEncodedInt64(m.BakeMs);

        bw.Write7BitEncodedInt(entry.Slots.Count);
        for (int i = 0; i < entry.Slots.Count; i++)
        {
            var slot = entry.Slots[i];
            bw.Write7BitEncodedInt(slot.SlotIndex);
            bw.Write(slot.InstanceId);
            bw.Write(slot.Label);
            WriteFloatTriple(bw, slot.Position);
            WriteFloatTriple(bw, slot.Scale);
            bw.Write(slot.HasFloorAnchor);
            bw.Write(slot.ReachableFromStart);
            bw.Write(slot.CanReachGoal);
            bw.Write(slot.Reason);
        }

        bw.Write(entry.ChunkOffset);
        bw.Write(entry.CompressedLength);
        bw.Write(entry.UncompressedLength);
    }

    private static void WriteFloatTriple(BinaryWriter bw, float[] v)
    {
        bw.Write(v[0]);
        bw.Write(v[1]);
        bw.Write(v[2]);
    }

    private static void WriteVector3(BinaryWriter bw, Vector3 v)
    {
        bw.Write(v.X);
        bw.Write(v.Y);
        bw.Write(v.Z);
    }
}
