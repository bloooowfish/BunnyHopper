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
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Extractor;

public sealed record JumpArcSummary(
    float StartTimeSec,
    float AirTimeSec,
    float ApexDeltaY,
    float DeltaXZ,
    float MeanSpeedXZ,
    string Regime,
    bool HasJog,
    bool HasSprint);

public sealed record TrophyAckSummary(
    uint EntityId,
    uint BaseId,
    string Name,
    long EnterUtcMs,
    long DespawnUtcMs,
    long AckLatencyMs,
    float EnterDistXZ,
    float EnterDistY,
    bool AirborneAtEnter,
    List<(ushort Opcode, long DeltaMs, int Length)> NearbyRxOpcodes);

public sealed record OpcodeStat(ushort Opcode, int Count, double AvgLength);

public sealed record VariantMatchSummary(
    string MapSlug,
    string VariantCode,
    string CachePath,
    int MatchedSpawnCount,
    int TotalSpawnCount,
    float MeanMatchError,
    List<int> MatchedSlotIndices);

public sealed record TrophyDwellSummary(
    uint EntityId,
    uint BaseId,
    string Name,
    float EnterTimeSec,
    float LeaveTimeSec,
    float DwellSec,
    float MinDistXZ,
    float MinDistY);

public sealed record StatusBoostSummary(
    uint StatusId,
    string Label,
    float StartTimeSec,
    float EndTimeSec,
    float DurationSec,
    float MedianGroundSpeedXZ,
    int JumpCount);

public sealed record ServerTrophyAckSummary(
    float TimeSec,
    int SlotIndex,
    uint EntityId,
    uint BaseId,
    float DistXZ,
    float DistY,
    bool Airborne,
    long AckLatencyMs);

public sealed record GimmickClockSummary(
    uint DirectorId,
    uint SubCommand,
    uint Param2,
    int Count,
    float FirstTimeSec,
    float LastTimeSec,
    float AvgPeriodSec);

public sealed record CaptureAnalysisReport(
    CaptureSessionMeta Meta,
    int TelemetryCount,
    int ObjectEventCount,
    int PacketCount,
    int RxPacketCount,
    int TxPacketCount,
    int UnscrambledRxCount,
    List<JumpArcSummary> JumpArcs,
    List<TrophyAckSummary> TrophyAcks,
    List<TrophyDwellSummary> TrophyDwells,
    List<OpcodeStat> TopRxOpcodes,
    List<OpcodeStat> TopTxOpcodes,
    VariantMatchSummary? MatchedVariant,
    List<StatusBoostSummary> StatusBoosts,
    List<ServerTrophyAckSummary> ServerTrophyAcks,
    List<GimmickClockSummary> GimmickClocks);

public static class CaptureAnalyzer
{
    private static bool IsNonTrophyBaseId(uint baseId) =>
        LeapOfFaithProtocolConstants.IsNonTrophyEventObj(baseId);

    public static CaptureAnalysisReport Analyze(string captureDir, string? cacheDir = null)
    {
        if (!Directory.Exists(captureDir))
            throw new DirectoryNotFoundException($"Capture directory not found: {captureDir}");

        string metaPath = Path.Combine(captureDir, "meta.json");
        var meta = File.Exists(metaPath)
            ? (JsonSerializer.Deserialize<CaptureSessionMeta>(File.ReadAllText(metaPath), CaptureJson.DefaultOptions) ?? new CaptureSessionMeta())
            : new CaptureSessionMeta();

        var telemetry = ReadJsonl<TelemetryFrame>(Path.Combine(captureDir, "telemetry.jsonl"));
        var objEvents = ReadJsonl<WorldObjectEvent>(Path.Combine(captureDir, "objects.jsonl"));
        var packets = ReadJsonl<CapturedPacketEntry>(Path.Combine(captureDir, "packets.jsonl"));

        var jumpArcs = ExtractJumpArcs(telemetry);
        var trophyAcks = ExtractTrophyAcks(objEvents, packets);
        var trophyDwells = ExtractTrophyDwells(objEvents);
        var statusBoosts = ExtractStatusBoosts(telemetry, jumpArcs);
        var serverTrophyAcks = ExtractServerTrophyAcks(telemetry, objEvents, packets);
        var gimmickClocks = ExtractGimmickClocks(packets);

        int rxCount = 0;
        int txCount = 0;
        int unscrambledRx = 0;
        var rxGroups = new Dictionary<ushort, (int Count, long SumLen)>();
        var txGroups = new Dictionary<ushort, (int Count, long SumLen)>();

        foreach (var p in packets)
        {
            if (p.Dir == "Rx")
            {
                rxCount++;
                if (p.Unscrambled)
                    unscrambledRx++;
                if (p.Opcode != 0)
                {
                    rxGroups.TryGetValue(p.Opcode, out var cur);
                    rxGroups[p.Opcode] = (cur.Count + 1, cur.SumLen + p.Length);
                }
            }
            else
            {
                txCount++;
                if (p.Opcode != 0)
                {
                    txGroups.TryGetValue(p.Opcode, out var cur);
                    txGroups[p.Opcode] = (cur.Count + 1, cur.SumLen + p.Length);
                }
            }
        }

        var topRx = rxGroups
            .OrderByDescending(kv => kv.Value.Count)
            .Take(15)
            .Select(kv => new OpcodeStat(kv.Key, kv.Value.Count, (double)kv.Value.SumLen / kv.Value.Count))
            .ToList();

        var topTx = txGroups
            .OrderByDescending(kv => kv.Value.Count)
            .Take(10)
            .Select(kv => new OpcodeStat(kv.Key, kv.Value.Count, (double)kv.Value.SumLen / kv.Value.Count))
            .ToList();

        VariantMatchSummary? matched = null;
        if (!string.IsNullOrEmpty(cacheDir) && Directory.Exists(cacheDir))
            matched = MatchVariantFromCache(meta.TerritoryId, objEvents, cacheDir);

        return new CaptureAnalysisReport(
            meta,
            telemetry.Count,
            objEvents.Count,
            packets.Count,
            rxCount,
            txCount,
            unscrambledRx,
            jumpArcs,
            trophyAcks,
            trophyDwells,
            topRx,
            topTx,
            matched,
            statusBoosts,
            serverTrophyAcks,
            gimmickClocks);
    }

    public static void PrintReport(CaptureAnalysisReport r)
    {
        Console.WriteLine($"[Capture] Session={r.Meta.SessionId} Territory={r.Meta.TerritoryId} GameVer={r.Meta.GameVersion}");
        Console.WriteLine($"  Telemetry={r.TelemetryCount} frames | ObjEvents={r.ObjectEventCount} | Packets={r.PacketCount} (Rx={r.RxPacketCount}, Tx={r.TxPacketCount}, UnscrambledRx={r.UnscrambledRxCount})");

        if (r.MatchedVariant != null)
        {
            var mv = r.MatchedVariant;
            Console.WriteLine($"  [VariantMatch] {mv.MapSlug} {mv.VariantCode} ({mv.MatchedSpawnCount}/{mv.TotalSpawnCount} matched, MeanErr={mv.MeanMatchError:F3}y) -> Slots=[{string.Join(",", mv.MatchedSlotIndices.Select(i => i + 1))}]");
        }

        Console.WriteLine($"  [Physics] JumpArcs={r.JumpArcs.Count}");
        foreach (var g in r.JumpArcs.GroupBy(j => j.Regime))
        {
            Console.WriteLine($"    Regime={g.Key,-9} Count={g.Count(),3} | AvgAir={g.Average(x => x.AirTimeSec):F3}s | AvgApex={g.Average(x => x.ApexDeltaY):F3}y | AvgSpdXZ={g.Average(x => x.MeanSpeedXZ):F2} y/s");
        }

        if (r.StatusBoosts.Count > 0)
        {
            Console.WriteLine($"  [StatusBoost] Intervals={r.StatusBoosts.Count}");
            foreach (var sb in r.StatusBoosts)
                Console.WriteLine($"    Status {sb.StatusId} ({sb.Label}): t={sb.StartTimeSec:F2}s..{sb.EndTimeSec:F2}s ({sb.DurationSec:F2}s) | MedianGroundSpd={sb.MedianGroundSpeedXZ:F2} y/s | Jumps={sb.JumpCount}");
        }

        if (r.ServerTrophyAcks.Count > 0)
        {
            Console.WriteLine($"  [ServerTrophyAck] Confirmed={r.ServerTrophyAcks.Count}");
            foreach (var sa in r.ServerTrophyAcks)
                Console.WriteLine($"    t={sa.TimeSec:F2}s Slot={sa.SlotIndex} Entity=0x{sa.EntityId:X} (base={sa.BaseId}) | dXZ={sa.DistXZ:F2} dY={sa.DistY:F2} Air={sa.Airborne} | Ack={sa.AckLatencyMs}ms");
        }

        if (r.GimmickClocks.Count > 0)
        {
            Console.WriteLine($"  [GimmickClock] Timers={r.GimmickClocks.Count}");
            foreach (var gc in r.GimmickClocks)
                Console.WriteLine($"    Dir=0x{gc.DirectorId:X8} Sub=0x{gc.SubCommand:X8} Param2={gc.Param2}: Count={gc.Count} ({gc.FirstTimeSec:F2}s..{gc.LastTimeSec:F2}s) | AvgPeriod={gc.AvgPeriodSec:F3}s");
        }

        Console.WriteLine($"  [TrophyAck] Collections={r.TrophyAcks.Count}");
        foreach (var ack in r.TrophyAcks)
        {
            string nearbyStr = ack.NearbyRxOpcodes.Count == 0
                ? "-"
                : string.Join(", ", ack.NearbyRxOpcodes.Select(x => $"0x{x.Opcode:X4}({x.DeltaMs:+#;-#;0}ms,{x.Length}B)"));
            Console.WriteLine($"    0x{ack.EntityId:X} ({ack.Name}, base={ack.BaseId}): Ack={ack.AckLatencyMs}ms | dXZ={ack.EnterDistXZ:F2} dY={ack.EnterDistY:F2} Air={ack.AirborneAtEnter} | RxNear=[{nearbyStr}]");
        }

        if (r.TrophyDwells.Count > 0)
        {
            double avgDwell = r.TrophyDwells.Average(d => d.DwellSec);
            Console.WriteLine($"  [TrophyDwell] Visits={r.TrophyDwells.Count} | AvgDwell={avgDwell:F2}s (Min={r.TrophyDwells.Min(d => d.DwellSec):F2}s, Max={r.TrophyDwells.Max(d => d.DwellSec):F2}s)");
            foreach (var d in r.TrophyDwells)
                Console.WriteLine($"    0x{d.EntityId:X} (base={d.BaseId}): t={d.EnterTimeSec:F2}s..{d.LeaveTimeSec:F2}s ({d.DwellSec:F2}s) | enter dXZ={d.MinDistXZ:F2} dY={d.MinDistY:F2}");
        }

        if (r.TopRxOpcodes.Count > 0)
            Console.WriteLine("  [Top Rx] " + string.Join(", ", r.TopRxOpcodes.Select(o => $"0x{o.Opcode:X4}x{o.Count}({o.AvgLength:F0}B)")));
        if (r.TopTxOpcodes.Count > 0)
            Console.WriteLine("  [Top Tx] " + string.Join(", ", r.TopTxOpcodes.Select(o => $"0x{o.Opcode:X4}x{o.Count}({o.AvgLength:F0}B)")));
    }

    private static List<JumpArcSummary> ExtractJumpArcs(List<TelemetryFrame> frames)
    {
        var frameHasMoonspore = new bool[frames.Count];
        bool activeMoonspore = false;
        for (int idx = 0; idx < frames.Count; idx++)
        {
            if (frames[idx].StatusIds != null)
                activeMoonspore = Array.IndexOf(frames[idx].StatusIds!, FfxivPhysicsConstants.MoonsporeStatusId) >= 0;
            frameHasMoonspore[idx] = activeMoonspore;
        }

        var arcs = new List<JumpArcSummary>();
        int i = 0;
        while (i < frames.Count)
        {
            if (!frames[i].IsJumping)
            {
                i++;
                continue;
            }

            int start = i;
            bool seenFallingOrLanded = false;
            while (i + 1 < frames.Count && frames[i + 1].IsJumping)
            {
                if (i > start && frames[i].Vy <= 0.5f)
                    seenFallingOrLanded = true;
                if (seenFallingOrLanded && frames[i].Vy <= 0.5f && frames[i + 1].Vy > 4.0f)
                    break;
                i++;
            }
            int end = i;
            i++;

            int len = end - start + 1;
            if (len < 3)
                continue;

            var f0 = frames[start];
            var f1 = frames[end];
            float airTime = MathF.Max(1e-3f, (f1.UtcMs - f0.UtcMs) * 0.001f);
            float baseY = f0.Y;
            float maxY = f0.Y;
            bool anyMoonspore = false;
            bool anyJog = false;
            bool anySprint = false;
            bool anyWalk = false;

            for (int k = start; k <= end; k++)
            {
                maxY = MathF.Max(maxY, frames[k].Y);
                if (frameHasMoonspore[k]) anyMoonspore = true;
                if (frames[k].HasSprint) anySprint = true;
                if (frames[k].HasJog) anyJog = true;
                if (frames[k].IsWalking) anyWalk = true;
            }

            float dx = f1.X - f0.X;
            float dz = f1.Z - f0.Z;
            float dXZ = MathF.Sqrt(dx * dx + dz * dz);
            float meanSpd = dXZ / airTime;
            float apexDeltaY = maxY - baseY;
            bool isLaunchPad = apexDeltaY > 3.5f || meanSpd > 15.0f;
            string regime = isLaunchPad
                ? "LaunchPad"
                : (anyMoonspore ? "Moonspore" : (anySprint ? "Sprint" : (anyJog ? "Jog" : (anyWalk ? "Walk" : "Run"))));

            arcs.Add(new JumpArcSummary(
                f0.TimeSec,
                airTime,
                apexDeltaY,
                dXZ,
                meanSpd,
                regime,
                anyJog,
                anySprint));
        }

        return arcs;
    }

    private static List<TrophyAckSummary> ExtractTrophyAcks(List<WorldObjectEvent> objEvents, List<CapturedPacketEntry> packets)
    {
        var lastEnterByEntity = new Dictionary<uint, WorldObjectEvent>();
        var collectedEntities = new HashSet<uint>();
        var list = new List<TrophyAckSummary>();

        foreach (var ev in objEvents)
        {
            if (IsNonTrophyBaseId(ev.BaseId))
                continue;

            if (ev.EventKind == "ProximityEnter")
            {
                lastEnterByEntity[ev.EntityId] = ev;
                continue;
            }

            bool isCollectionStateChange =
                ev.EventKind == "StateChanged" &&
                ev.PlayerDistXZ <= 8.0f &&
                ((ev.Visibility ?? 0) != 0 || (ev.RenderFlags ?? 0) != 0 || (ev.EventState ?? 0) != 0);
            bool isLocalDespawn = ev.EventKind == "Despawn" && ev.PlayerDistXZ <= 8.0f;

            if ((isCollectionStateChange || isLocalDespawn) && collectedEntities.Add(ev.EntityId))
            {
                lastEnterByEntity.TryGetValue(ev.EntityId, out var enter);
                long enterMs = enter?.UtcMs ?? ev.UtcMs;
                long latencyMs = Math.Max(0, ev.UtcMs - enterMs);

                var nearbyRx = new List<(ushort Opcode, long DeltaMs, int Length)>();
                foreach (var p in packets)
                {
                    if (p.Dir != "Rx" || p.Opcode == 0)
                        continue;
                    long delta = p.UtcMs - ev.UtcMs;
                    if (delta >= -50 && delta <= 150)
                        nearbyRx.Add((p.Opcode, delta, p.Length));
                }

                list.Add(new TrophyAckSummary(
                    ev.EntityId,
                    ev.BaseId,
                    ev.Name,
                    enterMs,
                    ev.UtcMs,
                    latencyMs,
                    enter?.PlayerDistXZ ?? ev.PlayerDistXZ,
                    enter?.PlayerDistY ?? ev.PlayerDistY,
                    enter?.PlayerIsJumping ?? ev.PlayerIsJumping,
                    nearbyRx));
            }
        }

        return list;
    }

    private static List<StatusBoostSummary> ExtractStatusBoosts(List<TelemetryFrame> frames, List<JumpArcSummary> jumpArcs)
    {
        var list = new List<StatusBoostSummary>();
        bool active = false;
        float startT = 0f;
        var speeds = new List<float>();

        for (int i = 0; i < frames.Count; i++)
        {
            var f = frames[i];
            bool nextActive = active;
            if (f.StatusIds != null)
                nextActive = Array.IndexOf(f.StatusIds, FfxivPhysicsConstants.MoonsporeStatusId) >= 0;

            if (!active && nextActive)
            {
                active = true;
                startT = f.TimeSec;
                speeds.Clear();
            }

            if (active && nextActive && !f.IsJumping && !f.OccupiedInEvent && f.SpeedXZ > 1.0f)
                speeds.Add(f.SpeedXZ);

            bool shouldClose = active && (!nextActive || i == frames.Count - 1);
            if (shouldClose)
            {
                float endT = f.TimeSec;
                speeds.Sort();
                float median = speeds.Count > 0 ? speeds[speeds.Count / 2] : 0f;
                int jCount = 0;
                foreach (var arc in jumpArcs)
                {
                    if (arc.Regime == "Moonspore" && arc.StartTimeSec >= startT - 0.1f && arc.StartTimeSec <= endT + 0.1f)
                        jCount++;
                }

                list.Add(new StatusBoostSummary(
                    FfxivPhysicsConstants.MoonsporeStatusId,
                    "Moonspore Spurred",
                    startT,
                    endT,
                    MathF.Max(0f, endT - startT),
                    median,
                    jCount));
                active = false;
                speeds.Clear();
            }
        }

        return list;
    }

    private static List<ServerTrophyAckSummary> ExtractServerTrophyAcks(
        List<TelemetryFrame> frames,
        List<WorldObjectEvent> objEvents,
        List<CapturedPacketEntry> packets)
    {
        var list = new List<ServerTrophyAckSummary>();
        if (frames.Count == 0 || packets.Count == 0)
            return list;

        var trophyPosByEntity = new Dictionary<uint, (uint BaseId, Vector3 Pos)>();
        foreach (var ev in objEvents)
        {
            if ((ev.EventKind == "Snapshot" || ev.EventKind == "Spawn") && !IsNonTrophyBaseId(ev.BaseId))
                trophyPosByEntity[ev.EntityId] = (ev.BaseId, new Vector3(ev.X, ev.Y, ev.Z));
        }

        if (trophyPosByEntity.Count == 0)
            return list;

        var lastEnterByEntity = new Dictionary<uint, long>();
        int evCursor = 0;
        var seenSlots = new HashSet<int>();

        foreach (var p in packets)
        {
            if (p.Dir != "Rx" || p.SrcEntity != p.DstEntity || string.IsNullOrEmpty(p.PayloadHex) || p.PayloadHex.Length < 64)
                continue;

            uint cat = ReadHexU32(p.PayloadHex, 16);
            uint a1 = ReadHexU32(p.PayloadHex, 20);
            uint a2 = ReadHexU32(p.PayloadHex, 24);
            uint a3 = ReadHexU32(p.PayloadHex, 28);
            if (cat != 0x006Du || (a1 & 0xFFFF0000u) != 0x80040000u || a2 != 0u || a3 > 15u)
                continue;

            while (evCursor < objEvents.Count && objEvents[evCursor].UtcMs <= p.UtcMs)
            {
                var ev = objEvents[evCursor++];
                if (ev.EventKind == "ProximityEnter" && !IsNonTrophyBaseId(ev.BaseId))
                    lastEnterByEntity[ev.EntityId] = ev.UtcMs;
            }

            var frame = FindFrameAtTime(frames, p.TimeSec);
            uint bestEntity = 0;
            uint bestBaseId = 0;
            float bestDistXZ = float.MaxValue;
            float bestDistY = 0f;

            foreach (var kv in trophyPosByEntity)
            {
                float dx = frame.X - kv.Value.Pos.X;
                float dz = frame.Z - kv.Value.Pos.Z;
                float dXZ = MathF.Sqrt(dx * dx + dz * dz);
                if (dXZ < bestDistXZ)
                {
                    bestDistXZ = dXZ;
                    bestDistY = frame.Y - kv.Value.Pos.Y;
                    bestEntity = kv.Key;
                    bestBaseId = kv.Value.BaseId;
                }
            }

            if (bestEntity == 0 || bestDistXZ > 8.0f)
                continue;

            int slotIdx = (int)a3;
            if (!seenSlots.Add(slotIdx))
                continue;

            long latencyMs = lastEnterByEntity.TryGetValue(bestEntity, out long enterMs)
                ? Math.Max(0, p.UtcMs - enterMs)
                : 0;

            list.Add(new ServerTrophyAckSummary(
                p.TimeSec,
                slotIdx,
                bestEntity,
                bestBaseId,
                bestDistXZ,
                bestDistY,
                frame.IsJumping,
                latencyMs));
        }

        return list;
    }

    private static List<GimmickClockSummary> ExtractGimmickClocks(List<CapturedPacketEntry> packets)
    {
        var grouped = new Dictionary<(uint DirId, uint SubCmd, uint Param2), List<float>>();
        foreach (var p in packets)
        {
            if (p.Dir != "Rx" || p.SrcEntity != p.DstEntity || string.IsNullOrEmpty(p.PayloadHex) || p.PayloadHex.Length < 64)
                continue;

            uint dirId = ReadHexU32(p.PayloadHex, 16);
            if ((dirId & 0xFFFF0000u) != 0x80040000u)
                continue;

            uint subCmd = ReadHexU32(p.PayloadHex, 20);
            if (subCmd != 0x00080004u)
                continue;

            uint param2 = ReadHexU32(p.PayloadHex, 24);
            var key = (dirId, subCmd, param2);
            if (!grouped.TryGetValue(key, out var times))
            {
                times = [];
                grouped[key] = times;
            }
            times.Add(p.TimeSec);
        }

        var result = new List<GimmickClockSummary>(grouped.Count);
        foreach (var kv in grouped)
        {
            if (kv.Value.Count < 3)
                continue;
            float first = kv.Value[0];
            float last = kv.Value[^1];
            float avgPeriod = (last - first) / (kv.Value.Count - 1);
            result.Add(new GimmickClockSummary(
                kv.Key.DirId,
                kv.Key.SubCmd,
                kv.Key.Param2,
                kv.Value.Count,
                first,
                last,
                avgPeriod));
        }

        result.Sort((a, b) =>
        {
            int c = a.SubCommand.CompareTo(b.SubCommand);
            return c != 0 ? c : a.Param2.CompareTo(b.Param2);
        });
        return result;
    }

    private static TelemetryFrame FindFrameAtTime(List<TelemetryFrame> frames, float timeSec)
    {
        int lo = 0;
        int hi = frames.Count - 1;
        while (lo < hi)
        {
            int mid = (lo + hi) / 2;
            if (frames[mid].TimeSec < timeSec)
                lo = mid + 1;
            else
                hi = mid;
        }
        return frames[lo];
    }

    private static uint ReadHexU32(string hex, int byteOffset)
    {
        int idx = byteOffset * 2;
        var span = hex.AsSpan();
        uint b0 = byte.Parse(span.Slice(idx, 2), System.Globalization.NumberStyles.HexNumber, System.Globalization.CultureInfo.InvariantCulture);
        uint b1 = byte.Parse(span.Slice(idx + 2, 2), System.Globalization.NumberStyles.HexNumber, System.Globalization.CultureInfo.InvariantCulture);
        uint b2 = byte.Parse(span.Slice(idx + 4, 2), System.Globalization.NumberStyles.HexNumber, System.Globalization.CultureInfo.InvariantCulture);
        uint b3 = byte.Parse(span.Slice(idx + 6, 2), System.Globalization.NumberStyles.HexNumber, System.Globalization.CultureInfo.InvariantCulture);
        return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
    }

    private static List<TrophyDwellSummary> ExtractTrophyDwells(List<WorldObjectEvent> objEvents)
    {
        var activeEnter = new Dictionary<uint, WorldObjectEvent>();
        var list = new List<TrophyDwellSummary>();

        foreach (var ev in objEvents)
        {
            if (IsNonTrophyBaseId(ev.BaseId))
                continue;

            if (ev.EventKind == "ProximityEnter")
            {
                activeEnter[ev.EntityId] = ev;
            }
            else if (ev.EventKind is "ProximityLeave" or "Despawn" && activeEnter.Remove(ev.EntityId, out var enter))
            {
                float dwellSec = MathF.Max(0f, (ev.UtcMs - enter.UtcMs) * 0.001f);
                list.Add(new TrophyDwellSummary(
                    ev.EntityId,
                    ev.BaseId,
                    ev.Name,
                    enter.TimeSec,
                    ev.TimeSec,
                    dwellSec,
                    enter.PlayerDistXZ,
                    enter.PlayerDistY));
            }
            else if (ev.EventKind == "StateChanged" &&
                     ev.PlayerDistXZ <= 8.0f &&
                     ((ev.Visibility ?? 0) != 0 || (ev.RenderFlags ?? 0) != 0 || (ev.EventState ?? 0) != 0) &&
                     activeEnter.Remove(ev.EntityId, out var enterState))
            {
                float dwellSec = MathF.Max(0f, (ev.UtcMs - enterState.UtcMs) * 0.001f);
                list.Add(new TrophyDwellSummary(
                    ev.EntityId,
                    ev.BaseId,
                    ev.Name,
                    enterState.TimeSec,
                    ev.TimeSec,
                    dwellSec,
                    enterState.PlayerDistXZ,
                    enterState.PlayerDistY));
            }
        }

        return list;
    }

    private static VariantMatchSummary? MatchVariantFromCache(uint territoryId, List<WorldObjectEvent> objEvents, string cacheDir)
    {
        string? prefix = territoryId switch
        {
            792 => "belahdia_",
            899 => "nym_",
            1098 => "sylphstep_",
            _ => null
        };

        var spawnPositions = new Dictionary<uint, Vector3>();
        foreach (var ev in objEvents)
        {
            if ((ev.EventKind == "Snapshot" || ev.EventKind == "Spawn") && !IsNonTrophyBaseId(ev.BaseId) && !spawnPositions.ContainsKey(ev.EntityId))
                spawnPositions[ev.EntityId] = new Vector3(ev.X, ev.Y, ev.Z);
        }

        if (spawnPositions.Count == 0)
            return null;

        VariantMatchSummary? best = null;
        foreach (string path in Directory.GetFiles(cacheDir, "*.poi.json"))
        {
            string fileName = Path.GetFileName(path);
            if (fileName.EndsWith("_run.poi.json", StringComparison.OrdinalIgnoreCase))
                continue;
            if (prefix != null && !fileName.StartsWith(prefix, StringComparison.OrdinalIgnoreCase))
                continue;

            var tbl = MacroPoiTable.LoadJson(path);
            if (territoryId != 0 && tbl.TerritoryId != territoryId)
                continue;

            int matchedCount = 0;
            float sumErr = 0f;
            var matchedSlots = new List<int>();
            var usedSlots = new HashSet<int>();

            foreach (var pos in spawnPositions.Values)
            {
                int bestSlot = -1;
                float bestDist = float.MaxValue;
                for (int s = 0; s < tbl.Slots.Count; s++)
                {
                    if (usedSlots.Contains(s))
                        continue;
                    float d = Vector3.Distance(pos, tbl.Slots[s].PositionVec);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        bestSlot = s;
                    }
                }

                if (bestSlot >= 0 && bestDist <= 1.25f)
                {
                    usedSlots.Add(bestSlot);
                    matchedSlots.Add(bestSlot);
                    matchedCount++;
                    sumErr += bestDist;
                }
            }

            if (matchedCount > 0)
            {
                float meanErr = sumErr / matchedCount;
                if (best == null ||
                    matchedCount > best.MatchedSpawnCount ||
                    (matchedCount == best.MatchedSpawnCount && meanErr < best.MeanMatchError))
                {
                    string slug = tbl.TerritoryId switch
                    {
                        899 => "nym",
                        1098 => "sylphstep",
                        _ => "belahdia"
                    };
                    matchedSlots.Sort();
                    best = new VariantMatchSummary(slug, tbl.VariantCode, path, matchedCount, spawnPositions.Count, meanErr, matchedSlots);
                }
            }
        }

        return best;
    }

    private static List<T> ReadJsonl<T>(string path)
    {
        var list = new List<T>();
        if (!File.Exists(path))
            return list;

        foreach (string line in File.ReadLines(path))
        {
            if (string.IsNullOrWhiteSpace(line))
                continue;
            var item = JsonSerializer.Deserialize<T>(line, CaptureJson.DefaultOptions);
            if (item != null)
                list.Add(item);
        }
        return list;
    }
}
