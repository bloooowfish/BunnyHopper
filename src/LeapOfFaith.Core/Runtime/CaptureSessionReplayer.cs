using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text.Json;
using LeapOfFaith.Core.Capture;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Runtime;

public sealed record CaptureReplayDiscovery(
    float TimeSec,
    uint EntityId,
    uint BaseId,
    int SlotIndex,
    string TierLabel);

public sealed record CaptureReplayProfileTransition(
    float TimeSec,
    MovementProfile Profile);

public sealed record CaptureReplaySummary(
    string SessionId,
    uint TerritoryId,
    string? MatchedVariant,
    bool VariantConfident,
    float VariantMatchError,
    float FirstVariantMatchTimeSec,
    MovementProfile InitialProfile,
    MovementProfile FinalProfile,
    List<CaptureReplayProfileTransition> ProfileTransitions,
    int DiscoveredTrophies,
    int CollectedTrophies,
    int PacketConfirmedTrophies,
    int ReplanCount,
    double MaxSolveMicroseconds,
    int ObservedLaunchFlights,
    bool ObservedMoonspore,
    List<GimmickClockState> GimmickClocks,
    Vector3? ObservedGoalPosition,
    LiveCoursePhase PeakPhase,
    LiveCoursePhase FinalPhase,
    List<CaptureReplayDiscovery> Discoveries,
    LiveCourseStateSnapshot FinalSnapshot);

/// <summary>
/// Replays recorded capture sessions (meta.json, objects.jsonl, packets.jsonl, telemetry.jsonl)
/// in strict chronological order against LiveCourseController for deterministic integration testing.
/// </summary>
public static class CaptureSessionReplayer
{
    private enum StreamEventKind
    {
        Object = 0,
        Packet = 1,
        Frame = 2
    }

    private readonly record struct StreamItem(
        long UtcMs,
        float TimeSec,
        StreamEventKind Kind,
        int Sequence,
        WorldObjectEvent? Obj,
        CapturedPacketEntry? Packet,
        TelemetryFrame? Frame,
        bool HasMoonspore);

    public static CaptureReplaySummary Replay(string captureDir, RuntimeCacheRepository repository)
    {
        if (!Directory.Exists(captureDir))
            throw new DirectoryNotFoundException($"Capture directory not found: {captureDir}");

        string metaPath = Path.Combine(captureDir, "meta.json");
        var meta = File.Exists(metaPath)
            ? (JsonSerializer.Deserialize<CaptureSessionMeta>(File.ReadAllText(metaPath), CaptureJson.DefaultOptions) ?? new CaptureSessionMeta())
            : new CaptureSessionMeta();

        var frames = ReadJsonl<TelemetryFrame>(Path.Combine(captureDir, "telemetry.jsonl"));
        var objEvents = ReadJsonl<WorldObjectEvent>(Path.Combine(captureDir, "objects.jsonl"));
        var packets = ReadJsonl<CapturedPacketEntry>(Path.Combine(captureDir, "packets.jsonl"));

        var items = new List<StreamItem>(frames.Count + objEvents.Count + packets.Count);
        int seq = 0;

        foreach (var ev in objEvents)
        {
            items.Add(new StreamItem(ev.UtcMs, ev.TimeSec, StreamEventKind.Object, seq++, ev, null, null, false));
        }

        foreach (var pkt in packets)
        {
            if (pkt.Dir == "Rx" && pkt.SrcEntity == pkt.DstEntity && !string.IsNullOrEmpty(pkt.PayloadHex))
                items.Add(new StreamItem(pkt.UtcMs, pkt.TimeSec, StreamEventKind.Packet, seq++, null, pkt, null, false));
        }

        bool activeMoonspore = false;
        foreach (var f in frames)
        {
            if (f.StatusIds != null)
                activeMoonspore = Array.IndexOf(f.StatusIds, LeapOfFaithProtocolConstants.StatusMoonspore) >= 0;

            items.Add(new StreamItem(f.UtcMs, f.TimeSec, StreamEventKind.Frame, seq++, null, null, f, activeMoonspore));
        }

        items.Sort((a, b) =>
        {
            int cmp = a.UtcMs.CompareTo(b.UtcMs);
            if (cmp != 0)
                return cmp;
            cmp = a.TimeSec.CompareTo(b.TimeSec);
            if (cmp != 0)
                return cmp;
            cmp = a.Kind.CompareTo(b.Kind);
            if (cmp != 0)
                return cmp;
            return a.Sequence.CompareTo(b.Sequence);
        });

        var controller = new LiveCourseController(repository);
        controller.EnterTerritory(meta.TerritoryId);
        if (meta.PacketHooksActive && packets.Count > 0)
            controller.MarkPacketTrackingActive();

        var initialProfile = controller.ActiveProfile;
        var lastProfile = initialProfile;
        var profileTransitions = new List<CaptureReplayProfileTransition>();
        var discoveredEntities = new HashSet<uint>();
        var discoveries = new List<CaptureReplayDiscovery>();
        float firstMatchTime = -1f;
        int launchFlights = 0;
        bool prevInFlight = false;
        bool observedMoonspore = false;
        Vector3? observedGoal = null;
        LiveCoursePhase peakPhase = controller.Phase;

        for (int i = 0; i < items.Count; i++)
        {
            var item = items[i];
            switch (item.Kind)
            {
                case StreamEventKind.Object:
                {
                    var ev = item.Obj!;
                    if (ev.EventKind is "Snapshot" or "Spawn" or "StateChanged" or "TargetableChanged")
                    {
                        var snap = new LiveObjectSnapshot(
                            ev.EntityId,
                            ev.BaseId,
                            new Vector3(ev.X, ev.Y, ev.Z),
                            ev.EventState ?? 0,
                            ev.Visibility ?? 0,
                            ev.RenderFlags ?? 0);
                        controller.OnObjectSpawnOrUpdate(snap, ev.TimeSec);

                        if (LeapOfFaithProtocolConstants.IsGoalBaseId(ev.BaseId) &&
                            LeapOfFaithProtocolConstants.IsValidGoalPosition(snap.Position))
                        {
                            observedGoal ??= snap.Position;
                        }
                    }
                    else if (ev.EventKind == "Despawn")
                    {
                        controller.OnObjectDespawn(ev.EntityId, ev.TimeSec);
                    }
                    break;
                }

                case StreamEventKind.Packet:
                {
                    controller.OnCapturedPacket(item.Packet!);
                    break;
                }

                case StreamEventKind.Frame:
                {
                    var f = item.Frame!;
                    if (item.HasMoonspore)
                        observedMoonspore = true;

                    controller.UpdatePlayer(new LivePlayerSnapshot(
                        f.TimeSec,
                        new Vector3(f.X, f.Y, f.Z),
                        f.YawRad,
                        new Vector3(f.Vx, f.Vy, f.Vz),
                        f.SpeedXZ,
                        f.IsJumping,
                        f.IsWalking,
                        f.HasJog,
                        f.HasSprint,
                        item.HasMoonspore,
                        0f,
                        f.BetweenAreas,
                        f.OccupiedInEvent,
                        f.State));
                    break;
                }
            }

            var snapNow = controller.GetSnapshot();
            if (snapNow.VariantCode != null && firstMatchTime < 0f)
                firstMatchTime = item.TimeSec;

            if (snapNow.ActiveProfile != lastProfile)
            {
                lastProfile = snapNow.ActiveProfile;
                profileTransitions.Add(new CaptureReplayProfileTransition(item.TimeSec, lastProfile));
            }

            if (snapNow.InLaunchFlight && !prevInFlight)
                launchFlights++;
            prevInFlight = snapNow.InLaunchFlight;

            if (snapNow.Phase > peakPhase && snapNow.Phase != LiveCoursePhase.Exited)
                peakPhase = snapNow.Phase;

            foreach (var tr in snapNow.TrackedTrophies)
            {
                if (discoveredEntities.Add(tr.EntityId))
                {
                    discoveries.Add(new CaptureReplayDiscovery(
                        tr.DiscoveredTimeSec,
                        tr.EntityId,
                        tr.BaseId,
                        tr.SlotIndex,
                        tr.TierLabel));
                }
            }
        }

        var finalSnap = controller.GetSnapshot();
        if (finalSnap.Phase > peakPhase && finalSnap.Phase != LiveCoursePhase.Exited)
            peakPhase = finalSnap.Phase;

        return new CaptureReplaySummary(
            meta.SessionId,
            meta.TerritoryId,
            finalSnap.VariantCode,
            finalSnap.VariantConfident,
            finalSnap.VariantMatchError,
            firstMatchTime,
            initialProfile,
            finalSnap.ActiveProfile,
            profileTransitions,
            finalSnap.DiscoveredTrophyCount,
            finalSnap.CollectedTrophyCount,
            finalSnap.PacketConfirmedCount,
            finalSnap.ReplanCount,
            finalSnap.MaxSolveMicroseconds,
            launchFlights,
            observedMoonspore,
            finalSnap.GimmickClocks,
            observedGoal ?? (finalSnap.GoalObserved ? finalSnap.GoalPosition : null),
            peakPhase,
            finalSnap.Phase,
            discoveries,
            finalSnap);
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
