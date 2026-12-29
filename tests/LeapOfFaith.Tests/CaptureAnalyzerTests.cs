using System;
using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using LeapOfFaith.Core.Capture;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Extractor;

namespace LeapOfFaith.Tests;

public class CaptureAnalyzerTests
{
    [Fact]
    public void Analyze_ComputesJumpArcsTrophyAckLatencyAndNearbyRxOpcodes()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"lof_cap_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            var meta = new CaptureSessionMeta
            {
                SessionId = "test_session",
                GameVersion = "2026.11.25.0000.0000",
                StartedUtcMs = 1_000_000,
                EndedUtcMs = 1_010_000,
                TerritoryId = 899,
                LocalPlayerEntityId = 0x10000001,
                PacketHooksActive = true,
                UnscramblerActive = true
            };
            File.WriteAllText(Path.Combine(tempDir, "meta.json"), JsonSerializer.Serialize(meta, CaptureJson.IndentedOptions));

            var telemetryLines = new List<string>();
            for (int i = 0; i < 6; i++)
            {
                bool jumping = i is >= 1 and <= 4;
                float y = jumping ? (i is 2 or 3 ? 1.80f : 0.85f) : 0f;
                float x = i * 0.12f;
                var tf = new TelemetryFrame(
                    TimeSec: i * 0.20f,
                    UtcMs: 1_000_000 + i * 200,
                    X: x,
                    Y: y,
                    Z: 0f,
                    YawRad: 1.57f,
                    Vx: 7.2f,
                    Vy: 0f,
                    Vz: 0f,
                    SpeedXZ: 7.2f,
                    IsJumping: jumping,
                    IsWalking: false,
                    HasJog: true,
                    HasSprint: false,
                    BetweenAreas: false,
                    OccupiedInEvent: false,
                    State: jumping ? JumpState.Ascending : JumpState.Grounded,
                    TrophyMask: 0);
                telemetryLines.Add(JsonSerializer.Serialize(tf, CaptureJson.DefaultOptions));
            }
            File.WriteAllLines(Path.Combine(tempDir, "telemetry.jsonl"), telemetryLines);

            var objEvents = new List<WorldObjectEvent>
            {
                new(0.0f, 1_000_000, "Snapshot", 0x40000101, 2009602, 2009602, "EventObj", "Cactpot Trophy", 1.0f, 0f, 0f, 3.0f, 0f, false),
                new(1.0f, 1_001_000, "ProximityEnter", 0x40000101, 2009602, 2009602, "EventObj", "Cactpot Trophy", 1.0f, 0f, 0f, 0.45f, 0.10f, false),
                new(1.42f, 1_001_420, "Despawn", 0x40000101, 2009602, 2009602, "EventObj", "Cactpot Trophy", 1.0f, 0f, 0f, 0.40f, 0.10f, false)
            };
            File.WriteAllLines(
                Path.Combine(tempDir, "objects.jsonl"),
                objEvents.ConvertAll(e => JsonSerializer.Serialize(e, CaptureJson.DefaultOptions)));

            var packets = new List<CapturedPacketEntry>
            {
                new(1.40f, 1_001_400, "Rx", 3, 0x0195, 0x40000101, 0x10000001, 1, 100, true, 32, "AABBCCDD"),
                new(1.02f, 1_001_020, "Tx", 3, 0x0088, 0x10000001, 0x10000001, 0, 101, false, 48, "11223344")
            };
            File.WriteAllLines(
                Path.Combine(tempDir, "packets.jsonl"),
                packets.ConvertAll(p => JsonSerializer.Serialize(p, CaptureJson.DefaultOptions)));

            var report = CaptureAnalyzer.Analyze(tempDir);
            Assert.Equal(6, report.TelemetryCount);
            Assert.Equal(3, report.ObjectEventCount);
            Assert.Equal(2, report.PacketCount);
            Assert.Equal(1, report.UnscrambledRxCount);

            var arc = Assert.Single(report.JumpArcs);
            Assert.Equal("Jog", arc.Regime);
            Assert.InRange(arc.ApexDeltaY, 0.90f, 1.00f);

            var ack = Assert.Single(report.TrophyAcks);
            Assert.Equal(420, ack.AckLatencyMs);
            var nearbyRx = Assert.Single(ack.NearbyRxOpcodes);
            Assert.Equal((ushort)0x0195, nearbyRx.Opcode);
            Assert.Equal(-20, nearbyRx.DeltaMs);
        }
        finally
        {
            if (Directory.Exists(tempDir))
                Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void Analyze_DetectsStateChangedCollectionAndIgnoresDistantRenderCullDespawns()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"lof_cap_state_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            var meta = new CaptureSessionMeta
            {
                SessionId = "test_state_changed",
                GameVersion = "2026.11.25.0000.0000",
                StartedUtcMs = 2_000_000,
                EndedUtcMs = 2_010_000,
                TerritoryId = 1098,
                LocalPlayerEntityId = 0x10000001
            };
            File.WriteAllText(Path.Combine(tempDir, "meta.json"), JsonSerializer.Serialize(meta, CaptureJson.IndentedOptions));
            File.WriteAllText(Path.Combine(tempDir, "telemetry.jsonl"), string.Empty);

            var objEvents = new List<WorldObjectEvent>
            {
                new(0.0f, 2_000_000, "Snapshot", 0x40000101, 2009588, 2009588, "EventObj", "Gold Trophy", 1.0f, 0f, 0f, 5.0f, 0f, false, 0, 0, 0),
                new(0.0f, 2_000_000, "Snapshot", 0x40000102, 2009590, 2009590, "EventObj", "Far Trophy", 100.0f, 0f, 0f, 100.0f, 0f, false, 0, 0, 0),
                new(1.0f, 2_001_000, "ProximityEnter", 0x40000101, 2009588, 2009588, "EventObj", "Gold Trophy", 1.0f, 0f, 0f, 0.55f, 0.05f, false, 0, 0, 0),
                new(1.85f, 2_001_850, "StateChanged", 0x40000101, 2009588, 2009588, "EventObj", "Gold Trophy", 1.0f, 0f, 0f, 0.52f, 0.05f, false, 0, 1, 2),
                new(5.0f, 2_005_000, "Despawn", 0x40000102, 2009590, 2009590, "EventObj", "Far Trophy", 100.0f, 0f, 0f, 120.0f, 0f, false, 0, 0, 0)
            };
            File.WriteAllLines(
                Path.Combine(tempDir, "objects.jsonl"),
                objEvents.ConvertAll(e => JsonSerializer.Serialize(e, CaptureJson.DefaultOptions)));

            var packets = new List<CapturedPacketEntry>
            {
                new(1.84f, 2_001_840, "Rx", 3, 0x0210, 0x40000101, 0x10000001, 1, 100, true, 32, "AABBCCDD")
            };
            File.WriteAllLines(
                Path.Combine(tempDir, "packets.jsonl"),
                packets.ConvertAll(p => JsonSerializer.Serialize(p, CaptureJson.DefaultOptions)));

            var report = CaptureAnalyzer.Analyze(tempDir);

            var ack = Assert.Single(report.TrophyAcks);
            Assert.Equal(0x40000101u, ack.EntityId);
            Assert.Equal(850, ack.AckLatencyMs);
            var rx = Assert.Single(ack.NearbyRxOpcodes);
            Assert.Equal((ushort)0x0210, rx.Opcode);

            var dwell = Assert.Single(report.TrophyDwells);
            Assert.Equal(0.85f, dwell.DwellSec, 2);
        }
        finally
        {
            if (Directory.Exists(tempDir))
                Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void Analyze_ExcludesBelahdiaLaunchPadSplitsBufferedJumpsAndTagsLaunchPadFlight()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"lof_cap_t792_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            var meta = new CaptureSessionMeta
            {
                SessionId = "test_belahdia_pad_and_bhop",
                GameVersion = "2026.11.25.0000.0000",
                StartedUtcMs = 3_000_000,
                EndedUtcMs = 3_010_000,
                TerritoryId = 792,
                LocalPlayerEntityId = 0x10000001
            };
            File.WriteAllText(Path.Combine(tempDir, "meta.json"), JsonSerializer.Serialize(meta, CaptureJson.IndentedOptions));

            var objEvents = new List<WorldObjectEvent>
            {
                new(0.0f, 3_000_000, "Spawn", 0x4000000D, 2009650, 2009650, "EventObj", "", -65.5f, -59.8f, -56.3f, 6.8f, 0.1f, false),
                new(0.4f, 3_000_400, "ProximityEnter", 0x4000000D, 2009650, 2009650, "EventObj", "", -65.5f, -59.8f, -56.3f, 2.4f, 0.1f, false),
                new(0.8f, 3_000_800, "ProximityLeave", 0x4000000D, 2009650, 2009650, "EventObj", "", -65.5f, -59.8f, -56.3f, 2.6f, 0.1f, true),
                new(0.0f, 3_000_000, "Spawn", 0x40000002, 2009590, 2009590, "EventObj", "", 1.0f, 0.0f, 0.0f, 10.0f, 0.0f, false),
                new(5.0f, 3_005_000, "ProximityEnter", 0x40000002, 2009590, 2009590, "EventObj", "", 1.0f, 0.0f, 0.0f, 0.5f, 0.0f, false),
                new(5.8f, 3_005_800, "ProximityLeave", 0x40000002, 2009590, 2009590, "EventObj", "", 1.0f, 0.0f, 0.0f, 2.6f, 0.0f, false)
            };
            File.WriteAllLines(
                Path.Combine(tempDir, "objects.jsonl"),
                objEvents.ConvertAll(e => JsonSerializer.Serialize(e, CaptureJson.DefaultOptions)));

            var frames = new List<TelemetryFrame>();
            void AddFrame(int msOffset, float x, float y, float vy, float spd, bool jumping)
            {
                frames.Add(new TelemetryFrame(
                    TimeSec: msOffset * 0.001f,
                    UtcMs: 3_000_000 + msOffset,
                    X: x,
                    Y: y,
                    Z: 0f,
                    YawRad: 1.57f,
                    Vx: spd,
                    Vy: vy,
                    Vz: 0f,
                    SpeedXZ: spd,
                    IsJumping: jumping,
                    IsWalking: false,
                    HasJog: false,
                    HasSprint: false,
                    BetweenAreas: false,
                    OccupiedInEvent: false,
                    State: jumping ? (vy >= 0f ? JumpState.Ascending : JumpState.Falling) : JumpState.Grounded,
                    TrophyMask: 0));
            }

            // 1. Scripted LaunchPad flight (Apex=10.0f, meanSpd=20.0f)
            AddFrame(1000, 0f, 0f, 20f, 20f, true);
            AddFrame(1500, 10f, 10f, 0f, 20f, true);
            AddFrame(2000, 20f, -5f, -15f, 20f, true);
            AddFrame(2200, 20f, -5f, 0f, 0f, false);

            // 2. Contiguous IsJumping sequence containing two jump-buffered hops
            // Hop A
            AddFrame(3000, 20.0f, 0.0f, 8.5f, 6.0f, true);
            AddFrame(3200, 21.2f, 1.5f, 4.0f, 6.0f, true);
            AddFrame(3400, 22.4f, 1.8f, -0.3f, 6.0f, true);
            AddFrame(3600, 23.6f, 0.0f, 0.0f, 6.0f, true);
            // Hop B (buffered jump right across landing frame)
            AddFrame(3800, 24.8f, 0.5f, 8.5f, 6.0f, true);
            AddFrame(4000, 26.0f, 1.7f, 4.0f, 6.0f, true);
            AddFrame(4200, 27.2f, 1.8f, -0.4f, 6.0f, true);
            AddFrame(4400, 28.4f, 0.2f, -4.0f, 6.0f, true);
            AddFrame(4600, 29.0f, 0.0f, 0.0f, 0.0f, false);

            File.WriteAllLines(
                Path.Combine(tempDir, "telemetry.jsonl"),
                frames.ConvertAll(f => JsonSerializer.Serialize(f, CaptureJson.DefaultOptions)));
            File.WriteAllText(Path.Combine(tempDir, "packets.jsonl"), string.Empty);

            var report = CaptureAnalyzer.Analyze(tempDir);

            var dwell = Assert.Single(report.TrophyDwells);
            Assert.Equal(2009590u, dwell.BaseId);

            Assert.Equal(3, report.JumpArcs.Count);
            Assert.Equal("LaunchPad", report.JumpArcs[0].Regime);
            Assert.Equal("Run", report.JumpArcs[1].Regime);
            Assert.Equal("Run", report.JumpArcs[2].Regime);
        }
        finally
        {
            if (Directory.Exists(tempDir))
                Directory.Delete(tempDir, recursive: true);
        }
    }

    [Fact]
    public void Analyze_ExcludesNymEntryAndCourseUpdraftPads()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"lof_cap_t899_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tempDir);

        try
        {
            var meta = new CaptureSessionMeta
            {
                SessionId = "test_nym_updraft_filter",
                GameVersion = "2026.11.25.0000.0000",
                StartedUtcMs = 4_000_000,
                EndedUtcMs = 4_010_000,
                TerritoryId = 899,
                LocalPlayerEntityId = 0x10000001
            };
            File.WriteAllText(Path.Combine(tempDir, "meta.json"), JsonSerializer.Serialize(meta, CaptureJson.IndentedOptions));

            var objEvents = new List<WorldObjectEvent>
            {
                new(0.0f, 4_000_000, "Spawn", 0x4000E233, 2010950, 2010950, "EventObj", "", 6.96f, 141.00f, 2.36f, 10.0f, 0f, false),
                new(0.5f, 4_000_500, "ProximityEnter", 0x4000E233, 2010950, 2010950, "EventObj", "", 6.96f, 141.00f, 2.36f, 2.4f, 0f, false),
                new(1.0f, 4_001_000, "ProximityLeave", 0x4000E233, 2010950, 2010950, "EventObj", "", 6.96f, 141.00f, 2.36f, 2.7f, 0f, true),
                new(0.0f, 4_000_000, "Spawn", 0x4000E237, 2010979, 2010979, "EventObj", "", 114.19f, 150.97f, 113.72f, 50.0f, 0f, false),
                new(2.0f, 4_002_000, "ProximityEnter", 0x4000E237, 2010979, 2010979, "EventObj", "", 114.19f, 150.97f, 113.72f, 2.4f, 0.5f, false),
                new(2.6f, 4_002_600, "ProximityLeave", 0x4000E237, 2010979, 2010979, "EventObj", "", 114.19f, 150.97f, 113.72f, 2.7f, -0.3f, true),
                new(0.0f, 4_000_000, "Spawn", 0x4000E236, 2010980, 2010980, "EventObj", "", 143.27f, 153.57f, 113.69f, 60.0f, 0f, false),
                new(3.0f, 4_003_000, "ProximityEnter", 0x4000E236, 2010980, 2010980, "EventObj", "", 143.27f, 153.57f, 113.69f, 2.4f, 0f, false),
                new(3.5f, 4_003_500, "ProximityLeave", 0x4000E236, 2010980, 2010980, "EventObj", "", 143.27f, 153.57f, 113.69f, 2.6f, 0f, true),
                new(0.0f, 4_000_000, "Spawn", 0x4000E235, 2010981, 2010981, "EventObj", "", 96.30f, 141.71f, 173.45f, 70.0f, 0f, false),
                new(4.0f, 4_004_000, "ProximityEnter", 0x4000E235, 2010981, 2010981, "EventObj", "", 96.30f, 141.71f, 173.45f, 2.4f, 0f, false),
                new(4.5f, 4_004_500, "ProximityLeave", 0x4000E235, 2010981, 2010981, "EventObj", "", 96.30f, 141.71f, 173.45f, 2.6f, 0f, true),
                new(0.0f, 4_000_000, "Spawn", 0x4000E232, 2009588, 2009588, "EventObj", "", 97.22f, 155.00f, 205.65f, 80.0f, 0f, false),
                new(6.0f, 4_006_000, "ProximityEnter", 0x4000E232, 2009588, 2009588, "EventObj", "", 97.22f, 155.00f, 205.65f, 2.4f, 0.1f, false),
                new(7.5f, 4_007_500, "ProximityLeave", 0x4000E232, 2009588, 2009588, "EventObj", "", 97.22f, 155.00f, 205.65f, 2.6f, 0.1f, false)
            };
            File.WriteAllLines(
                Path.Combine(tempDir, "objects.jsonl"),
                objEvents.ConvertAll(e => JsonSerializer.Serialize(e, CaptureJson.DefaultOptions)));
            File.WriteAllText(Path.Combine(tempDir, "telemetry.jsonl"), string.Empty);
            File.WriteAllText(Path.Combine(tempDir, "packets.jsonl"), string.Empty);

            var report = CaptureAnalyzer.Analyze(tempDir);

            var dwell = Assert.Single(report.TrophyDwells);
            Assert.Equal(2009588u, dwell.BaseId);
            Assert.Equal(1.50f, dwell.DwellSec, 2);
        }
        finally
        {
            if (Directory.Exists(tempDir))
                Directory.Delete(tempDir, recursive: true);
        }
    }
}
