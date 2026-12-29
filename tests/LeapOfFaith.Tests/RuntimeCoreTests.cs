using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Numerics;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Tests;

public class RuntimeCoreTests
{
    private static string FindRepoRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "LeapOfFaithResearch.sln")))
                return dir.FullName;
            dir = dir.Parent;
        }
        throw new DirectoryNotFoundException("Could not locate LeapOfFaithResearch.sln from test base directory.");
    }

    [Fact]
    public void RuntimeCachePack_RealArchive27JogTables_MatchesJsonParityAndMeetsPerformanceBudget()
    {
        string repoRoot = FindRepoRoot();
        string cacheDir = Path.Combine(repoRoot, "output", "cache");
        string binPath = Path.Combine(cacheDir, "leap_runtime_cache.bin");

        if (!File.Exists(binPath))
            return;
        long sizeBytes = new FileInfo(binPath).Length;
        Assert.InRange(sizeBytes, 100_000, 12 * 1024 * 1024);

        var swIndex = Stopwatch.StartNew();
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
        swIndex.Stop();

        Assert.Equal(27, repo.TableCount);
        Assert.Equal(27, repo.VariantCount);
        Assert.True(swIndex.Elapsed.TotalMilliseconds < 100.0, $"Index load took {swIndex.Elapsed.TotalMilliseconds:F2}ms");

        var checks = new (uint TerritoryId, string Slug, string Variant, MovementProfile Profile)[]
        {
            (792, "belahdia", "2-3", MovementProfile.Jog),
            (899, "nym", "3-2", MovementProfile.Jog),
            (1098, "sylphstep", "2-3", MovementProfile.Jog)
        };

        int[] subset10 = [0, 1, 2, 4, 6, 7, 9, 12, 13, 14];

        foreach (var c in checks)
        {
            string jsonPath = Path.Combine(cacheDir, $"{c.Slug}_{c.Variant}.poi.json");
            if (!File.Exists(jsonPath))
                continue;
            var jsonTable = MacroPoiTable.LoadJson(jsonPath);

            var swLoad = Stopwatch.StartNew();
            var packedTable = repo.GetTable(c.TerritoryId, c.Variant, c.Profile);
            swLoad.Stop();

            Assert.NotNull(packedTable);
            Assert.True(swLoad.Elapsed.TotalMilliseconds < 50.0, $"Load {c.Slug} {c.Variant} {c.Profile} took {swLoad.Elapsed.TotalMilliseconds:F2}ms");

            var exp = jsonTable.SolveSubset(subset10);
            var act = packedTable!.SolveSubset(subset10);

            Assert.Equal(exp.PlannedSlots, act.PlannedSlots);
            Assert.Equal(exp.Route.Segments.Count, act.Route.Segments.Count);
            Assert.Equal(exp.Route.TotalEstimatedSeconds, act.Route.TotalEstimatedSeconds, 4);

            // Verify SolveSubsetFromPoi from first planned slot
            int firstPoi = act.PlannedSlots[0] + 1;
            var mid = packedTable.SolveSubsetFromPoi(firstPoi, subset10);
            Assert.True(mid.Route.GoalReachable);
            Assert.Equal(act.PlannedSlots.Count - 1, mid.PlannedSlots.Count);
        }
    }

    [Fact]
    public void ProtocolConstants_ParsesRxSelfPacketsAndFiltersDummyGoal()
    {
        byte[] BuildWords56(uint w0, uint w1, uint w2, uint w3)
        {
            var buf = new byte[56];
            BitConverter.GetBytes(w0).CopyTo(buf, 16);
            BitConverter.GetBytes(w1).CopyTo(buf, 20);
            BitConverter.GetBytes(w2).CopyTo(buf, 24);
            BitConverter.GetBytes(w3).CopyTo(buf, 28);
            return buf;
        }

        // 1. Trophy ACK
        byte[] ackBytes = BuildWords56(0x6D, 0x80040018, 0, 7);
        Assert.True(LeapOfFaithProtocolConstants.TryParseServerTrophyAck(ackBytes, out var ack));
        Assert.Equal(0x80040018u, ack.DirectorId);
        Assert.Equal(7, ack.ServerSlotIndex);
        Assert.True(LeapOfFaithProtocolConstants.TryParseRxSelfEvent(Convert.ToHexString(ackBytes), out var ackParsed));
        Assert.Equal(RxSelfEventKind.ServerTrophyAck, ackParsed.Kind);

        // 2. Goal reached & Duty exit & Reward banner
        Assert.True(LeapOfFaithProtocolConstants.TryParseGoalOrExitEvent(BuildWords56(0x6D, 0x8004000C, 1, 0x73C69E), out var goalEvt));
        Assert.Equal(GoalOrExitEventKind.GoalReached, goalEvt.Kind);
        Assert.True(LeapOfFaithProtocolConstants.TryParseGoalOrExitEvent(BuildWords56(0x65, 0x80040027, 0, 0), out var exitEvt));
        Assert.Equal(GoalOrExitEventKind.DutyExit, exitEvt.Kind);
        Assert.True(LeapOfFaithProtocolConstants.TryParseGoalOrExitEvent(BuildWords56(0x205, 0x129F, 0, 0), out var bannerEvt));
        Assert.Equal(GoalOrExitEventKind.GoalRewardBanner, bannerEvt.Kind);

        // 3. Launch pad state
        Assert.True(LeapOfFaithProtocolConstants.TryParseLaunchPadState(BuildWords56(0xEC, 2, 0, 0), out var lpStart));
        Assert.Equal(LaunchPadSyncKind.LaunchArcStarted, lpStart.Kind);
        Assert.True(LeapOfFaithProtocolConstants.TryParseLaunchPadState(BuildWords56(0xFD, 0, 1, 0), out var lpEnd));
        Assert.Equal(LaunchPadSyncKind.ControlRestored, lpEnd.Kind);

        // 4. Gimmick clock (32B)
        var clockBytes = new byte[32];
        BitConverter.GetBytes(0x80040027u).CopyTo(clockBytes, 16);
        BitConverter.GetBytes(0x00080004u).CopyTo(clockBytes, 20);
        BitConverter.GetBytes(3u).CopyTo(clockBytes, 24);
        Assert.True(LeapOfFaithProtocolConstants.TryParseGimmickClock(clockBytes, out var clock));
        Assert.Equal(3u, clock.Param2);

        // 5. BaseId & dummy goal filters
        Assert.True(LeapOfFaithProtocolConstants.IsTrophyBaseId(2009588));
        Assert.False(LeapOfFaithProtocolConstants.IsTrophyBaseId(2009650));
        Assert.False(LeapOfFaithProtocolConstants.IsTrophyBaseId(2010979));
        Assert.False(LeapOfFaithProtocolConstants.IsValidGoalPosition(new Vector3(12.1f, -234.32f, -87.85f)));
        Assert.True(LeapOfFaithProtocolConstants.IsValidGoalPosition(new Vector3(-8.13f, -52.35f, -87.02f)));
    }

    [Fact]
    public void LiveCourseController_JogOnlySpeedWarningsAndOffRouteRecovery()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (!File.Exists(binPath))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
        var table = repo.GetTable(792, "2-3", MovementProfile.Jog)!;

        var ctrl = new LiveCourseController(repo);
        ctrl.EnterTerritory(792, 0f);

        // Spawn first 4 trophies of belahdia 2-3
        int[] slots = [0, 1, 4, 5];
        for (int i = 0; i < slots.Length; i++)
        {
            var slot = table.Slots[slots[i]];
            ctrl.OnObjectSpawnOrUpdate(new LiveObjectSnapshot((uint)(0x40001000 + i), 2009590, slot.PositionVec), 0.1f);
        }

        Assert.Equal("2-3", ctrl.VariantCode);
        Assert.Equal(MovementProfile.Jog, ctrl.ActiveProfile);
        Assert.Equal(MovementSpeedWarningKind.None, ctrl.GetSnapshot().SpeedWarning);

        // Sprint active without Jog keeps Jog profile and raises SprintActive warning (unless Sprint maneuver)
        for (int f = 1; f <= 30; f++)
        {
            float t = f * 0.1f;
            ctrl.UpdatePlayer(new LivePlayerSnapshot(t, table.StartVec, 0f, Vector3.Zero, 7.8f, false, false, HasJog: false, HasSprint: true, false, 0f, false, false, JumpState.Grounded));
        }
        Assert.Equal(MovementProfile.Jog, ctrl.ActiveProfile);
        Assert.Equal(MovementSpeedWarningKind.SprintActive, ctrl.GetSnapshot().SpeedWarning);

        // Neither Jog nor Sprint for >= 0.35s keeps Jog profile and raises NoJogBuff warning
        for (int f = 31; f <= 40; f++)
        {
            float t = f * 0.1f;
            ctrl.UpdatePlayer(new LivePlayerSnapshot(t, table.StartVec, 0f, Vector3.Zero, 6.0f, false, false, HasJog: false, HasSprint: false, false, 0f, false, false, JumpState.Grounded));
        }
        Assert.Equal(MovementProfile.Jog, ctrl.ActiveProfile);
        Assert.Equal(MovementSpeedWarningKind.NoJogBuff, ctrl.GetSnapshot().SpeedWarning);

        // Jog returning clears speed warning immediately
        ctrl.UpdatePlayer(new LivePlayerSnapshot(4.2f, table.StartVec, 0f, Vector3.Zero, 7.2f, false, false, HasJog: true, HasSprint: false, false, 0f, false, false, JumpState.Grounded));
        Assert.Equal(MovementProfile.Jog, ctrl.ActiveProfile);
        Assert.Equal(MovementSpeedWarningKind.None, ctrl.GetSnapshot().SpeedWarning);

        // Off-route for > 3s triggers recovery replan
        int replansBefore = ctrl.GetSnapshot().ReplanCount;
        var offRoutePos = table.Slots[4].PositionVec + new Vector3(35f, 0f, 35f);
        for (int f = 0; f <= 16; f++)
        {
            float t = 5.0f + f * 0.25f;
            ctrl.UpdatePlayer(new LivePlayerSnapshot(t, offRoutePos, 0f, Vector3.Zero, 0f, false, false, HasJog: true, HasSprint: false, false, 0f, false, false, JumpState.Grounded));
        }
        Assert.True(ctrl.GetSnapshot().ReplanCount > replansBefore);
    }

    [Fact]
    public void Replay_T1098_160008_Sylphstep23_JogMoonsporeClocksAnd10Of10()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        string captureDir = Path.Combine(repoRoot, "output", "captures", "20261217_160008_T1098");
        if (!File.Exists(binPath) || !Directory.Exists(captureDir))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

        var summary = CaptureSessionReplayer.Replay(captureDir, repo);

        Assert.Equal(1098u, summary.TerritoryId);
        Assert.Equal("2-3", summary.MatchedVariant);
        Assert.True(summary.VariantConfident);
        Assert.True(summary.VariantMatchError < 0.05f);
        Assert.Equal(MovementProfile.Jog, summary.FinalProfile);
        Assert.Equal(MovementSpeedWarningKind.None, summary.FinalSnapshot.SpeedWarning);
        Assert.Equal(4, summary.GimmickClocks.Count);
        Assert.Equal(new uint[] { 1, 2, 3, 4 }, summary.GimmickClocks.Select(c => c.Param2).ToArray());
        Assert.Equal(LiveCoursePhase.GoalReached, summary.PeakPhase);
        Assert.Equal(LiveCoursePhase.Exited, summary.FinalPhase);
        Assert.True(summary.FinalSnapshot.LastSolveMicroseconds < 5_000.0, $"LastSolve={summary.FinalSnapshot.LastSolveMicroseconds:F1}us");
        Assert.True(summary.MaxSolveMicroseconds < 50_000.0, $"MaxSolve={summary.MaxSolveMicroseconds:F1}us");
    }

    [Fact]
    public void Replay_T792_180048_Belahdia23_RunAirborneAckAndDummyGoalFiltered()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        string captureDir = Path.Combine(repoRoot, "output", "captures", "20261217_180048_T792");
        if (!File.Exists(binPath) || !Directory.Exists(captureDir))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

        var summary = CaptureSessionReplayer.Replay(captureDir, repo);

        Assert.Equal(792u, summary.TerritoryId);
        Assert.Equal("2-3", summary.MatchedVariant);
        Assert.True(summary.VariantConfident);
        Assert.Equal(MovementProfile.Jog, summary.FinalProfile);
        Assert.Equal(MovementSpeedWarningKind.NoJogBuff, summary.FinalSnapshot.SpeedWarning);
        Assert.NotNull(summary.ObservedGoalPosition);
        Assert.True(summary.ObservedGoalPosition!.Value.Y > -200f, $"Dummy underground goal leaked: Y={summary.ObservedGoalPosition.Value.Y}");
        Assert.Equal(10, summary.DiscoveredTrophies);
        Assert.Equal(10, summary.CollectedTrophies);
        Assert.Equal(10, summary.PacketConfirmedTrophies);
        Assert.Equal(LiveCoursePhase.GoalReached, summary.PeakPhase);
        Assert.Equal(LiveCoursePhase.Exited, summary.FinalPhase);
    }

    [Fact]
    public void Replay_T899_040026_Nym32_RunDelayedGoldDiscoveryAndUpdraftFlight()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        string captureDir = Path.Combine(repoRoot, "output", "captures", "20261218_040026_T899");
        if (!File.Exists(binPath) || !Directory.Exists(captureDir))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

        var summary = CaptureSessionReplayer.Replay(captureDir, repo);

        Assert.Equal(899u, summary.TerritoryId);
        Assert.Equal("3-2", summary.MatchedVariant);
        Assert.True(summary.VariantConfident);
        Assert.True(summary.FirstVariantMatchTimeSec < 2.0f);
        Assert.Equal(MovementProfile.Jog, summary.FinalProfile);
        Assert.Equal(MovementSpeedWarningKind.NoJogBuff, summary.FinalSnapshot.SpeedWarning);
        Assert.True(summary.ObservedLaunchFlights >= 2);
        Assert.Equal(10, summary.DiscoveredTrophies);
        Assert.Equal(10, summary.CollectedTrophies);
        Assert.Equal(10, summary.PacketConfirmedTrophies);

        var goldDiscovery = summary.Discoveries.Single(d => d.BaseId == LeapOfFaithProtocolConstants.GoldTrophyBaseId);
        Assert.True(goldDiscovery.TimeSec > 35.0f, $"Expected delayed AOI gold discovery >35s, got {goldDiscovery.TimeSec:F2}s");
        Assert.True(summary.ReplanCount >= 4);
        Assert.True(summary.FinalSnapshot.LastSolveMicroseconds < 5_000.0, $"LastSolve={summary.FinalSnapshot.LastSolveMicroseconds:F1}us");
        Assert.True(summary.MaxSolveMicroseconds < 50_000.0, $"MaxSolve={summary.MaxSolveMicroseconds:F1}us");
        Assert.Equal(LiveCoursePhase.GoalReached, summary.PeakPhase);
        Assert.Equal(LiveCoursePhase.Exited, summary.FinalPhase);
    }

    [Fact]
    public void Replay_T1098_000024_Sylphstep12_NoPacketFallbackMode()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        string captureDir = Path.Combine(repoRoot, "output", "captures", "20261217_000024_T1098");
        if (!File.Exists(binPath) || !Directory.Exists(captureDir))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

        var summary = CaptureSessionReplayer.Replay(captureDir, repo);

        Assert.Equal(1098u, summary.TerritoryId);
        Assert.Equal("1-2", summary.MatchedVariant);
        Assert.True(summary.VariantConfident);
        Assert.Equal(MovementProfile.Jog, summary.FinalProfile);
        Assert.Equal(MovementSpeedWarningKind.None, summary.FinalSnapshot.SpeedWarning);
        Assert.Equal(10, summary.DiscoveredTrophies);
        Assert.Equal(0, summary.PacketConfirmedTrophies);
        Assert.Equal(10, summary.CollectedTrophies);
        Assert.Equal(LiveCoursePhase.GoalReached, summary.PeakPhase);
        Assert.Equal(LiveCoursePhase.GoalReached, summary.FinalPhase);
    }

    [Fact]
    public void Replay_T1098_140008_Sylphstep11_RunSprintJogAndDirector0x80040022()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        string captureDir = Path.Combine(repoRoot, "output", "captures", "20261218_140008_T1098");
        if (!File.Exists(binPath) || !Directory.Exists(captureDir))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

        var summary = CaptureSessionReplayer.Replay(captureDir, repo);

        Assert.Equal(1098u, summary.TerritoryId);
        Assert.Equal("1-1", summary.MatchedVariant);
        Assert.True(summary.VariantConfident);
        Assert.True(summary.VariantMatchError < 0.05f);
        Assert.Equal(MovementProfile.Jog, summary.FinalProfile);
        Assert.Equal(MovementSpeedWarningKind.None, summary.FinalSnapshot.SpeedWarning);
        Assert.Equal(10, summary.DiscoveredTrophies);
        Assert.Equal(10, summary.CollectedTrophies);
        Assert.Equal(10, summary.PacketConfirmedTrophies);
        Assert.Equal(4, summary.GimmickClocks.Count);
        Assert.Equal(new uint[] { 1, 2, 3, 4 }, summary.GimmickClocks.Select(c => c.Param2).ToArray());
        Assert.Equal(LiveCoursePhase.GoalReached, summary.PeakPhase);
        Assert.Equal(LiveCoursePhase.Exited, summary.FinalPhase);
    }

    [Fact]
    public void Replay_T1098_150011_Sylphstep22_RunSprintJogAndNoEmptySlotDetour()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        string captureDir = Path.Combine(repoRoot, "output", "captures", "20261218_150011_T1098");
        if (!File.Exists(binPath) || !Directory.Exists(captureDir))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

        var summary = CaptureSessionReplayer.Replay(captureDir, repo);

        Assert.Equal(1098u, summary.TerritoryId);
        Assert.Equal("2-2", summary.MatchedVariant);
        Assert.True(summary.VariantConfident);
        Assert.True(summary.VariantMatchError < 0.05f);
        Assert.Equal(MovementProfile.Jog, summary.FinalProfile);
        Assert.Equal(MovementSpeedWarningKind.None, summary.FinalSnapshot.SpeedWarning);
        Assert.Equal(10, summary.DiscoveredTrophies);
        Assert.Equal(10, summary.CollectedTrophies);
        Assert.Equal(10, summary.PacketConfirmedTrophies);
        Assert.Equal(4, summary.GimmickClocks.Count);
        Assert.Equal(new uint[] { 1, 2, 3, 4 }, summary.GimmickClocks.Select(c => c.Param2).ToArray());
        Assert.Equal(LiveCoursePhase.GoalReached, summary.PeakPhase);
        Assert.Equal(LiveCoursePhase.Exited, summary.FinalPhase);
    }

    [Fact]
    public void LiveCourseController_MidCourseProfileSwitch_NeverSnapsToUnspawnedEmptySlot()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (!File.Exists(binPath))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
        var ctrl = new LiveCourseController(repo);
        ctrl.EnterTerritory(1098, 0f);
        ctrl.MarkPacketTrackingActive();

        // Spawn the 5 early real trophies from Sylphstep 2-2; leave empty candidate Slot 9 (97.26, 23.83, -47.40) unspawned.
        ctrl.SyncVisibleObjects(
            [
                new LiveObjectSnapshot(0x4001u, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, new Vector3(53.30f, 12.78f, -43.32f)),
                new LiveObjectSnapshot(0x4002u, LeapOfFaithProtocolConstants.SilverTrophyBaseId, new Vector3(83.85f, 20.68f, -43.58f)),
                new LiveObjectSnapshot(0x4003u, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, new Vector3(97.66f, 27.08f, -63.43f)),
                new LiveObjectSnapshot(0x4004u, LeapOfFaithProtocolConstants.GoldTrophyBaseId, new Vector3(95.47f, 31.09f, -108.82f)),
                new LiveObjectSnapshot(0x4005u, LeapOfFaithProtocolConstants.SilverTrophyBaseId, new Vector3(94.47f, 29.21f, -74.12f))
            ],
            0.5f);

        // Start grounded with Jog and collect Slot 1 & Slot 2 via server ACK.
        var basePlayer = new LivePlayerSnapshot(1.0f, new Vector3(53.30f, 12.78f, -43.32f), 0f, Vector3.Zero, 0f, false, false, true, false, false, 0f, false, false, JumpState.Grounded);
        ctrl.UpdatePlayer(basePlayer);
        ctrl.OnParsedRxEvent(
            new ParsedRxSelfEvent(RxSelfEventKind.ServerTrophyAck, new ServerTrophyAckEvent(0x80040026u, 1), default, default, default),
            1.2f);

        ctrl.UpdatePlayer(basePlayer with { TimeSec = 5.0f, Position = new Vector3(83.85f, 20.68f, -43.58f) });
        ctrl.OnParsedRxEvent(
            new ParsedRxSelfEvent(RxSelfEventKind.ServerTrophyAck, new ServerTrophyAckEvent(0x80040026u, 2), default, default, default),
            5.2f);

        // Move near empty Slot 9 (97.26, 23.83, -47.40) at (95.17, 24.69, -50.57) while Jog drops & restores, then replan.
        var nearEmptySlot9 = new Vector3(95.17f, 24.69f, -50.57f);
        ctrl.UpdatePlayer(basePlayer with { TimeSec = 6.0f, Position = nearEmptySlot9, HasJog = false });
        ctrl.UpdatePlayer(basePlayer with { TimeSec = 8.5f, Position = nearEmptySlot9, HasJog = false });
        Assert.Equal(MovementProfile.Jog, ctrl.GetSnapshot().ActiveProfile);
        Assert.Equal(MovementSpeedWarningKind.NoJogBuff, ctrl.GetSnapshot().SpeedWarning);

        ctrl.UpdatePlayer(basePlayer with { TimeSec = 9.0f, Position = nearEmptySlot9, HasJog = true });
        ctrl.ForceReplan();
        var snap = ctrl.GetSnapshot();

        Assert.Equal(MovementProfile.Jog, snap.ActiveProfile);
        Assert.Equal(MovementSpeedWarningKind.None, snap.SpeedWarning);
        Assert.NotNull(snap.CurrentRoute);
        int[] discoveredSlots = snap.TrackedTrophies.Select(t => t.SlotIndex).ToArray();
        Assert.All(snap.CurrentRoute!.TrophyOrder, slotIdx => Assert.Contains(slotIdx, discoveredSlots));
        Vector3 emptySlotCandidatePos = new(97.26f, 23.83f, -47.40f);
        Assert.All(snap.CurrentRoute.Segments, seg =>
        {
            if (seg.Maneuver != null)
            {
                Assert.True(Vector3.Distance(seg.Maneuver.RunwayStart, emptySlotCandidatePos) > 1.0f);
                Assert.True(Vector3.Distance(seg.Maneuver.LandingPoint, emptySlotCandidatePos) > 1.0f);
            }
        });
    }

    [Fact]
    public void RuntimeCachePack_V2RoundTrip_PreservesRollingPrecisionAndPhysicalSeconds()
    {
        var leg = new MacroPoiLeg(
            0,
            1,
            2.45f,
            [
                new MacroSegmentData(
                    RouteSegmentKind.Jump,
                    [],
                    new MacroJumpData(
                        12,
                        34,
                        JumpEdgeKind.Jump,
                        SpeedMode.Jog,
                        [1f, 2f, 3f],
                        [2f, 2.2f, 3f],
                        [6f, 2.5f, 3f],
                        1.57f,
                        1.95f,
                        [],
                        StandDuringStartup: false,
                        SupportsRolling: true,
                        RequiresPrecisionAlign: true,
                        PhysicalSeconds: 1.42f),
                    1.95f)
            ]);

        var table = new MacroPoiTable
        {
            Name = "V2RoundTrip",
            TerritoryId = 1098,
            VariantCode = "v2test",
            Profile = MovementProfile.Jog,
            StartPosition = [0f, 0f, 0f],
            GoalPosition = [10f, 0f, 0f],
            GoalScale = [1.5f, 2.0f, 1.5f],
            GoalFloorPosition = [10f, 0f, 0f],
            UpdraftCount = 0,
            Slots = [],
            Legs = [leg],
            Metrics = new MacroBakeMetrics(10, 5, 40, 2, 10, 1, 0, 0, true, 1)
        };

        string tempPath = Path.Combine(Path.GetTempPath(), $"lof_v2_{Guid.NewGuid():N}.bin");
        try
        {
            RuntimeCachePack.PackTables([table], tempPath);
            var loaded = RuntimeCacheArchive.LoadFromFile(tempPath).LoadTable(1098, "v2test", MovementProfile.Jog);
            Assert.NotNull(loaded);
            var edge = loaded!.Legs[0].Segments[0].Maneuver!.ToJumpEdge();
            Assert.True(edge.SupportsRolling);
            Assert.True(edge.RequiresPrecisionAlign);
            Assert.Equal(1.42f, edge.PhysicalSeconds, 4);
        }
        finally
        {
            if (File.Exists(tempPath))
                File.Delete(tempPath);
        }
    }

    [Fact]
    public void BallisticJumpPlanner_SlopedDomeRunway_SnapsTakeoffAndBindsRunwayNode()
    {
        var tris = new List<CollisionTriangle>();
        // Sloped launch ramp (~24 deg incline ascending toward +Z: y = z * 0.45)
        float slopeAngle = MathF.Atan(0.45f); // ~24.2 deg walkable slope (< 55.1 deg)
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-1.8f, -1.0f, 0.0f), new(1.8f, 0.0f, 4.4f)),
            Matrix4x4.CreateRotationX(-slopeAngle),
            ColliderMaterialFlags.None,
            "SlopedRamp",
            tris);
        float dz = 4.4f * MathF.Cos(slopeAngle);
        float dy = 4.4f * MathF.Sin(slopeAngle);

        // Landing deck across a gap
        PrimitiveMeshes.AppendTransformed(
            PrimitiveMeshes.CreateBoxFromBounds(new(-2.0f, dy - 1.0f, dz + 3.2f), new(2.0f, dy + 0.1f, dz + 7.2f)),
            Matrix4x4.Identity,
            ColliderMaterialFlags.None,
            "LandingDeck",
            tris);

        var scene = new CourseScene
        {
            Name = "SlopedDomeTest",
            TerritoryId = 0,
            VariantCode = "slope",
            StartPosition = new Vector3(0f, 0.45f * 1.0f, 1.0f),
            Goal = new CourseMarker(1, "Goal", new Vector3(0f, dy + 0.1f, dz + 5.4f), new Vector3(1.2f, 1.5f, 1.2f), MarkerKind.Goal),
            Trophies = [],
            ActiveBoundsMin = new Vector3(-3f, -2f, -1f),
            ActiveBoundsMax = new Vector3(3f, 5f, dz + 8.5f),
            Collision = new CollisionMesh(tris)
        };

        var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
        var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: MovementProfile.Jog, UseRealistic758Clearance: true));
        var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim, new JumpPlannerOptions(Profile: MovementProfile.Jog));
        var route = RouteSolver.Solve(scene, graph, jumpAdj, MovementProfile.Jog);

        Assert.True(route.GoalReachable);
        var jumps = route.Segments.Where(s => s.Kind == RouteSegmentKind.Jump && s.Maneuver != null).Select(s => s.Maneuver!).ToList();
        Assert.NotEmpty(jumps);
        var slopedJump = jumps[0];
        float expectedFloorY = slopedJump.TakeoffPoint.Z * 0.45f;
        Assert.InRange(MathF.Abs(slopedJump.TakeoffPoint.Y - expectedFloorY), 0f, 0.08f);
        Assert.True(Vector3.Distance(graph.Nodes[slopedJump.FromNodeId].Position, slopedJump.RunwayStart) <= 0.55f);
        Assert.True(slopedJump.Cost < 3.5f, $"Sloped jump should not trigger false +4..16 inflation; got {slopedJump.Cost:F2}s");
    }

    [Fact]
    public void LiveCourseController_EarlyGoalTouchWithRemainingTrophies_KeepsRouteActiveUntilReturnOrRewardBanner()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        if (!File.Exists(binPath))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);
        var table = repo.GetTable(792, "2-3", MovementProfile.Jog)!;

        int[] slots = [0, 1, 4, 5];

        static LivePlayerSnapshot MakePlayer(float t, Vector3 pos) =>
            new(t, pos, 0f, Vector3.Zero, 0f, false, false, HasJog: true, HasSprint: false, false, 0f, false, false, JumpState.Grounded);

        static void SetupWithTwoCollected(LiveCourseController ctrl, MacroPoiTable tbl, int[] slotIds)
        {
            ctrl.EnterTerritory(792, 0f);
            ctrl.MarkPacketTrackingActive();

            var objs = new List<LiveObjectSnapshot>(slotIds.Length + 1);
            for (int i = 0; i < slotIds.Length; i++)
                objs.Add(new LiveObjectSnapshot((uint)(0x40001000 + i), LeapOfFaithProtocolConstants.BronzeTrophyBaseId, tbl.Slots[slotIds[i]].PositionVec));
            objs.Add(new LiveObjectSnapshot(0x400010FFu, LeapOfFaithProtocolConstants.GoalBaseId, tbl.GoalFloorVec));
            ctrl.SyncVisibleObjects(objs, 0.1f);

            for (int i = 0; i < 2; i++)
            {
                float t = 1.0f + i;
                ctrl.UpdatePlayer(MakePlayer(t, tbl.Slots[slotIds[i]].PositionVec));
                ctrl.OnParsedRxEvent(
                    new ParsedRxSelfEvent(RxSelfEventKind.ServerTrophyAck, new ServerTrophyAckEvent(0x8004000Cu, i), default, default, default),
                    t + 0.05f);
            }
        }

        // Case 1: Touch Goal early at 2/4 trophies, collect remaining 2, then return to Goal without a second GoalReached packet
        var ctrl = new LiveCourseController(repo);
        SetupWithTwoCollected(ctrl, table, slots);

        ctrl.UpdatePlayer(MakePlayer(3.0f, table.GoalFloorVec));
        ctrl.OnParsedRxEvent(
            new ParsedRxSelfEvent(RxSelfEventKind.GoalOrExit, default, new GoalOrExitEvent(GoalOrExitEventKind.GoalReached, 0x8004000Cu, 1, 0x73C69E), default, default),
            3.1f);

        var snapEarlyGoal = ctrl.GetSnapshot();
        Assert.Equal(LiveCoursePhase.Active, snapEarlyGoal.Phase);
        Assert.True(snapEarlyGoal.GoalCreditReceived);
        Assert.NotNull(snapEarlyGoal.CurrentRoute);
        Assert.True(snapEarlyGoal.CurrentRoute!.Segments.Count > 0);
        int replansAtEarlyGoal = snapEarlyGoal.ReplanCount;

        for (int i = 2; i < 4; i++)
        {
            float t = 4.0f + i;
            ctrl.UpdatePlayer(MakePlayer(t, table.Slots[slots[i]].PositionVec));
            ctrl.OnParsedRxEvent(
                new ParsedRxSelfEvent(RxSelfEventKind.ServerTrophyAck, new ServerTrophyAckEvent(0x8004000Cu, i), default, default, default),
                t + 0.05f);
        }

        var snapAllCollected = ctrl.GetSnapshot();
        Assert.Equal(4, snapAllCollected.CollectedTrophyCount);
        Assert.Equal(LiveCoursePhase.Active, snapAllCollected.Phase);
        Assert.True(snapAllCollected.ReplanCount > replansAtEarlyGoal);

        for (int step = 1; step <= 4; step++)
            ctrl.UpdatePlayer(MakePlayer(10.0f + step * 0.12f, table.GoalFloorVec));

        var snapReturnedGoal = ctrl.GetSnapshot();
        Assert.Equal(LiveCoursePhase.GoalReached, snapReturnedGoal.Phase);
        Assert.True(snapReturnedGoal.GoalCreditReceived);

        // Case 2: Intentional early finish by claiming GoalRewardBanner while trophies remain uncollected
        var ctrlBanner = new LiveCourseController(repo);
        SetupWithTwoCollected(ctrlBanner, table, slots);
        ctrlBanner.UpdatePlayer(MakePlayer(3.0f, table.GoalFloorVec));
        ctrlBanner.OnParsedRxEvent(
            new ParsedRxSelfEvent(RxSelfEventKind.GoalOrExit, default, new GoalOrExitEvent(GoalOrExitEventKind.GoalReached, 0x8004000Cu, 1, 0x73C69E), default, default),
            3.1f);
        Assert.Equal(LiveCoursePhase.Active, ctrlBanner.GetSnapshot().Phase);

        ctrlBanner.OnParsedRxEvent(
            new ParsedRxSelfEvent(RxSelfEventKind.GoalOrExit, default, new GoalOrExitEvent(GoalOrExitEventKind.GoalRewardBanner, 0u, 0x129Fu, 0u), default, default),
            3.5f);
        Assert.Equal(LiveCoursePhase.GoalReached, ctrlBanner.GetSnapshot().Phase);
    }

    [Fact]
    public void Replay_T792_020101_Belahdia13_EarlyGoalTouchAt8Of10KeepsActiveUntilAllCollected()
    {
        string repoRoot = FindRepoRoot();
        string binPath = Path.Combine(repoRoot, "output", "cache", "leap_runtime_cache.bin");
        string captureDir = Path.Combine(repoRoot, "output", "captures", "20261219_020101_T792");
        if (!File.Exists(binPath) || !Directory.Exists(captureDir))
            return;
        var repo = RuntimeCacheRepository.LoadFromArchive(binPath);

        var summary = CaptureSessionReplayer.Replay(captureDir, repo);

        Assert.Equal(792u, summary.TerritoryId);
        Assert.Equal("1-3", summary.MatchedVariant);
        Assert.True(summary.VariantConfident);
        Assert.Equal(MovementProfile.Jog, summary.FinalProfile);
        Assert.Equal(MovementSpeedWarningKind.NoJogBuff, summary.FinalSnapshot.SpeedWarning);
        Assert.Equal(10, summary.DiscoveredTrophies);
        Assert.Equal(10, summary.CollectedTrophies);
        Assert.Equal(10, summary.PacketConfirmedTrophies);
        Assert.True(summary.FinalSnapshot.GoalCreditReceived);
        Assert.True(summary.ReplanCount >= 26, $"Expected replans after early Goal touch to stay active, got {summary.ReplanCount}");
        Assert.Equal(LiveCoursePhase.GoalReached, summary.PeakPhase);
        Assert.Equal(LiveCoursePhase.Exited, summary.FinalPhase);
    }
}
