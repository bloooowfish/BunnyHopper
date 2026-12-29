using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using Xunit;

namespace LeapOfFaith.Tests;

public sealed class V3MainThreadNonBlockingTests
{
    private static void AddSlab(List<CollisionTriangle> tris, float minX, float maxX, float minZ, float maxZ, float y, string tag)
    {
        var box = PrimitiveMeshes.CreateBoxFromBounds(new Vector3(minX, y - 0.8f, minZ), new Vector3(maxX, y, maxZ));
        PrimitiveMeshes.AppendTransformed(box, Matrix4x4.Identity, ColliderMaterialFlags.None, tag, tris);
    }

    private static CourseScene BuildSyntheticNymCourseScene()
    {
        var start = new Vector3(31.5f, 122.4f, 41.7f);
        var t0 = new Vector3(34.0f, 122.4f, 41.7f);
        var t1 = new Vector3(37.5f, 122.4f, 41.7f);
        var t2 = new Vector3(34.0f, 122.4f, 46.5f);
        var goal = new Vector3(38.0f, 122.4f, 48.0f);

        var tris = new List<CollisionTriangle>();
        AddSlab(tris, 29.5f, 40.0f, 39.7f, 44.0f, 122.4f, "StartDeck");
        AddSlab(tris, 32.0f, 40.0f, 44.0f, 50.0f, 122.4f, "UpperDeck");

        return new CourseScene
        {
            Name = "Nym NonBlocking Test",
            TerritoryId = LeapOfFaithProtocolConstants.NymTerritoryId,
            VariantCode = "3-1",
            StartPosition = start,
            Goal = new CourseMarker(1, "G", goal, new Vector3(1.5f, 2.0f, 1.5f), MarkerKind.Goal),
            Trophies =
            [
                new CourseMarker(2, "T0", t0, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(3, "T1", t1, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy),
                new CourseMarker(4, "T2", t2, new Vector3(1.0f, 2.0f, 1.0f), MarkerKind.Trophy)
            ],
            ActiveBoundsMin = new Vector3(27.0f, 118.0f, 37.0f),
            ActiveBoundsMax = new Vector3(43.0f, 128.0f, 53.0f),
            Collision = new CollisionMesh(tris)
        };
    }

    private static LivePlayerSnapshot MakePlayer(Vector3 pos, float timeSec, bool hasJog = true, bool occupied = false) =>
        new(timeSec, pos, 0f, Vector3.Zero, 0f, false, false, hasJog, false, false, 0f, false, occupied, JumpState.Grounded);

    private static bool WaitUntil(Func<bool> condition, int timeoutMs = 8000)
    {
        var deadline = Environment.TickCount64 + timeoutMs;
        while (Environment.TickCount64 < deadline)
        {
            if (condition())
                return true;
            Thread.Sleep(20);
        }
        return condition();
    }

    [Fact]
    public void ZeroBakeExecutionContext_ScopesLiveParallelismAndRestoresThreadPriority()
    {
        Assert.False(ZeroBakeExecutionContext.IsLiveBackground);
        var originalPriority = Thread.CurrentThread.Priority;

        int expectedLiveCap = ZeroBakeExecutionContext.GetLiveMaxDegreeOfParallelism();
        Assert.InRange(expectedLiveCap, 1, Math.Max(1, Environment.ProcessorCount - 1));
        if (Environment.ProcessorCount >= 8)
            Assert.True(expectedLiveCap <= Environment.ProcessorCount - 4);

        using (ZeroBakeExecutionContext.EnterLiveBackgroundScope())
        {
            Assert.True(ZeroBakeExecutionContext.IsLiveBackground);
            var opts = ZeroBakeTourSolver.GetSolverParallelOptions(double.PositiveInfinity);
            Assert.Equal(expectedLiveCap, opts.MaxDegreeOfParallelism);

            if (originalPriority > ThreadPriority.BelowNormal)
                Assert.Equal(ThreadPriority.BelowNormal, Thread.CurrentThread.Priority);

            using (ZeroBakeExecutionContext.LowerCurrentThreadIfLiveBackground())
            {
                if (originalPriority > ThreadPriority.BelowNormal)
                    Assert.Equal(ThreadPriority.BelowNormal, Thread.CurrentThread.Priority);
            }
        }

        Assert.False(ZeroBakeExecutionContext.IsLiveBackground);
        Assert.Equal(originalPriority, Thread.CurrentThread.Priority);
    }

    [Fact]
    public void AsyncMode_ZeroSynchronousSolves_AcrossSpawnIslandLaunchAckRecoveryAndRespawn()
    {
        var scene = BuildSyntheticNymCourseScene();
        var ctx = ZeroBakeCourseContext.Build(scene);
        var spawnIslandPos = new Vector3(-0.92f, 141.00f, -3.53f);

        Assert.True(LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(
            LeapOfFaithProtocolConstants.NymTerritoryId, spawnIslandPos, null, out _));
        Assert.True(ctx.Surface.FindNearestNode(spawnIslandPos, maxRadiusXZ: 4.5f, maxDeltaY: 4.5f) < 0);

        var ctrl = new LiveCourseController
        {
            UseAsyncBackgroundReplan = true,
            EnableHorizonLock = true
        };
        ctrl.EnterTerritory(LeapOfFaithProtocolConstants.NymTerritoryId, 0f);
        ctrl.MarkPacketTrackingActive();

        float t = 0.5f;
        ctrl.UpdatePlayer(MakePlayer(spawnIslandPos, t));
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x40000001u, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, scene.Trophies[0].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x40000002u, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, scene.Trophies[1].Position, 0, 0, 0)
        ], t);

        // 1) AttachZeroBakeContext with a failed precomputed report must NEVER run synchronous ReplanZeroBake
        var failedPrecompute = new ZeroBakeSolveReport(
            new PlannedRoute { GoalReachable = false, Segments = [] }, 12.0, 1, 0, 0, 0);
        ctrl.AttachZeroBakeContext(ctx, "3-1", confident: true, failedPrecompute);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
        Assert.True(ctrl.GetSnapshot().IsEmergencyReplanInProgress);

        // 2) Spawn-island discovery while emergency solve is running stays non-blocking
        t += 0.2f;
        ctrl.SyncVisibleObjects(
        [
            new LiveObjectSnapshot(0x40000001u, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, scene.Trophies[0].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x40000002u, LeapOfFaithProtocolConstants.BronzeTrophyBaseId, scene.Trophies[1].Position, 0, 0, 0),
            new LiveObjectSnapshot(0x40000003u, LeapOfFaithProtocolConstants.SilverTrophyBaseId, scene.Trophies[2].Position, 0, 0, 0)
        ], t);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);

        // Wait for async StartPosition solve to be adopted even while still on spawn island
        bool adopted = WaitUntil(() =>
        {
            t += 0.05f;
            ctrl.UpdatePlayer(MakePlayer(spawnIslandPos, t));
            var s = ctrl.GetSnapshot();
            return !s.IsEmergencyReplanInProgress &&
                   s.CurrentRoute is { GoalReachable: true, Segments.Count: > 0 } &&
                   s.CurrentRoute.TrophyOrder.Count == 3;
        });
        Assert.True(adopted, $"Async spawn-island solve did not finish: {ctrl.GetSnapshot().StatusNote}");
        Assert.Equal(0, ctrl.GetSnapshot().CurrentSegmentIndex);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);

        // Walking on spawn island for 4.0s must NOT trigger off-route recovery
        int replansBeforeWalk = ctrl.GetSnapshot().ReplanCount;
        for (int i = 0; i < 40; i++)
        {
            t += 0.10f;
            ctrl.UpdatePlayer(MakePlayer(spawnIslandPos + new Vector3(0.05f * (i % 5), 0f, 0.05f * (i % 5)), t));
        }
        Assert.Equal(replansBeforeWalk, ctrl.GetSnapshot().ReplanCount);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);

        // 3) Entry launch pad flight -> ControlRestored at StartPosition reuses ready route with NO emergency stall
        t += 0.1f;
        ctrl.OnParsedRxEvent(new ParsedRxSelfEvent(
            RxSelfEventKind.LaunchPadState,
            default,
            default,
            new LaunchPadStateEvent(LaunchPadSyncKind.LaunchArcStarted, 0, 1, 0),
            default), t);
        t += 1.0f;
        ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, t));
        ctrl.OnParsedRxEvent(new ParsedRxSelfEvent(
            RxSelfEventKind.LaunchPadState,
            default,
            default,
            new LaunchPadStateEvent(LaunchPadSyncKind.ControlRestored, 0, 1, 0),
            default), t);

        var postLandSnap = ctrl.GetSnapshot();
        Assert.False(postLandSnap.IsEmergencyReplanInProgress);
        Assert.Equal(replansBeforeWalk, postLandSnap.ReplanCount);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);

        // 4) Out-of-order ServerTrophyAck stays non-blocking
        int nonFirstSlot = postLandSnap.CurrentRoute!.TrophyOrder[^1];
        Vector3 farTrophyPos = scene.Trophies[nonFirstSlot].Position;
        t += 0.2f;
        ctrl.UpdatePlayer(MakePlayer(farTrophyPos, t));
        ctrl.OnParsedRxEvent(new ParsedRxSelfEvent(
            RxSelfEventKind.ServerTrophyAck,
            new ServerTrophyAckEvent(LeapOfFaithProtocolConstants.NymDirectorId, 0),
            default,
            default,
            default), t);
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
        Assert.True(WaitUntil(() =>
        {
            t += 0.05f;
            ctrl.UpdatePlayer(MakePlayer(farTrophyPos, t));
            return !ctrl.GetSnapshot().IsEmergencyReplanInProgress;
        }));

        // 5) ForceReplan and NotifyRespawnAtStart stay non-blocking
        ctrl.ForceReplan();
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
        Assert.True(ctrl.GetSnapshot().IsEmergencyReplanInProgress);
        Assert.True(WaitUntil(() =>
        {
            t += 0.05f;
            ctrl.UpdatePlayer(MakePlayer(farTrophyPos, t));
            return !ctrl.GetSnapshot().IsEmergencyReplanInProgress;
        }));

        ctrl.NotifyRespawnAtStart();
        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
        Assert.True(ctrl.GetSnapshot().IsEmergencyReplanInProgress);
        Assert.True(WaitUntil(() =>
        {
            t += 0.05f;
            ctrl.UpdatePlayer(MakePlayer(scene.StartPosition, t));
            return !ctrl.GetSnapshot().IsEmergencyReplanInProgress;
        }));

        Assert.Equal(0, ctrl.SynchronousZeroBakeReplanCount);
    }
}
