using System;
using System.Collections.Generic;
using System.IO;
using System.Numerics;
using System.Text.Json;
using System.Threading.Tasks;
using LeapOfFaith.Core.Capture;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using NativeFramework = FFXIVClientStructs.FFXIV.Client.System.Framework.Framework;
using NativeRaycastHit = FFXIVClientStructs.FFXIV.Common.Component.BGCollision.RaycastHit;

namespace LeapOfFaith.Recorder.Runtime;

public sealed record CollisionAuditSample(
    string Kind,
    int SegmentIndex,
    int WaypointIndex,
    float ExpectedX,
    float ExpectedY,
    float ExpectedZ,
    bool Hit,
    float HitX,
    float HitY,
    float HitZ,
    float NormalY,
    float DeltaY,
    float PlayerDistXZ,
    bool Mismatch);

public sealed record CollisionAuditReport(
    uint TerritoryId,
    string? VariantCode,
    int SampleCount,
    int HitCount,
    int MissCount,
    int MismatchCount,
    int NearMismatchCount,
    float MaxAbsDeltaY,
    string SummaryText,
    string? SavedPath,
    List<CollisionAuditSample> Samples);

/// <summary>
/// Audits planned route waypoints and jump anchors against the live client's BGCollisionModule
/// using the native character collision material filter (0x2800 / 0x2000).
/// </summary>
public static class LiveCollisionAuditor
{
    public const float SnapAcceptLipDeltaY = 0.20f;
    public const float SnapAcceptBevelLipDeltaY = 0.24f;
    public const float SnapAcceptLandingDeltaY = 0.20f;

    public static unsafe bool IsCollisionReady()
    {
        var fw = NativeFramework.Instance();
        var bg = fw != null ? fw->BGCollisionModule : null;
        return bg != null && !bg->ShuttingDown && bg->LoadInProgressCounter == 0;
    }

    public static unsafe (bool Hit, float HitY) ProbeWalkableFloorDown(
        Vector3 origin,
        float maxDistY = VariantStageProbeCatalog.ProbeMaxDistY)
    {
        var fw = NativeFramework.Instance();
        var bg = fw != null ? fw->BGCollisionModule : null;
        if (bg == null || bg->ShuttingDown || bg->LoadInProgressCounter != 0)
            return (false, 0f);

        int* flags = stackalloc int[]
        {
            (int)FfxivPhysicsConstants.NativeCharacterCollisionMask,
            0,
            (int)FfxivPhysicsConstants.NativeCharacterCollisionValue,
            0
        };
        Vector3 down = new(0f, -1f, 0f);
        var hit = new NativeRaycastHit();
        bool ok = bg->RaycastMaterialFilter(&hit, &origin, &down, maxDistY, 1, flags);
        return ok ? (true, hit.Point.Y) : (false, 0f);
    }

    internal readonly record struct AuditProbe(string Kind, int SegIdx, int WpIdx, Vector3 Point, JumpEdge? Maneuver);

    public sealed class IncrementalRouteAuditJob
    {
        private readonly LiveCourseStateSnapshot _snapshot;
        private readonly string? _outputDirectory;
        private readonly Vector3? _playerPos;
        private readonly List<AuditProbe> _probes;
        private readonly List<CollisionAuditSample> _samples;
        private int _cursor;
        private int _hits;
        private int _misses;
        private int _mismatches;
        private int _nearMismatches;
        private float _maxAbsDy;
        private bool _completed;

        internal IncrementalRouteAuditJob(
            LiveCourseStateSnapshot snapshot,
            string? outputDirectory,
            Vector3? playerPos,
            List<AuditProbe> probes)
        {
            _snapshot = snapshot;
            _outputDirectory = outputDirectory;
            _playerPos = playerPos;
            _probes = probes;
            _samples = new List<CollisionAuditSample>(probes.Count);
        }

        public bool IsCompleted => _completed;

        public unsafe bool Step(int maxProbes, out CollisionAuditReport? completedReport)
        {
            if (_completed)
            {
                completedReport = null;
                return true;
            }

            var fw = NativeFramework.Instance();
            var bg = fw != null ? fw->BGCollisionModule : null;
            if (bg == null || bg->ShuttingDown || bg->LoadInProgressCounter != 0)
            {
                completedReport = null;
                return false;
            }

            int* flags = stackalloc int[]
            {
                (int)FfxivPhysicsConstants.NativeCharacterCollisionMask,
                0,
                (int)FfxivPhysicsConstants.NativeCharacterCollisionValue,
                0
            };
            Vector3 down = new(0f, -1f, 0f);

            int end = Math.Min(_probes.Count, _cursor + Math.Max(1, maxProbes));
            for (int i = _cursor; i < end; i++)
            {
                var sample = EvaluateProbe(bg, flags, down, _probes[i], _playerPos, out bool ok, out bool mismatch, out bool nearMismatch, out float absDy);
                if (ok)
                {
                    _hits++;
                    _maxAbsDy = MathF.Max(_maxAbsDy, absDy);
                }
                else
                {
                    _misses++;
                }

                if (mismatch)
                {
                    _mismatches++;
                    if (nearMismatch)
                        _nearMismatches++;
                }

                _samples.Add(sample);
            }

            _cursor = end;
            if (_cursor < _probes.Count)
            {
                completedReport = null;
                return false;
            }

            _completed = true;
            completedReport = FinalizeReport(
                _snapshot,
                _outputDirectory,
                _probes.Count,
                _hits,
                _misses,
                _mismatches,
                _nearMismatches,
                _maxAbsDy,
                _samples);
            return true;
        }
    }

    public static IncrementalRouteAuditJob? BeginIncrementalAudit(
        LiveCourseStateSnapshot snapshot,
        string? outputDirectory = null,
        Vector3? playerPos = null)
    {
        var route = snapshot.CurrentRoute;
        if (route == null || route.Segments.Count == 0)
            return null;

        var probes = BuildProbeList(route);
        return probes.Count > 0
            ? new IncrementalRouteAuditJob(snapshot, outputDirectory, playerPos, probes)
            : null;
    }

    public static unsafe CollisionAuditReport AuditRoute(
        LiveCourseStateSnapshot snapshot,
        string? outputDirectory = null,
        Vector3? playerPos = null)
    {
        var route = snapshot.CurrentRoute;
        if (route == null || route.Segments.Count == 0)
        {
            return new CollisionAuditReport(
                snapshot.TerritoryId,
                snapshot.VariantCode,
                0,
                0,
                0,
                0,
                0,
                0f,
                $"Audit T{snapshot.TerritoryId}: no active planned route to audit",
                null,
                []);
        }

        var fw = NativeFramework.Instance();
        var bg = fw != null ? fw->BGCollisionModule : null;
        if (bg == null)
        {
            return new CollisionAuditReport(
                snapshot.TerritoryId,
                snapshot.VariantCode,
                0,
                0,
                0,
                0,
                0,
                0f,
                $"Audit T{snapshot.TerritoryId}: BGCollisionModule unavailable",
                null,
                []);
        }

        var probes = BuildProbeList(route);
        var samples = new List<CollisionAuditSample>(probes.Count);
        int hits = 0;
        int misses = 0;
        int mismatches = 0;
        int nearMismatches = 0;
        float maxAbsDy = 0f;

        int* flags = stackalloc int[]
        {
            (int)FfxivPhysicsConstants.NativeCharacterCollisionMask,
            0,
            (int)FfxivPhysicsConstants.NativeCharacterCollisionValue,
            0
        };
        Vector3 down = new(0f, -1f, 0f);

        for (int i = 0; i < probes.Count; i++)
        {
            var sample = EvaluateProbe(bg, flags, down, probes[i], playerPos, out bool ok, out bool mismatch, out bool nearMismatch, out float absDy);
            if (ok)
            {
                hits++;
                maxAbsDy = MathF.Max(maxAbsDy, absDy);
            }
            else
            {
                misses++;
            }

            if (mismatch)
            {
                mismatches++;
                if (nearMismatch)
                    nearMismatches++;
            }

            samples.Add(sample);
        }

        return FinalizeReport(
            snapshot,
            outputDirectory,
            probes.Count,
            hits,
            misses,
            mismatches,
            nearMismatches,
            maxAbsDy,
            samples);
    }

    private static List<AuditProbe> BuildProbeList(PlannedRoute route)
    {
        var probes = new List<AuditProbe>(256);
        for (int s = 0; s < route.Segments.Count && probes.Count < 400; s++)
        {
            var seg = route.Segments[s];
            if (seg.Kind is RouteSegmentKind.Walk or RouteSegmentKind.SpeedBoost)
            {
                for (int w = 0; w < seg.Waypoints.Count && probes.Count < 400; w++)
                    probes.Add(new AuditProbe(seg.Kind.ToString(), s, w, seg.Waypoints[w], null));
            }

            if (seg.Maneuver != null && probes.Count < 400)
            {
                probes.Add(new AuditProbe($"{seg.Kind}.Runway", s, 0, seg.Maneuver.RunwayStart, seg.Maneuver));
                if (probes.Count < 400)
                    probes.Add(new AuditProbe($"{seg.Kind}.Takeoff", s, 1, seg.Maneuver.TakeoffPoint, seg.Maneuver));
                if (probes.Count < 400)
                    probes.Add(new AuditProbe($"{seg.Kind}.Landing", s, 2, seg.Maneuver.LandingPoint, seg.Maneuver));
            }
        }
        return probes;
    }

    private static unsafe CollisionAuditSample EvaluateProbe(
        FFXIVClientStructs.FFXIV.Common.Component.BGCollision.BGCollisionModule* bg,
        int* flags,
        Vector3 down,
        AuditProbe probe,
        Vector3? playerPos,
        out bool ok,
        out bool mismatch,
        out bool nearMismatch,
        out float absDy)
    {
        Vector3 p = probe.Point;
        Vector3 origin = new(p.X, p.Y + 0.60f, p.Z);
        var hit = new NativeRaycastHit();
        ok = bg->RaycastMaterialFilter(&hit, &origin, &down, 2.20f, 1, flags);

        float playerDistXZ = playerPos.HasValue
            ? MathF.Sqrt((p.X - playerPos.Value.X) * (p.X - playerPos.Value.X) + (p.Z - playerPos.Value.Z) * (p.Z - playerPos.Value.Z))
            : -1f;
        float deltaY = ok ? (hit.Point.Y - p.Y) : 0f;
        float normalY = ok ? hit.Normal.Y : 0f;
        if (ok && hit.Normal.LengthSquared() < 0.1f)
        {
            // Step-safe finite difference (widened to 0.22y across 0.08y so 60..70 deg rock bevels
            // such as Nym 2-3 seg 8 resolve their true ~0.44 normalY instead of collapsing to 0).
            float crossOriginY = hit.Point.Y + 0.35f;
            const float crossStep = 0.08f;
            const float maxContinuousSlopeStepDy = 0.22f;
            Vector3 oPx = new(hit.Point.X + crossStep, crossOriginY, hit.Point.Z);
            Vector3 oNx = new(hit.Point.X - crossStep, crossOriginY, hit.Point.Z);
            Vector3 oPz = new(hit.Point.X, crossOriginY, hit.Point.Z + crossStep);
            Vector3 oNz = new(hit.Point.X, crossOriginY, hit.Point.Z - crossStep);
            var hPx = new NativeRaycastHit();
            var hNx = new NativeRaycastHit();
            var hPz = new NativeRaycastHit();
            var hNz = new NativeRaycastHit();
            bool okPx = bg->RaycastMaterialFilter(&hPx, &oPx, &down, 0.80f, 1, flags) && MathF.Abs(hPx.Point.Y - hit.Point.Y) <= maxContinuousSlopeStepDy;
            bool okNx = bg->RaycastMaterialFilter(&hNx, &oNx, &down, 0.80f, 1, flags) && MathF.Abs(hNx.Point.Y - hit.Point.Y) <= maxContinuousSlopeStepDy;
            bool okPz = bg->RaycastMaterialFilter(&hPz, &oPz, &down, 0.80f, 1, flags) && MathF.Abs(hPz.Point.Y - hit.Point.Y) <= maxContinuousSlopeStepDy;
            bool okNz = bg->RaycastMaterialFilter(&hNz, &oNz, &down, 0.80f, 1, flags) && MathF.Abs(hNz.Point.Y - hit.Point.Y) <= maxContinuousSlopeStepDy;

            float gx = okPx && okNx
                ? (hPx.Point.Y - hNx.Point.Y) / (crossStep * 2f)
                : (okPx ? (hPx.Point.Y - hit.Point.Y) / crossStep : (okNx ? (hit.Point.Y - hNx.Point.Y) / crossStep : 0f));
            float gz = okPz && okNz
                ? (hPz.Point.Y - hNz.Point.Y) / (crossStep * 2f)
                : (okPz ? (hPz.Point.Y - hit.Point.Y) / crossStep : (okNz ? (hit.Point.Y - hNz.Point.Y) / crossStep : 0f));
            if ((okPx || okNx) && (okPz || okNz))
                normalY = 1f / MathF.Sqrt(1f + gx * gx + gz * gz);
        }

        // BGCollisionModule (0x2800/0x2000) hits all character-colliding triangles including thin unwalkable
        // rock-rim bevels (e.g. Nym 2-3 seg 8 NormalY=0.439 overhanging +0.163y above the walkable ramp).
        // Check 0.10y upstream along -jumpDir before flagging a lip bevel as a true geometry mismatch.
        bool benignTakeoffBevel = false;
        if (ok && probe.Maneuver != null && probe.WpIdx == 1 && MathF.Abs(deltaY) <= SnapAcceptBevelLipDeltaY)
        {
            Vector2 dir = new(MathF.Sin(probe.Maneuver.HeadingRad), MathF.Cos(probe.Maneuver.HeadingRad));
            Vector3 backProbe = new(p.X - dir.X * 0.10f, p.Y + 0.60f, p.Z - dir.Y * 0.10f);
            var backHit = new NativeRaycastHit();
            if (bg->RaycastMaterialFilter(&backHit, &backProbe, &down, 1.40f, 1, flags) &&
                MathF.Abs(backHit.Point.Y - p.Y) <= 0.14f)
            {
                benignTakeoffBevel = true;
            }
        }

        // Exclude unloaded far Havok streaming chunks (> 95y from player) from collision mismatch alerts
        bool unloadedFarChunk = playerPos.HasValue && playerDistXZ > 95f && (!ok || deltaY < -SnapAcceptLipDeltaY);
        mismatch = !unloadedFarChunk &&
                   !benignTakeoffBevel &&
                   (!ok ||
                    MathF.Abs(deltaY) > SnapAcceptLipDeltaY ||
                    (normalY > 0.01f && normalY < 0.55f && probe.WpIdx != 1));
        nearMismatch = mismatch && (!playerPos.HasValue || playerDistXZ <= 95f);
        absDy = ok ? MathF.Abs(deltaY) : 0f;

        return new CollisionAuditSample(
            probe.Kind,
            probe.SegIdx,
            probe.WpIdx,
            p.X,
            p.Y,
            p.Z,
            ok,
            ok ? hit.Point.X : 0f,
            ok ? hit.Point.Y : 0f,
            ok ? hit.Point.Z : 0f,
            normalY,
            deltaY,
            playerDistXZ,
            mismatch);
    }

    private static CollisionAuditReport FinalizeReport(
        LiveCourseStateSnapshot snapshot,
        string? outputDirectory,
        int sampleCount,
        int hits,
        int misses,
        int mismatches,
        int nearMismatches,
        float maxAbsDy,
        List<CollisionAuditSample> samples)
    {
        string summary =
            $"Audit T{snapshot.TerritoryId} {snapshot.VariantCode ?? "?"}: {sampleCount} pts | hit={hits} miss={misses} mismatch={mismatches} (near<=95y: {nearMismatches}) max|dY|={maxAbsDy:F2}y";

        string? savedPath = null;
        if (!string.IsNullOrWhiteSpace(outputDirectory))
        {
            string filePath = Path.Combine(outputDirectory, "bgcollision_audit.json");
            var reportToWrite = new CollisionAuditReport(
                snapshot.TerritoryId,
                snapshot.VariantCode,
                sampleCount,
                hits,
                misses,
                mismatches,
                nearMismatches,
                maxAbsDy,
                summary,
                filePath,
                samples);
            QueueSaveReportJson(reportToWrite, outputDirectory, filePath);
            savedPath = filePath;
        }

        return new CollisionAuditReport(
            snapshot.TerritoryId,
            snapshot.VariantCode,
            sampleCount,
            hits,
            misses,
            mismatches,
            nearMismatches,
            maxAbsDy,
            summary,
            savedPath,
            samples);
    }

    private static void QueueSaveReportJson(CollisionAuditReport reportToWrite, string outputDirectory, string filePath)
    {
        Task.Run(() =>
        {
            try
            {
                Directory.CreateDirectory(outputDirectory);
                File.WriteAllText(filePath, JsonSerializer.Serialize(reportToWrite, CaptureJson.IndentedOptions));
            }
            catch
            {
                // Best-effort background save
            }
        });
    }

    /// <summary>
    /// Active pre-takeoff gate probing live BGCollisionModule (0x2800/0x2000) for an upcoming jump's
    /// walkable TakeoffPoint and NominalLandingPoint. Returns false if a surface mismatch or miss requires reroute.
    /// Absorbs thin unwalkable rock-rim bevels (&lt;= 0.24y when 0.10y upstream walkable ramp matches &lt;= 0.14y).
    /// </summary>
    public static unsafe bool VerifyAndSnapUpcomingJump(
        JumpEdge maneuver,
        out float snappedLipY,
        out float maxObservedDeltaY)
    {
        Vector3 primaryLip = maneuver.LipOrigin != default ? maneuver.LipOrigin : maneuver.TakeoffPoint;
        Vector3 fallbackTakeoff = maneuver.TakeoffPoint;
        snappedLipY = primaryLip.Y;
        maxObservedDeltaY = 0f;

        var fw = NativeFramework.Instance();
        var bg = fw != null ? fw->BGCollisionModule : null;
        if (bg == null || bg->ShuttingDown || bg->LoadInProgressCounter != 0)
            return true;

        int* flags = stackalloc int[]
        {
            (int)FfxivPhysicsConstants.NativeCharacterCollisionMask,
            0,
            (int)FfxivPhysicsConstants.NativeCharacterCollisionValue,
            0
        };
        Vector3 down = new(0f, -1f, 0f);

        Vector3 lip = primaryLip;
        Vector3 lipProbe = new(lip.X, lip.Y + 0.60f, lip.Z);
        var lipHit = new NativeRaycastHit();
        bool usedFallbackTakeoff = false;
        if (!bg->RaycastMaterialFilter(&lipHit, &lipProbe, &down, 1.40f, 1, flags) ||
            MathF.Abs(lipHit.Point.Y - lip.Y) > SnapAcceptBevelLipDeltaY)
        {
            lip = fallbackTakeoff;
            usedFallbackTakeoff = true;
            if (!TryRaycastDownWithRimFallback(bg, flags, lip, 0.60f, 1.40f, maneuver.HeadingRad, out lipHit))
            {
                maxObservedDeltaY = 99.0f;
                return false;
            }
        }

        float lipDy = MathF.Abs(lipHit.Point.Y - lip.Y);
        float candidateSnappedY = lipHit.Point.Y;
        if (lipDy > SnapAcceptLipDeltaY)
        {
            if (lipDy > SnapAcceptBevelLipDeltaY)
            {
                maxObservedDeltaY = lipDy;
                return false;
            }

            // Probe 0.10y upstream on the walkable approach ramp to distinguish a thin unwalkable rock-rim bevel
            // (e.g. Nym 2-3 seg 8 DeltaY=0.163y) from a genuinely missing or displaced platform.
            Vector2 dir = new(MathF.Sin(maneuver.HeadingRad), MathF.Cos(maneuver.HeadingRad));
            Vector3 backProbe = new(fallbackTakeoff.X - dir.X * 0.10f, fallbackTakeoff.Y + 0.60f, fallbackTakeoff.Z - dir.Y * 0.10f);
            var backHit = new NativeRaycastHit();
            if (!bg->RaycastMaterialFilter(&backHit, &backProbe, &down, 1.40f, 1, flags) ||
                MathF.Abs(backHit.Point.Y - fallbackTakeoff.Y) > 0.14f)
            {
                maxObservedDeltaY = lipDy;
                return false;
            }

            candidateSnappedY = backHit.Point.Y;
            usedFallbackTakeoff = true;
            lipDy = MathF.Abs(backHit.Point.Y - fallbackTakeoff.Y);
        }

        maxObservedDeltaY = lipDy;

        if (!TryRaycastDownWithRimFallback(bg, flags, maneuver.LandingPoint, 0.65f, 1.50f, maneuver.HeadingRad, out var landHit))
        {
            maxObservedDeltaY = 99.0f;
            return false;
        }

        float landDy = MathF.Abs(landHit.Point.Y - maneuver.LandingPoint.Y);
        maxObservedDeltaY = MathF.Max(maxObservedDeltaY, landDy);
        if (landDy > SnapAcceptLandingDeltaY)
            return false;

        snappedLipY = usedFallbackTakeoff && primaryLip != fallbackTakeoff
            ? MathF.Min(primaryLip.Y, candidateSnappedY)
            : candidateSnappedY;
        return true;
    }

    private static unsafe bool TryRaycastDownWithRimFallback(
        FFXIVClientStructs.FFXIV.Common.Component.BGCollision.BGCollisionModule* bg,
        int* flags,
        Vector3 center,
        float upOffsetY,
        float maxDistY,
        float headingRad,
        out NativeRaycastHit hit)
    {
        Vector3 down = new(0f, -1f, 0f);
        Vector3 probe = new(center.X, center.Y + upOffsetY, center.Z);
        var centerHit = new NativeRaycastHit();
        if (bg->RaycastMaterialFilter(&centerHit, &probe, &down, maxDistY, 1, flags))
        {
            hit = centerHit;
            return true;
        }
        hit = default;

        Vector2 dir = new(MathF.Sin(headingRad), MathF.Cos(headingRad));
        Vector2 perp = new(-dir.Y, dir.X);
        ReadOnlySpan<Vector2> offsets =
        [
            -dir * 0.10f,
            dir * 0.10f,
            perp * 0.10f,
            -perp * 0.10f
        ];

        bool foundAny = false;
        NativeRaycastHit bestHit = default;
        float bestAbsDy = float.MaxValue;
        for (int i = 0; i < offsets.Length; i++)
        {
            Vector3 p = new(center.X + offsets[i].X, center.Y + upOffsetY, center.Z + offsets[i].Y);
            var h = new NativeRaycastHit();
            if (!bg->RaycastMaterialFilter(&h, &p, &down, maxDistY, 1, flags))
                continue;
            float absDy = MathF.Abs(h.Point.Y - center.Y);
            if (absDy <= 0.24f)
            {
                hit = h;
                return true;
            }
            if (!foundAny || absDy < bestAbsDy)
            {
                foundAny = true;
                bestAbsDy = absDy;
                bestHit = h;
            }
        }

        if (foundAny)
        {
            hit = bestHit;
            return true;
        }
        return false;
    }
}
