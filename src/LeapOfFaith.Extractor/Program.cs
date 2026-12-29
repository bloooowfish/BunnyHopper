using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using LeapOfFaith.Core.Control;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Core.V3;
using LeapOfFaith.Core.Visualization;

namespace LeapOfFaith.Extractor;

public static class Program
{
    private const string DefaultSqPackPath = @"D:\SquareEnix\FINAL FANTASY XIV - A Realm Reborn\game\sqpack";

    public static int Main(string[] args)
    {
        if (args.Length == 0)
        {
            PrintUsage();
            return 1;
        }

        string cmd = args[0].ToLowerInvariant();
        string outPath = GetArg(args, "--out") ?? (cmd == "synthetic" ? "output/synthetic_showcase.html" : "output/course.html");
        string? recordPath = GetArg(args, "--record");
        RecordedRun? humanRun = !string.IsNullOrEmpty(recordPath) && File.Exists(recordPath)
            ? RecordedRun.LoadJson(recordPath)
            : null;

        return cmd switch
        {
            "extract" => RunExtract(args, outPath, humanRun),
            "pack-runtime" => RunPackRuntime(args),
            "solve-cache" => RunSolveCache(args, humanRun),
            "inspect-capture" => RunInspectCapture(args),
            "build-probes" => RunBuildProbes(args),
            "verify-v3" => RunVerifyV3(args),
            _ => PrintUsageAndReturnError()
        };
    }

    private static int RunExtract(string[] args, string outPath, RecordedRun? humanRun)
    {
        string mapArg = (GetArg(args, "--map") ?? "belahdia").ToLowerInvariant();
        string variant = GetArg(args, "--variant") ?? "1-1";
        string sqpack = GetArg(args, "--sqpack") ?? DefaultSqPackPath;
        var profile = ParseProfile(GetArg(args, "--profile"));

        LeapMapKind kind = ParseMapKind(mapArg);
        var sw = Stopwatch.StartNew();
        var extractor = new SqPackCourseExtractor(sqpack);
        var scene = extractor.Extract(kind, variant);
        var activeIndices = ResolveRequestedSlotIndices(args, scene.Trophies.Count);
        FilterSceneTrophies(scene, activeIndices);

        Console.WriteLine($"[Extract] {scene.Name} ({scene.VariantCode}) [Profile={profile}] extracted in {sw.ElapsedMilliseconds}ms");
        Console.WriteLine($"  Start: {scene.StartPosition} | Goal: {scene.Goal.Position} | Candidate Trophies: {scene.Trophies.Count} | Updrafts: {scene.Updrafts.Count}");
        Console.WriteLine($"  ActiveBounds: {scene.ActiveBoundsMin} .. {scene.ActiveBoundsMax}");

        string metaPath = Path.ChangeExtension(outPath, ".meta.json");
        scene.SaveMetadataJson(metaPath);
        Console.WriteLine($"  Metadata JSON: {Path.GetFullPath(metaPath)}");

        if (outPath.EndsWith(".html", StringComparison.OrdinalIgnoreCase))
        {
            var ctx = ZeroBakeCourseContext.Build(scene);
            var slots = Enumerable.Range(0, ctx.TrophyNodeIds.Length)
                .Where(i => ctx.TrophyNodeIds[i] >= 0)
                .ToList();
            var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
            var rtRunner = new LiveRuntimeSimulationRunner();
            var (simRes, finalRoute) = rtRunner.RunZeroBake(scene, ctx, slots, sim, profile: profile, allowAutonomousSprint: profile != MovementProfile.Run);
            var emptyAdj = new List<JumpEdge>[ctx.Surface.Nodes.Count];
            for (int ni = 0; ni < emptyAdj.Length; ni++)
                emptyAdj[ni] = [];
            Html3DExporter.Export(outPath, scene, ctx.Surface, emptyAdj, rtRunner.LastExecutedRoute ?? rtRunner.LastInitialRoute ?? finalRoute, simRes, humanRun, initialRoute: rtRunner.LastInitialRoute);
            Console.WriteLine($"[Export] 3D HTML viewer written to: {Path.GetFullPath(outPath)}");
            return simRes.ReachedGoal ? 0 : 2;
        }

        return 0;
    }

    private static int RunPackRuntime(string[] args)
    {
        string cacheDir = GetArg(args, "--cache-dir") ?? "output/cache";
        string outPath = GetArg(args, "--out") ?? Path.Combine(cacheDir, "leap_runtime_cache.bin");
        string profileArg = (GetArg(args, "--profile") ?? "jog").ToLowerInvariant();
        bool verify = HasFlag(args, "--verify");

        MovementProfile? profileFilter = profileArg switch
        {
            "jog" => MovementProfile.Jog,
            "run" => MovementProfile.Run,
            "both" or "all" => null,
            _ => throw new ArgumentException($"Unsupported profile '{profileArg}'. Use 'jog', 'run', or 'both'.")
        };

        var stats = RuntimeCachePack.PackFromDirectory(cacheDir, outPath, keepUpdraftArcPoints: true, profileFilter: profileFilter);
        double srcMb = stats.SourceJsonBytes / (1024.0 * 1024.0);
        double outMb = stats.PackedBytes / (1024.0 * 1024.0);
        double ratio = stats.SourceJsonBytes > 0 ? 100.0 * stats.PackedBytes / stats.SourceJsonBytes : 0.0;

        Console.WriteLine($"[PackRuntime] Packed {stats.TableCount} tables (profile={profileArg}) in {stats.ElapsedMs}ms");
        Console.WriteLine($"  Source JSON: {srcMb:F2} MB -> Packed Archive: {outMb:F2} MB ({ratio:F1}%)");
        Console.WriteLine($"  Output: {stats.OutputPath}");

        if (!verify)
            return 0;

        var swIndex = Stopwatch.StartNew();
        var archive = RuntimeCacheArchive.LoadFromFile(outPath);
        swIndex.Stop();

        var jsonTables = Directory.GetFiles(cacheDir, "*.poi.json", SearchOption.TopDirectoryOnly)
            .Where(f => profileFilter != MovementProfile.Jog ||
                        !Path.GetFileName(f).EndsWith("_run.poi.json", StringComparison.OrdinalIgnoreCase))
            .OrderBy(Path.GetFileName, StringComparer.OrdinalIgnoreCase)
            .Select(MacroPoiTable.LoadJson)
            .Where(t => !profileFilter.HasValue || t.Profile == profileFilter.Value)
            .ToList();

        int verified = 0;
        int failures = 0;
        double maxLoadMs = 0.0;
        double sumLoadMs = 0.0;

        foreach (var src in jsonTables)
        {
            var swLoad = Stopwatch.StartNew();
            var packed = archive.LoadTable(src.TerritoryId, src.VariantCode, src.Profile);
            swLoad.Stop();
            double loadMs = swLoad.Elapsed.TotalMilliseconds;
            maxLoadMs = Math.Max(maxLoadMs, loadMs);
            sumLoadMs += loadMs;

            if (packed == null)
            {
                Console.Error.WriteLine($"  [FAIL] Missing packed table T{src.TerritoryId} {src.VariantCode} {src.Profile}");
                failures++;
                continue;
            }

            var sample = SampleIndices(src.Slots.Count, Math.Min(10, src.Slots.Count), seed: 42);
            var expected = src.SolveSubset(sample);
            var actual = packed.SolveSubset(sample);

            bool slotsMatch = expected.PlannedSlots.SequenceEqual(actual.PlannedSlots);
            bool costMatch = MathF.Abs(expected.Route.TotalEstimatedSeconds - actual.Route.TotalEstimatedSeconds) <= 1e-4f;
            bool segMatch = expected.Route.Segments.Count == actual.Route.Segments.Count;

            if (!slotsMatch || !costMatch || !segMatch)
            {
                Console.Error.WriteLine(
                    $"  [FAIL] T{src.TerritoryId} {src.VariantCode} {src.Profile}: slotsMatch={slotsMatch}, costMatch={costMatch} ({expected.Route.TotalEstimatedSeconds:F4} vs {actual.Route.TotalEstimatedSeconds:F4}), segMatch={segMatch} ({expected.Route.Segments.Count} vs {actual.Route.Segments.Count})");
                failures++;
            }
            else
            {
                verified++;
            }
        }

        double avgLoadMs = jsonTables.Count > 0 ? sumLoadMs / jsonTables.Count : 0.0;
        Console.WriteLine($"[PackRuntime Verify] {verified}/{jsonTables.Count} verified | IndexLoad={swIndex.Elapsed.TotalMilliseconds:F2}ms | TableLoad avg={avgLoadMs:F2}ms, max={maxLoadMs:F2}ms");
        return failures == 0 ? 0 : 2;
    }

    private static int RunSolveCache(string[] args, RecordedRun? humanRun)
    {
        string cachePath = GetArg(args, "--cache") ?? throw new ArgumentException("Missing --cache <path.poi.json>");
        var swLoad = Stopwatch.StartNew();
        var table = MacroPoiTable.LoadJson(cachePath);
        swLoad.Stop();

        var activeIndices = ResolveRequestedSlotIndices(args, table.Slots.Count)
                            ?? Enumerable.Range(0, table.Slots.Count).ToList();

        var cold = table.SolveSubset(activeIndices);
        var warm = table.SolveSubset(activeIndices);

        Console.WriteLine($"[Cache] Loaded {table.Name} ({table.VariantCode}, Profile={table.Profile}) from {Path.GetFullPath(cachePath)} in {swLoad.ElapsedMilliseconds}ms");
        Console.WriteLine($"  RequestedSlots={cold.RequestedSlots.Count}, PlannedSlots={warm.PlannedSlots.Count}, Skipped={warm.SkippedSlots}");
        Console.WriteLine($"  GoalReachable={warm.Route.GoalReachable}, EstTime={warm.Route.TotalEstimatedSeconds:F2}s, Segments={warm.Route.Segments.Count}");
        Console.WriteLine($"  SolveTime: cold={cold.SolveMicroseconds:F1}us, warm={warm.SolveMicroseconds:F1}us");
        Console.WriteLine($"  Order (1-based slots): [{string.Join(" -> ", warm.PlannedSlots.Select(i => i + 1))}]");

        if (HasFlag(args, "--verify-sim"))
        {
            string? explicitProfile = GetArg(args, "--profile");
            var profile = !string.IsNullOrEmpty(explicitProfile) ? ParseProfile(explicitProfile) : table.Profile;
            string defaultMap = table.TerritoryId switch
            {
                899 => "nym",
                1098 => "sylphstep",
                _ => "belahdia"
            };
            string mapArg = (GetArg(args, "--map") ?? defaultMap).ToLowerInvariant();
            string variant = GetArg(args, "--variant") ?? table.VariantCode;
            string sqpack = GetArg(args, "--sqpack") ?? DefaultSqPackPath;

            var extractor = new SqPackCourseExtractor(sqpack);
            var scene = extractor.Extract(ParseMapKind(mapArg), variant);
            FilterSceneTrophies(scene, activeIndices);

            var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: profile, UseRealistic758Clearance: true));
            var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
            var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim, new JumpPlannerOptions(Profile: profile));
            var rtRunner = new LiveRuntimeSimulationRunner();
            var (simResult, exportRoute) = rtRunner.Run(scene, graph, table, activeIndices, sim, profile: profile);
            var (stops, maxSpdXZ, sprintFrames) = ComputeRunTelemetry(simResult.Frames);
            Console.WriteLine($"[VerifySim] Engine=ClosedLoopRuntime Profile={profile}, ReachedGoal={simResult.ReachedGoal}, Trophies={simResult.TrophiesCollected}/{simResult.TotalTrophies}, Time={simResult.TotalTimeSec:F2}s, Replans={simResult.ReplanCount}, Stops={stops}, SprintActs={rtRunner.LastSprintActivations}, MaxSpd={maxSpdXZ:F2}y/s, SprintFrames={sprintFrames}, Status='{simResult.StopReason}'");

            string? outHtml = GetArg(args, "--out");
            if (!string.IsNullOrEmpty(outHtml))
            {
                Html3DExporter.Export(outHtml, scene, graph, jumpAdj, exportRoute, simResult, humanRun);
                Console.WriteLine($"[Export] 3D HTML viewer written to: {Path.GetFullPath(outHtml)}");
            }
        }

        return warm.Route.GoalReachable ? 0 : 2;
    }

    private static int RunInspectCapture(string[] args)
    {
        string dir = GetArg(args, "--dir") ?? throw new ArgumentException("Missing --dir <capture_session_dir>");
        string? cacheDir = GetArg(args, "--cache-dir");
        if (string.IsNullOrEmpty(cacheDir) && Directory.Exists("output/cache"))
            cacheDir = "output/cache";

        var report = CaptureAnalyzer.Analyze(dir, cacheDir);
        CaptureAnalyzer.PrintReport(report);

        string? outHtml = GetArg(args, "--out");
        string recordedPath = Path.Combine(dir, "recorded_run.json");
        if (!string.IsNullOrEmpty(outHtml) && report.MatchedVariant != null && File.Exists(recordedPath))
        {
            var mv = report.MatchedVariant;
            string profileArg = (GetArg(args, "--profile") ?? "jog").ToLowerInvariant();
            MovementProfile profile = profileArg switch
            {
                "auto" => report.JumpArcs.Any(j => j.HasJog) ? MovementProfile.Jog : MovementProfile.Run,
                _ => ParseProfile(profileArg)
            };

            string resolvedCachePath = mv.CachePath;
            if (profile == MovementProfile.Run)
            {
                string? cacheDirPath = Path.GetDirectoryName(mv.CachePath);
                string runCacheName = $"{mv.MapSlug}_{mv.VariantCode}_run.poi.json";
                string runCachePath = cacheDirPath != null ? Path.Combine(cacheDirPath, runCacheName) : runCacheName;
                if (File.Exists(runCachePath))
                    resolvedCachePath = runCachePath;
                else
                    Console.WriteLine($"[Profile] Run cache '{runCachePath}' not found; falling back to '{mv.CachePath}'.");
            }

            var humanRun = RecordedRun.LoadJson(recordedPath);
            var table = MacroPoiTable.LoadJson(resolvedCachePath);
            var activeSlots = mv.MatchedSlotIndices.Count > 0
                ? mv.MatchedSlotIndices
                : Enumerable.Range(0, table.Slots.Count).ToList();
            var solve = table.SolveSubset(activeSlots);

            string sqpack = GetArg(args, "--sqpack") ?? DefaultSqPackPath;
            var extractor = new SqPackCourseExtractor(sqpack);
            var scene = extractor.Extract(ParseMapKind(mv.MapSlug), mv.VariantCode);
            bool useZeroBake = HasFlag(args, "--zero-bake");

            SimulationResult simResult;
            PlannedRoute exportRoute;
            SurfaceGraph exportGraph;
            IReadOnlyList<List<JumpEdge>> exportJumpAdj;

            PlannedRoute? exportInitialRoute = null;

            if (useZeroBake)
            {
                var swZb = Stopwatch.StartNew();
                var ctx = ZeroBakeCourseContext.Build(scene);
                double bldMs = swZb.Elapsed.TotalMilliseconds;
                var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
                var rtRunner = new LiveRuntimeSimulationRunner();
                float ackDelay = float.TryParse(GetArg(args, "--ack-delay"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float parsedInspAck)
                    ? Math.Max(0f, parsedInspAck)
                    : 0.16f;
                (simResult, exportRoute) = rtRunner.RunZeroBake(scene, ctx, activeSlots, sim, profile: profile, simulatedTrophyAckDelaySec: ackDelay, allowAutonomousSprint: profile != MovementProfile.Run);
                var cmp = RecordedRun.CompareAgainstSimulation(humanRun, simResult.Frames);
                var (stops, maxSpdXZ, sprintFrames) = ComputeRunTelemetry(simResult.Frames);
                Console.WriteLine($"[Compare] Engine=ZeroBake-v0.3 Profile={profile} Variant={mv.MapSlug} {mv.VariantCode} Bld={bldMs:F0}ms | Human={cmp.DurationHumanSec:F2}s vs Sim={cmp.DurationSimSec:F2}s | MeanErr={cmp.MeanPositionError:F3}y MaxErr={cmp.MaxPositionError:F3}y | Stops={stops} SprintActs={rtRunner.LastSprintActivations} MaxSpd={maxSpdXZ:F2}y/s SprintFrames={sprintFrames} ReachedGoal={simResult.ReachedGoal} Trophies={simResult.TrophiesCollected}/{simResult.TotalTrophies} Falls={rtRunner.LastRespawnCount} Replans={simResult.ReplanCount} Status='{simResult.StopReason}'");
                FilterSceneTrophies(scene, activeSlots);
                exportRoute = rtRunner.LastExecutedRoute ?? rtRunner.LastInitialRoute ?? exportRoute;
                exportInitialRoute = rtRunner.LastInitialRoute;
                exportGraph = ctx.Surface;
                exportJumpAdj = new List<JumpEdge>[ctx.Surface.Nodes.Count];
                for (int ni = 0; ni < ctx.Surface.Nodes.Count; ni++)
                    ((List<JumpEdge>[])exportJumpAdj)[ni] = [];
            }
            else
            {
                FilterSceneTrophies(scene, activeSlots);
                var graph = SurfaceGraphBuilder.Build(scene, new SurfaceBuildOptions(Profile: profile, UseRealistic758Clearance: true));
                var sim = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(profile));
                var jumpAdj = BallisticJumpPlanner.BuildJumpAdjacency(scene, graph, sim, new JumpPlannerOptions(Profile: profile));
                var rtRunner = new LiveRuntimeSimulationRunner();
                (simResult, exportRoute) = rtRunner.Run(scene, graph, table, activeSlots, sim, profile: profile);
                var cmp = RecordedRun.CompareAgainstSimulation(humanRun, simResult.Frames);
                var (stops, maxSpdXZ, sprintFrames) = ComputeRunTelemetry(simResult.Frames);
                Console.WriteLine($"[Compare] Engine=ClosedLoopRuntime Profile={profile} Cache={Path.GetFileName(resolvedCachePath)} | Human={cmp.DurationHumanSec:F2}s vs Sim={cmp.DurationSimSec:F2}s | MeanErr={cmp.MeanPositionError:F3}y MaxErr={cmp.MaxPositionError:F3}y | Stops={stops} SprintActs={rtRunner.LastSprintActivations} MaxSpd={maxSpdXZ:F2}y/s SprintFrames={sprintFrames} ReachedGoal={simResult.ReachedGoal} Trophies={simResult.TrophiesCollected}/{simResult.TotalTrophies} Replans={simResult.ReplanCount} Status='{simResult.StopReason}'");
                exportRoute = rtRunner.LastExecutedRoute ?? exportRoute;
                exportInitialRoute = rtRunner.LastInitialRoute;
                exportGraph = graph;
                exportJumpAdj = jumpAdj;
            }

            Html3DExporter.Export(outHtml, scene, exportGraph, exportJumpAdj, exportRoute, simResult, humanRun, initialRoute: exportInitialRoute);
            Console.WriteLine($"[Export] 3D comparison viewer written to: {Path.GetFullPath(outHtml)}");
        }

        return 0;
    }

    private static MovementProfile ParseProfile(string? profileArg) =>
        (profileArg ?? "jog").ToLowerInvariant() switch
        {
            "jog" => MovementProfile.Jog,
            "run" => MovementProfile.Run,
            _ => throw new ArgumentException($"Unsupported profile '{profileArg}'. Use 'jog' or 'run'.")
        };

    private static LeapMapKind ParseMapKind(string mapArg) => mapArg switch
    {
        "belahdia" or "792" or "w1eg" => LeapMapKind.Belahdia,
        "nym" or "899" or "s1e8" => LeapMapKind.Nym,
        "sylphstep" or "1098" or "f1eb" => LeapMapKind.Sylphstep,
        _ => throw new ArgumentException($"Unsupported map '{mapArg}'. Use 'belahdia', 'nym', or 'sylphstep'.")
    };

    private static List<int>? ResolveRequestedSlotIndices(string[] args, int totalSlots)
    {
        string? trophiesArg = GetArg(args, "--trophies");
        string? sampleArg = GetArg(args, "--sample-trophies");

        if (!string.IsNullOrWhiteSpace(trophiesArg))
        {
            var selected = new List<int>();
            var seen = new HashSet<int>();
            foreach (string part in trophiesArg.Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
            {
                if (int.TryParse(part, out int oneBased) && oneBased >= 1 && oneBased <= totalSlots && seen.Add(oneBased - 1))
                    selected.Add(oneBased - 1);
            }
            return selected;
        }

        if (!string.IsNullOrWhiteSpace(sampleArg) && int.TryParse(sampleArg, out int sampleCount))
        {
            int clamped = Math.Clamp(sampleCount, 0, totalSlots);
            int seed = int.TryParse(GetArg(args, "--seed"), out int s) ? s : 42;
            return SampleIndices(totalSlots, clamped, seed);
        }

        return null;
    }

    private static List<int> SampleIndices(int total, int count, int seed)
    {
        var rng = new Random(seed);
        return Enumerable.Range(0, total).OrderBy(_ => rng.Next()).Take(count).OrderBy(i => i).ToList();
    }

    private static void FilterSceneTrophies(CourseScene scene, List<int>? activeIndices)
    {
        if (activeIndices == null)
            return;

        var filtered = activeIndices.Select(i => scene.Trophies[i]).ToList();
        scene.Trophies.Clear();
        scene.Trophies.AddRange(filtered);
        Console.WriteLine($"[Filter] Active trophies ({scene.Trophies.Count}): [{string.Join(", ", activeIndices.Select(i => i + 1))}]");
    }

    private static CourseScene CloneWithSubsetTrophies(CourseScene source, List<int> activeIndices) => new()
    {
        Name = source.Name,
        TerritoryId = source.TerritoryId,
        VariantCode = source.VariantCode,
        StartPosition = source.StartPosition,
        Goal = source.Goal,
        Trophies = activeIndices.Select(i => source.Trophies[i]).ToList(),
        Updrafts = source.Updrafts,
        SpeedBoosts = source.SpeedBoosts,
        ActiveBoundsMin = source.ActiveBoundsMin,
        ActiveBoundsMax = source.ActiveBoundsMax,
        Collision = source.Collision
    };

    private static (int GroundedStops, float MaxSpeedXZ, int SprintFrames) ComputeRunTelemetry(IReadOnlyList<RecordedFrame> frames)
    {
        int stops = 0;
        bool inStop = false;
        float maxSpd = 0f;
        int sprintFrames = 0;

        for (int i = 0; i < frames.Count; i++)
        {
            var f = frames[i];
            float spd = MathF.Sqrt(f.Vx * f.Vx + f.Vz * f.Vz);
            if (spd > maxSpd)
                maxSpd = spd;
            if (spd > 7.5f)
                sprintFrames++;

            if (i == 0)
                continue;

            bool isGroundedSlow = f.State == JumpState.Grounded && spd < 0.5f;
            if (isGroundedSlow)
            {
                if (!inStop)
                {
                    stops++;
                    inStop = true;
                }
            }
            else
            {
                inStop = false;
            }
        }

        return (stops, maxSpd, sprintFrames);
    }

    private static bool HasFlag(string[] args, string flag) =>
        args.Any(a => string.Equals(a, flag, StringComparison.OrdinalIgnoreCase));

    private static string? GetArg(string[] args, string name)
    {
        for (int i = 0; i + 1 < args.Length; i++)
        {
            if (string.Equals(args[i], name, StringComparison.OrdinalIgnoreCase))
                return args[i + 1];
        }
        return null;
    }

    private static int PrintUsageAndReturnError()
    {
        PrintUsage();
        return 1;
    }

    private static void PrintUsage()
    {
        Console.WriteLine("LeapOfFaith.Extractor CLI");
        Console.WriteLine("  extract --map <belahdia|nym|sylphstep> --variant <1-1..3-3> [--profile jog|run] [--sqpack <dir>] [--trophies 1,3,5 | --sample-trophies N [--seed S]] [--record <run.json>] --out <path.html>");
        Console.WriteLine("  pack-runtime [--cache-dir <dir>] [--out <path.bin>] [--profile jog|run|both] [--verify]");
        Console.WriteLine("  solve-cache --cache <path.poi.json> [--profile jog|run] [--trophies 1,3,5 | --sample-trophies N [--seed S]] [--verify-sim [--map <belahdia|nym|sylphstep>] [--variant <R-S>] [--out <path.html>]]");
        Console.WriteLine("  inspect-capture --dir <capture_session_dir> [--profile auto|jog|run] [--zero-bake] [--cache-dir <dir>] [--out <diff.html>]");
        Console.WriteLine("  build-probes [--sqpack <dir>] [--out <variant_stage_probes.json>]");
        Console.WriteLine("  verify-v3 [--sqpack <dir>] [--map <all|belahdia|nym|sylphstep>] [--variant <all|1-1..3-3>] [--profile jog|run] [--out <path.html>]");
    }

    private static int RunBuildProbes(string[] args)
    {
        string sqpack = GetArg(args, "--sqpack") ?? DefaultSqPackPath;
        string outPath = GetArg(args, "--out") ?? @"src\LeapOfFaith.Recorder\Resources\variant_stage_probes.json";

        var sw = Stopwatch.StartNew();
        var extractor = new SqPackCourseExtractor(sqpack);
        var catalog = new VariantStageProbeCatalog();

        var maps = new (LeapMapKind Kind, uint Tid, string Slug)[]
        {
            (LeapMapKind.Belahdia, LeapOfFaithProtocolConstants.BelahdiaTerritoryId, "belahdia"),
            (LeapMapKind.Nym, LeapOfFaithProtocolConstants.NymTerritoryId, "nym"),
            (LeapMapKind.Sylphstep, LeapOfFaithProtocolConstants.SylphstepTerritoryId, "sylphstep")
        };

        foreach (var (kind, tid, slug) in maps)
        {
            var scenes = new List<CourseScene>(9);
            for (int r = 1; r <= 3; r++)
                for (int s = 1; s <= 3; s++)
                    scenes.Add(extractor.Extract(kind, $"{r}-{s}"));

            var table = VariantStageProbeCatalog.BuildTerritoryTable(tid, slug, scenes, maxProbeDistXZ: 95.0f, maxProbes: 12);
            catalog.Territories.Add(table);
            var (sep, tot) = VariantStageProbeCatalog.MeasurePairwiseSeparation(table);
            Console.WriteLine($"[build-probes] {slug} (T{tid}): probes={table.ProbeOrigins.Count} | pairwise={sep}/{tot}");

            // Verify 0-trophy pure-probe self-identification for every variant
            int selfOk = 0;
            foreach (var sc in scenes)
            {
                var match = catalog.DisambiguateVariant(tid, [], origin =>
                {
                    bool hit = sc.Collision.RaycastDown(origin.X, origin.Y, origin.Z, VariantStageProbeCatalog.ProbeMaxDistY, out RaycastHit rh, walkableOnly: true);
                    return (hit, hit ? rh.Point.Y : 0f);
                });
                if (match != null && match.VariantCode == sc.VariantCode && match.IsConfident)
                    selfOk++;
            }
            Console.WriteLine($"  0-trophy probe-only self-ID: {selfOk}/{scenes.Count} confident exact");
        }

        catalog.SaveJson(outPath);
        sw.Stop();
        long bytes = new FileInfo(outPath).Length;
        Console.WriteLine($"[build-probes] Saved {Path.GetFullPath(outPath)} ({bytes:N0} B / {bytes / 1024.0:F1} KB) in {sw.Elapsed.TotalSeconds:F2}s");
        return 0;
    }

    private static int RunVerifyV3(string[] args)
    {
        string sqpack = GetArg(args, "--sqpack") ?? DefaultSqPackPath;
        string mapArg = (GetArg(args, "--map") ?? "all").ToLowerInvariant();
        string varArg = (GetArg(args, "--variant") ?? "all").ToLowerInvariant();
        string? outHtml = GetArg(args, "--out");
        MovementProfile v3Profile = ParseProfile(GetArg(args, "--profile"));
        bool allowSprintOut = HasFlag(args, "--allow-sprint") || (!HasFlag(args, "--no-sprint") && v3Profile != MovementProfile.Run);
        float ackDelayOut = float.TryParse(GetArg(args, "--ack-delay"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float parsedAck)
            ? Math.Max(0f, parsedAck)
            : 0.16f;
        bool useLiveSimAll = HasFlag(args, "--live-sim");
        bool doReach = HasFlag(args, "--reach");
        bool doRandCombos = HasFlag(args, "--rand-combos");
        bool evalCaptures = HasFlag(args, "--eval-captures");

        LeapMapKind[] maps = mapArg == "all"
            ? [LeapMapKind.Belahdia, LeapMapKind.Nym, LeapMapKind.Sylphstep]
            : [ParseMapKind(mapArg)];
        string[] variants = varArg == "all"
            ? ["1-1", "1-2", "1-3", "2-1", "2-2", "2-3", "3-1", "3-2", "3-3"]
            : [varArg];

        var extractor = new SqPackCourseExtractor(sqpack);
        if (doReach || doRandCombos)
        {
            int sTot = 0, sOk = 0, rcTot = 0, rcOk = 0;
            var swReach = Stopwatch.StartNew();
            int variantIdx = 0;
            foreach (var map in maps)
            {
                foreach (var v in variants)
                {
                    variantIdx++;
                    var scene = extractor.Extract(map, v);
                    var ctx = ZeroBakeCourseContext.Build(scene);
                    // --run-start: Jog missing at entry, Sprint on a 45 s cooldown (the worst live start). --pure-run: Run for the whole course.
                    bool pureRun = HasFlag(args, "--pure-run");
                    var jog = pureRun || HasFlag(args, "--run-start")
                        ? new PlayerSpeedTimeline(HasJog: false, HasSprint: false, SprintRemainingSec: 0f, CanUseSprint: false, SprintCooldownRemainingSec: 45f, AllowAutonomousSprint: !pureRun)
                        : HasFlag(args, "--sprint-ready")
                        ? new PlayerSpeedTimeline(HasJog: true, HasSprint: false, SprintRemainingSec: 0f, CanUseSprint: true, SprintCooldownRemainingSec: 0f, AllowAutonomousSprint: true)
                        : PlayerSpeedTimeline.DefaultJog;

                    if (doReach)
                    {
                        var fails = new List<string>();
                        string? onlySlotArg = GetArg(args, "--slot");
                        int onlySlot = int.TryParse(onlySlotArg, out int ps) ? ps : -1;
                        for (int s = 0; s < scene.Trophies.Count; s++)
                        {
                            if (onlySlot >= 0 && s != onlySlot)
                                continue;
                            sTot++;
                            var r = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, [s], in jog);
                            if (r.Route.GoalReachable && r.Route.TrophyOrder.Count == 1)
                            {
                                sOk++;
                            }
                            else
                            {
                                int nid = s < ctx.TrophyNodeIds.Length ? ctx.TrophyNodeIds[s] : -1;
                                int pid = s < ctx.TrophyPlatformIds.Length ? ctx.TrophyPlatformIds[s] : -1;
                                int inPrtl = ctx.Portals.Count(p => p.ToPlatformId == pid);
                                int outPrtl = ctx.Portals.Count(p => p.FromPlatformId == pid);
                                int inNoGoal = ctx.Portals.Count(p => p.ToPlatformId == pid && !p.PassesNearGoal);
                                int platNodes = pid >= 0 && ctx.Surface.PlatformNodes.TryGetValue(pid, out var pn) ? pn.Count : 0;
                                int platAnchors = pid >= 0 && ctx.Surface.PlatformAnchors.TryGetValue(pid, out var pa) ? pa.Count : 0;
                                var tp = scene.Trophies[s].Position;
                                var np = nid >= 0 ? ctx.Surface.Nodes[nid].Position : default;
                                bool isGz = nid >= 0 && ctx.Surface.Nodes[nid].IsGoalZone;
                                fails.Add($"s{s}(nid={nid},pid={pid},pn={platNodes},pa={platAnchors},in={inPrtl}/{inNoGoal},out={outPrtl},gz={isGz},lp={r.LazyPasses},ms={r.TotalSolveMs:F0},pos={tp.X:F2},{tp.Y:F2},{tp.Z:F2},np={np.X:F2},{np.Y:F2},{np.Z:F2})");
                            }
                        }
                        if (fails.Count > 0)
                            Console.WriteLine($"[REACH FAIL] {map} {v}: {scene.Trophies.Count - fails.Count}/{scene.Trophies.Count} | {string.Join(" ", fails)}");
                        else
                            Console.WriteLine($"[REACH OK]   {map} {v}: {scene.Trophies.Count}/{scene.Trophies.Count}");
                    }

                    if (doRandCombos)
                    {
                        var allAnchored = Enumerable.Range(0, ctx.TrophyNodeIds.Length).Where(i => ctx.TrophyNodeIds[i] >= 0).ToList();
                        var rcFails = new List<string>();
                        for (int trial = 0; trial < 10; trial++)
                        {
                            rcTot++;
                            var rng = new Random(1000 * variantIdx + trial);
                            var pick = allAnchored.OrderBy(_ => rng.Next()).Take(10).OrderBy(x => x).ToList();
                            var r = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, pick, in jog);
                            if (r.Route.GoalReachable && r.Route.TrophyOrder.Count == pick.Count)
                                rcOk++;
                            else
                                rcFails.Add($"t{trial}(slots={string.Join(",", pick)},lp={r.LazyPasses},ms={r.TotalSolveMs:F0})");
                        }
                        if (rcFails.Count > 0)
                            Console.WriteLine($"[RAND FAIL]  {map} {v}: {10 - rcFails.Count}/10 | {string.Join(" ", rcFails)}");
                        else
                            Console.WriteLine($"[RAND OK]    {map} {v}: 10/10");
                    }
                }
            }
            swReach.Stop();
            Console.WriteLine($"SUMMARY ({swReach.Elapsed.TotalSeconds:F2}s): SingleSlot={sOk}/{sTot} | RandCombos={rcOk}/{rcTot}");
            return (sOk == sTot && rcOk == rcTot) ? 0 : 2;
        }
        if (!string.IsNullOrWhiteSpace(outHtml) && maps.Length == 1 && variants.Length == 1)
        {
            var swOut = Stopwatch.StartNew();
            var sc = extractor.Extract(maps[0], variants[0]);
            double eMs = swOut.Elapsed.TotalMilliseconds;
            swOut.Restart();
            var ctxOut = ZeroBakeCourseContext.Build(sc);
            double bMs = swOut.Elapsed.TotalMilliseconds;
            var slotsOut = Enumerable.Range(0, ctxOut.TrophyNodeIds.Length)
                .Where(i => ctxOut.TrophyNodeIds[i] >= 0)
                .Take(10)
                .ToList();
            var simOut = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(v3Profile));
            var rtOut = new LiveRuntimeSimulationRunner();
            var (simRes, finalRoute) = rtOut.RunZeroBake(
                sc, ctxOut, slotsOut, simOut, profile: v3Profile,
                simulatedTrophyAckDelaySec: ackDelayOut,
                allowAutonomousSprint: allowSprintOut);
            var (stops, maxSpdXZ, sprintFrames) = ComputeRunTelemetry(simRes.Frames);
            Console.WriteLine($"[verify-v3] {maps[0]} {variants[0]} ({v3Profile}, AllowSpr={allowSprintOut}, Ack={ackDelayOut:F2}s) Ext={eMs:F0}ms Bld={bMs:F0}ms | ReachedGoal={simRes.ReachedGoal} Trophies={simRes.TrophiesCollected}/{simRes.TotalTrophies} Time={simRes.TotalTimeSec:F2}s Replans={simRes.ReplanCount} Stops={stops} Spr={rtOut.LastSprintActivations} MaxSpd={maxSpdXZ:F2}y/s Status='{simRes.StopReason}'");
            FilterSceneTrophies(sc, slotsOut);
            var emptyAdj = new List<JumpEdge>[ctxOut.Surface.Nodes.Count];
            for (int ni = 0; ni < emptyAdj.Length; ni++) emptyAdj[ni] = [];
            Html3DExporter.Export(outHtml, sc, ctxOut.Surface, emptyAdj, rtOut.LastExecutedRoute ?? rtOut.LastInitialRoute ?? finalRoute, simRes, humanRun: null, initialRoute: rtOut.LastInitialRoute);
            Console.WriteLine($"[Export] 3D Zero-Bake viewer written to: {Path.GetFullPath(outHtml)}");
            return simRes.ReachedGoal ? 0 : 2;
        }
        int total = 0, goalOk = 0, sim15Ok = 0, sim30Ok = 0, sim60Ok = 0, sim120Ok = 0, sim180Ok = 0, varFpsOk = 0, liveOk = 0, zeroFallOk = 0, oneRunLiveOk = 0;
        double sumExtract = 0, sumBuild = 0, sumSolve10 = 0, maxTotal = 0;
        var swAll = Stopwatch.StartNew();

        var capNormal = new List<float[]>();
        var capThrottled = new List<float[]>();
        if (evalCaptures && Directory.Exists("output/captures"))
        {
            foreach (var dir in Directory.GetDirectories("output/captures").OrderBy(d => d, StringComparer.Ordinal))
            {
                string tPath = Path.Combine(dir, "telemetry.jsonl");
                if (!File.Exists(tPath)) continue;
                var dts = new List<float>(4096);
                double prevT = double.NaN;
                int slowCount = 0;
                foreach (var line in File.ReadLines(tPath))
                {
                    if (string.IsNullOrWhiteSpace(line)) continue;
                    try
                    {
                        using var doc = System.Text.Json.JsonDocument.Parse(line);
                        if (!doc.RootElement.TryGetProperty("TimeSec", out var tEl)) continue;
                        double t = tEl.GetDouble();
                        if (!double.IsNaN(prevT))
                        {
                            float dt = Math.Clamp((float)(t - prevT), 0.002f, 0.083f);
                            dts.Add(dt);
                            if (dt > 0.040f) slowCount++;
                        }
                        prevT = t;
                    }
                    catch { }
                }
                if (dts.Count >= 300)
                {
                    float fracSlow = (float)slowCount / dts.Count;
                    if (fracSlow < 0.02f) capNormal.Add(dts.ToArray());
                    else capThrottled.Add(dts.ToArray());
                }
            }
            Console.WriteLine($"[EvalCaptures] Loaded sessions: normal={capNormal.Count}, throttled={capThrottled.Count}");
        }
        int capNormPass = 0, capNormTot = 0, capThrPass = 0, capThrTot = 0;
        double sumRun60AsyncSec = 0;
        int cntRun60Async = 0;

        Console.WriteLine("Map       Var | ExtMs  BldMs  SlvMs  TotMs | Nodes  Prtl | G  T10  Lp | Sim15    Sim30    Sim60    Sim120   Sim180   VarFPS   | Live60             | Est(s) Spr");
        Console.WriteLine("--------------+----------------------------+-------------+------------+-------------------------------------------------------+--------------------+-----------");

        foreach (var map in maps)
        {
            foreach (var v in variants)
            {
                total++;
                var sw = Stopwatch.StartNew();
                var scene = extractor.Extract(map, v);
                double extMs = sw.Elapsed.TotalMilliseconds;

                sw.Restart();
                var ctx = ZeroBakeCourseContext.Build(scene);
                double bldMs = sw.Elapsed.TotalMilliseconds;

                // Pick 10 anchored trophy slots (for deterministic repeatable test)
                var validSlots = Enumerable.Range(0, ctx.TrophyNodeIds.Length)
                    .Where(i => ctx.TrophyNodeIds[i] >= 0)
                    .ToList();
                var slots10 = validSlots.Take(10).ToList();

                var jogTimeline = new PlayerSpeedTimeline(
                    HasJog: true, HasSprint: false, SprintRemainingSec: 0f,
                    CanUseSprint: true, SprintCooldownRemainingSec: 0f, AllowAutonomousSprint: true);

                var solve10 = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, slots10, in jogTimeline);
                double slvMs = solve10.TotalSolveMs;
                double totMs = extMs + bldMs + slvMs;
                sumExtract += extMs;
                sumBuild += bldMs;
                sumSolve10 += slvMs;
                if (totMs > maxTotal) maxTotal = totMs;

                bool gHit = solve10.Route.GoalReachable;
                if (gHit) goalOk++;

                string s15Str = "-";
                string s30Str = "-";
                string s60Str = "-";
                string s120Str = "-";
                string s180Str = "-";
                string vfStr = "-";
                string liveStr = "-";
                if (gHit)
                {
                    bool p15 = ClosedLoopRouteCertifierV3.TryVerifyOneRun(ctx, solve10.Route, slots10, MovementProfile.Jog, 1f / 15f, out var r15);
                    bool p30 = ClosedLoopRouteCertifierV3.TryVerifyOneRun(ctx, solve10.Route, slots10, MovementProfile.Jog, 1f / 30f, out var r30);
                    bool p60 = ClosedLoopRouteCertifierV3.TryVerifyOneRun(ctx, solve10.Route, slots10, MovementProfile.Jog, 1f / 60f, out var r60);
                    bool p120 = ClosedLoopRouteCertifierV3.TryVerifyOneRun(ctx, solve10.Route, slots10, MovementProfile.Jog, 1f / 120f, out var r120);
                    bool p180 = ClosedLoopRouteCertifierV3.TryVerifyOneRun(ctx, solve10.Route, slots10, MovementProfile.Jog, 1f / 180f, out var r180);
                    bool pVf = ClosedLoopRouteCertifierV3.TryVerifyOneRunVariableFps(ctx, solve10.Route, slots10, MovementProfile.Jog, out var rVf);
                    if (p15) sim15Ok++;
                    if (p30) sim30Ok++;
                    if (p60) sim60Ok++;
                    if (p120) sim120Ok++;
                    if (p180) sim180Ok++;
                    if (pVf) varFpsOk++;
                    s15Str = p15 ? $"OK({r15.TrophiesCollected}/{slots10.Count})" : $"F({r15.TrophiesCollected}/{slots10.Count})[{r15.Note}]";
                    s30Str = p30 ? $"OK({r30.TrophiesCollected}/{slots10.Count})" : $"F({r30.TrophiesCollected}/{slots10.Count})[{r30.Note}]";
                    s60Str = p60 ? $"OK({r60.TrophiesCollected}/{slots10.Count})" : $"F({r60.TrophiesCollected}/{slots10.Count})[{r60.Note}]";
                    s120Str = p120 ? $"OK({r120.TrophiesCollected}/{slots10.Count})" : $"F({r120.TrophiesCollected}/{slots10.Count})[{r120.Note}]";
                    s180Str = p180 ? $"OK({r180.TrophiesCollected}/{slots10.Count})" : $"F({r180.TrophiesCollected}/{slots10.Count})[{r180.Note}]";
                    vfStr = pVf ? $"OK({rVf.TrophiesCollected}/{slots10.Count})" : $"F({rVf.TrophiesCollected}/{slots10.Count})[{rVf.Note}]";

                    if (useLiveSimAll)
                    {
                        var rt = new LiveRuntimeSimulationRunner();
                        var simJog = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Jog));
                        var (lRes, _) = rt.RunZeroBake(scene, ctx, slots10, simJog, profile: MovementProfile.Jog, simulatedTrophyAckDelaySec: 0.16f, allowAutonomousSprint: true);
                        if (lRes.ReachedGoal) liveOk++;
                        if (lRes.ReachedGoal && rt.LastRespawnCount == 0) zeroFallOk++;
                        if (lRes.ReachedGoal && rt.LastRespawnCount == 0 && lRes.ReplanCount == 1) oneRunLiveOk++;
                        liveStr = $"{(lRes.ReachedGoal ? "OK" : "F")}({lRes.TrophiesCollected}/{lRes.TotalTrophies},{lRes.TotalTimeSec:F1}s,F{rt.LastRespawnCount},R{lRes.ReplanCount})";
                    }

                    if (evalCaptures)
                    {
                        var rAsync = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(
                            ctx, solve10.Route, scene.StartPosition, slots10, in jogTimeline,
                            simDt: 1f / 60f, simulatedTrophyAckDelaySec: 0.85f);
                        if (rAsync.Passed)
                        {
                            sumRun60AsyncSec += rAsync.ElapsedSeconds;
                            cntRun60Async++;
                        }

                        var evalLock = new object();
                        void EvalGroup(List<float[]> group, bool isNormal)
                        {
                            Parallel.For(0, group.Count, gi =>
                            {
                                var arr = group[gi];
                                int kIdx = ((total * 37 + gi * 13) & 0x7FFFFFFF) % arr.Length;
                                Func<float, float> provider = _ => arr[kIdx++ % arr.Length];
                                var rr = ClosedLoopRouteCertifierV3.RunSinglePlanRollout(
                                    ctx, solve10.Route, scene.StartPosition, slots10, in jogTimeline,
                                    simDt: 1f / 60f, simulatedTrophyAckDelaySec: 0.85f, dtProvider: provider);
                                lock (evalLock)
                                {
                                    if (isNormal) { capNormTot++; if (rr.Passed) capNormPass++; }
                                    else { capThrTot++; if (rr.Passed) capThrPass++; }
                                }
                            });
                        }
                        EvalGroup(capNormal, isNormal: true);
                        EvalGroup(capThrottled, isNormal: false);
                    }
                }

                Console.WriteLine($"{map,-9} {v,-3} | {extMs,5:F0}  {bldMs,5:F0}  {slvMs,5:F0}  {totMs,5:F0} | {ctx.Surface.Nodes.Count,5} {ctx.Portals.Count,5} | {(gHit ? "Y" : "N")} {solve10.Route.TrophyOrder.Count,2}/{slots10.Count,-2} {solve10.LazyPasses,2} | {s15Str,-8} {s30Str,-8} {s60Str,-8} {s120Str,-8} {s180Str,-8} {vfStr,-8} | {liveStr,-18} | {solve10.Route.TotalEstimatedSeconds,6:F1} {solve10.PlannedSprintActivations,2}");

                // Special DS29 check: Belahdia 2-2 Pure Run (6.0 y/s, no Jog, no Sprint)
                if (map == LeapMapKind.Belahdia && v == "2-2")
                {
                    var pureRun = new PlayerSpeedTimeline(false, false, 0f, false, 60f, AllowAutonomousSprint: false);
                    var runRes = ZeroBakeTourSolver.Solve(ctx, scene.StartPosition, slots10, in pureRun);
                    bool runSimOk = false;
                    int runSimT = 0;
                    string runSimNote = "NoRoute";
                    if (runRes.Route.GoalReachable)
                    {
                        runSimOk = ClosedLoopRouteCertifierV3.TryVerifyOneRun(ctx, runRes.Route, slots10, MovementProfile.Run, 1f / 60f, out var runCert);
                        runSimT = runCert.TrophiesCollected;
                        runSimNote = runCert.Note;
                    }
                    string runLive = "";
                    if (useLiveSimAll && runRes.Route.GoalReachable)
                    {
                        var rtRun = new LiveRuntimeSimulationRunner();
                        var simRun = new CharacterPhysicsSimulator(PhysicsConfig.Realistic758(MovementProfile.Run));
                        var (lr, _) = rtRun.RunZeroBake(scene, ctx, slots10, simRun, profile: MovementProfile.Run, simulatedTrophyAckDelaySec: 0.16f, allowAutonomousSprint: false);
                        runLive = $" Live60={(lr.ReachedGoal ? "OK" : "F")}({lr.TrophiesCollected}/{lr.TotalTrophies},{lr.TotalTimeSec:F1}s,F{rtRun.LastRespawnCount},R{lr.ReplanCount},Spr={rtRun.LastSprintActivations},{lr.StopReason})";
                    }
                    Console.WriteLine($"  >> [DS29 PureRun 6.0] Belahdia 2-2: Goal={runRes.Route.GoalReachable} T={runRes.Route.TrophyOrder.Count}/{slots10.Count} Solve={runRes.TotalSolveMs:F0}ms Sim60={(runSimOk ? "OK" : "FAIL")}({runSimT}/{slots10.Count}, {runSimNote}){runLive}");
                }
            }
        }

        swAll.Stop();
        Console.WriteLine("--------------+----------------------------+-------------+------------+-------------------------------------------------------+--------------------+-----------");
        string liveTot = useLiveSimAll ? $" | Live60={liveOk}/{total} | ZeroFall={zeroFallOk}/{total} | Live1Run={oneRunLiveOk}/{total}" : "";
        Console.WriteLine($"TOTAL ({swAll.Elapsed.TotalSeconds:F2}s): Goal={goalOk}/{total} | FullSim15={sim15Ok}/{total} | FullSim30={sim30Ok}/{total} | FullSim60={sim60Ok}/{total} | FullSim120={sim120Ok}/{total} | FullSim180={sim180Ok}/{total} | VarFPS={varFpsOk}/{total}{liveTot} | Avg(Ext={sumExtract / total:F0}ms Bld={sumBuild / total:F0}ms Slv={sumSolve10 / total:F0}ms) MaxTotal={maxTotal:F0}ms");
        if (evalCaptures)
        {
            double nPct = capNormTot > 0 ? 100.0 * capNormPass / capNormTot : 0.0;
            double tPct = capThrTot > 0 ? 100.0 * capThrPass / capThrTot : 0.0;
            int allP = capNormPass + capThrPass;
            int allT = capNormTot + capThrTot;
            double aPct = allT > 0 ? 100.0 * allP / allT : 0.0;
            double meanAsync = cntRun60Async > 0 ? sumRun60AsyncSec / cntRun60Async : 0.0;
            Console.WriteLine($"[EvalCaptures] Normal={capNormPass}/{capNormTot} ({nPct:F1}%) | Throttled={capThrPass}/{capThrTot} ({tPct:F1}%) | All={allP}/{allT} ({aPct:F1}%) | MeanRun60(Ack0.85s)={meanAsync:F1}s");
        }
        return goalOk == total ? 0 : 2;
    }
}
