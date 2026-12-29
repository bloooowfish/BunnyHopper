using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Numerics;
using System.Text;
using System.Text.Json;
using LeapOfFaith.Core.Geometry;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;

namespace LeapOfFaith.Core.Visualization;

/// <summary>
/// Exports a zero-CDN, self-contained interactive WebGL1 3D viewer HTML file
/// containing collision meshes, ballistic jump graphs, planned paths, and frame-by-frame playback.
/// </summary>
public static class Html3DExporter
{
    public static void Export(
        string outputPath,
        CourseScene scene,
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        PlannedRoute route,
        SimulationResult simResult,
        RecordedRun? humanRun = null,
        PlannedRoute? initialRoute = null)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(outputPath))!);

        string payloadJson = BuildPayloadJson(scene, graph, jumpAdj, route, simResult, humanRun, initialRoute);
        string html = HtmlTemplate.Replace("__SCENE_JSON_PAYLOAD__", payloadJson)
                                  .Replace("__TITLE_TEXT__", EscapeHtml($"{scene.Name} ({scene.VariantCode})"));
        File.WriteAllText(outputPath, html, Encoding.UTF8);
    }

    private static string EscapeHtml(string s) =>
        s.Replace("&", "&amp;").Replace("<", "&lt;").Replace(">", "&gt;").Replace("\"", "&quot;");

    private static string BuildPayloadJson(
        CourseScene scene,
        SurfaceGraph graph,
        IReadOnlyList<List<JumpEdge>> jumpAdj,
        PlannedRoute route,
        SimulationResult simResult,
        RecordedRun? humanRun,
        PlannedRoute? initialRoute = null)
    {
        var walkVerts = new List<float>();
        var walkNorms = new List<float>();
        var wallVerts = new List<float>();
        var wallNorms = new List<float>();

        int totalWalls = 0;
        foreach (var t in scene.Collision.Triangles)
        {
            if ((t.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                continue;
            if (!t.IsWalkable)
                totalWalls++;
        }

        int wallStride = totalWalls > 35000 ? Math.Max(1, totalWalls / 35000) : 1;
        int wallCounter = 0;

        foreach (var t in scene.Collision.Triangles)
        {
            if ((t.MaterialFlags & ColliderMaterialFlags.FlyThrough) != 0)
                continue;

            if (t.IsWalkable)
            {
                AppendTri(walkVerts, walkNorms, t);
            }
            else
            {
                if ((wallCounter++ % wallStride) == 0)
                    AppendTri(wallVerts, wallNorms, t);
            }
        }

        // All jump graph edges (evenly strided across the whole course)
        var graphJumpLines = new List<float>();
        int totalJumpEdges = 0;
        for (int i = 0; i < jumpAdj.Count; i++)
            totalJumpEdges += jumpAdj[i].Count;

        int edgeStride = totalJumpEdges > 3000 ? Math.Max(1, totalJumpEdges / 3000) : 1;
        int edgeIdx = 0;
        for (int i = 0; i < jumpAdj.Count; i++)
        {
            foreach (var je in jumpAdj[i])
            {
                if ((edgeIdx++ % edgeStride) == 0)
                    AppendPolyline(graphJumpLines, je.ArcPoints);
            }
        }

        // Planned route lines (walk, ballistic jumps/drops, Moonspore jumps, and scripted updrafts/launch pads)
        var plannedWalkLines = new List<float>();
        var plannedJumpLines = new List<float>();
        var plannedBoostLines = new List<float>();
        var plannedUpdraftLines = new List<float>();
        foreach (var seg in route.Segments)
        {
            if (seg.Kind == RouteSegmentKind.Walk && seg.Waypoints.Count >= 2)
            {
                AppendPolyline(plannedWalkLines, seg.Waypoints);
            }
            else if (seg.Maneuver != null)
            {
                IReadOnlyList<Vector3> pts = seg.Maneuver.ArcPoints.Count >= 2
                    ? seg.Maneuver.ArcPoints
                    : BuildFallbackManeuverArc(seg.Kind, seg.Maneuver, 17);
                if (seg.Kind == RouteSegmentKind.Updraft)
                    AppendPolyline(plannedUpdraftLines, pts);
                else if (seg.Maneuver.Speed == SpeedMode.Moonspore)
                    AppendPolyline(plannedBoostLines, pts);
                else
                    AppendPolyline(plannedJumpLines, pts);
            }
        }

        var initialWalkLines = new List<float>();
        var initialJumpLines = new List<float>();
        if (initialRoute != null && !ReferenceEquals(initialRoute, route))
        {
            foreach (var seg in initialRoute.Segments)
            {
                if (seg.Kind == RouteSegmentKind.Walk && seg.Waypoints.Count >= 2)
                {
                    AppendPolyline(initialWalkLines, seg.Waypoints, yOffset: 0.02f);
                }
                else if (seg.Maneuver != null)
                {
                    IReadOnlyList<Vector3> pts = seg.Maneuver.ArcPoints.Count >= 2
                        ? seg.Maneuver.ArcPoints
                        : BuildFallbackManeuverArc(seg.Kind, seg.Maneuver, 17);
                    AppendPolyline(initialJumpLines, pts, yOffset: 0.02f);
                }
            }
        }

        // Markers
        var trophyDtos = new List<object>(scene.Trophies.Count);
        for (int i = 0; i < scene.Trophies.Count; i++)
        {
            var tr = scene.Trophies[i];
            var diag = i < route.Diagnostics.Count ? route.Diagnostics[i] : null;
            trophyDtos.Add(new
            {
                index = i,
                label = tr.Label,
                pos = new[] { R(tr.Position.X), R(tr.Position.Y), R(tr.Position.Z) },
                radius = R(tr.RadiusXZ),
                reachable = diag is { ReachableFromStart: true, CanReachGoal: true },
                reason = diag?.Reason ?? "Unknown"
            });
        }

        // Frames [t, x, y, z, yaw, vx, vy, vz, state, trophyMask]
        var frameRows = new List<float[]>(simResult.Frames.Count);
        foreach (var f in simResult.Frames)
        {
            frameRows.Add([
                R(f.TimeSec), R(f.X), R(f.Y), R(f.Z), R(f.YawRad),
                R(f.Vx), R(f.Vy), R(f.Vz), (float)f.State, f.TrophyMask
            ]);
        }

        var humanRows = new List<float[]>();
        if (humanRun != null)
        {
            foreach (var f in humanRun.Frames)
            {
                humanRows.Add([
                    R(f.TimeSec), R(f.X), R(f.Y), R(f.Z), R(f.YawRad),
                    R(f.Vx), R(f.Vy), R(f.Vz), (float)f.State, f.TrophyMask
                ]);
            }
        }

        var updraftDtos = scene.Updrafts.ConvertAll(u => new
        {
            label = u.Label,
            trigger = new[] { R(u.TriggerPosition.X), R(u.TriggerPosition.Y), R(u.TriggerPosition.Z) },
            radius = R(u.TriggerRadius),
            dest = new[] { R(u.DestinationPosition.X), R(u.DestinationPosition.Y), R(u.DestinationPosition.Z) },
            flightSec = R(u.FlightSeconds),
            cycleSec = R(u.CyclePeriodSeconds)
        });

        var segmentDtos = new List<object>(route.Segments.Count);
        for (int si = 0; si < route.Segments.Count; si++)
        {
            var seg = route.Segments[si];
            Vector3 fromPt = seg.Maneuver?.RunwayStart ?? (seg.Waypoints.Count > 0 ? seg.Waypoints[0] : Vector3.Zero);
            Vector3 toPt = seg.Maneuver?.LandingPoint ?? (seg.Waypoints.Count > 0 ? seg.Waypoints[^1] : fromPt);
            float[]? lipPt = null;
            if (seg.Maneuver != null)
            {
                Vector3 lip = seg.Maneuver.LipOrigin != default ? seg.Maneuver.LipOrigin : seg.Maneuver.TakeoffPoint;
                lipPt = [R(lip.X), R(lip.Y), R(lip.Z)];
            }

            int fromPlat = (seg.Maneuver != null && seg.Maneuver.FromNodeId >= 0 && seg.Maneuver.FromNodeId < graph.Nodes.Count)
                ? graph.Nodes[seg.Maneuver.FromNodeId].PlatformId
                : -1;
            int toPlat = (seg.Maneuver != null && seg.Maneuver.ToNodeId >= 0 && seg.Maneuver.ToNodeId < graph.Nodes.Count)
                ? graph.Nodes[seg.Maneuver.ToNodeId].PlatformId
                : -1;

            float segDx = toPt.X - fromPt.X;
            float segDz = toPt.Z - fromPt.Z;
            float dXZ = MathF.Sqrt(segDx * segDx + segDz * segDz);
            float dY = toPt.Y - fromPt.Y;

            segmentDtos.Add(new
            {
                index = si,
                kind = seg.Kind.ToString(),
                estSec = R(seg.EstimatedSeconds),
                wpCount = seg.Waypoints.Count,
                from = new[] { R(fromPt.X), R(fromPt.Y), R(fromPt.Z) },
                lip = lipPt,
                to = new[] { R(toPt.X), R(toPt.Y), R(toPt.Z) },
                dXZ = R(dXZ),
                dY = R(dY),
                speed = seg.Maneuver?.Speed.ToString() ?? "",
                fromPlat,
                toPlat,
                roll = seg.Maneuver?.SupportsRolling ?? false,
                stand = seg.Maneuver?.StandDuringStartup ?? false,
                align = seg.Maneuver?.RequiresPrecisionAlign ?? false
            });
        }

        Vector3 center = 0.5f * (scene.ActiveBoundsMin + scene.ActiveBoundsMax);
        float diagLen = Vector3.Distance(scene.ActiveBoundsMin, scene.ActiveBoundsMax);

        var payload = new
        {
            meta = new
            {
                name = scene.Name,
                territoryId = scene.TerritoryId,
                variant = scene.VariantCode,
                walkableNodes = graph.Nodes.Count,
                platforms = graph.PlatformNodes.Count,
                jumpEdges = totalJumpEdges,
                goalReachable = route.GoalReachable,
                reachableTrophies = route.ReachableTrophyIndices.Count,
                simReachedGoal = simResult.ReachedGoal,
                simTrophies = simResult.TrophiesCollected,
                totalTrophies = simResult.TotalTrophies,
                simTime = R(simResult.TotalTimeSec),
                replans = simResult.ReplanCount,
                stopReason = simResult.StopReason,
                boundsCenter = new[] { R(center.X), R(center.Y), R(center.Z) },
                boundsRadius = R(MathF.Max(10f, diagLen * 0.55f))
            },
            start = new[] { R(scene.StartPosition.X), R(scene.StartPosition.Y), R(scene.StartPosition.Z) },
            goal = new
            {
                pos = new[] { R(scene.Goal.Position.X), R(scene.Goal.Position.Y), R(scene.Goal.Position.Z) },
                radius = R(scene.Goal.RadiusXZ)
            },
            trophies = trophyDtos,
            updrafts = updraftDtos,
            speedBoosts = scene.SpeedBoosts.ConvertAll(b => new
            {
                label = b.Label,
                pos = new[] { R(b.TriggerPosition.X), R(b.TriggerPosition.Y), R(b.TriggerPosition.Z) },
                radius = R(b.TriggerRadius)
            }),
            segments = segmentDtos,
            walkVerts,
            walkNorms,
            wallVerts,
            wallNorms,
            graphJumpLines,
            plannedWalkLines,
            plannedJumpLines,
            plannedBoostLines,
            plannedUpdraftLines,
            initialWalkLines,
            initialJumpLines,
            frames = frameRows,
            humanFrames = humanRows
        };

        return JsonSerializer.Serialize(payload);
    }

    private static float R(float v) => MathF.Round(v, 3);

    private static void AppendTri(List<float> verts, List<float> norms, in CollisionTriangle t)
    {
        verts.Add(R(t.V0.X)); verts.Add(R(t.V0.Y)); verts.Add(R(t.V0.Z));
        verts.Add(R(t.V1.X)); verts.Add(R(t.V1.Y)); verts.Add(R(t.V1.Z));
        verts.Add(R(t.V2.X)); verts.Add(R(t.V2.Y)); verts.Add(R(t.V2.Z));

        for (int k = 0; k < 3; k++)
        {
            norms.Add(R(t.Normal.X));
            norms.Add(R(t.Normal.Y));
            norms.Add(R(t.Normal.Z));
        }
    }

    private static void AppendPolyline(List<float> lines, IReadOnlyList<Vector3> pts, float yOffset = 0.04f)
    {
        for (int i = 0; i + 1 < pts.Count; i++)
        {
            Vector3 a = pts[i];
            Vector3 b = pts[i + 1];
            lines.Add(R(a.X)); lines.Add(R(a.Y) + yOffset); lines.Add(R(a.Z));
            lines.Add(R(b.X)); lines.Add(R(b.Y) + yOffset); lines.Add(R(b.Z));
        }
    }

    private static List<Vector3> BuildFallbackManeuverArc(RouteSegmentKind segKind, JumpEdge m, int pointCount)
    {
        Vector3 start = m.LipOrigin != default ? m.LipOrigin : m.TakeoffPoint;
        Vector3 end = m.LandingPoint;
        int n = Math.Max(2, pointCount - 1);
        var pts = new List<Vector3>(n + 1);

        if (segKind == RouteSegmentKind.Updraft || m.Kind == JumpEdgeKind.Updraft)
        {
            for (int i = 0; i <= n; i++)
                pts.Add(BallisticJumpPlanner.SampleUpdraftArc(start, end, (float)i / n));
            return pts;
        }

        float initialVy = m.Kind == JumpEdgeKind.Jump ? FfxivPhysicsConstants.JumpInitialVelocity : 0f;
        float horizDist = Vector2.Distance(new Vector2(start.X, start.Z), new Vector2(end.X, end.Z));
        float speed = MathF.Max(1.0f, m.TargetLiftoffSpeed > 0.1f ? m.TargetLiftoffSpeed : CharacterPhysicsSimulator.GetSpeedValue(m.Speed));
        float flightTime = m.FlightTimeNom > 0.05f
            ? m.FlightTimeNom
            : MathF.Max(0.10f, FfxivPhysicsConstants.ComputeFlightTimeToDeltaY(end.Y - start.Y, initialVy) ?? MathF.Max(0.25f, horizDist / speed));

        for (int i = 0; i <= n; i++)
        {
            if (i == n)
            {
                pts.Add(end);
                continue;
            }
            float u = (float)i / n;
            float x = start.X + (end.X - start.X) * u;
            float z = start.Z + (end.Z - start.Z) * u;
            float y = FfxivPhysicsConstants.ComputeAirY(start.Y, u * flightTime, initialVy);
            pts.Add(new Vector3(x, y, z));
        }

        return pts;
    }

    private const string HtmlTemplate = """
<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>LeapOfFaithResearch - __TITLE_TEXT__</title>
<style>
  * { box-sizing: border-box; }
  html, body { margin: 0; padding: 0; width: 100%; height: 100%; overflow: hidden; background: #0d1117; color: #e6edf3; font-family: ui-sans-serif, system-ui, -apple-system, Segoe UI, sans-serif; }
  canvas { display: block; width: 100%; height: 100%; cursor: grab; }
  canvas:active { cursor: grabbing; }
  canvas.pin-mode { cursor: crosshair; }
  .panel { position: fixed; background: rgba(16, 22, 31, 0.90); border: 1px solid rgba(255,255,255,0.12); border-radius: 10px; backdrop-filter: blur(8px); padding: 11px 13px; font-size: 12px; line-height: 1.45; box-shadow: 0 8px 24px rgba(0,0,0,0.45); }
  #hud { top: 12px; left: 12px; width: 340px; max-height: calc(100vh - 96px); overflow-y: auto; }
  #layers { top: 12px; right: 12px; width: 225px; }
  #playback { bottom: 14px; left: 50%; transform: translateX(-50%); width: min(920px, calc(100vw - 24px)); display: flex; flex-direction: column; gap: 7px; }
  h1 { margin: 0 0 6px; font-size: 14px; font-weight: 700; color: #58a6ff; }
  h2 { margin: 6px 0 4px; font-size: 12px; font-weight: 700; color: #a5d6ff; }
  .kv { display: flex; justify-content: space-between; gap: 8px; }
  .kv span:first-child { color: #8b949e; white-space: nowrap; }
  .kv span:last-child { font-family: ui-monospace, SFMono-Regular, Consolas, monospace; font-weight: 600; font-variant-numeric: tabular-nums; text-align: right; }
  .badge-ok { color: #3fb950; }
  .badge-warn { color: #f85149; }
  .badge-amber { color: #d29922; }
  label { display: flex; align-items: center; gap: 7px; margin: 4px 0; cursor: pointer; user-select: none; }
  .row { display: flex; align-items: center; gap: 6px; flex-wrap: nowrap; }
  .btn-row { display: flex; flex-wrap: wrap; gap: 5px; margin-top: 6px; }
  button, select, input[type=text] { background: #21262d; color: #e6edf3; border: 1px solid rgba(255,255,255,0.16); border-radius: 6px; padding: 4px 8px; font-size: 12px; }
  button, select { cursor: pointer; }
  button:hover { background: #30363d; }
  button.active { background: #1f6feb; border-color: #58a6ff; color: #fff; }
  button.step-btn { padding: 4px 7px; font-family: ui-monospace, SFMono-Regular, Consolas, monospace; font-variant-numeric: tabular-nums; }
  input[type=text] { width: 100%; margin-top: 5px; }
  input[type=text]::placeholder { color: #6e7681; }
  input[type=range] { flex: 1; accent-color: #58a6ff; min-width: 120px; }
  .hint { color: #8b949e; font-size: 11px; margin-top: 6px; }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 4px; }
  .sep { border: none; border-top: 1px solid rgba(255,255,255,0.1); margin: 8px 0; }
  #toast { position: fixed; bottom: 86px; left: 50%; transform: translateX(-50%); background: rgba(35, 134, 54, 0.94); color: #fff; padding: 6px 14px; border-radius: 999px; font-size: 12px; font-weight: 600; box-shadow: 0 6px 20px rgba(0,0,0,0.45); opacity: 0; pointer-events: none; transition: opacity 0.18s ease; z-index: 20; }
  #toast.show { opacity: 1; }
</style>
</head>
<body>
<canvas id="gl"></canvas>

<div id="hud" class="panel">
  <h1 id="courseTitle">Leap of Faith</h1>
  <div class="kv"><span>Platforms / Nodes</span><span id="statGraph">-</span></div>
  <div class="kv"><span>Jump Edges</span><span id="statJumps">-</span></div>
  <div class="kv"><span>Sim Result</span><span id="statOutcome">-</span></div>
  <hr class="sep">
  <div class="kv"><span>Time</span><span id="telTime">0.00s</span></div>
  <div class="kv"><span>Position</span><span id="telPos">-</span></div>
  <div class="kv"><span>Velocity</span><span id="telVel">-</span></div>
  <div class="kv"><span>SpdXZ</span><span id="telSpd">-</span></div>
  <div class="kv"><span>Jump State</span><span id="telState">-</span></div>
  <div class="kv"><span>Trophies</span><span id="telTrophies">0 / 0</span></div>
  <div class="kv"><span>Replans</span><span id="telReplans">0</span></div>
  <hr class="sep">
  <h2>Agent Report</h2>
  <div class="kv"><span>Leg</span><span id="telLeg">-</span></div>
  <div class="kv"><span>Nearest Seg</span><span id="telSeg">-</span></div>
  <div class="kv"><span>Pin</span><span id="telPin">없음 (Ctrl+클릭 / P)</span></div>
  <input id="noteInput" type="text" placeholder="메모 (선택: 왜 여기서 우회 등)">
  <div class="btn-row">
    <button id="btnCopy" title="현재 시점 진단 정보 복사 (C)">시점 복사 (C)</button>
    <button id="btnBookmark" title="현재 시점을 목록에 추가 (B)">+ 담기 (B)</button>
    <button id="btnPin" title="바닥 3D 핀 찍기 모드 토글 (P)">핀 찍기 (P)</button>
  </div>
  <div class="btn-row">
    <button id="btnCopyAll" style="display:none;">담은 목록 복사 (0)</button>
    <button id="btnClearBm" style="display:none;">목록 비우기</button>
    <button id="btnClearPin" style="display:none;">핀 해제</button>
  </div>
  <div class="hint">좌드래그: 회전 | 우/Shift드래그: 이동(추적 해제) | 휠: 줌 | Space: 재생/정지 | 방향키: +-0.1s (Shift +-1s) | ,/.: +-1프레임 | F: 추적 | O: 전체보기 | R: 초기화</div>
</div>

<div id="layers" class="panel">
  <h1>Layers</h1>
  <label><input type="checkbox" id="chkWalk" checked><span class="dot" style="background:#2ea8a0"></span>Walkable Surfaces</label>
  <label><input type="checkbox" id="chkWall" checked><span class="dot" style="background:#465264"></span>Walls &amp; Scenery</label>
  <label><input type="checkbox" id="chkGraph"><span class="dot" style="background:#38bdf8"></span>All Jump Graph</label>
  <label><input type="checkbox" id="chkPlan" checked><span class="dot" style="background:#f59e0b"></span>Executed Plan</label>
  <label id="lblInitPlan"><input type="checkbox" id="chkInitPlan"><span class="dot" style="background:#a78bfa"></span>Initial Plan</label>
  <label><input type="checkbox" id="chkUpdraft" checked><span class="dot" style="background:#39c5cf"></span>Updrafts / Launch Pads</label>
  <label><input type="checkbox" id="chkTrail" checked><span class="dot" style="background:#f43f5e"></span>Simulated Trail</label>
  <label><input type="checkbox" id="chkMarkers" checked><span class="dot" style="background:#eab308"></span>Markers &amp; Trophies</label>
  <label><input type="checkbox" id="chkHuman" checked><span class="dot" style="background:#22d3ee"></span>Human Overlay</label>
  <label><input type="checkbox" id="chkFollow" checked>Follow Player (F)</label>
  <div class="btn-row" style="margin-top:6px;">
    <button id="btnReset" style="flex:1;">Reset (R)</button>
    <button id="btnOverview" style="flex:1;">Overview (O)</button>
  </div>
</div>

<div id="playback" class="panel">
  <div class="row">
    <button id="btnPlay">Pause</button>
    <button id="btnStepM1" class="step-btn" title="-1.0s">-1s</button>
    <button id="btnStepM01" class="step-btn" title="-0.1s">-0.1s</button>
    <input type="range" id="scrubber" min="0" max="1" step="0.01" value="0" />
    <button id="btnStepP01" class="step-btn" title="+0.1s">+0.1s</button>
    <button id="btnStepP1" class="step-btn" title="+1.0s">+1s</button>
    <select id="legSel" title="구간 바로가기" style="max-width:190px;"></select>
    <select id="speedSel">
      <option value="0.25">0.25x</option>
      <option value="0.5">0.5x</option>
      <option value="1" selected>1.0x</option>
      <option value="2">2.0x</option>
      <option value="4">4.0x</option>
    </select>
  </div>
</div>

<div id="toast">복사됨!</div>

<script>
const SCENE = __SCENE_JSON_PAYLOAD__;

const STATE_NAMES = {0:"Grounded", 1:"Startup (0.066s)", 3:"Ascending", 4:"Falling", 5:"Landing (0.066s)"};

const canvas = document.getElementById('gl');
const gl = canvas.getContext('webgl', { antialias: true });
if (!gl) alert('WebGL unavailable');

const vsSrc = `
attribute vec3 aPos;
attribute vec3 aNorm;
uniform mat4 uMvp;
varying vec3 vNorm;
void main() {
  gl_Position = uMvp * vec4(aPos, 1.0);
  vNorm = aNorm;
}`;
const fsSrc = `
precision mediump float;
uniform vec4 uColor;
uniform float uLit;
varying vec3 vNorm;
void main() {
  vec3 l = normalize(vec3(0.45, 0.85, 0.35));
  float ndl = max(dot(normalize(vNorm), l), 0.0);
  float shade = mix(1.0, 0.38 + 0.62 * ndl, uLit);
  gl_FragColor = vec4(uColor.rgb * shade, uColor.a);
}`;

function compile(type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  return s;
}
const prog = gl.createProgram();
gl.attachShader(prog, compile(gl.VERTEX_SHADER, vsSrc));
gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, fsSrc));
gl.linkProgram(prog);
gl.useProgram(prog);

const locPos = gl.getAttribLocation(prog, 'aPos');
const locNorm = gl.getAttribLocation(prog, 'aNorm');
const locMvp = gl.getUniformLocation(prog, 'uMvp');
const locColor = gl.getUniformLocation(prog, 'uColor');
const locLit = gl.getUniformLocation(prog, 'uLit');

function makeBuf(arr, usage) {
  const b = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, b);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(arr), usage || gl.STATIC_DRAW);
  return b;
}

const walkPosBuf = makeBuf(SCENE.walkVerts);
const walkNormBuf = makeBuf(SCENE.walkNorms);
const walkCount = SCENE.walkVerts.length / 3;

const wallPosBuf = makeBuf(SCENE.wallVerts);
const wallNormBuf = makeBuf(SCENE.wallNorms);
const wallCount = SCENE.wallVerts.length / 3;

const graphLineBuf = makeBuf(SCENE.graphJumpLines);
const graphLineCount = SCENE.graphJumpLines.length / 3;

const planWalkBuf = makeBuf(SCENE.plannedWalkLines);
const planWalkCount = SCENE.plannedWalkLines.length / 3;

const planJumpBuf = makeBuf(SCENE.plannedJumpLines);
const planJumpCount = SCENE.plannedJumpLines.length / 3;

const planBoostLines = SCENE.plannedBoostLines || [];
const planBoostBuf = makeBuf(planBoostLines);
const planBoostCount = planBoostLines.length / 3;

const planUpdraftLines = SCENE.plannedUpdraftLines || [];
const planUpdraftBuf = makeBuf(planUpdraftLines);
const planUpdraftCount = planUpdraftLines.length / 3;

const initWalkLines = SCENE.initialWalkLines || [];
const initWalkBuf = makeBuf(initWalkLines);
const initWalkCount = initWalkLines.length / 3;

const initJumpLines = SCENE.initialJumpLines || [];
const initJumpBuf = makeBuf(initJumpLines);
const initJumpCount = initJumpLines.length / 3;

if (initWalkCount === 0 && initJumpCount === 0) {
  const lblInit = document.getElementById('lblInitPlan');
  if (lblInit) lblInit.style.display = 'none';
}

const pinLineBuf = gl.createBuffer();
gl.bindBuffer(gl.ARRAY_BUFFER, pinLineBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(6), gl.DYNAMIC_DRAW);

const simTrailArr = [];
for (let i = 0; i + 1 < SCENE.frames.length; i++) {
  const a = SCENE.frames[i], b = SCENE.frames[i+1];
  simTrailArr.push(a[1], a[2]+0.08, a[3], b[1], b[2]+0.08, b[3]);
}
const simTrailBuf = makeBuf(simTrailArr);
const simTrailCount = simTrailArr.length / 3;

const humanTrailArr = [];
for (let i = 0; i + 1 < SCENE.humanFrames.length; i++) {
  const a = SCENE.humanFrames[i], b = SCENE.humanFrames[i+1];
  humanTrailArr.push(a[1], a[2]+0.10, a[3], b[1], b[2]+0.10, b[3]);
}
const humanTrailBuf = makeBuf(humanTrailArr);
const humanTrailCount = humanTrailArr.length / 3;

// Unit cylinder mesh for dynamic markers, updraft discs, pin, and player capsule
function buildCylinderMesh(seg) {
  const v = [], n = [];
  for (let i = 0; i < seg; i++) {
    const a0 = (i / seg) * Math.PI * 2;
    const a1 = ((i + 1) / seg) * Math.PI * 2;
    const x0 = Math.cos(a0), z0 = Math.sin(a0);
    const x1 = Math.cos(a1), z1 = Math.sin(a1);
    v.push(x0,0,z0, x1,0,z1, x0,1,z0,  x0,1,z0, x1,0,z1, x1,1,z1);
    n.push(x0,0,z0, x1,0,z1, x0,0,z0,  x0,0,z0, x1,0,z1, x1,0,z1);
    v.push(0,1,0, x0,1,z0, x1,1,z1);
    n.push(0,1,0, 0,1,0, 0,1,0);
  }
  return { pos: makeBuf(v), norm: makeBuf(n), count: v.length / 3 };
}
const cylMesh = buildCylinderMesh(16);

// Matrix helpers (column-major)
function mul(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++)
    for (let r = 0; r < 4; r++)
      out[c*4+r] = a[r]*b[c*4] + a[4+r]*b[c*4+1] + a[8+r]*b[c*4+2] + a[12+r]*b[c*4+3];
  return out;
}
function perspective(fovY, aspect, near, far) {
  const f = 1 / Math.tan(fovY / 2), nf = 1 / (near - far);
  return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}
function lookAt(eye, target, up) {
  let zx = eye[0]-target[0], zy = eye[1]-target[1], zz = eye[2]-target[2];
  let zl = Math.hypot(zx,zy,zz) || 1; zx/=zl; zy/=zl; zz/=zl;
  let xx = up[1]*zz - up[2]*zy, xy = up[2]*zx - up[0]*zz, xz = up[0]*zy - up[1]*zx;
  let xl = Math.hypot(xx,xy,xz) || 1; xx/=xl; xy/=xl; xz/=xl;
  const yx = zy*xz - zz*xy, yy = zz*xx - zx*xz, yz = zx*xy - zy*xx;
  return new Float32Array([
    xx, yx, zx, 0,
    xy, yy, zy, 0,
    xz, yz, zz, 0,
    -(xx*eye[0]+xy*eye[1]+xz*eye[2]),
    -(yx*eye[0]+yy*eye[1]+yz*eye[2]),
    -(zx*eye[0]+zy*eye[1]+zz*eye[2]),
    1
  ]);
}
function modelMat(x, y, z, sx, sy, sz) {
  return new Float32Array([sx,0,0,0, 0,sy,0,0, 0,0,sz,0, x,y,z,1]);
}
function invertMat4(m) {
  const out = new Float32Array(16);
  const a00 = m[0], a01 = m[1], a02 = m[2], a03 = m[3];
  const a10 = m[4], a11 = m[5], a12 = m[6], a13 = m[7];
  const a20 = m[8], a21 = m[9], a22 = m[10], a23 = m[11];
  const a30 = m[12], a31 = m[13], a32 = m[14], a33 = m[15];

  const b00 = a00 * a11 - a01 * a10;
  const b01 = a00 * a12 - a02 * a10;
  const b02 = a00 * a13 - a03 * a10;
  const b03 = a01 * a12 - a02 * a11;
  const b04 = a01 * a13 - a03 * a11;
  const b05 = a02 * a13 - a03 * a12;
  const b06 = a20 * a31 - a21 * a30;
  const b07 = a20 * a32 - a22 * a30;
  const b08 = a20 * a33 - a23 * a30;
  const b09 = a21 * a32 - a22 * a31;
  const b10 = a21 * a33 - a23 * a31;
  const b11 = a22 * a33 - a23 * a32;

  let det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
  if (!det || Math.abs(det) < 1e-12) return null;
  det = 1.0 / det;

  out[0] = (a11 * b11 - a12 * b10 + a13 * b09) * det;
  out[1] = (a02 * b10 - a01 * b11 - a03 * b09) * det;
  out[2] = (a31 * b05 - a32 * b04 + a33 * b03) * det;
  out[3] = (a22 * b04 - a21 * b05 - a23 * b03) * det;
  out[4] = (a12 * b08 - a10 * b11 - a13 * b07) * det;
  out[5] = (a00 * b11 - a02 * b08 + a03 * b07) * det;
  out[6] = (a32 * b02 - a30 * b05 - a33 * b01) * det;
  out[7] = (a20 * b05 - a22 * b02 + a23 * b01) * det;
  out[8] = (a10 * b10 - a11 * b08 + a13 * b06) * det;
  out[9] = (a01 * b08 - a00 * b10 - a03 * b06) * det;
  out[10] = (a30 * b04 - a31 * b02 + a33 * b00) * det;
  out[11] = (a21 * b02 - a20 * b04 - a23 * b00) * det;
  out[12] = (a11 * b07 - a10 * b09 - a12 * b06) * det;
  out[13] = (a00 * b09 - a01 * b07 + a02 * b06) * det;
  out[14] = (a31 * b01 - a30 * b03 - a32 * b00) * det;
  out[15] = (a20 * b03 - a21 * b01 + a22 * b00) * det;
  return out;
}
function unproject(mInv, nx, ny, nz) {
  const x = mInv[0]*nx + mInv[4]*ny + mInv[8]*nz + mInv[12];
  const y = mInv[1]*nx + mInv[5]*ny + mInv[9]*nz + mInv[13];
  const z = mInv[2]*nx + mInv[6]*ny + mInv[10]*nz + mInv[14];
  const w = mInv[3]*nx + mInv[7]*ny + mInv[11]*nz + mInv[15];
  if (Math.abs(w) < 1e-8) return null;
  return [x / w, y / w, z / w];
}

// Camera state (Follow default ON when frames exist)
const hasFrames = SCENE.frames.length > 0;
let target = hasFrames
  ? [SCENE.frames[0][1], SCENE.frames[0][2] + 0.8, SCENE.frames[0][3]]
  : [...SCENE.meta.boundsCenter];
let dist = hasFrames ? 22 : SCENE.meta.boundsRadius * 1.25;
let yaw = 0.75, pitch = hasFrames ? 0.58 : 0.55;
let lastVp = null;

function setOverview() {
  chkFollow.checked = false;
  target = [...SCENE.meta.boundsCenter];
  dist = SCENE.meta.boundsRadius * 1.25;
  yaw = 0.75;
  pitch = 0.65;
}
function resetCamera() {
  if (chkFollow.checked && SCENE.frames.length > 0) {
    const cur = sampleFrames(SCENE.frames, simTime);
    if (cur) target = [cur[1], cur[2] + 0.8, cur[3]];
    dist = 22;
    yaw = 0.75;
    pitch = 0.58;
  } else {
    target = [...SCENE.meta.boundsCenter];
    dist = SCENE.meta.boundsRadius * 1.25;
    yaw = 0.75;
    pitch = 0.55;
  }
}

// UI references
const chkFollow = document.getElementById('chkFollow');
const scrubber = document.getElementById('scrubber');
const legSel = document.getElementById('legSel');
const noteInput = document.getElementById('noteInput');
const btnPin = document.getElementById('btnPin');
const btnClearPin = document.getElementById('btnClearPin');
const btnCopyAll = document.getElementById('btnCopyAll');
const btnClearBm = document.getElementById('btnClearBm');
const toastEl = document.getElementById('toast');

let toastTimer = null;
function showToast(msg) {
  toastEl.textContent = msg;
  toastEl.classList.add('show');
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => toastEl.classList.remove('show'), 1800);
}

function copyToClipboard(text) {
  const fallback = () => {
    const ta = document.createElement('textarea');
    ta.value = text;
    ta.style.position = 'fixed';
    ta.style.left = '-9999px';
    ta.style.top = '0';
    document.body.appendChild(ta);
    ta.focus();
    ta.select();
    let ok = false;
    try { ok = document.execCommand('copy'); } catch (_) { ok = false; }
    document.body.removeChild(ta);
    showToast(ok ? '복사됨!' : '복사 실패 (콘솔 확인)');
    if (!ok) console.log(text);
  };
  if (navigator.clipboard && typeof navigator.clipboard.writeText === 'function') {
    navigator.clipboard.writeText(text).then(() => showToast('복사됨!')).catch(fallback);
  } else {
    fallback();
  }
}

// Pin picking (Moller-Trumbore against walkable triangles)
let pinMode = false;
let pinPos = null;
const bookmarks = [];

function setPinMode(on) {
  pinMode = !!on;
  btnPin.classList.toggle('active', pinMode);
  canvas.classList.toggle('pin-mode', pinMode);
}
function clearPin() {
  pinPos = null;
  btnClearPin.style.display = 'none';
}
function pickWalkablePoint(clientX, clientY) {
  if (!lastVp || !SCENE.walkVerts || SCENE.walkVerts.length < 9) return null;
  const inv = invertMat4(lastVp);
  if (!inv) return null;
  const rect = canvas.getBoundingClientRect();
  if (rect.width <= 0 || rect.height <= 0) return null;
  const nx = ((clientX - rect.left) / rect.width) * 2 - 1;
  const ny = 1 - ((clientY - rect.top) / rect.height) * 2;
  const pNear = unproject(inv, nx, ny, -1);
  const pFar = unproject(inv, nx, ny, 1);
  if (!pNear || !pFar) return null;

  let dx = pFar[0] - pNear[0], dy = pFar[1] - pNear[1], dz = pFar[2] - pNear[2];
  const dl = Math.hypot(dx, dy, dz);
  if (dl < 1e-6) return null;
  dx /= dl; dy /= dl; dz /= dl;

  const ox = pNear[0], oy = pNear[1], oz = pNear[2];
  const wv = SCENE.walkVerts;
  let bestT = Infinity;
  const EPS = 1e-6;

  for (let i = 0; i + 8 < wv.length; i += 9) {
    const v0x = wv[i],   v0y = wv[i+1], v0z = wv[i+2];
    const e1x = wv[i+3] - v0x, e1y = wv[i+4] - v0y, e1z = wv[i+5] - v0z;
    const e2x = wv[i+6] - v0x, e2y = wv[i+7] - v0y, e2z = wv[i+8] - v0z;

    const hx = dy * e2z - dz * e2y;
    const hy = dz * e2x - dx * e2z;
    const hz = dx * e2y - dy * e2x;
    const a = e1x * hx + e1y * hy + e1z * hz;
    if (a > -EPS && a < EPS) continue;
    const f = 1.0 / a;
    const sx = ox - v0x, sy = oy - v0y, sz = oz - v0z;
    const u = f * (sx * hx + sy * hy + sz * hz);
    if (u < 0.0 || u > 1.0) continue;

    const qx = sy * e1z - sz * e1y;
    const qy = sz * e1x - sx * e1z;
    const qz = sx * e1y - sy * e1x;
    const v = f * (dx * qx + dy * qy + dz * qz);
    if (v < 0.0 || u + v > 1.0) continue;

    const t = f * (e2x * qx + e2y * qy + e2z * qz);
    if (t > 0.01 && t < bestT) bestT = t;
  }

  if (!Number.isFinite(bestT)) return null;
  return [ox + dx * bestT, oy + dy * bestT, oz + dz * bestT];
}

// Mouse controls
let dragMode = 0, lastX = 0, lastY = 0, downX = 0, downY = 0, dragMoved = 0;
canvas.addEventListener('contextmenu', e => e.preventDefault());
canvas.addEventListener('mousedown', e => {
  dragMode = (e.button === 2 || e.shiftKey) ? 2 : 1;
  lastX = downX = e.clientX;
  lastY = downY = e.clientY;
  dragMoved = 0;
});
window.addEventListener('mouseup', e => {
  const wasBtn0 = e.button === 0 && dragMode === 1;
  dragMode = 0;
  if (wasBtn0 && dragMoved < 4 && (pinMode || e.ctrlKey || e.altKey)) {
    const hit = pickWalkablePoint(e.clientX, e.clientY);
    if (hit) {
      pinPos = hit;
      btnClearPin.style.display = 'inline-block';
      showToast(`핀 설정: (${hit[0].toFixed(2)}, ${hit[1].toFixed(2)}, ${hit[2].toFixed(2)})`);
    } else {
      showToast('클릭 위치에 보행 바닥 없음');
    }
    if (pinMode) setPinMode(false);
  }
});
window.addEventListener('mousemove', e => {
  if (!dragMode) return;
  const dx = e.clientX - lastX, dy = e.clientY - lastY;
  lastX = e.clientX; lastY = e.clientY;
  dragMoved += Math.abs(dx) + Math.abs(dy);
  if (dragMode === 1) {
    yaw -= dx * 0.006;
    pitch = Math.max(-1.45, Math.min(1.45, pitch + dy * 0.006));
  } else {
    if (chkFollow.checked) chkFollow.checked = false;
    const scale = Math.max(0.014, dist * 0.0016);
    const rx = Math.cos(yaw), rz = -Math.sin(yaw);
    const fx = -Math.sin(yaw), fz = -Math.cos(yaw);
    target[0] -= (dx * rx - dy * fx) * scale;
    target[2] -= (dx * rz - dy * fz) * scale;
    target[1] += dy * scale * 0.5;
  }
});
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  const unit = e.deltaMode === 1 ? e.deltaY * 33 : (e.deltaMode === 2 ? e.deltaY * 300 : e.deltaY);
  const ticks = Math.max(-4, Math.min(4, unit / 100));
  const step = Math.max(2.2, dist * 0.16);
  dist = Math.max(1.5, Math.min(450, dist + ticks * step));
}, { passive: false });

chkFollow.addEventListener('change', () => {
  if (chkFollow.checked && dist > 60) dist = 26;
});

// Header stats
document.getElementById('chkGraph').checked = SCENE.meta.jumpEdges > 0 && SCENE.meta.jumpEdges <= 2000;
document.getElementById('courseTitle').textContent = `${SCENE.meta.name} (${SCENE.meta.variant})`;
document.getElementById('statGraph').textContent = `${SCENE.meta.platforms} plats / ${SCENE.meta.walkableNodes} nodes`;
document.getElementById('statJumps').textContent = `${SCENE.meta.jumpEdges}`;
const outEl = document.getElementById('statOutcome');
outEl.textContent = SCENE.meta.simReachedGoal
  ? `Goal (${SCENE.meta.simTrophies}/${SCENE.meta.totalTrophies} trophies)`
  : `${SCENE.meta.stopReason}`;
outEl.className = SCENE.meta.simReachedGoal ? 'badge-ok' : 'badge-warn';

const maxTime = SCENE.frames.length > 0 ? SCENE.frames[SCENE.frames.length - 1][0] : 1;
scrubber.max = String(Math.max(0.1, maxTime));
let simTime = 0, playing = true, speed = 1.0;

// Auto-detect trophy pickup timeline & populate leg jump dropdown
const legEvents = [];
if (SCENE.frames.length > 0) {
  legEvents.push({ label: 'Start', t: 0 });
  let prevMask = SCENE.frames[0][9] | 0;
  for (let i = 1; i < SCENE.frames.length; i++) {
    const mask = SCENE.frames[i][9] | 0;
    if (mask !== prevMask) {
      const added = mask & (~prevMask);
      for (const tr of SCENE.trophies) {
        if ((added & (1 << tr.index)) !== 0) {
          legEvents.push({ label: tr.label, t: SCENE.frames[i][0] });
        }
      }
      prevMask = mask;
    }
  }
  legEvents.push({ label: 'Goal', t: maxTime });
}
for (let i = 0; i < legEvents.length; i++) {
  const opt = document.createElement('option');
  opt.value = String(legEvents[i].t);
  opt.textContent = `${legEvents[i].label} (${legEvents[i].t.toFixed(2)}s)`;
  legSel.appendChild(opt);
}
legSel.onchange = () => {
  simTime = Math.max(0, Math.min(maxTime, parseFloat(legSel.value) || 0));
  scrubber.value = String(simTime);
  playing = false;
  document.getElementById('btnPlay').textContent = 'Play';
};

function pauseAndSeek(t) {
  simTime = Math.max(0, Math.min(maxTime, t));
  scrubber.value = String(simTime);
  playing = false;
  document.getElementById('btnPlay').textContent = 'Play';
}
function stepBySeconds(delta) {
  pauseAndSeek(simTime + delta);
}
function stepByFrames(deltaFrames) {
  if (SCENE.frames.length < 2) return;
  let lo = 0, hi = SCENE.frames.length - 1;
  while (lo + 1 < hi) {
    const mid = (lo + hi) >> 1;
    if (SCENE.frames[mid][0] <= simTime) lo = mid; else hi = mid;
  }
  const idx = Math.max(0, Math.min(SCENE.frames.length - 1, lo + deltaFrames));
  pauseAndSeek(SCENE.frames[idx][0]);
}

document.getElementById('btnPlay').onclick = () => {
  playing = !playing;
  document.getElementById('btnPlay').textContent = playing ? 'Pause' : 'Play';
};
document.getElementById('btnStepM1').onclick = () => stepBySeconds(-1.0);
document.getElementById('btnStepM01').onclick = () => stepBySeconds(-0.1);
document.getElementById('btnStepP01').onclick = () => stepBySeconds(0.1);
document.getElementById('btnStepP1').onclick = () => stepBySeconds(1.0);
document.getElementById('speedSel').onchange = e => speed = parseFloat(e.target.value);
scrubber.oninput = e => pauseAndSeek(parseFloat(e.target.value));
document.getElementById('btnReset').onclick = resetCamera;
document.getElementById('btnOverview').onclick = setOverview;
btnPin.onclick = () => setPinMode(!pinMode);
btnClearPin.onclick = clearPin;

function getCurrentLegText(t) {
  if (legEvents.length < 2) return '-';
  let idx = 0;
  for (let i = 0; i < legEvents.length - 1; i++) {
    if (t >= legEvents[i].t) idx = i;
  }
  const a = legEvents[idx];
  const b = legEvents[Math.min(legEvents.length - 1, idx + 1)];
  return `${a.label} -> ${b.label}`;
}

function pointToSegDistXZ(px, pz, ax, az, bx, bz) {
  const vx = bx - ax, vz = bz - az;
  const lenSq = vx * vx + vz * vz;
  if (lenSq < 1e-6) return Math.hypot(px - ax, pz - az);
  const u = Math.max(0, Math.min(1, ((px - ax) * vx + (pz - az) * vz) / lenSq));
  return Math.hypot(px - (ax + vx * u), pz - (az + vz * u));
}

function findNearestSegment(pos) {
  const segs = SCENE.segments || [];
  if (!segs.length) return null;
  let best = null, bestScore = Infinity;
  for (const s of segs) {
    const a = s.from, b = s.to;
    const dXZ = pointToSegDistXZ(pos[0], pos[2], a[0], a[2], b[0], b[2]);
    const midY = 0.5 * (a[1] + b[1]);
    const dY = Math.abs(pos[1] - midY);
    const score = dXZ + dY * 0.8;
    if (score < bestScore) {
      bestScore = score;
      best = { seg: s, dXZ, dY };
    }
  }
  return best;
}

function findNearestFrame(frames, pos) {
  if (!frames || !frames.length) return null;
  let best = frames[0], bestD = Infinity;
  for (let i = 0; i < frames.length; i++) {
    const f = frames[i];
    const dXZ = Math.hypot(f[1] - pos[0], f[3] - pos[2]);
    const d = dXZ + Math.abs(f[2] - pos[1]) * 1.5;
    if (d < bestD) { bestD = d; best = f; }
  }
  return { frame: best, dist: Math.hypot(best[1] - pos[0], best[2] - pos[1], best[3] - pos[2]) };
}

function findNearestPoi(pos) {
  let nearestTr = null, minTrD = Infinity;
  for (const tr of SCENE.trophies) {
    const d = Math.hypot(tr.pos[0] - pos[0], tr.pos[1] - pos[1], tr.pos[2] - pos[2]);
    if (d < minTrD) { minTrD = d; nearestTr = tr; }
  }
  let nearestUp = null, minUpD = Infinity;
  for (const u of (SCENE.updrafts || [])) {
    const d = Math.hypot(u.trigger[0] - pos[0], u.trigger[1] - pos[1], u.trigger[2] - pos[2]);
    if (d < minUpD) { minUpD = d; nearestUp = u; }
  }
  return {
    trophy: nearestTr ? { label: nearestTr.label, pos: nearestTr.pos, dist: minTrD } : null,
    updraft: nearestUp ? { label: nearestUp.label, trigger: nearestUp.trigger, dest: nearestUp.dest, dist: minUpD } : null
  };
}

function fmtPt(p) {
  return `(${p[0].toFixed(2)}, ${p[1].toFixed(2)}, ${p[2].toFixed(2)})`;
}

function buildReportText(cur) {
  if (!cur) return `${SCENE.meta.name} (${SCENE.meta.variant}) - no frame`;
  const pos = [cur[1], cur[2], cur[3]];
  const spdXZ = Math.hypot(cur[5], cur[7]);
  let pop = 0, m = cur[9] | 0; while (m) { pop += m & 1; m >>= 1; }
  const lines = [
    `[${SCENE.meta.name} ${SCENE.meta.variant}] t=${cur[0].toFixed(2)}s | Leg: ${getCurrentLegText(cur[0])} | Trophies: ${pop}/${SCENE.meta.totalTrophies}`,
    `AI Pos: ${fmtPt(pos)} | Vel: (${cur[5].toFixed(2)}, ${cur[6].toFixed(2)}, ${cur[7].toFixed(2)}) | SpdXZ=${spdXZ.toFixed(2)} y/s | State: ${STATE_NAMES[cur[8]] || cur[8]}`
  ];
  const ns = findNearestSegment(pos);
  if (ns) {
    const s = ns.seg;
    const spTxt = s.speed ? `/${s.speed}` : '';
    const lipTxt = s.lip ? ` lip=${fmtPt(s.lip)}` : '';
    const flags = `${s.roll ? ' roll' : ''}${s.stand ? ' stand' : ''}${s.align ? ' align' : ''}`;
    lines.push(`Plan Seg #${s.index}: ${s.kind}${spTxt} dXZ=${s.dXZ.toFixed(2)}y dY=${s.dY >= 0 ? '+' : ''}${s.dY.toFixed(2)}y est=${s.estSec.toFixed(2)}s plat=${s.fromPlat}->${s.toPlat}${flags} | dist=${ns.dXZ.toFixed(2)}y | from=${fmtPt(s.from)}${lipTxt} to=${fmtPt(s.to)}`);
  }
  const poi = findNearestPoi(pos);
  const poiParts = [];
  if (poi.trophy) poiParts.push(`Trophy=${poi.trophy.label} (${poi.trophy.dist.toFixed(2)}y)`);
  if (poi.updraft) poiParts.push(`Updraft=${poi.updraft.label} (${poi.updraft.dist.toFixed(2)}y)`);
  if (poiParts.length) lines.push(`Nearest POI: ${poiParts.join(' | ')}`);
  const hNear = findNearestFrame(SCENE.humanFrames, pos);
  if (hNear) {
    const hf = hNear.frame;
    const hSpd = Math.hypot(hf[5], hf[7]);
    lines.push(`Human Nearest: t=${hf[0].toFixed(2)}s pos=${fmtPt([hf[1], hf[2], hf[3]])} SpdXZ=${hSpd.toFixed(2)} y/s gap=${hNear.dist.toFixed(2)}y`);
  }
  if (pinPos) {
    const pdXZ = Math.hypot(pinPos[0] - pos[0], pinPos[2] - pos[2]);
    const pdY = pinPos[1] - pos[1];
    lines.push(`Pin: ${fmtPt(pinPos)} | from AI: dXZ=${pdXZ.toFixed(2)}y dY=${pdY >= 0 ? '+' : ''}${pdY.toFixed(2)}y`);
  }
  const note = noteInput.value.trim();
  if (note) lines.push(`Note: ${note}`);
  return lines.join('\n');
}

function refreshBookmarkButtons() {
  if (bookmarks.length > 0) {
    btnCopyAll.style.display = 'inline-block';
    btnClearBm.style.display = 'inline-block';
    btnCopyAll.textContent = `담은 목록 복사 (${bookmarks.length})`;
  } else {
    btnCopyAll.style.display = 'none';
    btnClearBm.style.display = 'none';
  }
}

document.getElementById('btnCopy').onclick = () => {
  copyToClipboard(buildReportText(sampleFrames(SCENE.frames, simTime)));
};
document.getElementById('btnBookmark').onclick = () => {
  const txt = buildReportText(sampleFrames(SCENE.frames, simTime));
  bookmarks.push(txt);
  refreshBookmarkButtons();
  showToast(`담김 (#${bookmarks.length})`);
};
btnCopyAll.onclick = () => {
  if (!bookmarks.length) return;
  copyToClipboard(bookmarks.map((b, i) => `### Spot #${i + 1}\n${b}`).join('\n\n'));
};
btnClearBm.onclick = () => {
  bookmarks.length = 0;
  refreshBookmarkButtons();
  showToast('담은 목록 비움');
};

window.addEventListener('keydown', e => {
  const tag = e.target && e.target.tagName ? e.target.tagName.toUpperCase() : '';
  if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;

  if (e.code === 'Space') { e.preventDefault(); document.getElementById('btnPlay').click(); }
  else if (e.code === 'KeyR') resetCamera();
  else if (e.code === 'KeyO') setOverview();
  else if (e.code === 'KeyF') { chkFollow.checked = !chkFollow.checked; if (chkFollow.checked && dist > 60) dist = 26; }
  else if (e.code === 'KeyC') document.getElementById('btnCopy').click();
  else if (e.code === 'KeyB') document.getElementById('btnBookmark').click();
  else if (e.code === 'KeyP') setPinMode(!pinMode);
  else if (e.code === 'Escape') { setPinMode(false); clearPin(); }
  else if (e.code === 'ArrowLeft') { e.preventDefault(); stepBySeconds(e.shiftKey ? -1.0 : -0.1); }
  else if (e.code === 'ArrowRight') { e.preventDefault(); stepBySeconds(e.shiftKey ? 1.0 : 0.1); }
  else if (e.code === 'Comma') { e.preventDefault(); stepByFrames(-1); }
  else if (e.code === 'Period') { e.preventDefault(); stepByFrames(1); }
});

function sampleFrames(frames, t) {
  if (!frames.length) return null;
  if (t <= frames[0][0]) return frames[0];
  if (t >= frames[frames.length-1][0]) return frames[frames.length-1];
  let lo = 0, hi = frames.length - 1;
  while (lo + 1 < hi) {
    const mid = (lo + hi) >> 1;
    if (frames[mid][0] <= t) lo = mid; else hi = mid;
  }
  const a = frames[lo], b = frames[hi];
  const u = (t - a[0]) / Math.max(1e-5, b[0] - a[0]);
  return [
    t,
    a[1]+(b[1]-a[1])*u, a[2]+(b[2]-a[2])*u, a[3]+(b[3]-a[3])*u,
    a[4],
    a[5]+(b[5]-a[5])*u, a[6]+(b[6]-a[6])*u, a[7]+(b[7]-a[7])*u,
    a[8], a[9]
  ];
}

function drawMesh(posBuf, normBuf, count, mvp, color, lit, mode) {
  if (count <= 0) return;
  gl.uniformMatrix4fv(locMvp, false, mvp);
  gl.uniform4fv(locColor, color);
  gl.uniform1f(locLit, lit);
  gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
  gl.enableVertexAttribArray(locPos);
  gl.vertexAttribPointer(locPos, 3, gl.FLOAT, false, 0, 0);
  if (normBuf) {
    gl.bindBuffer(gl.ARRAY_BUFFER, normBuf);
    gl.enableVertexAttribArray(locNorm);
    gl.vertexAttribPointer(locNorm, 3, gl.FLOAT, false, 0, 0);
  } else {
    gl.disableVertexAttribArray(locNorm);
    gl.vertexAttrib3f(locNorm, 0, 1, 0);
  }
  gl.drawArrays(mode, 0, count);
}

let lastTs = performance.now();
function render(now) {
  const dt = Math.min(0.05, (now - lastTs) * 0.001);
  lastTs = now;
  if (playing && SCENE.frames.length > 1) {
    simTime += dt * speed;
    if (simTime > maxTime) simTime = 0;
    scrubber.value = String(simTime);
  }

  const dpr = window.devicePixelRatio || 1;
  const cw = Math.round(canvas.clientWidth * dpr);
  const ch = Math.round(canvas.clientHeight * dpr);
  if (canvas.width !== cw || canvas.height !== ch) {
    canvas.width = cw;
    canvas.height = ch;
  }
  gl.viewport(0, 0, canvas.width, canvas.height);
  gl.enable(gl.DEPTH_TEST);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.clearColor(0.051, 0.067, 0.090, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

  const cur = sampleFrames(SCENE.frames, simTime);
  if (cur && chkFollow.checked) {
    target = [cur[1], cur[2] + 0.8, cur[3]];
  }

  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const sy = Math.sin(yaw), cy = Math.cos(yaw);
  const eye = [
    target[0] + dist * cp * sy,
    target[1] + dist * sp,
    target[2] + dist * cp * cy
  ];
  const proj = perspective(Math.PI / 4, canvas.width / Math.max(1, canvas.height), 0.2, 1000.0);
  const view = lookAt(eye, target, [0, 1, 0]);
  const vp = mul(proj, view);
  lastVp = vp;

  if (document.getElementById('chkWall').checked)
    drawMesh(wallPosBuf, wallNormBuf, wallCount, vp, [0.33, 0.39, 0.48, 0.78], 1.0, gl.TRIANGLES);
  if (document.getElementById('chkWalk').checked)
    drawMesh(walkPosBuf, walkNormBuf, walkCount, vp, [0.18, 0.68, 0.64, 1.0], 1.0, gl.TRIANGLES);

  if (document.getElementById('chkGraph').checked)
    drawMesh(graphLineBuf, null, graphLineCount, vp, [0.22, 0.74, 0.97, 0.35], 0.0, gl.LINES);

  if (document.getElementById('chkPlan').checked) {
    drawMesh(planWalkBuf, null, planWalkCount, vp, [0.24, 0.85, 0.45, 0.95], 0.0, gl.LINES);
    drawMesh(planJumpBuf, null, planJumpCount, vp, [0.98, 0.65, 0.12, 1.0], 0.0, gl.LINES);
    if (planBoostCount > 0)
      drawMesh(planBoostBuf, null, planBoostCount, vp, [0.25, 0.65, 1.0, 1.0], 0.0, gl.LINES);
  }
  const chkInitEl = document.getElementById('chkInitPlan');
  if (chkInitEl && chkInitEl.checked) {
    if (initWalkCount > 0)
      drawMesh(initWalkBuf, null, initWalkCount, vp, [0.62, 0.70, 0.82, 0.58], 0.0, gl.LINES);
    if (initJumpCount > 0)
      drawMesh(initJumpBuf, null, initJumpCount, vp, [0.66, 0.55, 0.98, 0.65], 0.0, gl.LINES);
  }
  if (document.getElementById('chkUpdraft').checked) {
    drawMesh(planUpdraftBuf, null, planUpdraftCount, vp, [0.224, 0.773, 0.812, 1.0], 0.0, gl.LINES);
    for (const u of (SCENE.updrafts || [])) {
      const r = Math.max(0.6, u.radius || 1.5);
      drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(u.trigger[0], u.trigger[1], u.trigger[2], r, 0.32, r)), [0.20, 0.82, 0.88, 0.45], 1.0, gl.TRIANGLES);
      drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(u.dest[0], u.dest[1], u.dest[2], 0.55, 0.25, 0.55)), [0.35, 0.95, 0.90, 0.45], 1.0, gl.TRIANGLES);
    }
  }
  if (document.getElementById('chkTrail').checked)
    drawMesh(simTrailBuf, null, simTrailCount, vp, [0.96, 0.25, 0.38, 0.9], 0.0, gl.LINES);
  if (document.getElementById('chkHuman').checked && humanTrailCount > 0)
    drawMesh(humanTrailBuf, null, humanTrailCount, vp, [0.13, 0.83, 0.93, 0.95], 0.0, gl.LINES);

  if (document.getElementById('chkMarkers').checked) {
    const s = SCENE.start;
    drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(s[0], s[1], s[2], 0.55, 0.6, 0.55)), [0.2, 0.9, 0.4, 0.75], 1.0, gl.TRIANGLES);
    const g = SCENE.goal;
    drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(g.pos[0], g.pos[1], g.pos[2], g.radius, 1.4, g.radius)), [0.92, 0.25, 0.85, 0.55], 1.0, gl.TRIANGLES);

    const mask = cur ? cur[9] : 0;
    for (const tr of SCENE.trophies) {
      const got = (mask & (1 << tr.index)) !== 0;
      const col = got ? [0.25, 0.85, 0.45, 0.35] : (tr.reachable ? [0.98, 0.80, 0.12, 0.85] : [0.95, 0.30, 0.25, 0.55]);
      drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(tr.pos[0], tr.pos[1]-0.2, tr.pos[2], tr.radius, 1.1, tr.radius)), col, 1.0, gl.TRIANGLES);
    }
    for (const sb of (SCENE.speedBoosts || [])) {
      drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(sb.pos[0], sb.pos[1], sb.pos[2], sb.radius, 0.35, sb.radius)), [0.20, 0.55, 1.0, 0.45], 1.0, gl.TRIANGLES);
    }
  }

  if (pinPos) {
    drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(pinPos[0], pinPos[1], pinPos[2], 0.24, 2.3, 0.24)), [0.18, 0.92, 0.42, 0.95], 1.0, gl.TRIANGLES);
    if (cur) {
      gl.bindBuffer(gl.ARRAY_BUFFER, pinLineBuf);
      gl.bufferSubData(gl.ARRAY_BUFFER, 0, new Float32Array([
        cur[1], cur[2] + 0.18, cur[3],
        pinPos[0], pinPos[1] + 0.18, pinPos[2]
      ]));
      drawMesh(pinLineBuf, null, 2, vp, [0.18, 0.96, 0.46, 0.98], 0.0, gl.LINES);
    }
  }

  if (cur) {
    drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(cur[1], cur[2], cur[3], 0.32, 1.70, 0.32)), [1.0, 0.32, 0.42, 0.95], 1.0, gl.TRIANGLES);
    const spdXZ = Math.hypot(cur[5], cur[7]);
    document.getElementById('telTime').textContent = `${cur[0].toFixed(2)}s`;
    document.getElementById('telPos').textContent = `(${cur[1].toFixed(2)}, ${cur[2].toFixed(2)}, ${cur[3].toFixed(2)})`;
    document.getElementById('telVel').textContent = `(${cur[5].toFixed(1)}, ${cur[6].toFixed(1)}, ${cur[7].toFixed(1)})`;
    const spdEl = document.getElementById('telSpd');
    spdEl.textContent = `${spdXZ.toFixed(2)} y/s`;
    if (cur[8] === 0 && spdXZ < 1.0) spdEl.className = 'badge-warn';
    else if (cur[8] === 0 && spdXZ < 4.5) spdEl.className = 'badge-amber';
    else if (spdXZ >= 6.8) spdEl.className = 'badge-ok';
    else spdEl.className = '';
    document.getElementById('telState').textContent = STATE_NAMES[cur[8]] || String(cur[8]);
    let pop = 0, m = cur[9]; while (m) { pop += m & 1; m >>= 1; }
    document.getElementById('telTrophies').textContent = `${pop} / ${SCENE.meta.totalTrophies}`;
    document.getElementById('telReplans').textContent = `${SCENE.meta.replans}`;
    document.getElementById('telLeg').textContent = getCurrentLegText(cur[0]);
    const ns = findNearestSegment([cur[1], cur[2], cur[3]]);
    document.getElementById('telSeg').textContent = ns
      ? `#${ns.seg.index} ${ns.seg.kind}${ns.seg.speed ? '/' + ns.seg.speed : ''} dXZ=${ns.seg.dXZ.toFixed(1)} dY=${ns.seg.dY >= 0 ? '+' : ''}${ns.seg.dY.toFixed(1)}`
      : '-';
    const pinEl = document.getElementById('telPin');
    if (pinPos) {
      const pdXZ = Math.hypot(pinPos[0] - cur[1], pinPos[2] - cur[3]);
      const pdY = pinPos[1] - cur[2];
      pinEl.textContent = `(${pinPos[0].toFixed(1)},${pinPos[1].toFixed(1)},${pinPos[2].toFixed(1)}) dXZ=${pdXZ.toFixed(1)} dY=${pdY >= 0 ? '+' : ''}${pdY.toFixed(1)}`;
    } else {
      pinEl.textContent = '없음 (Ctrl+클릭 / P)';
    }
  }

  const hCur = sampleFrames(SCENE.humanFrames, simTime);
  if (hCur && document.getElementById('chkHuman').checked) {
    drawMesh(cylMesh.pos, cylMesh.norm, cylMesh.count, mul(vp, modelMat(hCur[1], hCur[2], hCur[3], 0.28, 1.70, 0.28)), [0.13, 0.83, 0.93, 0.75], 1.0, gl.TRIANGLES);
  }

  requestAnimationFrame(render);
}
requestAnimationFrame(render);
</script>
</body>
</html>
""";
}
