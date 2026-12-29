using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Plugin.Services;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.Runtime;
using LeapOfFaith.Recorder.UI.Theme;

namespace LeapOfFaith.Recorder.UI;

/// <summary>
/// Real-time 3D world overlay drawn onto ImGui's background draw list via IGameGui.WorldToScreen.
/// Uses the same semantic palette as the plugin windows (LofTheme).
/// </summary>
public sealed class WorldOverlayRenderer
{
    private readonly Configuration _config;
    private readonly IGameGui _gameGui;
    private readonly IClientState _clientState;
    private readonly IObjectTable _objectTable;
    private readonly LivePrototypeCoordinator _coordinator;

    public WorldOverlayRenderer(
        Configuration config,
        IGameGui gameGui,
        IClientState clientState,
        IObjectTable objectTable,
        LivePrototypeCoordinator coordinator)
    {
        _config = config;
        _gameGui = gameGui;
        _clientState = clientState;
        _objectTable = objectTable;
        _coordinator = coordinator;
    }

    public void Draw()
    {
        if (!_config.EnableLiveGuide || !_config.Show3DOverlay)
            return;

        if (!LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(_clientState.TerritoryType))
            return;

        var lp = _objectTable.LocalPlayer;
        if (lp == null)
            return;

        var snapshot = _coordinator.LatestSnapshot;
        if (snapshot.Phase is not (LiveCoursePhase.WaitingForTrophies or LiveCoursePhase.Active or LiveCoursePhase.InLaunchFlight))
            return;

        var drawList = ImGui.GetBackgroundDrawList();
        var viewport = ImGui.GetMainViewport();
        Vector2 vpPos = viewport.Pos;
        Vector2 vpSize = viewport.Size;
        Vector3 playerPos = lp.Position;
        float maxDistSq = _config.OverlayMaxDrawDistance * _config.OverlayMaxDrawDistance;

        if (snapshot.CurrentRoute != null && snapshot.CurrentRoute.Segments.Count > 0)
            DrawRoute(drawList, snapshot, playerPos, maxDistSq, vpPos, vpSize);

        if (_config.ShowManeuverCues && snapshot.NextManeuver != null)
            DrawNextManeuverCue(drawList, snapshot.NextManeuver, vpPos, vpSize);

        if (_config.ShowTrophyLabels)
            DrawTrophiesAndGoal(drawList, snapshot, playerPos, vpPos, vpSize);

        // The compact HUD already shows these; only draw screen banners when the HUD is hidden.
        if (_config.ShowCompactHud)
            return;

        float topBannerY = vpPos.Y + 52f;
        if (!_config.EnableDynamicSpeedRouting && snapshot.SpeedWarning != MovementSpeedWarningKind.None)
        {
            string warnText = snapshot.SpeedWarning == MovementSpeedWarningKind.SprintActive
                ? Loc.T("hud.warn_sprint")
                : Loc.T("hud.warn_nojog");
            DrawCard(drawList, new Vector2(vpPos.X + (vpSize.X * 0.5f), topBannerY), warnText, LofTheme.Warning);
            topBannerY += 32f;
        }

        if (_coordinator.AutoPilotMode != AutoPilotMode.Off)
        {
            var ap = _coordinator.LatestAutoPilotOutput;
            string modeTag = _coordinator.AutoPilotMode == AutoPilotMode.StepSingleManeuver ? Loc.T("hud.step") : Loc.T("hud.auto");
            string banner = Loc.Tf("overlay.ap_banner", modeTag, LofUiText.SubStateLabel(ap.SubState));
            DrawCard(drawList, new Vector2(vpPos.X + (vpSize.X * 0.5f), topBannerY), banner, LofTheme.Success);
        }
    }

    private void DrawRoute(
        ImDrawListPtr drawList,
        LiveCourseStateSnapshot snapshot,
        Vector3 playerPos,
        float maxDistSq,
        Vector2 vpPos,
        Vector2 vpSize)
    {
        var route = snapshot.CurrentRoute!;
        int activeLegEnd = route.Segments.Count - 1;
        for (int i = 0; i < snapshot.CurrentLegSpans.Count; i++)
        {
            var span = snapshot.CurrentLegSpans[i];
            if (snapshot.CurrentSegmentIndex >= span.StartSegmentIndex &&
                snapshot.CurrentSegmentIndex < span.StartSegmentIndex + span.SegmentCount)
            {
                activeLegEnd = span.StartSegmentIndex + span.SegmentCount - 1;
                break;
            }
        }

        float baseThickness = Math.Clamp(_config.OverlayLineThickness, 1.0f, 8.0f);

        for (int s = snapshot.CurrentSegmentIndex; s < route.Segments.Count; s++)
        {
            bool isActiveLeg = s <= activeLegEnd;
            if (!isActiveLeg && !_config.ShowAllRemainingLegs)
                break;

            var seg = route.Segments[s];
            var pts = TrajectoryArcSampler.SampleSegmentPolyline(seg, 14);
            if (pts.Count < 2)
                continue;

            int startIdx = (s == snapshot.CurrentSegmentIndex && seg.Kind == RouteSegmentKind.Walk)
                ? Math.Clamp(snapshot.CurrentWaypointIndex > 0 ? snapshot.CurrentWaypointIndex - 1 : 0, 0, pts.Count - 1)
                : 0;

            bool isCurrent = s == snapshot.CurrentSegmentIndex;
            float alpha = isActiveLeg ? 0.95f : 0.45f;
            float thickness = isActiveLeg ? baseThickness : MathF.Max(1.5f, baseThickness * 0.65f);
            Vector4 baseCol = LofTheme.SegmentColor(seg.Kind);

            for (int i = startIdx; i + 1 < pts.Count; i++)
            {
                Vector3 a = pts[i];
                Vector3 b = pts[i + 1];
                if (Vector3.DistanceSquared(playerPos, a) > maxDistSq &&
                    Vector3.DistanceSquared(playerPos, b) > maxDistSq)
                {
                    continue;
                }

                bool isSteepUphillWalk = seg.Kind == RouteSegmentKind.Walk &&
                    b.Y - a.Y > 0.35f &&
                    new Vector2(b.X - a.X, b.Z - a.Z).Length() < 1.0f;
                Vector4 col = isSteepUphillWalk ? LofTheme.RouteSteep : baseCol;
                float t = isSteepUphillWalk ? thickness + 1.0f : thickness;

                // Soft glow under the current segment so the immediate path reads first.
                if (isCurrent)
                    DrawWorldSegment(drawList, a, b, LofTheme.U32(col with { W = 0.16f }), t + 6f, vpPos, vpSize);

                DrawWorldSegment(drawList, a, b, LofTheme.U32(col with { W = alpha }), t, vpPos, vpSize);
            }
        }
    }

    private void DrawNextManeuverCue(
        ImDrawListPtr drawList,
        NextManeuverCue cue,
        Vector2 vpPos,
        Vector2 vpSize)
    {
        bool readyToJump = cue.DistanceToTakeoffXZ <= 0.55f && MathF.Abs(cue.HeadingErrorRad) <= 0.26f;
        Vector4 edgeCol = LofTheme.EdgeColor(cue.EdgeKind);

        uint runwayColor = LofTheme.U32(LofTheme.RouteWalk with { W = 0.85f });
        Vector4 takeoffVec = readyToJump ? LofTheme.Success : edgeCol;
        uint takeoffColor = LofTheme.U32(takeoffVec with { W = 0.98f });

        if (Vector3.Distance(cue.RunwayStart, cue.TakeoffPoint) > 0.10f)
        {
            DrawWorldCircle(drawList, cue.RunwayStart, 0.30f, runwayColor, 18, 2.0f, vpPos, vpSize);
            DrawWorldSegment(drawList, cue.RunwayStart, cue.TakeoffPoint, runwayColor, 2.5f, vpPos, vpSize);
        }

        Vector3 dir = new(MathF.Sin(cue.HeadingRad), 0f, MathF.Cos(cue.HeadingRad));
        Vector3 perp = new(-dir.Z, 0f, dir.X);
        Vector3 lip = cue.LipOrigin != default ? cue.LipOrigin : cue.TakeoffPoint;
        float halfLat = Math.Clamp(cue.SafeLateralHalfWidth > 0.05f ? cue.SafeLateralHalfWidth : 0.35f, 0.20f, 0.75f);

        bool hasSpeedWindow = cue.MaxLiftoffSpeed > 0.1f;
        bool inSpeedWindow = hasSpeedWindow &&
                             cue.CurrentPlayerSpeedXZ >= cue.MinLiftoffSpeed - 0.15f &&
                             cue.CurrentPlayerSpeedXZ <= cue.MaxLiftoffSpeed + 0.15f;
        bool overSpeed = hasSpeedWindow && cue.CurrentPlayerSpeedXZ > cue.MaxLiftoffSpeed + 0.25f;
        Vector4 corridorVec = (hasSpeedWindow ? inSpeedWindow : readyToJump)
            ? LofTheme.Success
            : (overSpeed ? LofTheme.Danger : LofTheme.Warning);

        // Takeoff window: filled translucent quad + crisp outline.
        Vector3 cBack = cue.TakeoffPoint - (dir * 0.12f);
        Vector3 cFront = lip + (dir * 0.08f);
        Vector3 q0 = cBack - (perp * halfLat);
        Vector3 q1 = cBack + (perp * halfLat);
        Vector3 q2 = cFront + (perp * halfLat);
        Vector3 q3 = cFront - (perp * halfLat);
        if (TryProjectPoint(q0, out var s0, out bool i0, vpPos, vpSize) &&
            TryProjectPoint(q1, out var s1, out bool i1, vpPos, vpSize) &&
            TryProjectPoint(q2, out var s2, out bool i2, vpPos, vpSize) &&
            TryProjectPoint(q3, out var s3, out bool i3, vpPos, vpSize) &&
            (i0 || i1 || i2 || i3))
        {
            drawList.AddQuadFilled(s0, s1, s2, s3, LofTheme.U32(corridorVec with { W = 0.22f }));
            drawList.AddQuad(s0, s1, s2, s3, LofTheme.U32(corridorVec with { W = 0.92f }), 2.0f);
        }

        DrawWorldCircle(drawList, cue.TakeoffPoint, 0.42f, takeoffColor, 22, 2.6f, vpPos, vpSize);
        Vector3 arrowTip = cue.TakeoffPoint + (dir * 1.35f);
        DrawWorldSegment(drawList, cue.TakeoffPoint, arrowTip, takeoffColor, 3.0f, vpPos, vpSize);
        Vector3 headL = arrowTip - (dir * 0.35f) + (perp * 0.22f);
        Vector3 headR = arrowTip - (dir * 0.35f) - (perp * 0.22f);
        DrawWorldSegment(drawList, arrowTip, headL, takeoffColor, 3.0f, vpPos, vpSize);
        DrawWorldSegment(drawList, arrowTip, headR, takeoffColor, 3.0f, vpPos, vpSize);

        // Landing: solid ring + dashed tolerance ring.
        uint landing = LofTheme.U32(LofTheme.Success with { W = 0.92f });
        uint landingSoft = LofTheme.U32(LofTheme.Success with { W = 0.5f });
        DrawWorldCircle(drawList, cue.LandingPoint, 0.45f, landing, 24, 2.5f, vpPos, vpSize);
        DrawWorldCircle(drawList, cue.LandingPoint, 0.85f, landingSoft, 28, 1.4f, vpPos, vpSize, dashed: true);

        Vector3 badgeWorld = cue.TakeoffPoint + new Vector3(0f, 1.15f, 0f);
        if (TryProjectPoint(badgeWorld, out Vector2 badgeScreen, out bool inView, vpPos, vpSize) && inView)
        {
            float degErr = cue.HeadingErrorRad * (180f / MathF.PI);
            string stand = cue.StandDuringStartup ? $" | {Loc.T("course.stand_start")}" : string.Empty;
            string text = $"{LofUiText.EdgeLabel(cue.EdgeKind)} | {LofUiText.SpeedLabel(cue.RequiredSpeed)}{stand} | {cue.DistanceToTakeoffXZ:F1}y | {degErr:+0;-0;0}deg";
            Vector2 cardMax = DrawCard(drawList, badgeScreen, text, takeoffVec);

            if (hasSpeedWindow)
            {
                const float barW = 120f;
                const float barH = 6f;
                const float maxGaugeSpd = 8.0f;
                Vector2 barMin = new(badgeScreen.X - (barW * 0.5f), cardMax.Y + 7f);
                Vector2 barMax = new(barMin.X + barW, barMin.Y + barH);
                drawList.AddRectFilled(barMin - new Vector2(5f, 4f), barMax + new Vector2(5f, 4f), LofTheme.U32(LofTheme.OverlayCard), 7f);
                drawList.AddRectFilled(barMin, barMax, LofTheme.U32(LofTheme.Input), barH * 0.5f);

                float winX0 = barMin.X + (Math.Clamp(cue.MinLiftoffSpeed / maxGaugeSpd, 0f, 1f) * barW);
                float winX1 = barMin.X + (Math.Clamp(cue.MaxLiftoffSpeed / maxGaugeSpd, 0f, 1f) * barW);
                drawList.AddRectFilled(new Vector2(winX0, barMin.Y), new Vector2(MathF.Max(winX0 + 2f, winX1), barMax.Y), LofTheme.U32(LofTheme.Success with { W = 0.75f }), barH * 0.5f);

                float curX = barMin.X + (Math.Clamp(cue.CurrentPlayerSpeedXZ / maxGaugeSpd, 0f, 1f) * barW);
                Vector4 tick = inSpeedWindow ? LofTheme.TextStrong : (overSpeed ? LofTheme.Danger : LofTheme.Warning);
                drawList.AddRectFilled(new Vector2(curX - 1f, barMin.Y - 3f), new Vector2(curX + 1f, barMax.Y + 3f), LofTheme.U32(tick), 1f);
            }
        }
    }

    private void DrawTrophiesAndGoal(
        ImDrawListPtr drawList,
        LiveCourseStateSnapshot snapshot,
        Vector3 playerPos,
        Vector2 vpPos,
        Vector2 vpSize)
    {
        for (int i = 0; i < snapshot.TrackedTrophies.Count; i++)
        {
            var t = snapshot.TrackedTrophies[i];
            if (t.Collected)
                continue;

            Vector4 tint = LofTheme.TierColor(t.BaseId);
            Vector3 labelWorld = t.Position + new Vector3(0f, 1.1f, 0f);
            if (TryProjectPoint(labelWorld, out Vector2 screenPos, out bool inView, vpPos, vpSize) && inView)
            {
                float dist = Vector3.Distance(playerPos, t.Position);
                string orderStr = t.PlannedVisitOrder > 0 ? $"#{t.PlannedVisitOrder} " : string.Empty;
                string label = $"{orderStr}{LofUiText.TierLabel(t.BaseId)} {dist:F1}y";
                drawList.AddCircleFilled(screenPos + new Vector2(0f, 12f), 7f, LofTheme.U32(tint with { W = 0.28f }), 16);
                drawList.AddCircleFilled(screenPos + new Vector2(0f, 12f), 4.5f, LofTheme.U32(tint), 16);
                DrawCard(drawList, screenPos, label, tint);
            }
        }

        if (snapshot.GoalPosition != Vector3.Zero)
        {
            Vector4 goal = LofTheme.Sky;
            DrawWorldCircle(drawList, snapshot.GoalPosition, 1.4f, LofTheme.U32(goal with { W = 0.95f }), 32, 2.5f, vpPos, vpSize);
            DrawWorldCircle(drawList, snapshot.GoalPosition, 1.9f, LofTheme.U32(goal with { W = 0.45f }), 36, 1.4f, vpPos, vpSize, dashed: true);
            if (TryProjectPoint(snapshot.GoalPosition + new Vector3(0f, 1.6f, 0f), out Vector2 gScreen, out bool inView, vpPos, vpSize) && inView)
            {
                float dist = Vector3.Distance(playerPos, snapshot.GoalPosition);
                string goalLabel = snapshot.GoalCreditReceived
                    ? Loc.Tf("overlay.goal_exit", dist)
                    : Loc.Tf("overlay.goal", dist);
                DrawCard(drawList, gScreen, goalLabel, goal);
            }
        }
    }

    private void DrawWorldSegment(
        ImDrawListPtr drawList,
        Vector3 worldA,
        Vector3 worldB,
        uint color,
        float thickness,
        Vector2 vpPos,
        Vector2 vpSize)
    {
        if (!_gameGui.WorldToScreen(worldA, out Vector2 scrA, out bool inA))
            return;
        if (!_gameGui.WorldToScreen(worldB, out Vector2 scrB, out bool inB))
            return;
        if (!inA && !inB)
            return;
        if (!IsScreenCoordSafe(scrA, vpPos, vpSize) || !IsScreenCoordSafe(scrB, vpPos, vpSize))
            return;

        drawList.AddLine(scrA, scrB, color, thickness);
    }

    private void DrawWorldCircle(
        ImDrawListPtr drawList,
        Vector3 center,
        float radius,
        uint color,
        int segments,
        float thickness,
        Vector2 vpPos,
        Vector2 vpSize,
        bool dashed = false)
    {
        Vector3 prev = center + new Vector3(radius, 0.04f, 0f);
        for (int i = 1; i <= segments; i++)
        {
            float angle = i * (MathF.Tau / segments);
            Vector3 next = center + new Vector3(MathF.Cos(angle) * radius, 0.04f, MathF.Sin(angle) * radius);
            if (!dashed || (i & 1) == 0)
                DrawWorldSegment(drawList, prev, next, color, thickness, vpPos, vpSize);
            prev = next;
        }
    }

    private bool TryProjectPoint(Vector3 worldPos, out Vector2 screenPos, out bool inView, Vector2 vpPos, Vector2 vpSize)
    {
        if (!_gameGui.WorldToScreen(worldPos, out screenPos, out inView))
            return false;
        return IsScreenCoordSafe(screenPos, vpPos, vpSize);
    }

    private static bool IsScreenCoordSafe(Vector2 p, Vector2 vpPos, Vector2 vpSize)
    {
        if (!float.IsFinite(p.X) || !float.IsFinite(p.Y))
            return false;

        const float margin = 2000f;
        return p.X >= vpPos.X - margin &&
               p.X <= vpPos.X + vpSize.X + margin &&
               p.Y >= vpPos.Y - margin &&
               p.Y <= vpPos.Y + vpSize.Y + margin;
    }

    /// <summary>Rounded translucent card with a colored status dot; anchored bottom-center. Returns card max corner.</summary>
    private static Vector2 DrawCard(ImDrawListPtr drawList, Vector2 anchor, string text, Vector4 accent)
    {
        Vector2 textSize = ImGui.CalcTextSize(text);
        Vector2 pad = new(9f, 4.5f);
        float dotR = 3.5f;
        float dotGap = 7f;
        float w = textSize.X + (pad.X * 2f) + (dotR * 2f) + dotGap;
        float h = textSize.Y + (pad.Y * 2f);
        Vector2 boxMin = new(anchor.X - (w * 0.5f), anchor.Y - h);
        Vector2 boxMax = new(anchor.X + (w * 0.5f), anchor.Y);
        float r = 7f;

        drawList.AddRectFilled(boxMin + new Vector2(0f, 2f), boxMax + new Vector2(0f, 2f), LofTheme.U32(new Vector4(0f, 0f, 0f, 0.25f)), r);
        drawList.AddRectFilled(boxMin, boxMax, LofTheme.U32(LofTheme.OverlayCard), r);
        drawList.AddRect(boxMin, boxMax, LofTheme.U32(accent with { W = 0.7f }), r);
        Vector2 dotC = new(boxMin.X + pad.X + dotR, boxMin.Y + (h * 0.5f));
        drawList.AddCircleFilled(dotC, dotR, LofTheme.U32(accent), 12);
        drawList.AddText(new Vector2(dotC.X + dotR + dotGap, boxMin.Y + pad.Y), LofTheme.U32(LofTheme.OverlayText), text);
        return boxMax;
    }
}
