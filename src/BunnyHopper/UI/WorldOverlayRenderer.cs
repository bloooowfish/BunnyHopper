using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Plugin.Services;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

/// <summary>
/// Real-time 3D world overlay drawn onto ImGui's background draw list via IGameGui.WorldToScreen.
/// Uses the same semantic palette as the plugin windows (LofTheme).
/// </summary>
public sealed class WorldOverlayRenderer
{
    private const uint Halo = 0x8C000000;
    private const int ArcSamples = 14;
    private const int MaxPlacedCards = 32;

    // Neutral slate/white takeoff box color (#E2E8F0).
    private static readonly Vector4 TakeoffNeutral = new(0xE2 / 255f, 0xE8 / 255f, 0xF0 / 255f, 1f);

    private static readonly string IconArrowLeft = FontAwesomeIcon.ArrowLeft.ToIconString();
    private static readonly string IconArrowRight = FontAwesomeIcon.ArrowRight.ToIconString();
    private static readonly string IconCheck = FontAwesomeIcon.Check.ToIconString();
    private static readonly string IconCaretUp = FontAwesomeIcon.CaretUp.ToIconString();
    private static readonly string IconCaretDown = FontAwesomeIcon.CaretDown.ToIconString();

    private readonly Configuration _config;
    private readonly IGameGui _gameGui;
    private readonly IClientState _clientState;
    private readonly IObjectTable _objectTable;
    private readonly LivePrototypeCoordinator _coordinator;
    private readonly GameHudLayoutTracker _hudLayout;

    // Route polyline cache (invalidated only when route instance or replan count changes).
    private PlannedRoute? _cachedRoute;
    private int _cachedReplanCount = -1;
    private Vector3[][] _segPts = [];

    // Reusable projection scratch buffers (single WorldToScreen per vertex).
    private Vector2[] _scr = new Vector2[32];
    private bool[] _ok = new bool[32];
    private bool[] _in = new bool[32];

    private Vector2[] _circleScr = new Vector2[40];
    private bool[] _circleOk = new bool[40];
    private bool[] _circleIn = new bool[40];

    // Per-frame card placement state.
    private readonly Vector4[] _placed = new Vector4[MaxPlacedCards];
    private int _placedCount;
    private bool _hasPlayerScreenBox;
    private Vector4 _playerScreenBox;
    private bool _preferCueRight = true;

    public WorldOverlayRenderer(
        Configuration config,
        IGameGui gameGui,
        IClientState clientState,
        IObjectTable objectTable,
        LivePrototypeCoordinator coordinator,
        GameHudLayoutTracker hudLayout)
    {
        _config = config;
        _gameGui = gameGui;
        _clientState = clientState;
        _objectTable = objectTable;
        _coordinator = coordinator;
        _hudLayout = hudLayout;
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
        float maxDist = MathF.Max(30f, _config.OverlayMaxDrawDistance);
        float maxDistSq = maxDist * maxDist;

        _hudLayout.Update(vpPos, vpSize);
        _placedCount = 0;
        UpdatePlayerScreenBox(playerPos, vpPos, vpSize);

        float marginX = LofTheme.Px(12f);
        float marginY = LofTheme.Px(12f);
        Vector2 safeMin = new(vpPos.X + marginX, vpPos.Y + marginY);
        Vector2 safeMax = new(
            vpPos.X + vpSize.X - marginX,
            MathF.Max(safeMin.Y + LofTheme.Px(40f), _hudLayout.GetHotbarTopY(vpPos, vpSize) - marginY));

        // Top banners (only when compact HUD is hidden); register in _placed first so world cards avoid them.
        if (!_config.ShowCompactHud)
            DrawTopBanners(drawList, snapshot, vpPos, vpSize);

        if (snapshot.CurrentRoute != null && snapshot.CurrentRoute.Segments.Count > 0)
            DrawRoute(drawList, snapshot, playerPos, maxDist, maxDistSq, vpPos, vpSize);

        if (_config.ShowManeuverCues && snapshot.NextManeuver != null)
            DrawNextManeuverCue(drawList, snapshot, snapshot.NextManeuver, vpPos, vpSize, safeMin, safeMax);

        if (_config.ShowTrophyLabels)
            DrawTrophiesAndGoal(drawList, snapshot, playerPos, vpPos, vpSize, safeMin, safeMax);
    }

    private void DrawTopBanners(
        ImDrawListPtr drawList,
        LiveCourseStateSnapshot snapshot,
        Vector2 vpPos,
        Vector2 vpSize)
    {
        float topBannerY = vpPos.Y + LofTheme.Px(52f);
        float centerX = vpPos.X + (vpSize.X * 0.5f);

        if (!_config.EnableDynamicSpeedRouting && snapshot.SpeedWarning != MovementSpeedWarningKind.None)
        {
            string warnText = snapshot.SpeedWarning == MovementSpeedWarningKind.SprintActive
                ? Loc.T("hud.warn_sprint")
                : Loc.T("hud.warn_nojog");
            Vector4 rect = DrawCard(drawList, new Vector2(centerX, topBannerY), warnText, LofTheme.Warning);
            RecordPlaced(rect);
            topBannerY += LofTheme.Px(32f);
        }

        if (_coordinator.AutoPilotMode != AutoPilotMode.Off)
        {
            var ap = _coordinator.LatestAutoPilotOutput;
            string modeTag = _coordinator.AutoPilotMode == AutoPilotMode.StepSingleManeuver
                ? Loc.T("hud.state_step")
                : Loc.T("hud.state_auto");
            string bannerKey = _config.PauseAutoMoveOnManualInput
                ? "overlay.ap_banner"
                : "overlay.ap_banner_nowasd";
            string banner = Loc.Tf(bannerKey, modeTag, LofUiText.SubStateLabel(ap.SubState));
            Vector4 rect = DrawCard(drawList, new Vector2(centerX, topBannerY), banner, LofTheme.Success);
            RecordPlaced(rect);
        }
    }

    private void UpdatePlayerScreenBox(Vector3 playerPos, Vector2 vpPos, Vector2 vpSize)
    {
        _hasPlayerScreenBox = false;
        Vector3 headWorld = playerPos + new Vector3(0f, 2.0f, 0f);
        bool okFeet = TryProjectPoint(playerPos, out Vector2 scrFeet, out bool inFeet, vpPos, vpSize);
        bool okHead = TryProjectPoint(headWorld, out Vector2 scrHead, out bool inHead, vpPos, vpSize);
        if (!okFeet || !okHead || (!inFeet && !inHead))
            return;

        float expand = LofTheme.Px(18f);
        float minX = MathF.Min(scrFeet.X, scrHead.X) - expand;
        float maxX = MathF.Max(scrFeet.X, scrHead.X) + expand;
        float minY = MathF.Min(scrFeet.Y, scrHead.Y) - expand;
        float maxY = MathF.Max(scrFeet.Y, scrHead.Y) + expand;
        _playerScreenBox = new Vector4(minX, minY, maxX, maxY);
        _hasPlayerScreenBox = true;
    }

    private void EnsureRouteCache(PlannedRoute route, int replanCount)
    {
        if (ReferenceEquals(route, _cachedRoute) && replanCount == _cachedReplanCount)
            return;

        int segCount = route.Segments.Count;
        var cache = new Vector3[segCount][];
        for (int s = 0; s < segCount; s++)
        {
            var sampled = TrajectoryArcSampler.SampleSegmentPolyline(route.Segments[s], ArcSamples);
            var arr = new Vector3[sampled.Count];
            for (int i = 0; i < sampled.Count; i++)
                arr[i] = sampled[i];
            cache[s] = arr;
        }

        _segPts = cache;
        _cachedRoute = route;
        _cachedReplanCount = replanCount;
    }

    private void EnsureScratchCapacity(int count)
    {
        if (_scr.Length >= count)
            return;

        int newCap = _scr.Length;
        while (newCap < count)
            newCap *= 2;
        _scr = new Vector2[newCap];
        _ok = new bool[newCap];
        _in = new bool[newCap];
    }

    private void EnsureCircleCapacity(int count)
    {
        if (_circleScr.Length >= count)
            return;

        int newCap = _circleScr.Length;
        while (newCap < count)
            newCap *= 2;
        _circleScr = new Vector2[newCap];
        _circleOk = new bool[newCap];
        _circleIn = new bool[newCap];
    }

    private static int ResolveActiveLegEndSegment(LiveCourseStateSnapshot snapshot, PlannedRoute route)
    {
        int lastIdx = route.Segments.Count - 1;
        int cur = Math.Clamp(snapshot.CurrentSegmentIndex, 0, lastIdx);

        if (snapshot.CurrentLegSpans.Count > 0)
        {
            for (int i = 0; i < snapshot.CurrentLegSpans.Count; i++)
            {
                var span = snapshot.CurrentLegSpans[i];
                if (cur >= span.StartSegmentIndex && cur < span.StartSegmentIndex + span.SegmentCount)
                    return Math.Clamp(span.StartSegmentIndex + span.SegmentCount - 1, cur, lastIdx);
            }
        }

        // Zero-Bake fallback: stop at the next maneuver or uncollected trophy boundary (capped at cur + 12).
        int limit = Math.Min(lastIdx, cur + 12);
        var trophies = snapshot.TrackedTrophies;
        for (int s = cur; s <= limit; s++)
        {
            var seg = route.Segments[s];
            if (s > cur && seg.Kind != RouteSegmentKind.Walk)
                return s;

            Vector3 endPt = seg.Waypoints.Count > 0
                ? seg.Waypoints[seg.Waypoints.Count - 1]
                : (seg.Maneuver != null ? seg.Maneuver.LandingPoint : Vector3.Zero);

            if (endPt != Vector3.Zero && trophies.Count > 0)
            {
                for (int t = 0; t < trophies.Count; t++)
                {
                    var tr = trophies[t];
                    if (tr.Collected)
                        continue;
                    float dx = endPt.X - tr.Position.X;
                    float dz = endPt.Z - tr.Position.Z;
                    float dy = endPt.Y - tr.Position.Y;
                    if ((dx * dx) + (dz * dz) <= 1.8f * 1.8f && MathF.Abs(dy) <= 1.6f)
                        return s;
                }
            }
        }

        return limit;
    }

    private void DrawRoute(
        ImDrawListPtr drawList,
        LiveCourseStateSnapshot snapshot,
        Vector3 playerPos,
        float maxDist,
        float maxDistSq,
        Vector2 vpPos,
        Vector2 vpSize)
    {
        var route = snapshot.CurrentRoute!;
        EnsureRouteCache(route, snapshot.ReplanCount);

        int activeLegEnd = ResolveActiveLegEndSegment(snapshot, route);
        float baseCfgThickness = LofTheme.Px(Math.Clamp(_config.OverlayLineThickness, 1.0f, 8.0f));
        float haloPad = LofTheme.Px(2.5f);
        float dashOn = LofTheme.Px(6f);
        float dashOff = LofTheme.Px(5f);

        int curSeg = Math.Clamp(snapshot.CurrentSegmentIndex, 0, route.Segments.Count - 1);
        for (int s = curSeg; s < route.Segments.Count; s++)
        {
            bool isActiveLeg = s <= activeLegEnd;
            if (!isActiveLeg && !_config.ShowAllRemainingLegs)
                break;

            var pts = _segPts[s];
            if (pts.Length < 2)
                continue;

            var seg = route.Segments[s];
            int startIdx = (s == snapshot.CurrentSegmentIndex && seg.Kind == RouteSegmentKind.Walk)
                ? Math.Clamp(snapshot.CurrentWaypointIndex > 0 ? snapshot.CurrentWaypointIndex - 1 : 0, 0, pts.Length - 1)
                : 0;

            int projCount = pts.Length - startIdx;
            if (projCount < 2)
                continue;

            EnsureScratchCapacity(projCount);
            for (int i = 0; i < projCount; i++)
            {
                bool projOk = _gameGui.WorldToScreen(pts[startIdx + i], out Vector2 scr, out bool inView);
                _ok[i] = projOk && IsScreenCoordSafe(scr, vpPos, vpSize);
                _in[i] = inView;
                _scr[i] = scr;
            }

            float baseAlpha = isActiveLeg ? 0.95f : 0.45f;
            float baseT = isActiveLeg ? baseCfgThickness : MathF.Max(LofTheme.Px(1.5f), baseCfgThickness * 0.65f);
            Vector4 baseCol = LofTheme.SegmentColor(seg.Kind);
            bool isWalk = seg.Kind == RouteSegmentKind.Walk;

            for (int i = 0; i + 1 < projCount; i++)
            {
                if (!_ok[i] || !_ok[i + 1] || (!_in[i] && !_in[i + 1]))
                    continue;

                Vector3 a = pts[startIdx + i];
                Vector3 b = pts[startIdx + i + 1];
                float distSqA = Vector3.DistanceSquared(playerPos, a);
                float distSqB = Vector3.DistanceSquared(playerPos, b);
                if (distSqA > maxDistSq && distSqB > maxDistSq)
                    continue;

                float distSq = MathF.Min(distSqA, distSqB);
                float dist = MathF.Sqrt(distSq);
                float fade = 1f - SmoothStep(28f, maxDist, dist);
                float fadeClamped = Math.Clamp(fade, 0.14f, 1f);
                float alpha = baseAlpha * fadeClamped;
                float t = baseT * Math.Clamp(12f / MathF.Max(4f, dist), 0.6f, 1.3f);

                Vector2 sA = _scr[i];
                Vector2 sB = _scr[i + 1];

                // 2-pass dark halo under colored line for contrast against bright skies/platforms.
                uint haloCol = ScaleAlpha(Halo, isActiveLeg ? fadeClamped : fadeClamped * 0.60f);
                drawList.AddLine(sA, sB, haloCol, t + haloPad);
                drawList.AddLine(sA, sB, LofTheme.U32(baseCol with { W = alpha }), t);

                if (isWalk && b.Y - a.Y > 0.35f)
                {
                    float hdx = b.X - a.X;
                    float hdz = b.Z - a.Z;
                    if ((hdx * hdx) + (hdz * hdz) < 1.0f)
                    {
                        uint tickCol = LofTheme.U32(LofTheme.Goal with { W = Math.Clamp(alpha * 0.95f, 0.2f, 1f) });
                        DrawDashedLine(drawList, sA, sB, tickCol, MathF.Max(LofTheme.Px(1.5f), t * 0.72f), dashOn, dashOff);
                    }
                }
            }
        }
    }

    private void DrawNextManeuverCue(
        ImDrawListPtr drawList,
        LiveCourseStateSnapshot snapshot,
        NextManeuverCue cue,
        Vector2 vpPos,
        Vector2 vpSize,
        Vector2 safeMin,
        Vector2 safeMax)
    {
        bool readyToJump = cue.DistanceToTakeoffXZ <= 0.55f && MathF.Abs(cue.HeadingErrorRad) <= 0.26f;
        JumpEdge? edge = LofUiText.GetManeuverEdge(snapshot, cue);
        PrecisionWindowKind precisionKind = LofUiText.ClassifyPrecisionWindow(cue, edge);
        bool isPrecision = precisionKind != PrecisionWindowKind.None;

        uint runwayColor = LofTheme.U32(LofTheme.RouteWalk with { W = 0.85f });
        Vector4 takeoffFillVec = readyToJump ? LofTheme.Success : TakeoffNeutral;
        Vector4 takeoffOutlineVec = isPrecision ? LofTheme.Amber : (readyToJump ? LofTheme.Success : TakeoffNeutral);
        uint takeoffRingColor = LofTheme.U32(takeoffOutlineVec with { W = 0.96f });

        float lineThickThin = LofTheme.Px(1.4f);
        float lineThickMed = LofTheme.Px(2.0f);
        float lineThickBold = LofTheme.Px(2.6f);
        float lineThickArrow = LofTheme.Px(3.0f);

        if (Vector3.Distance(cue.RunwayStart, cue.TakeoffPoint) > 0.10f)
        {
            DrawWorldCircle(drawList, cue.RunwayStart, 0.30f, runwayColor, 18, lineThickMed, vpPos, vpSize);
            DrawWorldSegment(drawList, cue.RunwayStart, cue.TakeoffPoint, runwayColor, LofTheme.Px(2.5f), vpPos, vpSize);
        }

        Vector3 dir = new(MathF.Sin(cue.HeadingRad), 0f, MathF.Cos(cue.HeadingRad));
        Vector3 perp = new(-dir.Z, 0f, dir.X);
        Vector3 lip = cue.LipOrigin != default ? cue.LipOrigin : cue.TakeoffPoint;
        float halfLat = Math.Clamp(cue.SafeLateralHalfWidth > 0.05f ? cue.SafeLateralHalfWidth : 0.35f, 0.20f, 0.75f);

        // Takeoff window: neutral slate/white normally, Success when ready, Amber outline on precision windows.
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
            drawList.AddQuadFilled(s0, s1, s2, s3, LofTheme.U32(takeoffFillVec with { W = readyToJump ? 0.24f : 0.14f }));
            drawList.AddQuad(s0, s1, s2, s3, LofTheme.U32(takeoffOutlineVec with { W = isPrecision ? 0.96f : 0.86f }), lineThickMed);
        }

        DrawWorldCircle(drawList, cue.TakeoffPoint, 0.42f, takeoffRingColor, 22, lineThickBold, vpPos, vpSize);
        Vector3 arrowTip = cue.TakeoffPoint + (dir * 1.35f);
        DrawWorldSegment(drawList, cue.TakeoffPoint, arrowTip, takeoffRingColor, lineThickArrow, vpPos, vpSize);
        Vector3 headL = arrowTip - (dir * 0.35f) + (perp * 0.22f);
        Vector3 headR = arrowTip - (dir * 0.35f) - (perp * 0.22f);
        DrawWorldSegment(drawList, arrowTip, headL, takeoffRingColor, lineThickArrow, vpPos, vpSize);
        DrawWorldSegment(drawList, arrowTip, headR, takeoffRingColor, lineThickArrow, vpPos, vpSize);

        // Landing: solid ring + dashed tolerance ring.
        uint landing = LofTheme.U32(LofTheme.Success with { W = 0.92f });
        uint landingSoft = LofTheme.U32(LofTheme.Success with { W = 0.50f });
        DrawWorldCircle(drawList, cue.LandingPoint, 0.45f, landing, 24, LofTheme.Px(2.5f), vpPos, vpSize);
        DrawWorldCircle(drawList, cue.LandingPoint, 0.85f, landingSoft, 28, lineThickThin, vpPos, vpSize, dashed: true);

        Vector3 badgeWorld = cue.TakeoffPoint + new Vector3(0f, 1.15f, 0f);
        bool projOk = _gameGui.WorldToScreen(badgeWorld, out Vector2 badgeScreen, out bool inView);
        bool onScreen = projOk && inView &&
                        IsScreenCoordSafe(badgeScreen, vpPos, vpSize) &&
                        badgeScreen.X >= vpPos.X && badgeScreen.X <= vpPos.X + vpSize.X &&
                        badgeScreen.Y >= vpPos.Y && badgeScreen.Y <= vpPos.Y + vpSize.Y;

        if (onScreen)
        {
            DrawCueCard(drawList, badgeScreen, snapshot, cue, takeoffOutlineVec, safeMin, safeMax);
        }
        else if (projOk)
        {
            DrawOffScreenTakeoffChip(drawList, badgeScreen, inView, snapshot, cue, takeoffOutlineVec, vpPos, vpSize, safeMin, safeMax);
        }
    }

    private void DrawCueCard(
        ImDrawListPtr drawList,
        Vector2 anchor,
        LiveCourseStateSnapshot snapshot,
        NextManeuverCue cue,
        Vector4 accent,
        Vector2 safeMin,
        Vector2 safeMax)
    {
        float degErr = cue.HeadingErrorRad * (180f / MathF.PI);
        float absDeg = MathF.Abs(degErr);
        FontAwesomeIcon headingIconEnum = LofUiText.HeadingDirectionIcon(degErr);
        string headingIcon = HeadingIconString(headingIconEnum);
        Vector4 headingCol = headingIconEnum == FontAwesomeIcon.Check ? LofTheme.Success : LofTheme.TextStrong;

        bool hasSpeedWindow = cue.MaxLiftoffSpeed > 0.1f;
        bool inSpeedWindow = hasSpeedWindow &&
                             cue.CurrentPlayerSpeedXZ >= cue.MinLiftoffSpeed - 0.15f &&
                             cue.CurrentPlayerSpeedXZ <= cue.MaxLiftoffSpeed + 0.15f;
        bool underSpeed = hasSpeedWindow && cue.CurrentPlayerSpeedXZ < cue.MinLiftoffSpeed - 0.15f;
        bool overSpeed = hasSpeedWindow && cue.CurrentPlayerSpeedXZ > cue.MaxLiftoffSpeed + 0.15f;
        bool showSpeedCaret = underSpeed || overSpeed;
        string speedCaretIcon = overSpeed ? IconCaretDown : IconCaretUp;

        string mainText;
        if (_config.ShowCompactHud)
        {
            mainText = $"{LofUiText.ManeuverLabel(snapshot, cue)} {cue.DistanceToTakeoffXZ:F1}{Loc.T("unit.dist")}";
        }
        else
        {
            string stand = cue.StandDuringStartup ? $" | {Loc.T("course.stand_start")}" : string.Empty;
            mainText = $"{LofUiText.ManeuverLabel(snapshot, cue)} | {LofUiText.SpeedLabel(cue.RequiredSpeed)}{stand} | {cue.DistanceToTakeoffXZ:F1}{Loc.T("unit.dist")}";
        }

        string degText = $"{absDeg:F0}\u00B0";
        Vector2 pad = LofTheme.Px(9f, 4.5f);
        float dotR = LofTheme.Px(3.5f);
        float dotGap = LofTheme.Px(7f);
        float segGap = LofTheme.Px(8f);
        float iconGap = LofTheme.Px(4f);

        Vector2 mainSize = ImGui.CalcTextSize(mainText);
        Vector2 degSize = ImGui.CalcTextSize(degText);

        ImGui.PushFont(UiBuilder.IconFont);
        Vector2 headIconSize = ImGui.CalcTextSize(headingIcon);
        Vector2 caretSize = showSpeedCaret ? ImGui.CalcTextSize(speedCaretIcon) : Vector2.Zero;
        ImGui.PopFont();

        float contentW = (dotR * 2f) + dotGap + mainSize.X + segGap + headIconSize.X + iconGap + degSize.X;
        if (showSpeedCaret)
            contentW += segGap + caretSize.X;

        float cardW = contentW + (pad.X * 2f);
        float textMaxH = MathF.Max(MathF.Max(mainSize.Y, degSize.Y), MathF.Max(headIconSize.Y, caretSize.Y));
        float cardH = textMaxH + (pad.Y * 2f);

        float barW = LofTheme.Px(120f);
        float barH = LofTheme.Px(6f);
        float barPadX = LofTheme.Px(5f);
        float barPadY = LofTheme.Px(4f);
        float barGap = LofTheme.Px(5f);
        float barBoxH = hasSpeedWindow ? (barGap + barH + (barPadY * 2f)) : 0f;
        float totalW = hasSpeedWindow ? MathF.Max(cardW, barW + (barPadX * 2f)) : cardW;
        float totalH = cardH + barBoxH;

        Vector4 placed = PlaceCard(anchor, new Vector2(totalW, totalH), safeMin, safeMax, out bool displaced);
        if (displaced)
            DrawCardLeaderLine(drawList, placed, anchor, LofTheme.U32(accent with { W = 0.65f }));

        float cardMinX = placed.X + ((totalW - cardW) * 0.5f);
        Vector2 boxMin = new(cardMinX, placed.Y);
        Vector2 boxMax = new(cardMinX + cardW, placed.Y + cardH);
        float r = LofTheme.Px(LofTheme.RadiusMd);

        drawList.AddRectFilled(boxMin + new Vector2(0f, LofTheme.Px(2f)), boxMax + new Vector2(0f, LofTheme.Px(2f)), LofTheme.U32(new Vector4(0f, 0f, 0f, 0.28f)), r);
        drawList.AddRectFilled(boxMin, boxMax, LofTheme.U32(LofTheme.OverlayCard), r);
        drawList.AddRect(boxMin, boxMax, LofTheme.U32(accent with { W = 0.78f }), r);

        float centerY = boxMin.Y + (cardH * 0.5f);
        float x = boxMin.X + pad.X;
        drawList.AddCircleFilled(new Vector2(x + dotR, centerY), dotR, LofTheme.U32(accent), 12);
        x += (dotR * 2f) + dotGap;

        uint textCol = LofTheme.U32(LofTheme.OverlayText);
        drawList.AddText(new Vector2(x, centerY - (mainSize.Y * 0.5f)), textCol, mainText);
        x += mainSize.X + segGap;

        ImGui.PushFont(UiBuilder.IconFont);
        drawList.AddText(new Vector2(x, centerY - (headIconSize.Y * 0.5f)), LofTheme.U32(headingCol), headingIcon);
        ImGui.PopFont();
        x += headIconSize.X + iconGap;

        drawList.AddText(new Vector2(x, centerY - (degSize.Y * 0.5f)), textCol, degText);
        x += degSize.X;

        if (showSpeedCaret)
        {
            x += segGap;
            ImGui.PushFont(UiBuilder.IconFont);
            // Never use Danger/red for overspeed; always Amber for outside speed window.
            drawList.AddText(new Vector2(x, centerY - (caretSize.Y * 0.5f)), LofTheme.U32(LofTheme.Amber), speedCaretIcon);
            ImGui.PopFont();
        }

        if (hasSpeedWindow)
        {
            const float maxGaugeSpd = 8.0f;
            float barCenterX = placed.X + (totalW * 0.5f);
            Vector2 barMin = new(barCenterX - (barW * 0.5f), boxMax.Y + barGap + barPadY);
            Vector2 barMax = new(barMin.X + barW, barMin.Y + barH);
            float barR = LofTheme.Px(LofTheme.RadiusSm);

            drawList.AddRectFilled(
                barMin - new Vector2(barPadX, barPadY),
                barMax + new Vector2(barPadX, barPadY),
                LofTheme.U32(LofTheme.OverlayCard),
                r);
            drawList.AddRectFilled(barMin, barMax, LofTheme.U32(LofTheme.Input), barR);

            float winX0 = barMin.X + (Math.Clamp(cue.MinLiftoffSpeed / maxGaugeSpd, 0f, 1f) * barW);
            float winX1 = barMin.X + (Math.Clamp(cue.MaxLiftoffSpeed / maxGaugeSpd, 0f, 1f) * barW);
            drawList.AddRectFilled(
                new Vector2(winX0, barMin.Y),
                new Vector2(MathF.Max(winX0 + LofTheme.Px(2f), winX1), barMax.Y),
                LofTheme.U32(LofTheme.Success with { W = 0.78f }),
                barR);

            float curX = barMin.X + (Math.Clamp(cue.CurrentPlayerSpeedXZ / maxGaugeSpd, 0f, 1f) * barW);
            // Never red (Danger) for overspeed; Amber when outside speed window, white when inside.
            Vector4 tickCol = inSpeedWindow ? LofTheme.TextStrong : LofTheme.Amber;
            float tickHalfW = LofTheme.Px(1.2f);
            float tickExtY = LofTheme.Px(3f);
            drawList.AddRectFilled(
                new Vector2(curX - tickHalfW, barMin.Y - tickExtY),
                new Vector2(curX + tickHalfW, barMax.Y + tickExtY),
                LofTheme.U32(tickCol),
                LofTheme.Px(1f));
        }
    }

    private void DrawOffScreenTakeoffChip(
        ImDrawListPtr drawList,
        Vector2 projectedPos,
        bool inView,
        LiveCourseStateSnapshot snapshot,
        NextManeuverCue cue,
        Vector4 accent,
        Vector2 vpPos,
        Vector2 vpSize,
        Vector2 safeMin,
        Vector2 safeMax)
    {
        Vector2 vpCenter = vpPos + (vpSize * 0.5f);
        Vector2 dir2 = projectedPos - vpCenter;
        if (!inView)
            dir2 = -dir2;
        if (!float.IsFinite(dir2.X) || !float.IsFinite(dir2.Y) || dir2.LengthSquared() < 1e-3f)
            dir2 = new Vector2(0f, 1f);
        dir2 = Vector2.Normalize(dir2);

        string label = $"{LofUiText.ManeuverLabel(snapshot, cue)} {cue.DistanceToTakeoffXZ:F1}{Loc.T("unit.dist")}";
        Vector2 textSize = ImGui.CalcTextSize(label);
        Vector2 pad = LofTheme.Px(8f, 4.5f);
        float arrowSize = LofTheme.Px(6f);
        float arrowGap = LofTheme.Px(7f);
        float chipW = (pad.X * 2f) + (arrowSize * 2f) + arrowGap + textSize.X;
        float chipH = MathF.Max(textSize.Y, arrowSize * 2f) + (pad.Y * 2f);

        float edgePad = LofTheme.Px(8f);
        float minCx = safeMin.X + (chipW * 0.5f) + edgePad;
        float maxCx = MathF.Max(minCx, safeMax.X - (chipW * 0.5f) - edgePad);
        float minCy = safeMin.Y + (chipH * 0.5f) + edgePad;
        float maxCy = MathF.Max(minCy, safeMax.Y - (chipH * 0.5f) - edgePad);

        float tX = MathF.Abs(dir2.X) > 1e-4f
            ? (dir2.X > 0f ? (maxCx - vpCenter.X) / dir2.X : (minCx - vpCenter.X) / dir2.X)
            : float.MaxValue;
        float tY = MathF.Abs(dir2.Y) > 1e-4f
            ? (dir2.Y > 0f ? (maxCy - vpCenter.Y) / dir2.Y : (minCy - vpCenter.Y) / dir2.Y)
            : float.MaxValue;
        float t = MathF.Max(0f, MathF.Min(tX, tY));

        Vector2 chipCenter = new(
            Math.Clamp(vpCenter.X + (dir2.X * t), minCx, maxCx),
            Math.Clamp(vpCenter.Y + (dir2.Y * t), minCy, maxCy));
        Vector2 boxMin = new(chipCenter.X - (chipW * 0.5f), chipCenter.Y - (chipH * 0.5f));
        Vector2 boxMax = new(boxMin.X + chipW, boxMin.Y + chipH);
        float r = LofTheme.Px(LofTheme.RadiusMd);

        drawList.AddRectFilled(boxMin + new Vector2(0f, LofTheme.Px(2f)), boxMax + new Vector2(0f, LofTheme.Px(2f)), LofTheme.U32(new Vector4(0f, 0f, 0f, 0.28f)), r);
        drawList.AddRectFilled(boxMin, boxMax, LofTheme.U32(LofTheme.OverlayCard), r);
        drawList.AddRect(boxMin, boxMax, LofTheme.U32(accent with { W = 0.85f }), r);

        Vector2 arrowC = new(boxMin.X + pad.X + arrowSize, chipCenter.Y);
        Vector2 perp2 = new(-dir2.Y, dir2.X);
        Vector2 tip = arrowC + (dir2 * arrowSize);
        Vector2 left = arrowC - (dir2 * (arrowSize * 0.7f)) + (perp2 * (arrowSize * 0.72f));
        Vector2 right = arrowC - (dir2 * (arrowSize * 0.7f)) - (perp2 * (arrowSize * 0.72f));
        drawList.AddTriangleFilled(tip, left, right, LofTheme.U32(accent));

        drawList.AddText(new Vector2(boxMin.X + pad.X + (arrowSize * 2f) + arrowGap, chipCenter.Y - (textSize.Y * 0.5f)), LofTheme.U32(LofTheme.OverlayText), label);
        RecordPlaced(new Vector4(boxMin.X, boxMin.Y, boxMax.X, boxMax.Y));
    }

    private void DrawTrophiesAndGoal(
        ImDrawListPtr drawList,
        LiveCourseStateSnapshot snapshot,
        Vector3 playerPos,
        Vector2 vpPos,
        Vector2 vpSize,
        Vector2 safeMin,
        Vector2 safeMax)
    {
        float markerOffY = LofTheme.Px(10f);
        float haloR = LofTheme.Px(7f);
        float coreR = LofTheme.Px(4.5f);

        for (int i = 0; i < snapshot.TrackedTrophies.Count; i++)
        {
            var t = snapshot.TrackedTrophies[i];
            if (t.Collected)
                continue;

            Vector3 labelWorld = t.Position + new Vector3(0f, 1.1f, 0f);
            if (!TryProjectPoint(labelWorld, out Vector2 screenPos, out bool inView, vpPos, vpSize) || !inView)
                continue;

            Vector4 tint = LofTheme.TierColor(t.BaseId);
            TrophyTierKind tier = LofUiText.TrophyTier(t.BaseId);
            float dist = Vector3.Distance(playerPos, t.Position);
            string orderStr = t.PlannedVisitOrder > 0 ? $"#{t.PlannedVisitOrder} " : string.Empty;
            string label = $"{orderStr}{LofUiText.TierLabel(t.BaseId)} {dist:F1}{Loc.T("unit.dist")}";

            Vector2 markerPos = screenPos + new Vector2(0f, markerOffY);
            LofWidgets.DrawTrophyShape(drawList, markerPos, haloR, tier, LofTheme.U32(tint with { W = 0.25f }), filled: true);
            LofWidgets.DrawTrophyShape(drawList, markerPos, coreR, tier, LofTheme.U32(tint), filled: true);

            DrawTrophyCard(drawList, screenPos, label, tint, tier, safeMin, safeMax);
        }

        if (snapshot.GoalPosition != Vector3.Zero)
        {
            Vector4 goal = LofTheme.Goal;
            DrawWorldCircle(drawList, snapshot.GoalPosition, 1.4f, LofTheme.U32(goal with { W = 0.95f }), 32, LofTheme.Px(2.5f), vpPos, vpSize);
            DrawWorldCircle(drawList, snapshot.GoalPosition, 1.9f, LofTheme.U32(goal with { W = 0.48f }), 36, LofTheme.Px(1.4f), vpPos, vpSize, dashed: true);

            if (TryProjectPoint(snapshot.GoalPosition + new Vector3(0f, 1.6f, 0f), out Vector2 gScreen, out bool inView, vpPos, vpSize) && inView)
            {
                float dist = Vector3.Distance(playerPos, snapshot.GoalPosition);
                string goalLabel = snapshot.GoalCreditReceived
                    ? Loc.Tf("overlay.goal_exit", dist)
                    : Loc.Tf("overlay.goal", dist);
                Vector2 gSize = MeasureCard(goalLabel);
                Vector4 placed = PlaceCard(gScreen, gSize, safeMin, safeMax, out bool displaced);
                if (displaced)
                    DrawCardLeaderLine(drawList, placed, gScreen, LofTheme.U32(goal with { W = 0.6f }));
                DrawCardAt(drawList, new Vector2(placed.X, placed.Y), gSize, goalLabel, goal);
            }
        }
    }

    private Vector4 PlaceCard(Vector2 anchor, Vector2 size, Vector2 safeMin, Vector2 safeMax, out bool displaced)
    {
        float gap = LofTheme.Px(6f);
        float minX = anchor.X - (size.X * 0.5f);
        float minY = anchor.Y - size.Y;
        Vector4 rect = ClampToSafe(minX, minY, size, safeMin, safeMax);

        // Push left or right (whichever side has more room) if overlapping player screen box.
        if (_hasPlayerScreenBox && RectsOverlap(rect, _playerScreenBox))
        {
            float leftRoom = _playerScreenBox.X - safeMin.X;
            float rightRoom = safeMax.X - _playerScreenBox.Z;
            float hyster = LofTheme.Px(24f);
            if (_preferCueRight)
            {
                if (leftRoom > rightRoom + hyster)
                    _preferCueRight = false;
            }
            else if (rightRoom > leftRoom + hyster)
            {
                _preferCueRight = true;
            }
            bool tryRight = _preferCueRight;

            float pushedX = tryRight
                ? _playerScreenBox.Z + gap
                : _playerScreenBox.X - size.X - gap;

            if ((tryRight && pushedX + size.X <= safeMax.X) || (!tryRight && pushedX >= safeMin.X))
            {
                rect = ClampToSafe(pushedX, rect.Y, size, safeMin, safeMax);
            }
            else if ((tryRight && _playerScreenBox.X - size.X - gap >= safeMin.X) ||
                     (!tryRight && _playerScreenBox.Z + gap + size.X <= safeMax.X))
            {
                float altX = tryRight ? _playerScreenBox.X - size.X - gap : _playerScreenBox.Z + gap;
                rect = ClampToSafe(altX, rect.Y, size, safeMin, safeMax);
            }
            else
            {
                rect = ClampToSafe(rect.X, _playerScreenBox.Y - size.Y - gap, size, safeMin, safeMax);
            }
        }

        // Avoid native minimap & duty list.
        rect = AvoidObstacle(rect, _hudLayout.MinimapRect, size, safeMin, safeMax, gap);
        rect = AvoidObstacle(rect, _hudLayout.DutyListRect, size, safeMin, safeMax, gap);

        // Push upward on collision with previously placed cards.
        for (int pass = 0; pass < 16; pass++)
        {
            bool hit = false;
            for (int i = 0; i < _placedCount; i++)
            {
                var other = _placed[i];
                if (!RectsOverlap(rect, other))
                    continue;

                float candidateY = other.Y - size.Y - gap;
                if (candidateY >= safeMin.Y)
                {
                    rect = new Vector4(rect.X, candidateY, rect.X + size.X, candidateY + size.Y);
                }
                else
                {
                    float pushX = other.Z + gap;
                    if (pushX + size.X <= safeMax.X)
                        rect = ClampToSafe(pushX, rect.Y, size, safeMin, safeMax);
                    else
                        rect = ClampToSafe(other.X - size.X - gap, rect.Y, size, safeMin, safeMax);
                }
                hit = true;
                break;
            }
            if (!hit)
                break;
        }

        RecordPlaced(rect);
        Vector2 bottomCenter = new(rect.X + (size.X * 0.5f), rect.W);
        float thresh = LofTheme.Px(14f);
        displaced = Vector2.DistanceSquared(bottomCenter, anchor) > thresh * thresh;
        return rect;
    }

    private void RecordPlaced(Vector4 rect)
    {
        if (_placedCount < MaxPlacedCards)
            _placed[_placedCount++] = rect;
    }

    private static Vector4 AvoidObstacle(Vector4 rect, Vector4 obstacle, Vector2 size, Vector2 safeMin, Vector2 safeMax, float gap)
    {
        if (obstacle.Z <= obstacle.X || obstacle.W <= obstacle.Y || !RectsOverlap(rect, obstacle))
            return rect;

        float leftX = obstacle.X - size.X - gap;
        if (leftX >= safeMin.X)
            return ClampToSafe(leftX, rect.Y, size, safeMin, safeMax);

        float belowY = obstacle.W + gap;
        if (belowY + size.Y <= safeMax.Y)
            return ClampToSafe(rect.X, belowY, size, safeMin, safeMax);

        return ClampToSafe(rect.X, obstacle.Y - size.Y - gap, size, safeMin, safeMax);
    }

    private static Vector4 ClampToSafe(float minX, float minY, Vector2 size, Vector2 safeMin, Vector2 safeMax)
    {
        float maxValidX = MathF.Max(safeMin.X, safeMax.X - size.X);
        float maxValidY = MathF.Max(safeMin.Y, safeMax.Y - size.Y);
        float x = Math.Clamp(minX, safeMin.X, maxValidX);
        float y = Math.Clamp(minY, safeMin.Y, maxValidY);
        return new Vector4(x, y, x + size.X, y + size.Y);
    }

    private static bool RectsOverlap(Vector4 a, Vector4 b)
    {
        return a.X < b.Z && a.Z > b.X && a.Y < b.W && a.W > b.Y;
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
        if (segments < 3)
            return;

        EnsureCircleCapacity(segments);
        float step = MathF.Tau / segments;
        for (int i = 0; i < segments; i++)
        {
            float angle = i * step;
            Vector3 world = center + new Vector3(MathF.Cos(angle) * radius, 0.04f, MathF.Sin(angle) * radius);
            bool projOk = _gameGui.WorldToScreen(world, out Vector2 scr, out bool inView);
            _circleOk[i] = projOk && IsScreenCoordSafe(scr, vpPos, vpSize);
            _circleIn[i] = inView;
            _circleScr[i] = scr;
        }

        for (int i = 0; i < segments; i++)
        {
            if (dashed && (i & 1) != 0)
                continue;

            int next = i + 1;
            if (next == segments)
                next = 0;

            if (!_circleOk[i] || !_circleOk[next] || (!_circleIn[i] && !_circleIn[next]))
                continue;

            drawList.AddLine(_circleScr[i], _circleScr[next], color, thickness);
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

    private static float SmoothStep(float edge0, float edge1, float x)
    {
        if (edge1 <= edge0)
            return x >= edge1 ? 1f : 0f;
        float t = Math.Clamp((x - edge0) / (edge1 - edge0), 0f, 1f);
        return t * t * (3f - (2f * t));
    }

    private static uint ScaleAlpha(uint color, float alphaScale)
    {
        uint a = (color >> 24) & 0xFFu;
        uint na = (uint)Math.Clamp((int)MathF.Round(a * alphaScale), 0, 255);
        return (color & 0x00FFFFFFu) | (na << 24);
    }

    private static string HeadingIconString(FontAwesomeIcon icon) => icon switch
    {
        FontAwesomeIcon.ArrowLeft => IconArrowLeft,
        FontAwesomeIcon.ArrowRight => IconArrowRight,
        _ => IconCheck,
    };

    private static void DrawCardLeaderLine(ImDrawListPtr drawList, Vector4 rect, Vector2 anchor, uint color)
    {
        Vector2 start = new(
            Math.Clamp(anchor.X, rect.X + LofTheme.Px(6f), rect.Z - LofTheme.Px(6f)),
            Math.Clamp(anchor.Y, rect.Y, rect.W));
        DrawDashedLine(drawList, start, anchor, color, 1f, LofTheme.Px(4f), LofTheme.Px(3f));
    }

    private static void DrawDashedLine(ImDrawListPtr drawList, Vector2 from, Vector2 to, uint color, float thickness, float dashLen, float gapLen)
    {
        Vector2 delta = to - from;
        float len = delta.Length();
        if (len < 1f)
            return;

        if (len <= dashLen)
        {
            drawList.AddLine(from, to, color, thickness);
            return;
        }

        Vector2 dir = delta / len;
        float pos = 0f;
        int steps = 0;
        while (pos < len && steps < 18)
        {
            float end = MathF.Min(len, pos + dashLen);
            drawList.AddLine(from + (dir * pos), from + (dir * end), color, thickness);
            pos = end + gapLen;
            steps++;
        }
    }

    private static Vector2 MeasureCard(string text)
    {
        Vector2 textSize = ImGui.CalcTextSize(text);
        Vector2 pad = LofTheme.Px(9f, 4.5f);
        float dotR = LofTheme.Px(3.5f);
        float dotGap = LofTheme.Px(7f);
        return new Vector2(textSize.X + (pad.X * 2f) + (dotR * 2f) + dotGap, textSize.Y + (pad.Y * 2f));
    }

    private void DrawTrophyCard(
        ImDrawListPtr drawList,
        Vector2 anchor,
        string text,
        Vector4 accent,
        TrophyTierKind tier,
        Vector2 safeMin,
        Vector2 safeMax)
    {
        Vector2 textSize = ImGui.CalcTextSize(text);
        Vector2 pad = LofTheme.Px(9f, 4.5f);
        float shapeR = LofTheme.Px(4.2f);
        float shapeGap = LofTheme.Px(7f);
        Vector2 size = new(textSize.X + (pad.X * 2f) + (shapeR * 2f) + shapeGap, MathF.Max(textSize.Y, shapeR * 2f) + (pad.Y * 2f));

        Vector4 placed = PlaceCard(anchor, size, safeMin, safeMax, out bool displaced);
        if (displaced)
            DrawCardLeaderLine(drawList, placed, anchor, LofTheme.U32(accent with { W = 0.55f }));

        Vector2 boxMin = new(placed.X, placed.Y);
        Vector2 boxMax = new(placed.Z, placed.W);
        float r = LofTheme.Px(LofTheme.RadiusMd);

        drawList.AddRectFilled(boxMin + new Vector2(0f, LofTheme.Px(2f)), boxMax + new Vector2(0f, LofTheme.Px(2f)), LofTheme.U32(new Vector4(0f, 0f, 0f, 0.25f)), r);
        drawList.AddRectFilled(boxMin, boxMax, LofTheme.U32(LofTheme.OverlayCard), r);
        drawList.AddRect(boxMin, boxMax, LofTheme.U32(accent with { W = 0.72f }), r);

        float centerY = boxMin.Y + (size.Y * 0.5f);
        Vector2 shapeC = new(boxMin.X + pad.X + shapeR, centerY);
        LofWidgets.DrawTrophyShape(drawList, shapeC, shapeR, tier, LofTheme.U32(accent), filled: true);
        drawList.AddText(new Vector2(shapeC.X + shapeR + shapeGap, centerY - (textSize.Y * 0.5f)), LofTheme.U32(LofTheme.OverlayText), text);
    }

    /// <summary>Sharp obsidian translucent card with a colored status dot; anchored bottom-center.</summary>
    private static Vector4 DrawCard(ImDrawListPtr drawList, Vector2 anchor, string text, Vector4 accent)
    {
        Vector2 size = MeasureCard(text);
        Vector2 boxMin = new(anchor.X - (size.X * 0.5f), anchor.Y - size.Y);
        DrawCardAt(drawList, boxMin, size, text, accent);
        return new Vector4(boxMin.X, boxMin.Y, boxMin.X + size.X, boxMin.Y + size.Y);
    }

    private static void DrawCardAt(ImDrawListPtr drawList, Vector2 boxMin, Vector2 size, string text, Vector4 accent)
    {
        Vector2 boxMax = boxMin + size;
        Vector2 pad = LofTheme.Px(9f, 4.5f);
        float dotR = LofTheme.Px(3.5f);
        float dotGap = LofTheme.Px(7f);
        float r = LofTheme.Px(LofTheme.RadiusMd);

        drawList.AddRectFilled(boxMin + new Vector2(0f, LofTheme.Px(2f)), boxMax + new Vector2(0f, LofTheme.Px(2f)), LofTheme.U32(new Vector4(0f, 0f, 0f, 0.25f)), r);
        drawList.AddRectFilled(boxMin, boxMax, LofTheme.U32(LofTheme.OverlayCard), r);
        drawList.AddRect(boxMin, boxMax, LofTheme.U32(accent with { W = 0.72f }), r);

        float centerY = boxMin.Y + (size.Y * 0.5f);
        Vector2 dotC = new(boxMin.X + pad.X + dotR, centerY);
        drawList.AddCircleFilled(dotC, dotR, LofTheme.U32(accent), 12);
        drawList.AddText(new Vector2(dotC.X + dotR + dotGap, boxMin.Y + pad.Y), LofTheme.U32(LofTheme.OverlayText), text);
    }
}
