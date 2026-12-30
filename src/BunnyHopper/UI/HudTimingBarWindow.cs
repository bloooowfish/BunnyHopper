using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Windowing;
using Dalamud.Plugin.Services;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

/// <summary>
/// Lower-center skewed BunnyHopper timing and speed bar positioned above the native FFXIV hotbar.
/// Renders maneuver badge, italic countdown, slanted speed/cycle timing gauge, fixed-width
/// speed and heading telemetry chips, and safe Start (hold) / Stop (instant) controls.
/// </summary>
public sealed class HudTimingBarWindow : Window
{
    private const float BarWidthBase = 404f;
    private const float OuterPadXBase = 6f;
    private const float OuterPadYBase = 4f;
    private const float RowGapBase = 5f;
    private const float TimingBarHeightBase = 14f;
    private const float TimingBarSkewBase = 6f;
    private const float ChipSkewBase = 5f;
    private const float SpeedScaleMax = 8.5f;
    private const float StartHoldSeconds = 0.35f;

    private const ImGuiWindowFlags BaseFlags =
        ImGuiWindowFlags.NoTitleBar |
        ImGuiWindowFlags.NoResize |
        ImGuiWindowFlags.NoScrollbar |
        ImGuiWindowFlags.NoScrollWithMouse |
        ImGuiWindowFlags.NoCollapse |
        ImGuiWindowFlags.NoFocusOnAppearing |
        ImGuiWindowFlags.NoNav |
        ImGuiWindowFlags.NoDocking |
        ImGuiWindowFlags.NoBackground;

    private readonly Configuration _config;
    private readonly IClientState _clientState;
    private readonly LivePrototypeCoordinator _coordinator;
    private readonly SolverSplitTracker _splitTracker;
    private readonly GameHudLayoutTracker _hudLayout;

    private bool _hasInitialPos;
    private float _cachedScale = -1f;
    private UiLanguage? _cachedLang;
    private string _lblUnitSec = string.Empty;
    private string _lblUnitDist = string.Empty;
    private string _lblUnitSpeed = string.Empty;
    private string _lblStop = string.Empty;
    private string _lblStart = string.Empty;
    private string _lblHoldStartTip = string.Empty;
    private string _lblPrecision = string.Empty;
    private string _lblGoal = string.Empty;
    private string _lblNextNone = string.Empty;

    private float _cachedTopRowH;
    private float _cachedBarH;
    private float _cachedBottomRowH;
    private float _cachedWinH;
    private float _cachedSpeedChipW;
    private float _cachedHeadingChipW;
    private float _cachedStopBtnW;
    private float _cachedStartBtnW;

    private int _pushedVars;
    private int _pushedColors;

    public HudTimingBarWindow(
        Configuration config,
        IClientState clientState,
        LivePrototypeCoordinator coordinator,
        SolverSplitTracker splitTracker,
        GameHudLayoutTracker hudLayout)
        : base("BunnyHopper Timing Bar###BunnyHopperTimingBar", BaseFlags, forceMainWindow: true)
    {
        _config = config;
        _clientState = clientState;
        _coordinator = coordinator;
        _splitTracker = splitTracker;
        _hudLayout = hudLayout;
        IsOpen = true;
        RespectCloseHotkey = false;
    }

    public override bool DrawConditions()
    {
        if (!_config.ShowCompactHud || !_config.EnableLiveGuide)
            return false;
        if (!LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(_clientState.TerritoryType))
            return false;
        var phase = _coordinator.LatestSnapshot.Phase;
        return phase is LiveCoursePhase.WaitingForTrophies or LiveCoursePhase.Active or LiveCoursePhase.InLaunchFlight or LiveCoursePhase.GoalReached;
    }

    public override void PreDraw()
    {
        EnsureLayoutCache();

        var vp = ImGui.GetMainViewport();
        Vector2 vpPos = vp.Pos;
        Vector2 vpSize = vp.Size;
        _hudLayout.Update(vpPos, vpSize);

        float barW = LofTheme.Px(BarWidthBase);
        float padX = LofTheme.Px(OuterPadXBase);
        float winW = barW + (padX * 2f);
        float winH = _cachedWinH;

        Flags = _config.HudLocked ? BaseFlags | ImGuiWindowFlags.NoMove : BaseFlags;
        LofTheme.PushForWindow();
        ImGui.PushStyleColor(ImGuiCol.WindowBg, Vector4.Zero);
        ImGui.PushStyleColor(ImGuiCol.Border, Vector4.Zero);
        _pushedColors = 2;

        ImGui.PushStyleVar(ImGuiStyleVar.WindowRounding, 0f);
        ImGui.PushStyleVar(ImGuiStyleVar.WindowBorderSize, 0f);
        ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, new Vector2(padX, LofTheme.Px(OuterPadYBase)));
        ImGui.PushStyleVar(ImGuiStyleVar.ItemSpacing, Vector2.Zero);
        _pushedVars = 4;

        ImGui.SetNextWindowSize(new Vector2(winW, winH), ImGuiCond.Always);

        if (_config.HudLocked || !_hasInitialPos)
        {
            float targetX = vpPos.X + ((vpSize.X - winW) * 0.5f);
            float hotbarTop = _hudLayout.GetHotbarTopY(vpPos, vpSize);
            float targetY = Math.Clamp(
                hotbarTop - winH - LofTheme.Px(12f),
                vpPos.Y + LofTheme.Px(16f),
                vpPos.Y + vpSize.Y - winH - LofTheme.Px(8f));
            ImGui.SetNextWindowPos(new Vector2(targetX, targetY), ImGuiCond.Always);
            _hasInitialPos = true;
        }
    }

    public override void PostDraw()
    {
        ImGui.PopStyleVar(_pushedVars);
        ImGui.PopStyleColor(_pushedColors);
        LofTheme.PopForWindow();
    }

    public override void Draw()
    {
        EnsureLayoutCache();

        var snap = _coordinator.LatestSnapshot;
        _splitTracker.Update(snap, _coordinator.LivePlayerPosition, _coordinator.LivePlayerSpeedXZ);

        var draw = ImGui.GetWindowDrawList();
        Vector2 origin = ImGui.GetCursorScreenPos();
        float barW = LofTheme.Px(BarWidthBase);
        float gap = LofTheme.Px(RowGapBase);
        float alpha = Math.Clamp(_config.HudBackgroundAlpha, 0.30f, 1.0f);

        var m = snap.NextManeuver;
        var edge = m != null ? LofUiText.GetManeuverEdge(snap, m) : null;
        var prec = m != null ? LofUiText.ClassifyPrecisionWindow(m, edge) : PrecisionWindowKind.None;
        bool stuck = _coordinator.LatestAutoPilotOutput.SubState == AutoPilotSubState.PausedOnStuck;

        // 1. Top row: skewed maneuver badge (left) + italic countdown (right)
        DrawTopRow(draw, origin, barW, _cachedTopRowH, alpha, snap, m, prec, stuck);

        // 2. Middle row: skewed 14px timing / speed gauge
        float barY = origin.Y + _cachedTopRowH + gap;
        DrawTimingBar(draw, new Vector2(origin.X, barY), barW, _cachedBarH, alpha, snap, m);

        // 3. Bottom row: fixed-column telemetry chips (left) + safe action button (right)
        float bottomY = barY + _cachedBarH + gap;
        DrawBottomRow(draw, new Vector2(origin.X, bottomY), barW, _cachedBottomRowH, alpha, snap, m);

        ImGui.SetCursorScreenPos(origin);
        ImGui.Dummy(new Vector2(barW, _cachedTopRowH + gap + _cachedBarH + gap + _cachedBottomRowH));
    }

    private void DrawTopRow(
        ImDrawListPtr draw,
        Vector2 pos,
        float width,
        float height,
        float alpha,
        LiveCourseStateSnapshot snap,
        NextManeuverCue? m,
        PrecisionWindowKind prec,
        bool stuck)
    {
        Vector4 bg;
        Vector4 border;
        Vector4 fg;
        string badgeText;

        if (m != null)
        {
            if (prec != PrecisionWindowKind.None || stuck)
            {
                bg = LofTheme.Amber;
                border = LofTheme.Amber;
                fg = LofTheme.Ink;
            }
            else if (m.EdgeKind == JumpEdgeKind.Updraft)
            {
                bg = LofTheme.RouteUpdraft;
                border = LofTheme.RouteUpdraft;
                fg = LofTheme.Ink;
            }
            else
            {
                bg = LofTheme.TextStrong;
                border = LofTheme.TextStrong;
                fg = LofTheme.Ink;
            }

            badgeText = prec != PrecisionWindowKind.None
                ? $"{LofUiText.ManeuverLabel(snap, m)} {m.DistanceToTakeoffXZ:F1}{_lblUnitDist} / {_lblPrecision}"
                : $"{LofUiText.ManeuverLabel(snap, m)} {m.DistanceToTakeoffXZ:F1}{_lblUnitDist}";
        }
        else if (snap.Phase == LiveCoursePhase.GoalReached)
        {
            bg = LofTheme.Goal;
            border = LofTheme.Goal;
            fg = LofTheme.Ink;
            badgeText = _lblGoal;
        }
        else
        {
            bg = LofTheme.Surface with { W = alpha };
            border = LofTheme.BorderStrong;
            fg = LofTheme.TextMuted;
            badgeText = _lblNextNone;
        }

        float badgeH = MathF.Min(height, MathF.Max(LofTheme.Px(22f), ImGui.GetTextLineHeight() + LofTheme.Px(6f)));
        ImGui.SetCursorScreenPos(new Vector2(pos.X, pos.Y + (height - badgeH)));
        LofWidgets.SkewPill(badgeText, bg, border, fg, ChipSkewBase, heightOverride: badgeH);

        // Right italic countdown: numeric part in HeroNumericText, localized unit in default font.
        float etaSec = m != null ? MathF.Max(0f, _splitTracker.NextManeuverEtaSec) : 0f;
        if (m != null && IsPeriodicUpdraft(snap, m) && m.DistanceToTakeoffXZ <= 1.5f && TryGetActiveGimmickCycle(snap, out _, out float remSec))
            etaSec = MathF.Max(0f, remSec);
        string etaNum = $"{etaSec:F2}";
        const float etaScale = 1.50f;
        Vector2 numSz = LofWidgets.CalcHeroNumericSize(etaNum, etaScale);
        Vector2 unitSz = ImGui.CalcTextSize(_lblUnitSec);
        float totalW = numSz.X + LofTheme.Px(2f) + unitSz.X;
        float numX = pos.X + width - totalW;
        float numY = pos.Y + height - numSz.Y;

        Vector4 numCol = m == null
            ? LofTheme.TextMuted
            : prec != PrecisionWindowKind.None
                ? LofTheme.Amber
                : LofTheme.TextStrong;

        ImGui.SetCursorScreenPos(new Vector2(numX, numY));
        LofWidgets.HeroNumericText(etaNum, etaScale, numCol);
        draw.AddText(
            new Vector2(numX + numSz.X + LofTheme.Px(2f), numY + numSz.Y - unitSz.Y - LofTheme.Px(2f)),
            LofTheme.U32(m == null ? LofTheme.TextFaint : LofTheme.TextMuted),
            _lblUnitSec);
    }

    private void DrawTimingBar(
        ImDrawListPtr draw,
        Vector2 pos,
        float width,
        float height,
        float alpha,
        LiveCourseStateSnapshot snap,
        NextManeuverCue? m)
    {
        float skew = LofTheme.Px(TimingBarSkewBase);
        float innerSpan = width - skew;
        float y0 = pos.Y;
        float y1 = pos.Y + height;

        // Track parallelogram
        DrawSkewSlice(draw, pos.X, y0, y1, innerSpan, skew, 0f, 1f, LofTheme.Bg with { W = Math.Clamp(alpha + 0.06f, 0.4f, 1f) });

        if (m != null && m.MaxLiftoffSpeed > 0.1f)
        {
            // Speed window mode: map 0..8.5 y/s across the bar.
            float tMin = Math.Clamp(m.MinLiftoffSpeed / SpeedScaleMax, 0f, 1f);
            float tMax = Math.Clamp(m.MaxLiftoffSpeed / SpeedScaleMax, 0f, 1f);
            if (tMax < tMin)
                tMax = tMin;

            // Subtle reference ticks for Run (6.0) and Jog (7.2).
            DrawSkewLine(draw, pos.X, y0 + 2f, y1 - 2f, innerSpan, skew, 6.0f / SpeedScaleMax, LofTheme.TextFaint with { W = 0.25f }, 1f);
            DrawSkewLine(draw, pos.X, y0 + 2f, y1 - 2f, innerSpan, skew, 7.2f / SpeedScaleMax, LofTheme.TextFaint with { W = 0.25f }, 1f);

            // Allowed speed window in Lime translucent fill + Lime left/right edges.
            DrawSkewSlice(draw, pos.X, y0, y1, innerSpan, skew, tMin, MathF.Max(tMin + 0.006f, tMax), LofTheme.Lime with { W = 0.28f });
            DrawSkewLine(draw, pos.X, y0, y1, innerSpan, skew, tMin, LofTheme.Lime, LofTheme.Px(1.8f));
            DrawSkewLine(draw, pos.X, y0, y1, innerSpan, skew, tMax, LofTheme.Lime, LofTheme.Px(1.8f));

            // Glowing white needle at current horizontal speed.
            float tNow = Math.Clamp(m.CurrentPlayerSpeedXZ / SpeedScaleMax, 0f, 1f);
            DrawNeedle(draw, pos.X, y0, y1, innerSpan, skew, tNow, LofTheme.TextStrong);
        }
        else if (m != null && IsPeriodicUpdraft(snap, m) && TryGetActiveGimmickCycle(snap, out float cycleProgress, out _))
        {
            // Updraft gimmick cycle mode: pink launch window + white cycle needle.
            const float winStart = 0.82f;
            DrawSkewSlice(draw, pos.X, y0, y1, innerSpan, skew, winStart, 1.0f, LofTheme.RouteUpdraft with { W = 0.34f });
            DrawSkewLine(draw, pos.X, y0, y1, innerSpan, skew, winStart, LofTheme.RouteUpdraft, LofTheme.Px(1.8f));
            DrawNeedle(draw, pos.X, y0, y1, innerSpan, skew, cycleProgress, LofTheme.TextStrong);
        }
        else
        {
            // Idle / goal fallback bar.
            if (snap.Phase == LiveCoursePhase.GoalReached)
                DrawSkewSlice(draw, pos.X, y0, y1, innerSpan, skew, 0f, 1f, LofTheme.Goal with { W = 0.24f });
            else
                DrawSkewSlice(draw, pos.X, y0, y1, innerSpan, skew, 0f, Math.Clamp(_splitTracker.MonotonicProgress, 0f, 1f), LofTheme.SurfaceActive with { W = 0.55f });
        }

        // Crisp border outline drawn last over fills.
        Vector2 p1 = new(pos.X + skew, y0);
        Vector2 p2 = new(pos.X + width, y0);
        Vector2 p3 = new(pos.X + width - skew, y1);
        Vector2 p4 = new(pos.X, y1);
        draw.AddQuad(p1, p2, p3, p4, LofTheme.U32(LofTheme.BorderStrong with { W = 0.95f }), 1.1f);
    }

    private void DrawBottomRow(
        ImDrawListPtr draw,
        Vector2 pos,
        float width,
        float height,
        float alpha,
        LiveCourseStateSnapshot snap,
        NextManeuverCue? m)
    {
        float chipGap = LofTheme.Px(6f);

        // Speed chip (fixed cached width)
        float speed = m?.CurrentPlayerSpeedXZ ?? 0f;
        FontAwesomeIcon speedIcon;
        Vector4 speedColor;
        Vector4 speedBorder;
        if (m != null && m.MaxLiftoffSpeed > 0.1f)
        {
            bool inWindow = speed >= m.MinLiftoffSpeed - 0.15f && speed <= m.MaxLiftoffSpeed + 0.15f;
            if (inWindow)
            {
                speedIcon = FontAwesomeIcon.Check;
                speedColor = LofTheme.Lime;
                speedBorder = LofTheme.Lime with { W = 0.78f };
            }
            else if (speed > m.MaxLiftoffSpeed + 0.15f)
            {
                speedIcon = FontAwesomeIcon.CaretUp;
                speedColor = LofTheme.Crimson;
                speedBorder = LofTheme.Crimson with { W = 0.80f };
            }
            else
            {
                speedIcon = FontAwesomeIcon.CaretDown;
                speedColor = LofTheme.Amber;
                speedBorder = LofTheme.Amber with { W = 0.80f };
            }
        }
        else if (m?.StandDuringStartup == true || speed < 0.15f)
        {
            speedIcon = FontAwesomeIcon.Stop;
            speedColor = LofTheme.TextMuted;
            speedBorder = LofTheme.BorderStrong;
        }
        else
        {
            speedIcon = FontAwesomeIcon.Bolt;
            speedColor = LofTheme.Cyan;
            speedBorder = LofTheme.Cyan with { W = 0.65f };
        }

        string speedText = $"{speed:F2} {_lblUnitSpeed}";
        DrawTelemetryChip(draw, pos, _cachedSpeedChipW, height, alpha, speedBorder, speedIcon, speedColor, speedText, LofTheme.TextStrong);

        // Heading chip (fixed cached width)
        Vector2 hdgPos = new(pos.X + _cachedSpeedChipW + chipGap, pos.Y);
        FontAwesomeIcon hdgIcon;
        Vector4 hdgColor;
        Vector4 hdgBorder;
        string hdgText;
        if (m != null)
        {
            float degErr = m.HeadingErrorRad * (180f / MathF.PI);
            hdgIcon = LofUiText.HeadingDirectionIcon(degErr);
            float absDeg = MathF.Abs(degErr);
            if (absDeg <= 8f)
            {
                hdgColor = LofTheme.Lime;
                hdgBorder = LofTheme.Lime with { W = 0.78f };
            }
            else if (absDeg <= 20f)
            {
                hdgColor = LofTheme.Amber;
                hdgBorder = LofTheme.Amber with { W = 0.80f };
            }
            else
            {
                hdgColor = LofTheme.Crimson;
                hdgBorder = LofTheme.Crimson with { W = 0.80f };
            }
            hdgText = $"{absDeg:F0}\u00B0";
        }
        else
        {
            hdgIcon = FontAwesomeIcon.Check;
            hdgColor = LofTheme.TextFaint;
            hdgBorder = LofTheme.BorderStrong;
            hdgText = "0\u00B0";
        }

        DrawTelemetryChip(draw, hdgPos, _cachedHeadingChipW, height, alpha, hdgBorder, hdgIcon, hdgColor, hdgText, m != null ? LofTheme.TextStrong : LofTheme.TextMuted);

        // Right-aligned safe action button (instant Stop when running, 0.35s hold Start when stopped)
        bool running = _coordinator.AutoPilotMode != AutoPilotMode.Off;
        if (running)
        {
            ImGui.SetCursorScreenPos(new Vector2(pos.X + width - _cachedStopBtnW, pos.Y));
            if (LofWidgets.SkewButton(
                "##hud_stop",
                _lblStop,
                LofTheme.CrimsonSoft,
                LofTheme.Crimson,
                LofTheme.DangerText,
                FontAwesomeIcon.Stop,
                skewPx: ChipSkewBase,
                width: _cachedStopBtnW,
                heightOverride: height))
            {
                _coordinator.StopAutoMove("Stopped from HUD");
            }
        }
        else if (_coordinator.MoveHooksActive && _coordinator.IsRouteEngineReady)
        {
            ImGui.SetCursorScreenPos(new Vector2(pos.X + width - _cachedStartBtnW, pos.Y));
            if (LofWidgets.HoldButton(
                "##hud_start",
                _lblStart,
                LofButtonStyle.Primary,
                FontAwesomeIcon.Play,
                holdSeconds: StartHoldSeconds,
                width: _cachedStartBtnW,
                heightOverride: height,
                skewed: true,
                skewPx: ChipSkewBase))
            {
                _coordinator.StartAutoContinuous();
            }
            if (ImGui.IsItemHovered())
                ImGui.SetTooltip(_lblHoldStartTip);
        }
    }

    private static void DrawTelemetryChip(
        ImDrawListPtr draw,
        Vector2 pos,
        float width,
        float height,
        float alpha,
        Vector4 borderCol,
        FontAwesomeIcon icon,
        Vector4 iconCol,
        string text,
        Vector4 textCol)
    {
        float skew = LofTheme.Px(ChipSkewBase);
        Vector2 p1 = new(pos.X + skew, pos.Y);
        Vector2 p2 = new(pos.X + width, pos.Y);
        Vector2 p3 = new(pos.X + width - skew, pos.Y + height);
        Vector2 p4 = new(pos.X, pos.Y + height);

        draw.AddQuadFilled(p1, p2, p3, p4, LofTheme.U32(LofTheme.Bg with { W = alpha }));
        draw.AddQuad(p1, p2, p3, p4, LofTheme.U32(borderCol), 1f);

        Vector2 iconSz = LofWidgets.IconSize(icon);
        Vector2 textSz = ImGui.CalcTextSize(text);
        float iconGap = LofTheme.Px(6f);
        float contentW = iconSz.X + iconGap + textSz.X;
        float x = pos.X + ((width - contentW) * 0.5f);

        ImGui.PushFont(UiBuilder.IconFont);
        draw.AddText(new Vector2(x, pos.Y + ((height - iconSz.Y) * 0.5f)), LofTheme.U32(iconCol), icon.ToIconString());
        ImGui.PopFont();

        draw.AddText(new Vector2(x + iconSz.X + iconGap, pos.Y + ((height - textSz.Y) * 0.5f)), LofTheme.U32(textCol), text);
    }

    private static void DrawSkewSlice(ImDrawListPtr draw, float x0, float y0, float y1, float innerSpan, float skew, float t0, float t1, Vector4 color)
    {
        float ct0 = Math.Clamp(t0, 0f, 1f);
        float ct1 = Math.Clamp(t1, ct0, 1f);
        Vector2 p1 = new(x0 + skew + (ct0 * innerSpan), y0);
        Vector2 p2 = new(x0 + skew + (ct1 * innerSpan), y0);
        Vector2 p3 = new(x0 + (ct1 * innerSpan), y1);
        Vector2 p4 = new(x0 + (ct0 * innerSpan), y1);
        draw.AddQuadFilled(p1, p2, p3, p4, LofTheme.U32(color));
    }

    private static void DrawSkewLine(ImDrawListPtr draw, float x0, float y0, float y1, float innerSpan, float skew, float t, Vector4 color, float thickness)
    {
        float ct = Math.Clamp(t, 0f, 1f);
        Vector2 top = new(x0 + skew + (ct * innerSpan), y0);
        Vector2 bot = new(x0 + (ct * innerSpan), y1);
        draw.AddLine(top, bot, LofTheme.U32(color), thickness);
    }

    private static void DrawNeedle(ImDrawListPtr draw, float x0, float y0, float y1, float innerSpan, float skew, float t, Vector4 color)
    {
        float ct = Math.Clamp(t, 0f, 1f);
        float ext = LofTheme.Px(2f);
        float topX = x0 + skew + (ct * innerSpan);
        float botX = x0 + (ct * innerSpan);
        draw.AddLine(new Vector2(topX, y0 - ext), new Vector2(botX, y1 + ext), LofTheme.U32(color with { W = 0.28f }), LofTheme.Px(6f));
        draw.AddLine(new Vector2(topX, y0 - ext), new Vector2(botX, y1 + ext), LofTheme.U32(color), LofTheme.Px(2.2f));
    }

    private static bool IsPeriodicUpdraft(LiveCourseStateSnapshot snap, NextManeuverCue m)
        => LofUiText.IsPeriodicJumpMushroom(snap, m) && m.DistanceToTakeoffXZ <= 25.0f;

    private static bool TryGetActiveGimmickCycle(LiveCourseStateSnapshot snap, out float progress, out float remainingSec)
    {
        progress = 0f;
        remainingSec = 0f;
        var clocks = snap.GimmickClocks;
        GimmickClockState? best = null;
        for (int i = 0; i < clocks.Count; i++)
        {
            var c = clocks[i];
            // Param2 1,2 drive blue Moonspore pads, half a period out of phase with red launchers (3,4).
            if (snap.TerritoryId == LeapOfFaithProtocolConstants.SylphstepTerritoryId && (c.Param2 is 1u or 2u))
                continue;
            if (c.PulseCount <= 0 || c.EstimatedPeriodSec <= 0.1f)
                continue;
            if (best == null || c.LastPulseTimeSec > best.LastPulseTimeSec)
                best = c;
        }

        if (best == null)
            return false;

        remainingSec = best.GetSecondsUntilNextPulse(snap.SessionTimeSec);
        progress = Math.Clamp(1f - (remainingSec / best.EstimatedPeriodSec), 0f, 1f);
        return true;
    }

    private void EnsureLayoutCache()
    {
        float scale = MathF.Max(0.25f, ImGuiHelpers.GlobalScale);
        if (_cachedLang == Loc.Active && MathF.Abs(scale - _cachedScale) <= 0.005f && _cachedWinH > 0f)
            return;

        _cachedScale = scale;
        _cachedLang = Loc.Active;

        _lblUnitSec = Loc.T("unit.sec");
        _lblUnitDist = Loc.T("unit.dist");
        _lblUnitSpeed = Loc.T("unit.speed");
        _lblStop = Loc.T("hud.stop");
        _lblStart = Loc.T("hud.start");
        _lblHoldStartTip = Loc.T("hud.hold_start_tip");
        _lblPrecision = Loc.T("badge.precision");
        _lblGoal = Loc.T("hud.goal");
        _lblNextNone = Loc.T("course.next_none");

        float lineH = ImGui.GetTextLineHeight();
        float badgeH = MathF.Max(LofTheme.Px(22f), lineH + LofTheme.Px(6f));
        float etaNumH = LofWidgets.CalcHeroNumericSize("0.00", 1.50f).Y;
        _cachedTopRowH = MathF.Max(badgeH, etaNumH);
        _cachedBarH = LofTheme.Px(TimingBarHeightBase);
        _cachedBottomRowH = ImGui.GetFrameHeight() + LofTheme.Px(4f);

        float outerPadY = LofTheme.Px(OuterPadYBase);
        _cachedWinH = (outerPadY * 2f)
            + _cachedTopRowH
            + LofTheme.Px(RowGapBase)
            + _cachedBarH
            + LofTheme.Px(RowGapBase)
            + _cachedBottomRowH;

        float skew = MathF.Abs(LofTheme.Px(ChipSkewBase));
        float chipPadX = LofTheme.Px(11f);
        float iconGap = LofTheme.Px(6f);

        float maxSpdIconW = MathF.Max(LofWidgets.IconSize(FontAwesomeIcon.Check).X, LofWidgets.IconSize(FontAwesomeIcon.CaretUp).X);
        _cachedSpeedChipW = maxSpdIconW + iconGap + ImGui.CalcTextSize($"8.88 {_lblUnitSpeed}").X + (chipPadX * 2f) + skew;

        float maxHdgIconW = MathF.Max(LofWidgets.IconSize(FontAwesomeIcon.ArrowLeft).X, LofWidgets.IconSize(FontAwesomeIcon.ArrowRight).X);
        _cachedHeadingChipW = maxHdgIconW + iconGap + ImGui.CalcTextSize("180\u00B0").X + (chipPadX * 2f) + skew;

        float btnPadX = LofTheme.Px(12f);
        _cachedStopBtnW = LofWidgets.IconSize(FontAwesomeIcon.Stop).X + iconGap + ImGui.CalcTextSize(_lblStop).X + (btnPadX * 2f) + skew;
        _cachedStartBtnW = LofWidgets.IconSize(FontAwesomeIcon.Play).X + iconGap + ImGui.CalcTextSize(_lblStart).X + (btnPadX * 2f) + skew;
    }
}
