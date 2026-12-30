using System;
using System.Globalization;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Utility;
using Dalamud.Interface.Windowing;
using Dalamud.Plugin.Services;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

/// <summary>
/// Compact obsidian BunnyHopper HUD panel: skewed AutoPilot mode chip above a fixed-width,
/// zero-jitter 5-row sliding trophy split tracker with ETA, delta vs AI, progress bar, and speed line.
/// </summary>
public sealed class HudWindow : Window
{
    private const int MaxSplitRows = 5;
    private const float PanelWidthBase = 276f;
    private const float RowHeightBase = 24f;
    private const float OuterPadXBase = 6f;
    private const float OuterPadYBase = 4f;
    private const float ElementGapBase = 6f;
    private const float PanelPadXBase = 10f;
    private const float PanelPadYBase = 8f;
    private const float ColOrderBase = 22f;
    private const float ColDeltaBase = 62f;
    private const float ColTimeBase = 58f;
    private const float ChipSkewBase = 6f;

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

    private static readonly string[] NumberLabels = BuildNumberLabels(20);
    private static readonly string[] HashNumberLabels = BuildHashNumberLabels(20);
    private static readonly string[] TrophyCountLabels = BuildTrophyCountLabels(10);

    private readonly Configuration _config;
    private readonly IClientState _clientState;
    private readonly LivePrototypeCoordinator _coordinator;
    private readonly SolverSplitTracker _splitTracker;
    private readonly Action _openMain;

    private float _cachedScale = -1f;
    private UiLanguage? _cachedLang;
    private string _lblStateAuto = string.Empty;
    private string _lblStateStep = string.Empty;
    private string _lblStateManual = string.Empty;
    private string _lblStateStuck = string.Empty;
    private string _lblWasdStop = string.Empty;
    private string _lblCmdStop = string.Empty;
    private string _lblIdentifying = string.Empty;
    private string _lblSolverDelta = string.Empty;
    private string _lblEta = string.Empty;
    private string _lblUnitSec = string.Empty;
    private string _lblOpenMainTip = string.Empty;
    private string _lblPrecision = string.Empty;
    private string _lblWarnNoJog = string.Empty;
    private string _lblWarnSprint = string.Empty;
    private string _lblGoal = string.Empty;
    private string _lblTierGold = string.Empty;
    private string _lblTierSilver = string.Empty;
    private string _lblTierBronze = string.Empty;

    private float _solverDeltaW;
    private float _cachedWinH;
    private float _cachedChipH;
    private float _cachedHeaderH;
    private float _cachedFooterH;
    private float _cachedBarSlotH;
    private float _cachedStatusH;
    private float _cachedDividerGap;
    private float _cachedPanelH;

    private int _pushedVars;
    private int _pushedColors;

    public HudWindow(
        Configuration config,
        IClientState clientState,
        LivePrototypeCoordinator coordinator,
        SolverSplitTracker splitTracker,
        Action openMain)
        : base("BunnyHopper HUD###BunnyHopperHud", BaseFlags, forceMainWindow: true)
    {
        _config = config;
        _clientState = clientState;
        _coordinator = coordinator;
        _splitTracker = splitTracker;
        _openMain = openMain;
        IsOpen = true;
        RespectCloseHotkey = false;
        Position = new Vector2(18f, 18f);
        PositionCondition = ImGuiCond.FirstUseEver;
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

        float panelW = LofTheme.Px(PanelWidthBase);
        float padX = LofTheme.Px(OuterPadXBase);
        float padY = LofTheme.Px(OuterPadYBase);

        Flags = _config.HudLocked ? BaseFlags | ImGuiWindowFlags.NoMove : BaseFlags;
        LofTheme.PushForWindow();
        ImGui.PushStyleColor(ImGuiCol.WindowBg, Vector4.Zero);
        ImGui.PushStyleColor(ImGuiCol.Border, Vector4.Zero);
        _pushedColors = 2;

        ImGui.PushStyleVar(ImGuiStyleVar.WindowRounding, 0f);
        ImGui.PushStyleVar(ImGuiStyleVar.WindowBorderSize, 0f);
        ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, new Vector2(padX, padY));
        ImGui.PushStyleVar(ImGuiStyleVar.ItemSpacing, Vector2.Zero);
        _pushedVars = 4;

        ImGui.SetNextWindowSize(new Vector2(panelW + (padX * 2f), _cachedWinH), ImGuiCond.Always);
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
        float panelW = LofTheme.Px(PanelWidthBase);
        float gap = LofTheme.Px(ElementGapBase);
        float alpha = Math.Clamp(_config.HudBackgroundAlpha, 0.30f, 1.0f);

        DrawModeChip(draw, origin, panelW, _cachedChipH, alpha);

        Vector2 panelMin = new(origin.X, origin.Y + _cachedChipH + gap);
        DrawSplitPanel(draw, panelMin, panelW, _cachedPanelH, alpha, snap);

        ImGui.SetCursorScreenPos(origin);
        ImGui.Dummy(new Vector2(panelW, _cachedChipH + gap + _cachedPanelH));
    }

    private void DrawModeChip(ImDrawListPtr draw, Vector2 pos, float width, float height, float alpha)
    {
        var mode = _coordinator.AutoPilotMode;
        var subState = _coordinator.LatestAutoPilotOutput.SubState;
        bool stuck = subState == AutoPilotSubState.PausedOnStuck;
        bool running = mode != AutoPilotMode.Off && !stuck;

        Vector4 dotCol;
        Vector4 borderCol;
        Vector4 textCol;
        string stateText;

        if (stuck)
        {
            dotCol = LofTheme.Crimson;
            borderCol = LofTheme.Crimson with { W = 0.88f };
            textCol = LofTheme.DangerText;
            stateText = _lblStateStuck;
        }
        else if (mode == AutoPilotMode.StepSingleManeuver)
        {
            dotCol = LofTheme.Lime;
            borderCol = LofTheme.Lime with { W = 0.82f };
            textCol = LofTheme.TextStrong;
            stateText = _lblStateStep;
        }
        else if (mode == AutoPilotMode.Continuous)
        {
            dotCol = LofTheme.Lime;
            borderCol = LofTheme.Lime with { W = 0.82f };
            textCol = LofTheme.TextStrong;
            stateText = _lblStateAuto;
        }
        else
        {
            dotCol = LofTheme.TextMuted;
            borderCol = LofTheme.BorderStrong with { W = 0.92f };
            textCol = LofTheme.Text;
            stateText = _lblStateManual;
        }

        float skew = LofTheme.Px(ChipSkewBase);
        Vector2 p1 = new(pos.X + skew, pos.Y);
        Vector2 p2 = new(pos.X + width, pos.Y);
        Vector2 p3 = new(pos.X + width - skew, pos.Y + height);
        Vector2 p4 = new(pos.X, pos.Y + height);

        Vector4 bgCol = stuck
            ? Vector4.Lerp(LofTheme.Bg, LofTheme.Crimson, 0.14f) with { W = alpha }
            : running
                ? Vector4.Lerp(LofTheme.Bg, LofTheme.Lime, 0.08f) with { W = alpha }
                : LofTheme.Bg with { W = alpha };

        draw.AddQuadFilled(p1, p2, p3, p4, LofTheme.U32(bgCol));
        draw.AddQuad(p1, p2, p3, p4, LofTheme.U32(borderCol), 1f);

        float dotR = LofTheme.Px(3.6f);
        float centerY = pos.Y + (height * 0.5f);
        Vector2 dotCenter = new(pos.X + skew + LofTheme.Px(9f) + dotR, centerY);
        if (running || stuck)
            draw.AddCircleFilled(dotCenter, dotR + LofTheme.Px(2.2f), LofTheme.U32(dotCol with { W = 0.25f }), 12);
        draw.AddCircleFilled(dotCenter, dotR, LofTheme.U32(dotCol), 12);

        float textH = ImGui.GetTextLineHeight();
        float textY = pos.Y + ((height - textH) * 0.5f);
        float stateX = dotCenter.X + dotR + LofTheme.Px(7f);
        draw.AddText(new Vector2(stateX, textY), LofTheme.U32(textCol), stateText);

        string stopHint = _config.PauseAutoMoveOnManualInput ? _lblWasdStop : _lblCmdStop;
        Vector2 hintSz = ImGui.CalcTextSize(stopHint);
        float hintX = pos.X + width - skew - LofTheme.Px(9f) - hintSz.X;
        if (hintX > stateX + ImGui.CalcTextSize(stateText).X + LofTheme.Px(8f))
        {
            Vector4 hintCol = stuck
                ? LofTheme.DangerText with { W = 0.85f }
                : running
                    ? LofTheme.TextMuted
                    : LofTheme.TextFaint;
            draw.AddText(new Vector2(hintX, textY), LofTheme.U32(hintCol), stopHint);
        }
    }

    private void DrawSplitPanel(
        ImDrawListPtr draw,
        Vector2 panelMin,
        float panelW,
        float panelH,
        float alpha,
        LiveCourseStateSnapshot snap)
    {
        Vector2 panelMax = new(panelMin.X + panelW, panelMin.Y + panelH);
        float rounding = LofTheme.Px(LofTheme.RadiusMd);
        float padX = LofTheme.Px(PanelPadXBase);
        float padY = LofTheme.Px(PanelPadYBase);
        float innerX = panelMin.X + padX;
        float innerW = panelW - (padX * 2f);

        draw.AddRectFilled(panelMin, panelMax, LofTheme.U32(LofTheme.Bg with { W = alpha }), rounding);
        draw.AddRect(panelMin, panelMax, LofTheme.U32(LofTheme.BorderStrong with { W = 0.92f }), rounding);
        // Subtle 2px top accent gradient strip inside the sharp obsidian frame.
        draw.AddRectFilledMultiColor(
            new Vector2(panelMin.X + 1f, panelMin.Y + 1f),
            new Vector2(panelMax.X - 1f, panelMin.Y + LofTheme.Px(2.5f)),
            LofTheme.U32(LofTheme.Lime),
            LofTheme.U32(LofTheme.Cyan),
            LofTheme.U32(LofTheme.Cyan),
            LofTheme.U32(LofTheme.Lime));

        float y = panelMin.Y + padY;

        // 1. Header row: clickable Map + Variant | right-aligned "vs Solver"
        string courseTitle = snap.VariantCode != null
            ? $"{LofUiText.MapName(_clientState.TerritoryType)} {snap.VariantCode}"
            : _lblIdentifying;
        float maxTitleW = MathF.Max(LofTheme.Px(40f), innerW - _solverDeltaW - LofTheme.Px(8f));
        Vector2 titlePos = new(innerX, y + ((_cachedHeaderH - ImGui.GetTextLineHeight()) * 0.5f));

        ImGui.SetCursorScreenPos(new Vector2(innerX, y));
        bool clickedTitle = ImGui.InvisibleButton("##hud_open_main", new Vector2(maxTitleW, _cachedHeaderH));
        bool hoveredTitle = ImGui.IsItemHovered();
        if (clickedTitle)
            _openMain();
        if (hoveredTitle)
        {
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);
            ImGui.SetTooltip(_lblOpenMainTip);
        }

        draw.PushClipRect(new Vector2(innerX, y), new Vector2(innerX + maxTitleW, y + _cachedHeaderH), true);
        draw.AddText(titlePos, LofTheme.U32(hoveredTitle ? LofTheme.Cyan : LofTheme.TextStrong), courseTitle);
        draw.PopClipRect();

        float solverX = innerX + innerW - _solverDeltaW;
        draw.AddText(
            new Vector2(solverX, y + ((_cachedHeaderH - ImGui.GetTextLineHeight()) * 0.5f)),
            LofTheme.U32(LofTheme.Cyan),
            _lblSolverDelta);

        y += _cachedHeaderH;
        DrawThinDivider(draw, innerX, innerW, ref y);

        // 2. Fixed 5-row sliding trophy split table
        DrawSplitRows(draw, innerX, innerW, ref y);
        DrawThinDivider(draw, innerX, innerW, ref y);

        // 3. Summary footer: ETA (left) + Delta vs AI and Hero X/10 count (right)
        DrawSummaryFooter(draw, innerX, innerW, y, snap);
        y += _cachedFooterH;

        // 4. Monotonic progress bar (fixed slot)
        float barH = LofTheme.Px(4f);
        float barY = y + ((_cachedBarSlotH - barH) * 0.5f);
        ImGui.SetCursorScreenPos(new Vector2(innerX, barY - ((ImGui.GetTextLineHeight() - barH) * 0.5f)));
        LofWidgets.GradientBar(_splitTracker.MonotonicProgress, innerW, 4f);
        y += _cachedBarSlotH;

        // 5. Always-reserved bottom status line (zero height pop)
        DrawBottomStatusLine(draw, innerX, innerW, y, _cachedStatusH, snap);
    }

    private void DrawSplitRows(ImDrawListPtr draw, float innerX, float innerW, ref float y)
    {
        var rows = _splitTracker.GetSlidingSplitRows(MaxSplitRows);
        float rowH = LofTheme.Px(RowHeightBase);
        float colOrderW = LofTheme.Px(ColOrderBase);
        float colDeltaW = LofTheme.Px(ColDeltaBase);
        float colTimeW = LofTheme.Px(ColTimeBase);
        float colShapeX = innerX + colOrderW;
        float colShapeW = MathF.Max(LofTheme.Px(40f), innerW - colOrderW - colDeltaW - colTimeW);
        float colDeltaX = colShapeX + colShapeW;
        float colTimeX = colDeltaX + colDeltaW;
        float textH = ImGui.GetTextLineHeight();
        float shapeR = LofTheme.Px(4.4f);

        for (int i = 0; i < MaxSplitRows; i++)
        {
            float rMinY = y;
            float rMaxY = y + rowH;
            float rMidY = rMinY + (rowH * 0.5f);
            float tY = rMinY + ((rowH - textH) * 0.5f);

            if (i < rows.Count)
            {
                var row = rows[i];
                if (row.IsCurrent)
                {
                    draw.AddRectFilledMultiColor(
                        new Vector2(innerX, rMinY),
                        new Vector2(innerX + innerW, rMaxY),
                        LofTheme.U32(LofTheme.Cyan with { W = 0.16f }),
                        LofTheme.U32(LofTheme.Cyan with { W = 0.02f }),
                        LofTheme.U32(LofTheme.Cyan with { W = 0.02f }),
                        LofTheme.U32(LofTheme.Cyan with { W = 0.16f }));
                    draw.AddRectFilled(
                        new Vector2(innerX, rMinY),
                        new Vector2(innerX + LofTheme.Px(3f), rMaxY),
                        LofTheme.U32(LofTheme.Cyan));
                }
                else if ((i & 1) == 1)
                {
                    draw.AddRectFilled(new Vector2(innerX, rMinY), new Vector2(innerX + innerW, rMaxY), LofTheme.U32(LofTheme.RowAlt));
                }

                // Col 1: Order (fixed 22px)
                string orderStr = GetCachedNumber(row.DisplayOrder);
                Vector2 ordSz = ImGui.CalcTextSize(orderStr);
                Vector4 ordCol = row.IsCurrent ? LofTheme.Cyan : (row.Collected ? LofTheme.TextMuted : LofTheme.TextFaint);
                draw.AddText(new Vector2(innerX + LofTheme.Px(4f) + ((colOrderW - LofTheme.Px(6f) - ordSz.X) * 0.5f), tY), LofTheme.U32(ordCol), orderStr);

                // Col 2: Tier shape + #n (+ tier label when space permits)
                Vector4 tierBaseCol = TierColor(row.Tier);
                float tierAlpha = (row.Collected || row.IsCurrent) ? 1.0f : 0.45f;
                Vector2 shapeCenter = new(colShapeX + LofTheme.Px(6f) + shapeR, rMidY);
                LofWidgets.DrawTrophyShape(draw, shapeCenter, shapeR, row.Tier, LofTheme.U32(tierBaseCol with { W = tierAlpha }), filled: row.Collected, thickness: LofTheme.Px(1.35f));

                float labelX = shapeCenter.X + shapeR + LofTheme.Px(6f);
                draw.PushClipRect(new Vector2(colShapeX, rMinY), new Vector2(colDeltaX - LofTheme.Px(2f), rMaxY), true);
                string hashStr = GetCachedHashNumber(row.DisplayOrder);
                Vector4 nameCol = row.IsCurrent ? LofTheme.TextStrong : (row.Collected ? LofTheme.Text : LofTheme.TextMuted);
                draw.AddText(new Vector2(labelX, tY), LofTheme.U32(nameCol), hashStr);

                string tierName = TierName(row.Tier);
                if (!string.IsNullOrEmpty(tierName))
                {
                    float tierX = labelX + ImGui.CalcTextSize(hashStr).X + LofTheme.Px(5f);
                    if (tierX + ImGui.CalcTextSize(tierName).X <= colDeltaX - LofTheme.Px(4f))
                        draw.AddText(new Vector2(tierX, tY), LofTheme.U32(tierBaseCol with { W = tierAlpha * 0.90f }), tierName);
                }
                draw.PopClipRect();

                // Col 3: Delta (fixed 62px right-aligned)
                if (row.HasDelta)
                {
                    string deltaStr = LofUiText.FormatDelta(row.DeltaSec);
                    Vector4 dCol = row.DeltaSec <= 0.045f ? LofTheme.Lime : LofTheme.Crimson;
                    Vector2 dSz = ImGui.CalcTextSize(deltaStr);
                    draw.AddText(new Vector2(colDeltaX + colDeltaW - dSz.X - LofTheme.Px(4f), tY), LofTheme.U32(dCol), deltaStr);
                }
                else
                {
                    Vector2 dashSz = ImGui.CalcTextSize("-");
                    draw.AddText(new Vector2(colDeltaX + colDeltaW - dashSz.X - LofTheme.Px(4f), tY), LofTheme.U32(LofTheme.TextFaint), "-");
                }

                // Col 4: Time (fixed 58px right-aligned)
                if (row.HasTime)
                {
                    string timeStr = row.Collected
                        ? LofUiText.FormatClock(row.TimeSec)
                        : $"{row.TimeSec:F1}{_lblUnitSec}";
                    Vector4 tmCol = row.IsCurrent ? LofTheme.Cyan : LofTheme.TextMuted;
                    Vector2 tmSz = ImGui.CalcTextSize(timeStr);
                    draw.AddText(new Vector2(colTimeX + colTimeW - tmSz.X, tY), LofTheme.U32(tmCol), timeStr);
                }
                else
                {
                    Vector2 dashSz = ImGui.CalcTextSize("-");
                    draw.AddText(new Vector2(colTimeX + colTimeW - dashSz.X, tY), LofTheme.U32(LofTheme.TextFaint), "-");
                }
            }
            else
            {
                if ((i & 1) == 1)
                    draw.AddRectFilled(new Vector2(innerX, rMinY), new Vector2(innerX + innerW, rMaxY), LofTheme.U32(LofTheme.RowAlt));

                uint faintCol = LofTheme.U32(LofTheme.TextFaint with { W = 0.24f });
                Vector2 ordDashSz = ImGui.CalcTextSize("-");
                draw.AddText(new Vector2(innerX + LofTheme.Px(4f) + ((colOrderW - LofTheme.Px(6f) - ordDashSz.X) * 0.5f), tY), faintCol, "-");
                Vector2 shapeCenter = new(colShapeX + LofTheme.Px(6f) + shapeR, rMidY);
                LofWidgets.DrawTrophyShape(draw, shapeCenter, shapeR * 0.85f, TrophyTierKind.Silver, faintCol, filled: false, thickness: LofTheme.Px(1.1f));
                draw.AddText(new Vector2(colDeltaX + colDeltaW - ordDashSz.X - LofTheme.Px(4f), tY), faintCol, "-");
                draw.AddText(new Vector2(colTimeX + colTimeW - ordDashSz.X, tY), faintCol, "-");
            }

            y += rowH;
        }
    }

    private void DrawSummaryFooter(ImDrawListPtr draw, float innerX, float innerW, float y, LiveCourseStateSnapshot snap)
    {
        float rightEdge = innerX + innerW;

        // Left: label "Remaining" + Cyan ETA
        draw.AddText(new Vector2(innerX, y + LofTheme.Px(1f)), LofTheme.U32(LofTheme.TextMuted), _lblEta);

        string etaVal = snap.CurrentRoute != null ? $"{snap.RemainingEstimatedSeconds:F1}" : "-";
        const float etaScale = 1.24f;
        Vector2 etaValSz = LofWidgets.CalcHeroNumericSize(etaVal, etaScale);
        float etaBottomY = y + _cachedFooterH - etaValSz.Y - LofTheme.Px(1f);
        ImGui.SetCursorScreenPos(new Vector2(innerX, etaBottomY));
        LofWidgets.HeroNumericText(etaVal, etaScale, LofTheme.Cyan);
        if (snap.CurrentRoute != null)
        {
            Vector2 unitSz = ImGui.CalcTextSize(_lblUnitSec);
            draw.AddText(
                new Vector2(innerX + etaValSz.X + LofTheme.Px(2f), etaBottomY + etaValSz.Y - unitSz.Y - LofTheme.Px(1f)),
                LofTheme.U32(LofTheme.Cyan with { W = 0.85f }),
                _lblUnitSec);
        }

        // Right top: italic "Delta vs AI" + delta value (split unit so Korean renders cleanly)
        float liveDelta = _splitTracker.IsRunStarted ? _splitTracker.LiveDeltaSec : 0f;
        Vector4 dCol = !_splitTracker.IsRunStarted
            ? LofTheme.TextMuted
            : (liveDelta <= 0.045f ? LofTheme.Lime : LofTheme.Crimson);
        string dSign = _splitTracker.IsRunStarted
            ? (liveDelta > 0.045f ? "+" : (liveDelta < -0.045f ? "-" : ""))
            : "";
        string dNum = float.IsFinite(liveDelta) ? $"{dSign}{MathF.Abs(liveDelta):F1}" : "0.0";
        const float dTagScale = 1.12f;
        string dTag = $"\u0394 vs AI {dNum}";
        Vector2 dTagSz = LofWidgets.CalcHeroNumericSize(dTag, dTagScale);
        Vector2 dUnitSz = ImGui.CalcTextSize(_lblUnitSec);
        float dTotalW = dTagSz.X + LofTheme.Px(1f) + dUnitSz.X;
        float dX = rightEdge - dTotalW;
        float dY = y;
        ImGui.SetCursorScreenPos(new Vector2(dX, dY));
        LofWidgets.HeroNumericText(dTag, dTagScale, dCol);
        draw.AddText(
            new Vector2(dX + dTagSz.X + LofTheme.Px(1f), dY + dTagSz.Y - dUnitSz.Y - LofTheme.Px(1f)),
            LofTheme.U32(dCol),
            _lblUnitSec);

        // Right bottom: large italic "{collected}/10"
        int collected = Math.Clamp(snap.CollectedTrophyCount, 0, 10);
        string countStr = TrophyCountLabels[collected];
        const float countScale = 1.48f;
        Vector2 countSz = LofWidgets.CalcHeroNumericSize(countStr, countScale);
        float countY = y + _cachedFooterH - countSz.Y;
        ImGui.SetCursorScreenPos(new Vector2(rightEdge - countSz.X, countY));
        LofWidgets.HeroNumericText(countStr, countScale, LofTheme.TextStrong);
    }

    private void DrawBottomStatusLine(ImDrawListPtr draw, float innerX, float innerW, float y, float h, LiveCourseStateSnapshot snap)
    {
        FontAwesomeIcon icon;
        Vector4 color;
        string text;
        string? tooltip = null;

        bool hasPrecision = false;
        if (snap.NextManeuver is { } nm)
        {
            var edge = LofUiText.GetManeuverEdge(snap, nm);
            hasPrecision = LofUiText.ClassifyPrecisionWindow(nm, edge) != PrecisionWindowKind.None;
        }

        if (snap.Phase == LiveCoursePhase.GoalReached)
        {
            icon = FontAwesomeIcon.Trophy;
            color = LofTheme.Goal;
            text = _lblGoal;
        }
        else if (hasPrecision)
        {
            icon = FontAwesomeIcon.ExclamationTriangle;
            color = LofTheme.Amber;
            text = _lblPrecision;
            tooltip = LofUiText.LocalizedSpeedBadge(snap, _config.EnableDynamicSpeedRouting);
        }
        else if (!_config.EnableDynamicSpeedRouting && snap.SpeedWarning != MovementSpeedWarningKind.None)
        {
            icon = FontAwesomeIcon.ExclamationTriangle;
            color = LofTheme.Amber;
            text = snap.SpeedWarning == MovementSpeedWarningKind.SprintActive ? _lblWarnSprint : _lblWarnNoJog;
        }
        else
        {
            icon = FontAwesomeIcon.Bolt;
            color = LofUiText.SpeedStateColor(snap, _config.EnableDynamicSpeedRouting);
            text = LofUiText.LocalizedSpeedBadge(snap, _config.EnableDynamicSpeedRouting);
        }

        Vector2 iconSz = LofWidgets.IconSize(icon);
        float textH = ImGui.GetTextLineHeight();
        float midY = y + (h * 0.5f);

        ImGui.PushFont(UiBuilder.IconFont);
        draw.AddText(new Vector2(innerX, midY - (iconSz.Y * 0.5f)), LofTheme.U32(color), icon.ToIconString());
        ImGui.PopFont();

        float textX = innerX + iconSz.X + LofTheme.Px(6f);
        float maxTextW = MathF.Max(LofTheme.Px(20f), innerW - iconSz.X - LofTheme.Px(6f));
        draw.PushClipRect(new Vector2(textX, y), new Vector2(innerX + innerW, y + h), true);
        draw.AddText(new Vector2(textX, midY - (textH * 0.5f)), LofTheme.U32(color), text);
        draw.PopClipRect();

        if (!string.IsNullOrEmpty(tooltip) || ImGui.CalcTextSize(text).X > maxTextW + 0.5f)
        {
            ImGui.SetCursorScreenPos(new Vector2(innerX, y));
            ImGui.Dummy(new Vector2(innerW, h));
            if (ImGui.IsItemHovered())
                ImGui.SetTooltip(tooltip ?? text);
        }
    }

    private void DrawThinDivider(ImDrawListPtr draw, float innerX, float innerW, ref float y)
    {
        float halfGap = _cachedDividerGap * 0.5f;
        draw.AddLine(new Vector2(innerX, y + halfGap), new Vector2(innerX + innerW, y + halfGap), LofTheme.U32(LofTheme.Border), 1f);
        y += _cachedDividerGap;
    }

    private void EnsureLayoutCache()
    {
        float scale = MathF.Max(0.25f, ImGuiHelpers.GlobalScale);
        if (_cachedLang == Loc.Active && MathF.Abs(scale - _cachedScale) <= 0.005f && _cachedWinH > 0f)
            return;

        _cachedScale = scale;
        _cachedLang = Loc.Active;

        _lblStateAuto = Loc.T("hud.state_auto");
        _lblStateStep = Loc.T("hud.state_step");
        _lblStateManual = Loc.T("hud.state_manual");
        _lblStateStuck = Loc.T("hud.state_stuck");
        _lblWasdStop = Loc.T("hud.wasd_stop");
        _lblCmdStop = Loc.T("hud.cmd_stop");
        _lblIdentifying = Loc.T("course.identifying");
        _lblSolverDelta = Loc.T("course.solver_delta");
        _lblEta = Loc.T("course.eta");
        _lblUnitSec = Loc.T("unit.sec");
        _lblOpenMainTip = Loc.T("hud.open_main");
        _lblPrecision = Loc.T("badge.precision");
        _lblWarnNoJog = Loc.T("hud.warn_nojog");
        _lblWarnSprint = Loc.T("hud.warn_sprint");
        _lblGoal = Loc.T("hud.goal");
        _lblTierGold = Loc.T("tier.gold");
        _lblTierSilver = Loc.T("tier.silver");
        _lblTierBronze = Loc.T("tier.bronze");

        float lineH = ImGui.GetTextLineHeight();
        _solverDeltaW = ImGui.CalcTextSize(_lblSolverDelta).X;
        _cachedChipH = MathF.Max(LofTheme.Px(24f), lineH + LofTheme.Px(8f));
        _cachedHeaderH = MathF.Max(LofTheme.Px(20f), lineH + LofTheme.Px(4f));
        _cachedDividerGap = LofTheme.Px(7f);

        float rowsH = LofTheme.Px(RowHeightBase) * MaxSplitRows;
        float deltaTagH = LofWidgets.CalcHeroNumericSize("\u0394 vs AI +0.0", 1.12f).Y;
        float heroCountH = LofWidgets.CalcHeroNumericSize("10/10", 1.48f).Y;
        float etaValH = LofWidgets.CalcHeroNumericSize("99.9", 1.24f).Y;
        _cachedFooterH = MathF.Max(deltaTagH + heroCountH, lineH + etaValH + LofTheme.Px(2f)) + LofTheme.Px(2f);
        _cachedBarSlotH = LofTheme.Px(10f);
        _cachedStatusH = MathF.Max(LofTheme.Px(18f), lineH + LofTheme.Px(2f));

        float padY = LofTheme.Px(PanelPadYBase);
        _cachedPanelH = (padY * 2f)
            + _cachedHeaderH
            + _cachedDividerGap
            + rowsH
            + _cachedDividerGap
            + _cachedFooterH
            + _cachedBarSlotH
            + _cachedStatusH;

        float outerPadY = LofTheme.Px(OuterPadYBase);
        _cachedWinH = (outerPadY * 2f) + _cachedChipH + LofTheme.Px(ElementGapBase) + _cachedPanelH;
    }

    private string TierName(TrophyTierKind tier) => tier switch
    {
        TrophyTierKind.Gold => _lblTierGold,
        TrophyTierKind.Silver => _lblTierSilver,
        TrophyTierKind.Bronze => _lblTierBronze,
        _ => string.Empty,
    };

    private static Vector4 TierColor(TrophyTierKind tier) => tier switch
    {
        TrophyTierKind.Gold => LofTheme.TierGold,
        TrophyTierKind.Silver => LofTheme.TierSilver,
        TrophyTierKind.Bronze => LofTheme.TierBronze,
        _ => LofTheme.TextFaint,
    };

    private static string GetCachedNumber(int n)
    {
        if (n >= 0 && n < NumberLabels.Length)
            return NumberLabels[n];
        return n.ToString(CultureInfo.InvariantCulture);
    }

    private static string GetCachedHashNumber(int n)
    {
        if (n >= 0 && n < HashNumberLabels.Length)
            return HashNumberLabels[n];
        return $"#{n}";
    }

    private static string[] BuildNumberLabels(int max)
    {
        var arr = new string[max + 1];
        for (int i = 0; i <= max; i++)
            arr[i] = i.ToString(CultureInfo.InvariantCulture);
        return arr;
    }

    private static string[] BuildHashNumberLabels(int max)
    {
        var arr = new string[max + 1];
        for (int i = 0; i <= max; i++)
            arr[i] = $"#{i}";
        return arr;
    }

    private static string[] BuildTrophyCountLabels(int max)
    {
        var arr = new string[max + 1];
        for (int i = 0; i <= max; i++)
            arr[i] = $"{i}/{max}";
        return arr;
    }
}
