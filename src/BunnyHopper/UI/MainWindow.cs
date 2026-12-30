using System;
using System.Collections.Generic;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Windowing;
using Dalamud.Plugin.Services;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.Capture;
using BunnyHopper.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

/// <summary>
/// Main plugin window: top BUNNYHOPPER header bar (Course, Display, Research)
/// and obsidian themed content cards.
/// </summary>
public sealed partial class MainWindow : Window
{
    private enum Section
    {
        Course = 0,
        Display = 1,
        Research = 2,
    }

    private readonly Configuration _config;
    private readonly IClientState _clientState;
    private readonly ZonePacketCapture _packetCapture;
    private readonly TelemetryCaptureManager _captureManager;
    private readonly LivePrototypeCoordinator _liveCoordinator;
    private readonly SolverSplitTracker _splitTracker;
    private readonly Action _saveConfig;

    private Section _section = Section.Course;
    private int _researchSubTab = 0;
    private bool _apSettingsOpen = false;
    private bool _apAdvancedOpen = false;
    private bool _stoppedByUser = false;
    private string _dirInput;
    private string _cachePathInput;

    // Reusable per-frame buffers (zero allocation at 60Hz)
    private readonly List<(string Text, Vector4 Color, bool Filled, Vector4? TextColor)> _statusPills = new(4);
    private readonly List<(string Text, Vector4 Color)> _legendItems = new(6);
    private UiLanguage? _legendLang;
    private readonly string[] _researchTabLabels = new string[2];
    private UiLanguage? _researchTabLang;
    private readonly string[] _rangeLabels = new string[2];
    private UiLanguage? _rangeLang;
    private static readonly string[] LangLabels = ["English", "\uD55C\uAD6D\uC5B4"];

    public MainWindow(
        Configuration config,
        IClientState clientState,
        ZonePacketCapture packetCapture,
        TelemetryCaptureManager captureManager,
        LivePrototypeCoordinator liveCoordinator,
        SolverSplitTracker splitTracker,
        Action saveConfig)
        : base("BunnyHopper###BunnyHopperMain")
    {
        _config = config;
        _clientState = clientState;
        _packetCapture = packetCapture;
        _captureManager = captureManager;
        _liveCoordinator = liveCoordinator;
        _splitTracker = splitTracker;
        _saveConfig = saveConfig;
        _dirInput = config.OutputDirectory;
        _cachePathInput = config.RuntimeCachePath;

        Size = new Vector2(900f, 600f);
        SizeCondition = ImGuiCond.FirstUseEver;
        SizeConstraints = new WindowSizeConstraints
        {
            MinimumSize = new Vector2(620f, 440f),
            MaximumSize = new Vector2(1800f, 1400f),
        };
        RespectCloseHotkey = true;
    }

    public override void PreDraw()
    {
        WindowName = $"{Loc.T("win.main")}###BunnyHopperMain";
        LofTheme.PushForWindow();
    }

    public override void PostDraw() => LofTheme.PopForWindow();

    public override void Draw()
    {
        LofTheme.TitleBarAccent();
        using var content = LofTheme.WindowContent();

        if (_config.ResearchMode)
            RecordAutoPilotHistory();
        _splitTracker.Update(_liveCoordinator.LatestSnapshot, _liveCoordinator.LivePlayerPosition, _liveCoordinator.LivePlayerSpeedXZ);

        if (_liveCoordinator.AutoPilotMode != AutoPilotMode.Off)
            _stoppedByUser = false;

        DrawHeaderBar();

        ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, LofTheme.Px(4f, 4f));
        if (ImGui.BeginChild("##LofContent", Vector2.Zero, false, ImGuiWindowFlags.AlwaysUseWindowPadding))
        {
            switch (_section)
            {
                case Section.Course: DrawCourseSection(); break;
                case Section.Display: DrawDisplaySection(); break;
                case Section.Research: DrawResearchSection(); break;
            }
        }
        ImGui.EndChild();
        ImGui.PopStyleVar();
    }

    // ------------------------------------------------------------------ top header bar

    private void DrawHeaderBar()
    {
        float headerH = LofTheme.Px(40f);
        Vector2 startScreen = ImGui.GetCursorScreenPos();
        float fullW = MathF.Max(LofTheme.Px(200f), ImGui.GetContentRegionAvail().X);
        var draw = ImGui.GetWindowDrawList();

        // Fill header background across the window inner width + 1px bottom BorderStrong
        draw.AddRectFilled(
            startScreen,
            new Vector2(startScreen.X + fullW, startScreen.Y + headerH),
            LofTheme.U32(LofTheme.Rail));
        draw.AddLine(
            new Vector2(startScreen.X, startScreen.Y + headerH - 0.5f),
            new Vector2(startScreen.X + fullW, startScreen.Y + headerH - 0.5f),
            LofTheme.U32(LofTheme.BorderStrong),
            1f);

        // Left: BUNNYHOPPER wordmark
        const float wordScale = 1.15f;
        Vector2 bunnySz = LofWidgets.CalcHeroNumericSize("BUNNY", wordScale);
        Vector2 hopperSz = LofWidgets.CalcHeroNumericSize("HOPPER", wordScale);
        float wordH = MathF.Max(bunnySz.Y, hopperSz.Y);
        float wordY = (headerH - wordH) * 0.5f;

        float curX = startScreen.X + LofTheme.Px(12f);
        ImGui.SetCursorScreenPos(new Vector2(curX, startScreen.Y + wordY));
        LofWidgets.HeroNumericText("BUNNY", wordScale, LofTheme.TextStrong);
        curX += bunnySz.X + LofTheme.Px(1f);

        ImGui.SetCursorScreenPos(new Vector2(curX, startScreen.Y + wordY));
        LofWidgets.HeroNumericText("HOPPER", wordScale, LofTheme.Lime);
        curX += hopperSz.X + LofTheme.Px(14f);

        // Vertical hairline divider after brand
        draw.AddLine(
            new Vector2(curX, startScreen.Y + LofTheme.Px(10f)),
            new Vector2(curX, startScreen.Y + headerH - LofTheme.Px(10f)),
            LofTheme.U32(LofTheme.BorderStrong),
            1f);
        curX += LofTheme.Px(8f);

        // Center-left: 1-line top tabs
        var snap = _liveCoordinator.LatestSnapshot;
        bool inCourse = snap.Phase is LiveCoursePhase.WaitingForTrophies or LiveCoursePhase.Active or LiveCoursePhase.InLaunchFlight or LiveCoursePhase.GoalReached;
        Vector4? courseDot = snap.Phase switch
        {
            LiveCoursePhase.Active or LiveCoursePhase.InLaunchFlight => LofTheme.Success,
            LiveCoursePhase.WaitingForTrophies => LofTheme.Lime,
            LiveCoursePhase.GoalReached => LofTheme.Cyan,
            _ => null,
        };
        bool apOn = _liveCoordinator.AutoPilotMode != AutoPilotMode.Off;
        bool capturing = _captureManager.IsCapturing;

        ImGui.SetCursorScreenPos(new Vector2(curX, startScreen.Y));
        if (LofWidgets.TopTab("##loftop_course", Loc.T("nav.course"), _section == Section.Course, headerH,
                dotColor: courseDot, badge: apOn ? Loc.T("badge.on") : null, badgeColor: LofTheme.Lime))
            _section = Section.Course;
        curX = ImGui.GetItemRectMax().X;

        ImGui.SetCursorScreenPos(new Vector2(curX, startScreen.Y));
        if (LofWidgets.TopTab("##loftop_disp", Loc.T("nav.display"), _section == Section.Display, headerH))
            _section = Section.Display;
        curX = ImGui.GetItemRectMax().X;

        ImGui.SetCursorScreenPos(new Vector2(curX, startScreen.Y));
        if (_config.ResearchMode)
        {
            if (LofWidgets.TopTab("##loftop_research", Loc.T("nav.research"), _section == Section.Research, headerH,
                    badge: capturing ? "REC" : null, badgeColor: LofTheme.Crimson))
                _section = Section.Research;
        }
        else
        {
            if (LofWidgets.TopTab("##loftop_research_locked", Loc.T("nav.lab_short"), _section == Section.Research, headerH,
                    dimmed: true, icon: FontAwesomeIcon.Lock))
                _section = Section.Research;
        }
        float tabsRightX = ImGui.GetItemRectMax().X;

        // Right-aligned live status pills & version
        string verText = $"v{Plugin.PluginVersion}";
        Vector2 verSz = ImGui.CalcTextSize(verText);
        float rightX = startScreen.X + fullW - LofTheme.Px(12f);

        float verX = rightX - verSz.X;
        if (verX > tabsRightX + LofTheme.Px(12f))
        {
            draw.AddText(
                new Vector2(verX, startScreen.Y + ((headerH - verSz.Y) * 0.5f)),
                LofTheme.U32(LofTheme.TextMuted),
                verText);
            rightX = verX - LofTheme.Px(10f);
        }

        if (inCourse && rightX > tabsRightX + LofTheme.Px(20f))
        {
            string mapName = LofUiText.MapName(_clientState.TerritoryType);
            string coursePill = snap.VariantCode != null ? $"{mapName} {snap.VariantCode}" : mapName;
            Vector2 cpSz = ImGui.CalcTextSize(coursePill);
            float cpW = cpSz.X + LofTheme.Px(16f);
            float cpH = cpSz.Y + LofTheme.Px(6f);
            if (rightX - cpW > tabsRightX + LofTheme.Px(8f))
            {
                Vector2 cpMin = new(rightX - cpW, startScreen.Y + ((headerH - cpH) * 0.5f));
                draw.AddRectFilled(cpMin, cpMin + new Vector2(cpW, cpH), LofTheme.U32(LofTheme.LimeSoft), LofTheme.Px(LofTheme.RadiusSm));
                draw.AddRect(cpMin, cpMin + new Vector2(cpW, cpH), LofTheme.U32(LofTheme.Lime with { W = 0.72f }), LofTheme.Px(LofTheme.RadiusSm));
                draw.AddText(new Vector2(cpMin.X + LofTheme.Px(8f), cpMin.Y + LofTheme.Px(3f)), LofTheme.U32(LofTheme.Lime), coursePill);
                rightX = cpMin.X - LofTheme.Px(8f);
            }
        }

        if (!_config.ResearchMode && capturing && rightX > tabsRightX + LofTheme.Px(20f))
        {
            const string recText = "REC";
            Vector2 recSz = ImGui.CalcTextSize(recText);
            float recW = recSz.X + LofTheme.Px(14f);
            float recH = recSz.Y + LofTheme.Px(6f);
            if (rightX - recW > tabsRightX + LofTheme.Px(8f))
            {
                Vector2 recMin = new(rightX - recW, startScreen.Y + ((headerH - recH) * 0.5f));
                draw.AddRectFilled(recMin, recMin + new Vector2(recW, recH), LofTheme.U32(LofTheme.CrimsonSoft), LofTheme.Px(LofTheme.RadiusSm));
                draw.AddRect(recMin, recMin + new Vector2(recW, recH), LofTheme.U32(LofTheme.Crimson with { W = 0.8f }), LofTheme.Px(LofTheme.RadiusSm));
                draw.AddText(new Vector2(recMin.X + LofTheme.Px(7f), recMin.Y + LofTheme.Px(3f)), LofTheme.U32(LofTheme.Crimson), recText);
            }
        }

        // Advance cursor below the header bar
        ImGui.SetCursorScreenPos(new Vector2(startScreen.X, startScreen.Y + headerH));
        ImGui.Dummy(new Vector2(fullW, 0f));
    }

    // ------------------------------------------------------------------ shared helpers

    private void Save() => _saveConfig();

    private static bool BeginColumns(string id, int count, params float[] weights)
    {
        if (!ImGui.BeginTable(id, count, ImGuiTableFlags.SizingStretchProp | ImGuiTableFlags.NoSavedSettings))
            return false;
        for (int i = 0; i < count; i++)
            ImGui.TableSetupColumn($"c{i}", ImGuiTableColumnFlags.WidthStretch, i < weights.Length ? weights[i] : 1f);
        ImGui.TableNextRow();
        return true;
    }

    /// <summary>Column count for an even tile grid: as many as fit, preferring counts that divide the items evenly.</summary>
    private static int GridColumns(int count, float minItemWidth)
    {
        float avail = ImGui.GetContentRegionAvail().X;
        float gap = LofTheme.Px(8f);
        int maxCols = Math.Clamp((int)((avail + gap) / (LofTheme.Px(minItemWidth) + gap)), 1, Math.Max(1, count));
        if (maxCols >= count || maxCols <= 2)
            return maxCols;
        for (int c = maxCols; c >= 2; c--)
        {
            if (count % c == 0)
                return c;
        }
        return maxCols;
    }

    /// <summary>Equal-width tile grid; call ImGui.TableNextColumn() before each tile (wraps rows automatically).</summary>
    private static bool BeginGrid(string id, int count, float minItemWidth)
    {
        int cols = GridColumns(count, minItemWidth);
        if (!ImGui.BeginTable(id, cols, ImGuiTableFlags.SizingStretchSame | ImGuiTableFlags.NoSavedSettings))
            return false;
        for (int i = 0; i < cols; i++)
            ImGui.TableSetupColumn($"g{i}", ImGuiTableColumnFlags.WidthStretch, 1f);
        return true;
    }

    /// <summary>
    /// Places a right-aligned block of the given width on the current line if it fits after the last item,
    /// otherwise on a new line. Returns true when it stayed on the same line.
    /// </summary>
    private static bool RightAlignBlock(float blockWidth, float gap)
    {
        float lastRight = ImGui.GetItemRectMax().X - ImGui.GetWindowPos().X;
        float targetX = ImGui.GetContentRegionMax().X - blockWidth;
        if (targetX >= lastRight + gap)
        {
            ImGui.SameLine(targetX);
            return true;
        }

        ImGui.SetCursorPosX(MathF.Max(ImGui.GetCursorPosX(), targetX));
        return false;
    }

    private static void StatTile(string id, string label, string value, string unit = "", string? foot = null, Vector4? valueColor = null, Vector4? footColor = null)
    {
        using (LofWidgets.Card(id, 10f))
        {
            LofWidgets.Faint(label);
            LofWidgets.ValueWithUnit(value, unit, 1.3f, valueColor, useNumericFont: true);
            if (!string.IsNullOrEmpty(foot))
                ImGui.TextColored(footColor ?? LofTheme.TextMuted, foot);
        }
    }

    // AutoPilot sub-state history (for the timeline strip)
    private readonly List<(double Time, AutoPilotSubState State)> _apHistory = new(2048);
    private const double ApHistorySeconds = 20.0;

    private void RecordAutoPilotHistory()
    {
        double now = ImGui.GetTime();
        var sub = _liveCoordinator.AutoPilotMode != AutoPilotMode.Off
            ? _liveCoordinator.LatestAutoPilotOutput.SubState
            : AutoPilotSubState.Idle;
        if (_apHistory.Count == 0 ? sub != AutoPilotSubState.Idle : _apHistory[^1].State != sub)
            _apHistory.Add((now, sub));

        int drop = 0;
        while (drop < _apHistory.Count - 1 && _apHistory[drop + 1].Time < now - ApHistorySeconds)
            drop++;
        if (drop > 0)
            _apHistory.RemoveRange(0, drop);
    }
}
