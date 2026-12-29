using System;
using System.Collections.Generic;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Windowing;
using Dalamud.Plugin.Services;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.Capture;
using LeapOfFaith.Recorder.Runtime;
using LeapOfFaith.Recorder.UI.Theme;

namespace LeapOfFaith.Recorder.UI;

/// <summary>
/// Main plugin window: left navigation rail (Course, AutoPilot, Display, Recorder, Diagnostics) and themed content cards.
/// </summary>
public sealed partial class MainWindow : Window
{
    private enum Section
    {
        Course = 0,
        AutoPilot = 1,
        Display = 2,
        Recorder = 3,
        Diagnostics = 4,
    }

    private readonly Configuration _config;
    private readonly IClientState _clientState;
    private readonly ZonePacketCapture _packetCapture;
    private readonly TelemetryCaptureManager _captureManager;
    private readonly LivePrototypeCoordinator _liveCoordinator;
    private readonly Action _saveConfig;

    private Section _section = Section.Course;
    private string _dirInput;
    private string _cachePathInput;

    public MainWindow(
        Configuration config,
        IClientState clientState,
        ZonePacketCapture packetCapture,
        TelemetryCaptureManager captureManager,
        LivePrototypeCoordinator liveCoordinator,
        Action saveConfig)
        : base("Leap of Faith###LofRecorderMain")
    {
        _config = config;
        _clientState = clientState;
        _packetCapture = packetCapture;
        _captureManager = captureManager;
        _liveCoordinator = liveCoordinator;
        _saveConfig = saveConfig;
        _dirInput = config.OutputDirectory;
        _cachePathInput = config.RuntimeCachePath;

        Size = new Vector2(880f, 640f);
        SizeCondition = ImGuiCond.FirstUseEver;
        SizeConstraints = new WindowSizeConstraints
        {
            MinimumSize = new Vector2(680f, 460f),
            MaximumSize = new Vector2(1800f, 1400f),
        };
        RespectCloseHotkey = true;
    }

    public override void PreDraw()
    {
        WindowName = $"{Loc.T("win.main")}###LofRecorderMain";
        LofTheme.PushForWindow();
    }

    public override void PostDraw() => LofTheme.PopForWindow();

    public override void Draw()
    {
        LofTheme.TitleBarAccent();
        using var content = LofTheme.WindowContent();

        RecordAutoPilotHistory();

        float railWidth = LofTheme.Px(196f);
        ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, LofTheme.Px(12f, 12f));
        const ImGuiWindowFlags railFlags = ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse | ImGuiWindowFlags.AlwaysUseWindowPadding;
        if (ImGui.BeginChild("##LofRail", new Vector2(railWidth, 0f), false, railFlags))
            DrawRail();
        ImGui.EndChild();
        ImGui.PopStyleVar();

        ImGui.SameLine(0f, LofTheme.Px(12f));
        ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, LofTheme.Px(4f, 2f));
        if (ImGui.BeginChild("##LofContent", Vector2.Zero, false, ImGuiWindowFlags.AlwaysUseWindowPadding))
        {
            switch (_section)
            {
                case Section.Course: DrawCourseSection(); break;
                case Section.AutoPilot: DrawAutoPilotSection(); break;
                case Section.Display: DrawDisplaySection(); break;
                case Section.Recorder: DrawRecorderSection(); break;
                case Section.Diagnostics: DrawDiagnosticsSection(); break;
            }
        }
        ImGui.EndChild();
        ImGui.PopStyleVar();
    }

    // ------------------------------------------------------------------ rail

    private void DrawRail()
    {
        DrawRailBackground();

        // Brand block
        Vector2 logoPos = ImGui.GetCursorScreenPos();
        float logo = LofTheme.Px(28f);
        var draw = ImGui.GetWindowDrawList();
        LofWidgets.GradientRoundedRect(draw, logoPos, logoPos + new Vector2(logo, logo), LofTheme.Gold, LofTheme.Sky, LofTheme.Px(7f), 14);
        draw.AddRect(logoPos, logoPos + new Vector2(logo, logo), LofTheme.U32(new Vector4(1f, 1f, 1f, 0.14f)), LofTheme.Px(7f));
        ImGui.PushFont(UiBuilder.IconFont);
        string icon = FontAwesomeIcon.Trophy.ToIconString();
        Vector2 isz = ImGui.CalcTextSize(icon);
        draw.AddText(logoPos + ((new Vector2(logo, logo) - isz) * 0.5f), LofTheme.U32(LofTheme.Ink), icon);
        ImGui.PopFont();
        ImGui.Dummy(new Vector2(logo, logo));
        ImGui.SameLine(0f, LofTheme.Px(9f));
        ImGui.BeginGroup();
        ImGui.TextColored(LofTheme.TextStrong, "Leap of Faith");
        ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(4f));
        ImGui.TextColored(LofTheme.TextFaint, Loc.T("nav.subtitle"));
        ImGui.EndGroup();

        ImGui.Spacing();
        LofTheme.GradientDivider();

        float w = MathF.Max(60f, ImGui.GetContentRegionAvail().X);
        var snap = _liveCoordinator.LatestSnapshot;
        Vector4? courseDot = snap.Phase switch
        {
            LiveCoursePhase.Active or LiveCoursePhase.InLaunchFlight => LofTheme.Success,
            LiveCoursePhase.WaitingForTrophies => LofTheme.Gold,
            LiveCoursePhase.GoalReached => LofTheme.Sky,
            _ => null,
        };
        bool apOn = _liveCoordinator.AutoPilotMode != AutoPilotMode.Off;

        NavEntry(Section.Course, FontAwesomeIcon.Flag, Loc.T("nav.course"), w, courseDot);
        NavEntry(Section.AutoPilot, FontAwesomeIcon.Robot, Loc.T("nav.autopilot"), w, null, apOn ? Loc.T("badge.on") : null, LofTheme.Success);
        NavEntry(Section.Display, FontAwesomeIcon.LayerGroup, Loc.T("nav.display"), w);
        NavEntry(Section.Recorder, FontAwesomeIcon.DotCircle, Loc.T("nav.recorder"), w, null, _captureManager.IsCapturing ? "REC" : null, LofTheme.Danger);
        NavEntry(Section.Diagnostics, FontAwesomeIcon.Wrench, Loc.T("nav.diagnostics"), w);

        DrawRailFooter(w, snap);
    }

    private void NavEntry(Section s, FontAwesomeIcon icon, string label, float width, Vector4? dot = null, string? badge = null, Vector4? badgeColor = null)
    {
        if (LofWidgets.NavItem($"##lofnav_{(int)s}", icon, label, _section == s, width, dot, badge, badgeColor))
            _section = s;
    }

    private void DrawRailFooter(float width, LiveCourseStateSnapshot snap)
    {
        float lineH = ImGui.GetTextLineHeightWithSpacing();
        float footerH = (lineH * 4f) + LofTheme.Px(14f);
        float targetY = ImGui.GetWindowHeight() - ImGui.GetStyle().WindowPadding.Y - footerH;
        if (ImGui.GetCursorPosY() + LofTheme.Px(8f) > targetY)
            return;

        ImGui.SetCursorPosY(targetY);
        LofTheme.SubtleDivider();
        ImGui.Dummy(new Vector2(0f, LofTheme.Px(2f)));

        bool pktOk = _packetCapture.ZoneRxActive && snap.PacketTrackingActive;
        LofWidgets.StatusLine(
            Loc.T("rail.packets"),
            pktOk ? Loc.T("status.ok") : (_packetCapture.ZoneRxActive ? Loc.T("status.idle") : Loc.T("status.off")),
            pktOk ? LofTheme.Success : (_packetCapture.ZoneRxActive ? LofTheme.TextFaint : LofTheme.Danger),
            width: width);

        LofWidgets.StatusLine(
            Loc.T("rail.cache"),
            _liveCoordinator.CacheLoaded ? Loc.Tf("rail.cache_value", _liveCoordinator.CacheTableCount) : Loc.T("status.off"),
            _liveCoordinator.CacheLoaded ? LofTheme.Success : LofTheme.Danger,
            width: width);

        bool inCourse = snap.Phase is LiveCoursePhase.WaitingForTrophies or LiveCoursePhase.Active or LiveCoursePhase.InLaunchFlight;
        (string moveText, Vector4 moveDot, Vector4 moveCol, string? moveTip) = !inCourse
            ? ("-", LofTheme.TextFaint, LofTheme.TextFaint, null)
            : !string.IsNullOrEmpty(snap.ActiveSpeedStateLabel)
                ? (LofUiText.CompactSpeedLabel(snap, _config.EnableDynamicSpeedRouting),
                   LofUiText.SpeedStateColor(snap, _config.EnableDynamicSpeedRouting),
                   LofUiText.SpeedStateColor(snap, _config.EnableDynamicSpeedRouting),
                   LofUiText.LocalizedSpeedBadge(snap, _config.EnableDynamicSpeedRouting))
                : snap.SpeedWarning switch
            {
                MovementSpeedWarningKind.NoJogBuff => (Loc.T("move.no_jog"), LofTheme.Warning, LofTheme.Warning, (string?)null),
                MovementSpeedWarningKind.SprintActive => (Loc.T("move.sprint"), LofTheme.Warning, LofTheme.Warning, (string?)null),
                _ => (Loc.T("move.jog"), LofTheme.Success, LofTheme.TextStrong, (string?)null),
            };
        LofWidgets.StatusLine(Loc.T("rail.movement"), moveText, moveDot, moveCol, width, moveTip);

        ImGui.TextColored(LofTheme.TextFaint, $"v{Plugin.PluginVersion}");
    }

    private static void DrawRailBackground()
    {
        Vector2 min = ImGui.GetWindowPos();
        Vector2 max = min + ImGui.GetWindowSize();
        float rounding = LofTheme.Px(LofTheme.RadiusLg);
        var draw = ImGui.GetWindowDrawList();
        draw.AddRectFilled(min, max, LofTheme.U32(LofTheme.Rail), rounding);

        Vector2 start = min + new Vector2(1f, 1f);
        float peakY = MathF.Min(max.Y - 1f, min.Y + LofTheme.Px(36f));
        float endY = MathF.Min(max.Y - 1f, min.Y + MathF.Min(LofTheme.Px(150f), (max.Y - min.Y) * 0.45f));
        uint zero = LofTheme.U32(LofTheme.Gold with { W = 0f });
        uint peak = LofTheme.U32(LofTheme.Gold with { W = 0.08f });
        uint skyZero = LofTheme.U32(LofTheme.Sky with { W = 0f });
        if (peakY > start.Y + 1f && endY > peakY + 1f)
        {
            draw.AddRectFilledMultiColor(start, new Vector2(max.X - 1f, peakY), zero, zero, peak, peak);
            draw.AddRectFilledMultiColor(new Vector2(start.X, peakY), new Vector2(max.X - 1f, endY), peak, peak, skyZero, skyZero);
        }

        draw.AddRect(min, max, LofTheme.U32(LofTheme.Border), rounding);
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
            LofWidgets.ValueWithUnit(value, unit, 1.3f, valueColor);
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
