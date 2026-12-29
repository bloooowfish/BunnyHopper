using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Windowing;
using Dalamud.Plugin.Services;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.Runtime;
using LeapOfFaith.Recorder.UI.Theme;

namespace LeapOfFaith.Recorder.UI;

/// <summary>
/// Compact in-play HUD strip: course + trophy progress, ETA, next maneuver, AutoPilot state and stop button.
/// </summary>
public sealed class HudWindow : Window
{
    private const ImGuiWindowFlags BaseFlags =
        ImGuiWindowFlags.NoTitleBar |
        ImGuiWindowFlags.NoResize |
        ImGuiWindowFlags.AlwaysAutoResize |
        ImGuiWindowFlags.NoScrollbar |
        ImGuiWindowFlags.NoScrollWithMouse |
        ImGuiWindowFlags.NoCollapse |
        ImGuiWindowFlags.NoFocusOnAppearing |
        ImGuiWindowFlags.NoNav |
        ImGuiWindowFlags.NoDocking;

    private readonly Configuration _config;
    private readonly IClientState _clientState;
    private readonly LivePrototypeCoordinator _coordinator;
    private readonly Action _openMain;
    private int _pushedVars;
    private int _pushedColors;

    public HudWindow(Configuration config, IClientState clientState, LivePrototypeCoordinator coordinator, Action openMain)
        : base("Leap of Faith HUD###LofHud", BaseFlags, forceMainWindow: true)
    {
        _config = config;
        _clientState = clientState;
        _coordinator = coordinator;
        _openMain = openMain;
        IsOpen = true;
        RespectCloseHotkey = false;
        Position = new Vector2(80f, 220f);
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
        Flags = _config.HudLocked ? BaseFlags | ImGuiWindowFlags.NoMove : BaseFlags;
        LofTheme.PushForWindow();
        ImGui.PushStyleColor(ImGuiCol.WindowBg, LofTheme.Rail with { W = Math.Clamp(_config.HudBackgroundAlpha, 0.3f, 1f) });
        ImGui.PushStyleColor(ImGuiCol.Border, LofTheme.BorderStrong with { W = 0.9f });
        _pushedColors = 2;
        ImGui.PushStyleVar(ImGuiStyleVar.WindowRounding, LofTheme.Px(12f));
        ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, LofTheme.Px(11f, 9f));
        ImGui.PushStyleVar(ImGuiStyleVar.ItemSpacing, LofTheme.Px(6f, 6f));
        ImGui.PushStyleVar(ImGuiStyleVar.FramePadding, LofTheme.Px(7f, 3f));
        _pushedVars = 4;
    }

    public override void PostDraw()
    {
        ImGui.PopStyleVar(_pushedVars);
        ImGui.PopStyleColor(_pushedColors);
        LofTheme.PopForWindow();
    }

    public override void Draw()
    {
        var snap = _coordinator.LatestSnapshot;
        float width = LofTheme.Px(352f);
        float x0 = ImGui.GetCursorPosX();

        // Row 1: course pill + trophy dots + ETA
        string course = snap.VariantCode != null
            ? $"{LofUiText.MapName(_clientState.TerritoryType)} {snap.VariantCode}"
            : Loc.T("course.identifying");
        LofWidgets.Pill(course, LofTheme.Gold, filled: true, textColor: LofTheme.GoldHover);
        if (ImGui.IsItemClicked())
            _openMain();
        if (ImGui.IsItemHovered())
            ImGui.SetTooltip(Loc.T("hud.open_main"));
        ImGui.SameLine(0f, LofTheme.Px(8f));
        LofWidgets.MiniTrophyDots(LofUiText.BuildTrophyTokens(snap));

        string eta = snap.CurrentRoute != null ? $"{snap.RemainingEstimatedSeconds:F1}" : "-";
        float etaScale = 1.2f;
        Vector2 etaSz = LofWidgets.CalcLargeTextSize(eta, etaScale);
        float etaW = etaSz.X + LofTheme.Px(3f) + ImGui.CalcTextSize("s").X;
        float row1Right = ImGui.GetItemRectMax().X - ImGui.GetWindowPos().X;
        ImGui.SameLine(MathF.Max(row1Right + LofTheme.Px(8f), x0 + width - etaW));
        ImGui.SetCursorPosY(ImGui.GetCursorPosY() + ((ImGui.GetFrameHeight() - etaSz.Y) * 0.5f));
        LofWidgets.ValueWithUnit(eta, "s", etaScale);

        // Row 2: route progress
        int segCount = snap.CurrentRoute?.Segments.Count ?? 0;
        float frac = segCount > 0 ? Math.Clamp((float)snap.CurrentSegmentIndex / segCount, 0f, 1f) : 0f;
        if (snap.Phase == LiveCoursePhase.GoalReached)
            frac = 1f;
        LofWidgets.GradientBar(frac, width, 5f);

        // Row 3: next maneuver + autopilot
        var m = snap.NextManeuver;
        if (m != null)
        {
            string kind = $"{LofUiText.EdgeLabel(m.EdgeKind)} | {m.DistanceToTakeoffXZ:F1}y";
            LofWidgets.Pill(kind, LofTheme.EdgeColor(m.EdgeKind), filled: true);
            float degErr = m.HeadingErrorRad * (180f / MathF.PI);
            Vector4 yawCol = MathF.Abs(degErr) <= 8f ? LofTheme.Success : (MathF.Abs(degErr) <= 20f ? LofTheme.Warning : LofTheme.Danger);
            ImGui.SameLine(0f, LofTheme.Px(6f));
            ImGui.AlignTextToFramePadding();
            ImGui.TextColored(yawCol, $"{degErr:+0.0;-0.0;0.0}deg");
            if (m.MaxLiftoffSpeed > 0.1f)
            {
                bool inWindow = m.CurrentPlayerSpeedXZ >= m.MinLiftoffSpeed - 0.15f && m.CurrentPlayerSpeedXZ <= m.MaxLiftoffSpeed + 0.15f;
                ImGui.SameLine(0f, LofTheme.Px(6f));
                ImGui.TextColored(inWindow ? LofTheme.TextMuted : LofTheme.Warning, $"{m.CurrentPlayerSpeedXZ:F2} y/s");
            }
        }
        else
        {
            ImGui.AlignTextToFramePadding();
            ImGui.TextColored(LofTheme.TextMuted, snap.Phase == LiveCoursePhase.GoalReached ? Loc.T("hud.goal") : Loc.T("course.next_none"));
        }

        DrawAutoPilotControls(x0, width);

        // Optional warning / dynamic speed line
        if (_config.EnableDynamicSpeedRouting &&
            (snap.SprintRemainingSec > 0.05f || snap.HasMoonspore || snap.SpeedWarning == MovementSpeedWarningKind.NoJogBuff))
        {
            Vector4 speedCol = LofUiText.SpeedStateColor(snap, true);
            LofWidgets.Icon(FontAwesomeIcon.Bolt, speedCol);
            ImGui.SameLine(0f, LofTheme.Px(6f));
            ImGui.TextColored(speedCol, LofUiText.LocalizedSpeedBadge(snap, true));
        }
        else if (!_config.EnableDynamicSpeedRouting && snap.SpeedWarning != MovementSpeedWarningKind.None)
        {
            LofWidgets.Icon(FontAwesomeIcon.ExclamationTriangle, LofTheme.Warning);
            ImGui.SameLine(0f, LofTheme.Px(6f));
            ImGui.TextColored(LofTheme.Warning, snap.SpeedWarning == MovementSpeedWarningKind.SprintActive ? Loc.T("hud.warn_sprint") : Loc.T("hud.warn_nojog"));
        }

        ImGui.Dummy(new Vector2(width, 0f));
    }

    private void DrawAutoPilotControls(float x0, float width)
    {
        var mode = _coordinator.AutoPilotMode;
        bool running = mode != AutoPilotMode.Off;
        float small = ImGui.GetFrameHeight();

        if (running)
        {
            string stateText = mode == AutoPilotMode.StepSingleManeuver ? Loc.T("hud.step") : Loc.T("hud.auto");
            string stop = Loc.T("hud.stop");
            float stateW = ImGui.CalcTextSize(stateText).X + LofTheme.Px(29f);
            float stopW = LofWidgets.ButtonWidth(stop, FontAwesomeIcon.Stop);
            float total = stateW + LofTheme.Px(6f) + stopW;
            float prevRight = ImGui.GetItemRectMax().X - ImGui.GetWindowPos().X;
            ImGui.SameLine(MathF.Max(prevRight + LofTheme.Px(8f), x0 + width - total));
            LofWidgets.DotPill(stateText, LofTheme.Success);
            ImGui.SameLine(0f, LofTheme.Px(6f));
            if (LofWidgets.Button("##hud_stop", stop, LofButtonStyle.Danger, FontAwesomeIcon.Stop, heightOverride: small))
                _coordinator.StopAutoMove("Stopped from HUD");
        }
        else
        {
            bool canStart = _coordinator.MoveHooksActive && _coordinator.CacheLoaded;
            if (!canStart)
                return;
            string start = Loc.T("hud.start");
            float w = LofWidgets.ButtonWidth(start, FontAwesomeIcon.Play);
            float prevRight = ImGui.GetItemRectMax().X - ImGui.GetWindowPos().X;
            ImGui.SameLine(MathF.Max(prevRight + LofTheme.Px(8f), x0 + width - w));
            if (LofWidgets.Button("##hud_start", start, LofButtonStyle.Ghost, FontAwesomeIcon.Play, heightOverride: small))
                _coordinator.StartAutoContinuous();
        }
    }
}
