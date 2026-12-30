using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

public sealed partial class MainWindow
{
    private void DrawCourseAutoPilotControlCard(LiveCourseStateSnapshot snap, bool inLof)
    {
        var ap = _liveCoordinator.LatestAutoPilotOutput;
        var mode = _liveCoordinator.AutoPilotMode;
        bool running = mode != AutoPilotMode.Off;
        bool hooksOk = _liveCoordinator.MoveHooksActive;
        bool engineReady = _liveCoordinator.IsRouteEngineReady;
        bool canStart = hooksOk && inLof && engineReady;
        bool wasdStops = _config.PauseAutoMoveOnManualInput;
        bool paused = ap.SubState is AutoPilotSubState.PausedOnManualInput or AutoPilotSubState.PausedOnStepComplete or AutoPilotSubState.PausedOnGoal;
        bool stuck = !running && ap.SubState == AutoPilotSubState.PausedOnStuck;

        using (LofWidgets.Card("course_controls", 9f, tint: running ? LofTheme.Success with { W = 0.08f } : null))
        {
            float orb = LofTheme.Px(30f);
            Vector2 p = ImGui.GetCursorScreenPos();
            var draw = ImGui.GetWindowDrawList();
            Vector2 c = p + new Vector2(orb * 0.5f);
            (Vector4 orbCol, FontAwesomeIcon orbIcon) = running
                ? (LofTheme.Success, FontAwesomeIcon.Play)
                : stuck ? (LofTheme.Danger, FontAwesomeIcon.ExclamationTriangle)
                : paused ? (LofTheme.Warning, FontAwesomeIcon.Pause)
                : (LofTheme.TextMuted, FontAwesomeIcon.PowerOff);
            draw.AddCircleFilled(c, orb * 0.5f, LofTheme.U32(orbCol with { W = running || stuck || paused ? 0.16f : 0.08f }), 28);
            draw.AddCircle(c, (orb * 0.5f) - 0.5f, LofTheme.U32(orbCol with { W = 0.7f }), 28, 1.1f);
            ImGui.PushFont(UiBuilder.IconFont);
            string ic = orbIcon.ToIconString();
            Vector2 isz = ImGui.CalcTextSize(ic);
            draw.AddText(c - (isz * 0.5f), LofTheme.U32(orbCol), ic);
            ImGui.PopFont();
            ImGui.Dummy(new Vector2(orb, orb));

            ImGui.SameLine(0f, LofTheme.Px(10f));
            ImGui.BeginGroup();
            string title = running
                ? (mode == AutoPilotMode.StepSingleManeuver ? Loc.T("ap.title_step") : Loc.T("ap.title_running"))
                : (paused || stuck ? Loc.T("ap.title_paused") : Loc.T("ap.title_stopped"));
            ImGui.TextColored(LofTheme.TextStrong, title);
            string moveMode = _liveCoordinator.LegacyMoveMode ? Loc.T("ap.mode_legacy") : Loc.T("ap.mode_standard");
            string subtitle = _config.ResearchMode
                ? (running || paused || stuck
                    ? Loc.Tf("ap.subtitle", LofUiText.SubStateDoingLabel(ap.SubState), ap.ActiveSegmentIndex + 1, moveMode)
                    : (_stoppedByUser ? Loc.T("ap.stopped_by_user") : moveMode))
                : (running || paused || stuck
                    ? LofUiText.SubStateDoingLabel(ap.SubState)
                    : (_stoppedByUser ? Loc.T("ap.stopped_by_user") : Loc.T("ap.ready_idle")));
            ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(2f));
            ImGui.TextColored(LofTheme.TextMuted, subtitle);
            if (_config.ResearchMode && !string.IsNullOrEmpty(ap.StatusText) && ImGui.IsItemHovered())
                ImGui.SetTooltip(ap.StatusText);
            ImGui.EndGroup();

            if (snap.HasMoonspore)
            {
                ImGui.SameLine(0f, LofTheme.Px(10f));
                ImGui.SetCursorPosY(ImGui.GetCursorPosY() + MathF.Max(0f, (orb - ImGui.GetFrameHeight()) * 0.5f));
                LofWidgets.DotPill(Loc.Tf("course.moonspore", snap.MoonsporeRemainingSec), LofTheme.RouteBoost);
            }

            float gap = LofTheme.Px(6f);
            float groupGap = LofTheme.Px(10f);
            float btnH = ImGui.GetFrameHeight() + LofTheme.Px(2f);
            string replanLabel = Loc.T("course.replan");
            string resetLabel = Loc.T("course.reset");
            float replanW = LofWidgets.ButtonWidth(replanLabel, FontAwesomeIcon.Redo);
            float resetW = LofWidgets.ButtonWidth(resetLabel, FontAwesomeIcon.TrashAlt);

            string stop = Loc.T("ap.stop");
            string? stopHint = wasdStops ? Loc.T("hud.wasd_stop") : null;
            float stopHintW = stopHint != null ? ImGui.CalcTextSize(stopHint).X + LofTheme.Px(6f) : 0f;
            string start = Loc.T("ap.start");
            string step = Loc.T("ap.step");
            float apW = running
                ? LofWidgets.ButtonWidth(stop, FontAwesomeIcon.Stop) + stopHintW
                : LofWidgets.ButtonWidth(step, FontAwesomeIcon.StepForward) + gap + LofWidgets.ButtonWidth(start, FontAwesomeIcon.Play);

            float rightW = apW + groupGap + replanW + gap + resetW;
            bool sameRow = RightAlignBlock(rightW, gap * 2f);
            float btnY = sameRow ? ImGui.GetCursorPosY() + ((orb - btnH) * 0.5f) : ImGui.GetCursorPosY();

            ImGui.SetCursorPosY(btnY);
            if (running)
            {
                if (LofWidgets.Button("##ap_stop", stop, LofButtonStyle.Danger, FontAwesomeIcon.Stop, hint: stopHint))
                {
                    _stoppedByUser = true;
                    _liveCoordinator.StopAutoMove("Stopped from UI");
                }
            }
            else
            {
                if (LofWidgets.Button("##ap_step", step, LofButtonStyle.Default, FontAwesomeIcon.StepForward, disabled: !canStart))
                {
                    _stoppedByUser = false;
                    _liveCoordinator.StartAutoStep();
                }
                ImGui.SameLine(0f, gap);
                ImGui.SetCursorPosY(btnY);
                if (LofWidgets.Button("##ap_start", start, LofButtonStyle.Primary, FontAwesomeIcon.Play, disabled: !canStart))
                {
                    _stoppedByUser = false;
                    _liveCoordinator.StartAutoContinuous();
                }
            }

            ImGui.SameLine(0f, groupGap);
            ImGui.SetCursorPosY(btnY);
            if (LofWidgets.Button("##lof_replan", replanLabel, LofButtonStyle.Default, FontAwesomeIcon.Redo))
                _liveCoordinator.ForceReplan();

            ImGui.SameLine(0f, gap);
            ImGui.SetCursorPosY(btnY);
            if (LofWidgets.HoldButton("##lof_reset", resetLabel, LofButtonStyle.Danger, FontAwesomeIcon.TrashAlt, holdSeconds: 0.5f))
                _liveCoordinator.ResetSession();
            if (ImGui.IsItemHovered())
                ImGui.SetTooltip(Loc.T("course.reset_hold_tip"));

            if (!canStart && !running)
            {
                ImGui.Spacing();
                string reason = !hooksOk
                    ? Loc.Tf("ap.cannot_hooks", _liveCoordinator.MoveHookStatus)
                    : !inLof
                        ? Loc.T("ap.cannot_territory")
                        : (_liveCoordinator.HasZeroBakeContext ? Loc.T("ap.ready_zerobake_building") : Loc.T("ap.cannot_cache"));
                LofWidgets.Icon(FontAwesomeIcon.InfoCircle, LofTheme.Info);
                ImGui.SameLine(0f, LofTheme.Px(8f));
                LofWidgets.MutedWrapped(reason);
            }
        }

        if (!wasdStops)
        {
            LofWidgets.DrawInlineBanner("ap_warn_nowasd", FontAwesomeIcon.ExclamationTriangle, Loc.T("ap.warn_no_manual_pause"), LofTheme.Danger);
            ImGui.Dummy(new Vector2(0f, LofTheme.Px(2f)));
        }
    }

    private void DrawAutoPilotSettingsCards()
    {
        // Grouped Option Cards: Safety | Automation
        if (BeginColumns("##lofap_groups", 2, 1.0f, 1.0f))
        {
            ImGui.TableNextColumn();
            using (LofWidgets.Card("ap_group_safety", 10f))
            {
                LofWidgets.CardHeader(FontAwesomeIcon.ShieldAlt, Loc.T("ap.group_safety"));
                bool pauseManual = _config.PauseAutoMoveOnManualInput;
                if (LofWidgets.SettingRowToggle("ap_pause", Loc.T("ap.opt_pause"), Loc.T("ap.opt_pause_sub"), ref pauseManual))
                {
                    _config.PauseAutoMoveOnManualInput = pauseManual;
                    Save();
                }
            }

            ImGui.TableNextColumn();
            using (LofWidgets.Card("ap_group_auto", 10f))
            {
                LofWidgets.CardHeader(FontAwesomeIcon.Magic, Loc.T("ap.group_auto"));
                bool autoEntry = _config.AutoStartOnEntry;
                if (LofWidgets.SettingRowToggle("ap_autoentry", Loc.T("ap.opt_auto_entry"), Loc.T("ap.opt_auto_entry_sub"), ref autoEntry))
                {
                    _config.AutoStartOnEntry = autoEntry;
                    Save();
                }
                LofTheme.SubtleDivider();
                bool autoExit = _config.AutoExitOnGoal;
                if (LofWidgets.SettingRowToggle("ap_autoexit", Loc.T("ap.opt_auto_exit"), Loc.T("ap.opt_auto_exit_sub"), ref autoExit))
                {
                    _config.AutoExitOnGoal = autoExit;
                    Save();
                }
            }
            ImGui.EndTable();
        }

        // Full-width Driving card
        using (LofWidgets.Card("ap_group_drive", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.TachometerAlt, Loc.T("ap.group_drive"));
            bool dynSpeed = _config.EnableDynamicSpeedRouting;
            if (LofWidgets.SettingRowToggle("ap_dynspeed", Loc.T("ap.opt_dyn_speed"), Loc.T("ap.opt_dyn_speed_sub"), ref dynSpeed))
            {
                _config.EnableDynamicSpeedRouting = dynSpeed;
                Save();
            }
            LofTheme.SubtleDivider();
            bool autoSprint = _config.AutoUseSprint;
            if (LofWidgets.SettingRowToggle("ap_autosprint", Loc.T("ap.opt_auto_sprint"), Loc.T("ap.opt_auto_sprint_sub"), ref autoSprint))
            {
                _config.AutoUseSprint = autoSprint;
                Save();
            }
        }

        // ResearchMode-only collapsible Advanced / Lab card
        if (_config.ResearchMode)
        {
            using (LofWidgets.Card("ap_group_adv", 10f))
            {
                if (LofWidgets.Disclosure("ap_adv", Loc.T("ap.group_advanced"), ref _apAdvancedOpen, Loc.T("badge.lab"), LofTheme.Warning))
                {
                    ImGui.Spacing();
                    bool waitAck = _config.AutoMoveWaitForTrophyAck;
                    if (LofWidgets.SettingRowToggle("ap_ack", Loc.T("ap.opt_ack"), Loc.T("ap.opt_ack_sub"), ref waitAck))
                    {
                        _config.AutoMoveWaitForTrophyAck = waitAck;
                        Save();
                    }
                    LofTheme.SubtleDivider();
                    bool legacyOnly = _config.RequireLegacyMoveMode;
                    if (LofWidgets.SettingRowToggle("ap_legacyonly", Loc.T("ap.opt_legacy_only"), Loc.T("ap.opt_legacy_only_sub"), ref legacyOnly))
                    {
                        _config.RequireLegacyMoveMode = legacyOnly;
                        Save();
                    }
                    LofTheme.SubtleDivider();
                    bool closedLoop = _config.UseClosedLoopJumpDriver;
                    if (LofWidgets.SettingRowToggle(
                            "ap_closedloop",
                            Loc.T("ap.opt_closed_loop"),
                            Loc.T("ap.opt_closed_loop_sub"),
                            ref closedLoop,
                            badge: Loc.T("badge.experimental"),
                            badgeColor: LofTheme.Warning))
                    {
                        _config.UseClosedLoopJumpDriver = closedLoop;
                        Save();
                    }
                }
            }
        }
    }
}
