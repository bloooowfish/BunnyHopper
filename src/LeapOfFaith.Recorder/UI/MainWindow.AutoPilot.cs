using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.UI.Theme;

namespace LeapOfFaith.Recorder.UI;

public sealed partial class MainWindow
{
    private void DrawAutoPilotSection()
    {
        var ap = _liveCoordinator.LatestAutoPilotOutput;
        var mode = _liveCoordinator.AutoPilotMode;
        bool running = mode != AutoPilotMode.Off;
        bool hooksOk = _liveCoordinator.MoveHooksActive;
        bool inLof = LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(_clientState.TerritoryType);
        bool canStart = hooksOk && inLof && _liveCoordinator.CacheLoaded;
        var snap = _liveCoordinator.LatestSnapshot;
        bool paused = ap.SubState is AutoPilotSubState.PausedOnManualInput or AutoPilotSubState.PausedOnStepComplete or AutoPilotSubState.PausedOnGoal;
        bool stuck = !running && ap.SubState == AutoPilotSubState.PausedOnStuck;

        LofWidgets.PageHeader(Loc.T("nav.autopilot"), Loc.T("page.autopilot_sub"));

        using (LofWidgets.Card("ap_status", 14f, tint: running ? LofTheme.Success with { W = 0.08f } : null))
        {
            // Status orb: running = green play, paused = amber pause, stuck = red warning, stopped = neutral power.
            float orb = LofTheme.Px(40f);
            Vector2 p = ImGui.GetCursorScreenPos();
            var draw = ImGui.GetWindowDrawList();
            Vector2 c = p + new Vector2(orb * 0.5f);
            (Vector4 orbCol, FontAwesomeIcon orbIcon) = running
                ? (LofTheme.Success, FontAwesomeIcon.Play)
                : stuck ? (LofTheme.Danger, FontAwesomeIcon.ExclamationTriangle)
                : paused ? (LofTheme.Warning, FontAwesomeIcon.Pause)
                : (LofTheme.TextMuted, FontAwesomeIcon.PowerOff);
            draw.AddCircleFilled(c, orb * 0.5f, LofTheme.U32(orbCol with { W = running || stuck || paused ? 0.16f : 0.08f }), 32);
            draw.AddCircle(c, (orb * 0.5f) - 0.5f, LofTheme.U32(orbCol with { W = 0.7f }), 32, 1.2f);
            ImGui.PushFont(UiBuilder.IconFont);
            string ic = orbIcon.ToIconString();
            Vector2 isz = ImGui.CalcTextSize(ic);
            draw.AddText(c - (isz * 0.5f), LofTheme.U32(orbCol), ic);
            ImGui.PopFont();
            ImGui.Dummy(new Vector2(orb, orb));

            ImGui.SameLine(0f, LofTheme.Px(12f));
            ImGui.BeginGroup();
            string title = running
                ? (mode == AutoPilotMode.StepSingleManeuver ? Loc.T("ap.title_step") : Loc.T("ap.title_running"))
                : (paused || stuck ? Loc.T("ap.title_paused") : Loc.T("ap.title_stopped"));
            LofWidgets.LargeText(title, 1.12f, LofTheme.TextStrong);
            string moveMode = _liveCoordinator.LegacyMoveMode ? Loc.T("ap.mode_legacy") : Loc.T("ap.mode_standard");
            string subtitle = running || paused || stuck
                ? Loc.Tf("ap.subtitle", LofUiText.SubStateLabel(ap.SubState), ap.ActiveSegmentIndex + 1, moveMode)
                : moveMode;
            ImGui.TextColored(LofTheme.TextMuted, subtitle);
            ImGui.EndGroup();

            // Action buttons: right-aligned on the title row when they fit, otherwise on their own row.
            float gap = LofTheme.Px(8f);
            if (running)
            {
                string stop = Loc.T("ap.stop");
                float w = LofWidgets.ButtonWidth(stop, FontAwesomeIcon.Stop) + ImGui.CalcTextSize("WASD").X + LofTheme.Px(6f);
                if (RightAlignBlock(w, gap * 2f))
                    ImGui.SetCursorPosY(ImGui.GetCursorPosY() + ((orb - ImGui.GetFrameHeight()) * 0.5f) - LofTheme.Px(1f));
                if (LofWidgets.Button("##ap_stop", stop, LofButtonStyle.Danger, FontAwesomeIcon.Stop, hint: "WASD"))
                    _liveCoordinator.StopAutoMove("Stopped from UI");
            }
            else
            {
                string start = Loc.T("ap.start");
                string step = Loc.T("ap.step");
                float w = LofWidgets.ButtonWidth(start, FontAwesomeIcon.Play) + gap + LofWidgets.ButtonWidth(step, FontAwesomeIcon.StepForward);
                if (RightAlignBlock(w, gap * 2f))
                    ImGui.SetCursorPosY(ImGui.GetCursorPosY() + ((orb - ImGui.GetFrameHeight()) * 0.5f) - LofTheme.Px(1f));
                if (LofWidgets.Button("##ap_step", step, LofButtonStyle.Default, FontAwesomeIcon.StepForward, disabled: !canStart))
                    _liveCoordinator.StartAutoStep();
                ImGui.SameLine(0f, gap);
                if (LofWidgets.Button("##ap_start", start, LofButtonStyle.Primary, FontAwesomeIcon.Play, disabled: !canStart))
                    _liveCoordinator.StartAutoContinuous();
            }

            ImGui.Spacing();
            DrawAutoPilotTimeline();

            if (!canStart && !running)
            {
                ImGui.Spacing();
                string reason = !hooksOk
                    ? Loc.Tf("ap.cannot_hooks", _liveCoordinator.MoveHookStatus)
                    : !inLof ? Loc.T("ap.cannot_territory") : Loc.T("ap.cannot_cache");
                LofWidgets.Icon(FontAwesomeIcon.InfoCircle, LofTheme.Info);
                ImGui.SameLine(0f, LofTheme.Px(8f));
                LofWidgets.MutedWrapped(reason);
            }
        }

        if (!_config.EnableDynamicSpeedRouting)
            DrawSpeedWarningBanner(snap.SpeedWarning, "ap");

        if (BeginGrid("##lofap_stats", 3, 130f))
        {
            ImGui.TableNextColumn();
            float err = ap.LastLandingErrorXZ;
            bool hasLanding = err > 0.0001f || ap.LastLandingErrorY > 0.0001f;
            Vector4 errCol = !hasLanding ? LofTheme.TextFaint : (err <= 0.8f ? LofTheme.Success : (err <= 1.6f ? LofTheme.Warning : LofTheme.Danger));
            StatTile("ap_tile_landing", Loc.T("ap.last_landing"), hasLanding ? $"{err:F2}" : "-", hasLanding ? "y" : "",
                hasLanding ? Loc.Tf("ap.landing_dy", ap.LastLandingErrorY) : Loc.T("ap.no_landing"), errCol);
            ImGui.TableNextColumn();
            StatTile("ap_tile_replans", Loc.T("ap.replans"), $"{snap.ReplanCount}", "",
                snap.BlacklistedManeuverCount > 0 ? Loc.Tf("ap.replans_bl", snap.BlacklistedManeuverCount) : Loc.T("ap.this_session"));
            ImGui.TableNextColumn();
            StatTile("ap_tile_hook", Loc.T("ap.move_hook"), hooksOk ? Loc.T("ap.hook_on") : Loc.T("ap.hook_off"), "",
                _liveCoordinator.LegacyMoveMode ? Loc.T("ap.mode_legacy") : Loc.T("ap.mode_standard"), hooksOk ? LofTheme.Success : LofTheme.Danger);
            ImGui.EndTable();
        }

        using (LofWidgets.Card("ap_options", 12f))
        {
            bool pauseManual = _config.PauseAutoMoveOnManualInput;
            if (LofWidgets.SettingRowToggle("ap_pause", Loc.T("ap.opt_pause"), Loc.T("ap.opt_pause_sub"), ref pauseManual))
            {
                _config.PauseAutoMoveOnManualInput = pauseManual;
                Save();
            }
            LofTheme.SubtleDivider();
            bool waitAck = _config.AutoMoveWaitForTrophyAck;
            if (LofWidgets.SettingRowToggle("ap_ack", Loc.T("ap.opt_ack"), Loc.T("ap.opt_ack_sub"), ref waitAck))
            {
                _config.AutoMoveWaitForTrophyAck = waitAck;
                Save();
            }
            LofTheme.SubtleDivider();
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
            LofTheme.SubtleDivider();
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
            LofTheme.SubtleDivider();
            bool legacyOnly = _config.RequireLegacyMoveMode;
            if (LofWidgets.SettingRowToggle("ap_legacyonly", Loc.T("ap.opt_legacy_only"), Loc.T("ap.opt_legacy_only_sub"), ref legacyOnly))
            {
                _config.RequireLegacyMoveMode = legacyOnly;
                Save();
            }
            LofTheme.SubtleDivider();
            bool closedLoop = _config.UseClosedLoopJumpDriver;
            if (LofWidgets.SettingRowToggle("ap_closedloop", Loc.T("ap.opt_closed_loop"), Loc.T("ap.opt_closed_loop_sub"), ref closedLoop))
            {
                _config.UseClosedLoopJumpDriver = closedLoop;
                Save();
            }
        }

        if (!string.IsNullOrEmpty(ap.StatusText))
        {
            LofWidgets.Faint(Loc.T("ap.status_label"));
            ImGui.SameLine(0f, LofTheme.Px(6f));
            ImGui.PushStyleColor(ImGuiCol.Text, LofTheme.TextMuted);
            ImGui.TextWrapped(ap.StatusText);
            ImGui.PopStyleColor();
        }

        ImGui.Dummy(new Vector2(0f, LofTheme.Px(6f)));
    }

    private void DrawAutoPilotTimeline()
    {
        float width = ImGui.GetContentRegionAvail().X;
        float h = LofTheme.Px(6f);
        Vector2 pos = ImGui.GetCursorScreenPos();
        var draw = ImGui.GetWindowDrawList();
        draw.AddRectFilled(pos, pos + new Vector2(width, h), LofTheme.U32(LofTheme.Input), h * 0.5f);

        double now = ImGui.GetTime();
        double t0 = now - ApHistorySeconds;
        float gap = LofTheme.Px(2f);
        bool anyActivity = false;
        for (int i = 0; i < _apHistory.Count; i++)
        {
            double a = Math.Max(t0, _apHistory[i].Time);
            double b = i + 1 < _apHistory.Count ? _apHistory[i + 1].Time : now;
            if (b <= t0 || b - a <= 0.0)
                continue;
            float x0 = pos.X + (float)((a - t0) / ApHistorySeconds * width);
            float x1 = pos.X + (float)((b - t0) / ApHistorySeconds * width) - gap;
            if (x1 - x0 < 1f)
                continue;
            var st = _apHistory[i].State;
            Vector4 col = LofUiText.SubStateColor(st);
            if (st == AutoPilotSubState.Idle)
                col = col with { W = 0.35f };
            else
                anyActivity = true;
            draw.AddRectFilled(new Vector2(x0, pos.Y), new Vector2(x1, pos.Y + h), LofTheme.U32(col), h * 0.5f);
        }
        ImGui.Dummy(new Vector2(width, h));

        string window = Loc.T("ap.timeline_window");
        float ww = ImGui.CalcTextSize(window).X;
        if (!anyActivity)
        {
            LofWidgets.Faint(Loc.T("ap.timeline_empty"));
            ImGui.SameLine(MathF.Max(ImGui.GetCursorPosX() + LofTheme.Px(10f), ImGui.GetContentRegionMax().X - ww));
            LofWidgets.Faint(window);
            return;
        }

        LofWidgets.Legend(Loc.T("route.walk"), LofTheme.RouteWalk);
        ImGui.SameLine(0f, LofTheme.Px(10f));
        LofWidgets.Legend(Loc.T("route.jump"), LofTheme.RouteJump);
        ImGui.SameLine(0f, LofTheme.Px(10f));
        LofWidgets.Legend(Loc.T("route.updraft"), LofTheme.RouteUpdraft);
        ImGui.SameLine(0f, LofTheme.Px(10f));
        LofWidgets.Legend(Loc.T("ap.sub.trophydwell"), LofTheme.TextMuted);
        ImGui.SameLine(MathF.Max(ImGui.GetCursorPosX() + LofTheme.Px(10f), ImGui.GetContentRegionMax().X - ww));
        LofWidgets.Faint(window);
    }
}
