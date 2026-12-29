using System;
using System.Collections.Generic;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.UI.Theme;

namespace LeapOfFaith.Recorder.UI;

public sealed partial class MainWindow
{
    private void DrawCourseSection()
    {
        var snap = _liveCoordinator.LatestSnapshot;
        uint territoryId = _clientState.TerritoryType;
        bool inLof = LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(territoryId);

        if (!inLof || snap.Phase == LiveCoursePhase.Inactive)
        {
            DrawCourseEmptyState(inLof);
            return;
        }

        DrawCourseHero(snap, territoryId);

        if (BeginColumns("##lofcourse_cols", 2, 1.15f, 1.0f))
        {
            ImGui.TableNextColumn();
            DrawTrophyCard(snap);
            ImGui.TableNextColumn();
            DrawNextManeuverCard(snap);
            ImGui.EndTable();
        }

        if (!_config.EnableDynamicSpeedRouting)
            DrawSpeedWarningBanner(snap.SpeedWarning, "course");

        if (snap.HasMoonspore || snap.GimmickClocks.Count > 0)
            DrawGimmickCard(snap);

        ImGui.Spacing();
        if (LofWidgets.Button("##lof_replan", Loc.T("course.replan"), LofButtonStyle.Default, FontAwesomeIcon.Redo))
            _liveCoordinator.ForceReplan();
        ImGui.SameLine();
        if (LofWidgets.Button("##lof_reset", Loc.T("course.reset"), LofButtonStyle.Ghost))
            _liveCoordinator.ResetSession();
    }

    private void DrawCourseEmptyState(bool inLof)
    {
        LofWidgets.PageHeader(Loc.T("nav.course"), Loc.T("page.course_sub"));

        using (LofWidgets.Card("course_empty", 16f, tint: LofTheme.Gold with { W = 0.07f }))
        {
            float orb = LofTheme.Px(44f);
            Vector2 p = ImGui.GetCursorScreenPos();
            Vector2 c = p + new Vector2(orb * 0.5f);
            var draw = ImGui.GetWindowDrawList();
            draw.AddCircleFilled(c, orb * 0.5f, LofTheme.U32(LofTheme.GoldSoft), 32);
            draw.AddCircle(c, (orb * 0.5f) - 0.5f, LofTheme.U32(LofTheme.Gold with { W = 0.6f }), 32, 1.2f);
            ImGui.PushFont(UiBuilder.IconFont);
            string ic = (inLof ? FontAwesomeIcon.Hourglass : FontAwesomeIcon.Flag).ToIconString();
            Vector2 isz = ImGui.CalcTextSize(ic);
            draw.AddText(c - (isz * 0.5f), LofTheme.U32(LofTheme.GoldHover), ic);
            ImGui.PopFont();
            ImGui.Dummy(new Vector2(orb, orb));

            ImGui.SameLine(0f, LofTheme.Px(14f));
            ImGui.BeginGroup();
            LofWidgets.LargeText(inLof ? Loc.T("course.waiting_title") : Loc.T("course.outside_title"), 1.12f, LofTheme.TextStrong);
            ImGui.PushTextWrapPos(ImGui.GetContentRegionMax().X);
            ImGui.TextColored(LofTheme.TextMuted, inLof ? Loc.T("course.waiting_body") : Loc.T("course.outside_body"));
            ImGui.PopTextWrapPos();
            ImGui.EndGroup();
        }

        ImGui.Spacing();
        LofWidgets.Faint(Loc.T("course.ready"));
        if (BeginGrid("##lofcourse_ready", 3, 130f))
        {
            bool pktOk = _packetCapture.ZoneRxActive;
            ImGui.TableNextColumn();
            HookTile("ready_cache", Loc.T("rail.cache"), _liveCoordinator.CacheLoaded,
                _liveCoordinator.CacheLoaded ? Loc.Tf("rail.cache_value", _liveCoordinator.CacheTableCount) : Loc.T("status.off"));
            ImGui.TableNextColumn();
            HookTile("ready_pkt", Loc.T("rail.packets"), pktOk, pktOk ? Loc.T("status.ok") : Loc.T("status.off"));
            ImGui.TableNextColumn();
            HookTile("ready_move", Loc.T("ap.move_hook"), _liveCoordinator.MoveHooksActive,
                _liveCoordinator.MoveHooksActive
                    ? (_liveCoordinator.LegacyMoveMode ? Loc.T("ap.mode_legacy") : Loc.T("ap.mode_standard"))
                    : Loc.T("ap.hook_off"));
            ImGui.EndTable();
        }

        ImGui.Spacing();
        using (LofWidgets.Card("course_how", 14f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Route, Loc.T("course.how"));
            ImGui.Spacing();
            HowStep(1, Loc.T("course.how1"));
            HowStep(2, Loc.T("course.how2"));
            HowStep(3, Loc.T("course.how3"));
        }
    }

    private static void HowStep(int n, string text)
    {
        float d = LofTheme.Px(20f);
        Vector2 p = ImGui.GetCursorScreenPos();
        var draw = ImGui.GetWindowDrawList();
        Vector2 c = p + new Vector2(d * 0.5f, ImGui.GetTextLineHeight() * 0.5f + LofTheme.Px(1f));
        draw.AddCircleFilled(c, d * 0.5f, LofTheme.U32(LofTheme.SurfaceActive), 20);
        draw.AddCircle(c, (d * 0.5f) - 0.5f, LofTheme.U32(LofTheme.BorderStrong), 20);
        string s = n.ToString();
        Vector2 ts = ImGui.CalcTextSize(s);
        draw.AddText(c - (ts * 0.5f), LofTheme.U32(LofTheme.GoldHover), s);
        ImGui.Dummy(new Vector2(d, ImGui.GetTextLineHeight()));
        ImGui.SameLine(0f, LofTheme.Px(10f));
        ImGui.PushTextWrapPos(ImGui.GetContentRegionMax().X);
        ImGui.TextColored(LofTheme.Text, text);
        ImGui.PopTextWrapPos();
        ImGui.Dummy(new Vector2(0f, LofTheme.Px(2f)));
    }

    private void DrawCourseHero(LiveCourseStateSnapshot snap, uint territoryId)
    {
        using (LofWidgets.Card("course_hero", 14f, tint: LofTheme.Gold with { W = 0.10f }))
        {
            float etaScale = 1.55f;
            string eta = snap.CurrentRoute != null ? $"{snap.RemainingEstimatedSeconds:F1}" : "-";
            float etaW = LofWidgets.CalcLargeTextSize(eta, etaScale).X + ImGui.CalcTextSize("s").X + LofTheme.Px(6f);
            float labelW = ImGui.CalcTextSize(Loc.T("course.eta")).X;
            float blockW = MathF.Max(etaW, labelW);

            if (ImGui.BeginTable("##lofhero_top", 2, ImGuiTableFlags.SizingStretchProp | ImGuiTableFlags.NoSavedSettings))
            {
                ImGui.TableSetupColumn("L", ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableSetupColumn("R", ImGuiTableColumnFlags.WidthFixed, blockW + LofTheme.Px(8f));
                ImGui.TableNextRow();

                ImGui.TableNextColumn();
                LofWidgets.Faint(Loc.T("course.current"));
                ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(2f));
                LofWidgets.LargeText(LofUiText.MapName(territoryId), 1.35f, LofTheme.TextStrong);
                if (snap.VariantCode != null)
                {
                    float varW = LofWidgets.PillWidth(snap.VariantCode);
                    float lastR = ImGui.GetItemRectMax().X - ImGui.GetWindowPos().X;
                    if (lastR + LofTheme.Px(10f) + varW <= ImGui.GetContentRegionMax().X)
                    {
                        ImGui.SameLine(0f, LofTheme.Px(10f));
                        ImGui.SetCursorPosY(ImGui.GetCursorPosY() + LofTheme.Px(3f));
                    }
                    LofWidgets.Pill(snap.VariantCode, LofTheme.Gold, filled: true, textColor: LofTheme.GoldHover);

                    string confText = snap.VariantConfident
                        ? Loc.Tf("course.confident", snap.VariantMatchError)
                        : Loc.Tf("course.tentative", snap.VariantMatchError);
                    float confW = LofWidgets.PillWidth(confText);
                    float afterVarR = ImGui.GetItemRectMax().X - ImGui.GetWindowPos().X;
                    if (afterVarR + LofTheme.Px(6f) + confW <= ImGui.GetContentRegionMax().X)
                        ImGui.SameLine(0f, LofTheme.Px(6f));
                    LofWidgets.Pill(confText, snap.VariantConfident ? LofTheme.Success : LofTheme.Warning);
                }
                else
                {
                    ImGui.SameLine(0f, LofTheme.Px(10f));
                    ImGui.SetCursorPosY(ImGui.GetCursorPosY() + LofTheme.Px(3f));
                    LofWidgets.Pill(Loc.T("course.identifying"), LofTheme.BorderStrong, textColor: LofTheme.TextMuted);
                }

                ImGui.TableNextColumn();
                float colAvail = ImGui.GetContentRegionAvail().X;
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, colAvail - labelW));
                LofWidgets.Faint(Loc.T("course.eta"));
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, colAvail - etaW));
                LofWidgets.ValueWithUnit(eta, "s", etaScale);

                ImGui.EndTable();
            }

            // Dynamic status pills wrapped cleanly below the header row so they never overlap the ETA block.
            var statusPills = new List<(string Text, Vector4 Color, bool Filled, Vector4? TextColor)>(3);
            if (snap.Phase is LiveCoursePhase.WaitingForTrophies or LiveCoursePhase.Active or LiveCoursePhase.InLaunchFlight
                && !string.IsNullOrEmpty(snap.ActiveSpeedStateLabel))
            {
                statusPills.Add((
                    LofUiText.LocalizedSpeedBadge(snap, _config.EnableDynamicSpeedRouting),
                    LofUiText.SpeedStateColor(snap, _config.EnableDynamicSpeedRouting),
                    false,
                    null));
            }
            if (snap.BlacklistedManeuverCount > 0)
                statusPills.Add((Loc.Tf("course.blacklisted", snap.BlacklistedManeuverCount), LofTheme.Warning, false, null));
            if (snap.GoalCreditReceived && snap.Phase is not (LiveCoursePhase.GoalReached or LiveCoursePhase.Exited))
                statusPills.Add((Loc.T("course.goal_passed"), LofTheme.Sky, false, null));

            if (statusPills.Count > 0)
            {
                ImGui.Dummy(new Vector2(0f, LofTheme.Px(1f)));
                LofWidgets.PillFlow(statusPills, gap: 6f);
            }

            ImGui.Spacing();
            int phaseIdx = LofUiText.PhaseIndex(snap, out bool finished);
            LofWidgets.PhaseStepper(LofUiText.PhaseLabels(), phaseIdx, finished);

            int segCount = snap.CurrentRoute?.Segments.Count ?? 0;
            float frac = segCount > 0 ? Math.Clamp((float)snap.CurrentSegmentIndex / segCount, 0f, 1f) : 0f;
            if (finished)
                frac = 1f;
            string segText = Loc.Tf("course.segment", Math.Min(snap.CurrentSegmentIndex + 1, Math.Max(segCount, 1)), segCount);
            float segTextW = ImGui.CalcTextSize(segText).X;
            ImGui.Spacing();
            LofWidgets.GradientBar(frac, MathF.Max(LofTheme.Px(80f), ImGui.GetContentRegionAvail().X - segTextW - LofTheme.Px(12f)));
            ImGui.SameLine(0f, LofTheme.Px(12f));
            ImGui.TextColored(LofTheme.TextMuted, segText);
        }
    }

    private static void DrawTrophyCard(LiveCourseStateSnapshot snap)
    {
        using (LofWidgets.Card("course_trophies", 12f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Trophy, Loc.T("course.trophies"));
            ImGui.SameLine(0f, LofTheme.Px(8f));
            ImGui.TextColored(LofTheme.TextMuted, Loc.Tf("course.trophy_counts", snap.CollectedTrophyCount, Math.Max(10, snap.DiscoveredTrophyCount), snap.PacketConfirmedCount));
            ImGui.Spacing();
            LofWidgets.TrophyTokens(LofUiText.BuildTrophyTokens(snap));
            ImGui.Spacing();
            LofWidgets.Legend(Loc.T("tier.gold"), LofTheme.TierGold);
            ImGui.SameLine(0f, LofTheme.Px(12f));
            LofWidgets.Legend(Loc.T("tier.silver"), LofTheme.TierSilver);
            ImGui.SameLine(0f, LofTheme.Px(12f));
            LofWidgets.Legend(Loc.T("tier.bronze"), LofTheme.TierBronze);
            string hint = Loc.T("course.token_hint");
            float hw = ImGui.CalcTextSize(hint).X;
            LofWidgets.RightAlignOrWrap(hw, 12f);
            LofWidgets.Faint(hint);
        }
    }

    private static void DrawNextManeuverCard(LiveCourseStateSnapshot snap)
    {
        using (LofWidgets.Card("course_next", 12f))
        {
            var m = snap.NextManeuver;
            ImGui.AlignTextToFramePadding();
            ImGui.TextColored(LofTheme.TextStrong, Loc.T("course.next"));
            if (m == null)
            {
                ImGui.Spacing();
                LofWidgets.MutedWrapped(Loc.T("course.next_none"));
                return;
            }

            string kindText = $"{LofUiText.EdgeLabel(m.EdgeKind)} | {LofUiText.SpeedLabel(m.RequiredSpeed)}";
            Vector4 kindCol = LofTheme.EdgeColor(m.EdgeKind);
            float pillW = LofWidgets.PillWidth(kindText);
            LofWidgets.RightAlignOrWrap(pillW, 8f);
            LofWidgets.Pill(kindText, kindCol, filled: true);

            if (m.StandDuringStartup)
                LofWidgets.Pill(Loc.T("course.stand_start"), LofTheme.Info);

            float degErr = m.HeadingErrorRad * (180f / MathF.PI);
            Vector4 yawCol = MathF.Abs(degErr) <= 8f ? LofTheme.Success : (MathF.Abs(degErr) <= 20f ? LofTheme.Warning : LofTheme.Danger);

            if (ImGui.BeginTable("##lofnext_stats", 3, ImGuiTableFlags.SizingStretchSame | ImGuiTableFlags.NoSavedSettings))
            {
                ImGui.TableNextRow();
                ImGui.TableNextColumn();
                LofWidgets.Faint(Loc.T("course.runway"));
                LofWidgets.ValueWithUnit($"{m.DistanceToRunwayXZ:F2}", "y", 1.08f);
                ImGui.TableNextColumn();
                LofWidgets.Faint(Loc.T("course.takeoff"));
                LofWidgets.ValueWithUnit($"{m.DistanceToTakeoffXZ:F2}", "y", 1.08f);
                ImGui.TableNextColumn();
                LofWidgets.Faint(Loc.T("course.yaw"));
                LofWidgets.ValueWithUnit($"{degErr:+0.0;-0.0;0.0}", "°", 1.08f, yawCol);
                ImGui.EndTable();
            }

            if (m.MaxLiftoffSpeed > 0.1f)
            {
                ImGui.Spacing();
                string label = Loc.T("course.speed_window");
                string range = $"{m.MinLiftoffSpeed:F2}~{m.MaxLiftoffSpeed:F2} y/s";
                LofWidgets.Faint(label);
                float rw = ImGui.CalcTextSize(range).X;
                LofWidgets.RightAlignOrWrap(rw, 8f);
                LofWidgets.Faint(range);
                LofWidgets.SpeedBand(m.MinLiftoffSpeed, m.MaxLiftoffSpeed, m.CurrentPlayerSpeedXZ, 8.0f, ImGui.GetContentRegionAvail().X);
                LofWidgets.Faint(Loc.Tf("course.current_speed", m.CurrentPlayerSpeedXZ));
            }
        }
    }

    private void DrawSpeedWarningBanner(MovementSpeedWarningKind kind, string id)
    {
        if (kind == MovementSpeedWarningKind.None)
            return;

        bool sprint = kind == MovementSpeedWarningKind.SprintActive;
        Vector4 col = sprint ? LofTheme.Warning : LofTheme.Warning;
        using (LofWidgets.Card($"warn_{id}", 11f, LofTheme.Warning with { W = 0.08f }, LofTheme.Warning with { W = 0.55f }))
        {
            LofWidgets.Icon(FontAwesomeIcon.ExclamationTriangle, col);
            ImGui.SameLine(0f, LofTheme.Px(10f));
            ImGui.BeginGroup();
            ImGui.TextColored(LofTheme.TextStrong, sprint ? Loc.T("warn.sprint_title") : Loc.T("warn.nojog_title"));
            LofWidgets.MutedWrapped(sprint ? Loc.T("warn.sprint_body") : Loc.T("warn.nojog_body"));
            ImGui.EndGroup();
        }
    }

    private static void DrawGimmickCard(LiveCourseStateSnapshot snap)
    {
        using (LofWidgets.Card("course_gimmick", 12f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Stopwatch, Loc.T("course.gimmicks"), LofTheme.RouteBoost);
            float avail = ImGui.GetContentRegionAvail().X;
            float gap = LofTheme.Px(6f);
            float used = 0f;
            if (snap.HasMoonspore)
            {
                string mText = Loc.Tf("course.moonspore", snap.MoonsporeRemainingSec);
                LofWidgets.DotPill(mText, LofTheme.RouteBoost);
                used = LofWidgets.PillWidth(mText) + LofTheme.Px(13f);
            }

            for (int i = 0; i < snap.GimmickClocks.Count; i++)
            {
                var c = snap.GimmickClocks[i];
                string cText = Loc.Tf("course.clock", c.Param2, c.GetSecondsUntilNextPulse(snap.SessionTimeSec), c.EstimatedPeriodSec);
                float w = LofWidgets.PillWidth(cText);
                if (used > 0f && used + gap + w <= avail)
                {
                    ImGui.SameLine(0f, gap);
                    used += gap + w;
                }
                else
                {
                    used = w;
                }
                LofWidgets.Pill(cText, LofTheme.RouteUpdraft);
            }
        }
    }
}
