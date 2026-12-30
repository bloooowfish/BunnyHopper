using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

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

        var nextCue = snap.NextManeuver;
        var nextEdge = nextCue != null ? LofUiText.GetManeuverEdge(snap, nextCue) : null;
        var precisionKind = nextCue != null ? LofUiText.ClassifyPrecisionWindow(nextCue, nextEdge) : PrecisionWindowKind.None;

        DrawCourseHero(snap, territoryId, precisionKind);

        if (precisionKind != PrecisionWindowKind.None)
        {
            LofWidgets.DrawInlineBanner("course_precision", FontAwesomeIcon.ExclamationTriangle, Loc.T("course.precision_warn"), LofTheme.Amber);
            ImGui.Dummy(new Vector2(0f, LofTheme.Px(2f)));
        }

        if (BeginColumns("##lofcourse_cols", 2, 1.12f, 1.0f))
        {
            ImGui.TableNextColumn();
            DrawTrophyCard(snap);
            ImGui.TableNextColumn();
            DrawNextManeuverCard(snap, precisionKind);
            ImGui.EndTable();
        }

        if (!_config.EnableDynamicSpeedRouting)
            DrawSpeedWarningBanner(snap.SpeedWarning, "course");

        DrawCourseAutoPilotControlCard(snap, inLof);

        using (LofWidgets.Card("course_ap_settings", 8f))
            LofWidgets.Disclosure("course_ap_cfg", Loc.T("ap.settings_header"), ref _apSettingsOpen);

        if (_apSettingsOpen)
            DrawAutoPilotSettingsCards();

        DrawRouteLegendCard();
    }

    private void DrawCourseEmptyState(bool inLof)
    {
        using (LofWidgets.Card("course_empty", 10f, tint: LofTheme.Lime with { W = 0.06f }))
        {
            float orb = LofTheme.Px(38f);
            Vector2 p = ImGui.GetCursorScreenPos();
            Vector2 c = p + new Vector2(orb * 0.5f);
            var draw = ImGui.GetWindowDrawList();
            draw.AddCircleFilled(c, orb * 0.5f, LofTheme.U32(LofTheme.LimeSoft), 32);
            draw.AddCircle(c, (orb * 0.5f) - 0.5f, LofTheme.U32(LofTheme.Lime with { W = 0.6f }), 32, 1.2f);
            ImGui.PushFont(UiBuilder.IconFont);
            string ic = (inLof ? FontAwesomeIcon.Hourglass : FontAwesomeIcon.Flag).ToIconString();
            Vector2 isz = ImGui.CalcTextSize(ic);
            draw.AddText(c - (isz * 0.5f), LofTheme.U32(LofTheme.Lime), ic);
            ImGui.PopFont();
            ImGui.Dummy(new Vector2(orb, orb));

            ImGui.SameLine(0f, LofTheme.Px(12f));
            ImGui.BeginGroup();
            LofWidgets.LargeText(inLof ? Loc.T("course.waiting_title") : Loc.T("course.outside_title"), 1.08f, LofTheme.TextStrong);
            ImGui.PushTextWrapPos(ImGui.GetContentRegionMax().X);
            ImGui.TextColored(LofTheme.TextMuted, inLof ? Loc.T("course.waiting_body") : Loc.T("course.outside_body"));
            ImGui.PopTextWrapPos();
            ImGui.EndGroup();
        }

        if (_config.ResearchMode)
        {
            if (BeginGrid("##lofcourse_ready", 3, 130f))
            {
                bool pktOk = _packetCapture.ZoneRxActive;
                bool engineReady = _liveCoordinator.IsRouteEngineReady;
                string cacheValue = engineReady
                    ? (_liveCoordinator.CacheLoaded ? Loc.Tf("rail.cache_value", _liveCoordinator.CacheTableCount) : Loc.T("status.ok"))
                    : (_liveCoordinator.HasZeroBakeContext ? Loc.T("ap.ready_zerobake_building") : Loc.T("status.off"));

                ImGui.TableNextColumn();
                HookTile("ready_cache", Loc.T("rail.cache"), engineReady, cacheValue);
                ImGui.TableNextColumn();
                HookTile("ready_pkt", Loc.T("rail.packets"), pktOk, pktOk ? Loc.T("status.ok") : Loc.T("status.off"));
                ImGui.TableNextColumn();
                HookTile("ready_move", Loc.T("ap.move_hook"), _liveCoordinator.MoveHooksActive,
                    _liveCoordinator.MoveHooksActive
                        ? (_liveCoordinator.LegacyMoveMode ? Loc.T("ap.mode_legacy") : Loc.T("ap.mode_standard"))
                        : Loc.T("ap.hook_off"));
                ImGui.EndTable();
            }
        }
        else if (!_liveCoordinator.MoveHooksActive || !_liveCoordinator.IsRouteEngineReady)
        {
            string warnMsg = !_liveCoordinator.MoveHooksActive
                ? Loc.Tf("ap.cannot_hooks", _liveCoordinator.MoveHookStatus)
                : (_liveCoordinator.HasZeroBakeContext ? Loc.T("ap.ready_zerobake_building") : Loc.T("ap.cannot_cache"));
            LofWidgets.DrawInlineBanner("course_not_ready", FontAwesomeIcon.ExclamationTriangle, warnMsg, LofTheme.Warning);
        }

        if (!_config.PauseAutoMoveOnManualInput)
            LofWidgets.DrawInlineBanner("ap_warn_nowasd", FontAwesomeIcon.ExclamationTriangle, Loc.T("ap.warn_no_manual_pause"), LofTheme.Danger);

        DrawAutoPilotSettingsCards();

        using (LofWidgets.Card("course_how", 9f))
        {
            if (BeginColumns("##lofhow_cols", 3, 1f, 1f, 1f))
            {
                ImGui.TableNextColumn();
                HowStepCompact(1, Loc.T("course.how1"));
                ImGui.TableNextColumn();
                HowStepCompact(2, Loc.T("course.how2"));
                ImGui.TableNextColumn();
                HowStepCompact(3, Loc.T("course.how3"));
                ImGui.EndTable();
            }
        }

        DrawRouteLegendCard();
    }

    private static void HowStepCompact(int n, string text)
    {
        float d = LofTheme.Px(18f);
        Vector2 p = ImGui.GetCursorScreenPos();
        var draw = ImGui.GetWindowDrawList();
        Vector2 c = p + new Vector2(d * 0.5f, (ImGui.GetTextLineHeight() * 0.5f) + LofTheme.Px(1f));
        draw.AddCircleFilled(c, d * 0.5f, LofTheme.U32(LofTheme.SurfaceActive), 20);
        draw.AddCircle(c, (d * 0.5f) - 0.5f, LofTheme.U32(LofTheme.BorderStrong), 20);
        string s = n.ToString();
        Vector2 ts = ImGui.CalcTextSize(s);
        draw.AddText(c - (ts * 0.5f), LofTheme.U32(LofTheme.Lime), s);
        ImGui.Dummy(new Vector2(d, ImGui.GetTextLineHeight()));
        ImGui.SameLine(0f, LofTheme.Px(7f));
        ImGui.PushTextWrapPos(ImGui.GetContentRegionMax().X);
        ImGui.TextColored(LofTheme.TextMuted, text);
        ImGui.PopTextWrapPos();
    }

    private void DrawCourseHero(LiveCourseStateSnapshot snap, uint territoryId, PrecisionWindowKind precisionKind)
    {
        using (LofWidgets.Card("course_hero", 11f, tint: LofTheme.Lime with { W = 0.06f }))
        {
            bool research = _config.ResearchMode;
            float etaScale = 1.6f;
            float deltaScale = 1.05f;
            string eta = snap.CurrentRoute != null ? $"{snap.RemainingEstimatedSeconds:F1}" : "-";
            string unitSec = Loc.T("unit.sec");
            float liveDelta = _splitTracker.IsRunStarted && float.IsFinite(_splitTracker.LiveDeltaSec) ? _splitTracker.LiveDeltaSec : 0f;
            string deltaSign = _splitTracker.IsRunStarted
                ? (liveDelta > 0.045f ? "+" : (liveDelta < -0.045f ? "-" : ""))
                : "";
            string deltaNum = $"{deltaSign}{MathF.Abs(liveDelta):F1}";
            const string deltaTag = "\u0394 vs AI";
            Vector4 deltaCol = !_splitTracker.IsRunStarted
                ? LofTheme.TextMuted
                : (liveDelta <= 0f ? LofTheme.Lime : LofTheme.Crimson);
            string etaLabel = Loc.T("course.eta");

            float etaW = LofWidgets.CalcHeroNumericSize(eta, etaScale).X + ImGui.CalcTextSize(unitSec).X + LofTheme.Px(5f);
            float deltaTagW = ImGui.CalcTextSize(deltaTag).X;
            float deltaNumW = LofWidgets.CalcHeroNumericSize(deltaNum, deltaScale).X;
            float deltaUnitW = ImGui.CalcTextSize(unitSec).X;
            float deltaW = deltaTagW + LofTheme.Px(6f) + deltaNumW + deltaUnitW + LofTheme.Px(2f);
            float etaLabelW = ImGui.CalcTextSize(etaLabel).X;
            float rightW = MathF.Max(etaW, MathF.Max(deltaW, etaLabelW));

            if (ImGui.BeginTable("##lofhero_top", 2, ImGuiTableFlags.SizingStretchProp | ImGuiTableFlags.NoSavedSettings))
            {
                ImGui.TableSetupColumn("L", ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableSetupColumn("R", ImGuiTableColumnFlags.WidthFixed, rightW + LofTheme.Px(8f));
                ImGui.TableNextRow();

                ImGui.TableNextColumn();
                LofWidgets.Faint(Loc.T("course.current"));
                ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(2f));
                LofWidgets.LargeText(LofUiText.MapName(territoryId), 1.35f, LofTheme.TextStrong);

                _statusPills.Clear();
                if (snap.VariantCode != null)
                {
                    _statusPills.Add((snap.VariantCode, LofTheme.Lime, true, LofTheme.LimeHover));
                    if (research)
                    {
                        string confText = snap.VariantConfident
                            ? Loc.Tf("course.confident", snap.VariantMatchError)
                            : Loc.Tf("course.tentative", snap.VariantMatchError);
                        _statusPills.Add((confText, snap.VariantConfident ? LofTheme.Success : LofTheme.Warning, false, null));
                    }
                    else if (!snap.VariantConfident)
                    {
                        _statusPills.Add((Loc.T("course.tentative_short"), LofTheme.Warning, false, null));
                    }
                }
                else
                {
                    _statusPills.Add((Loc.T("course.identifying"), LofTheme.BorderStrong, false, LofTheme.TextMuted));
                }

                if (precisionKind != PrecisionWindowKind.None)
                    _statusPills.Add((Loc.T("badge.precision"), LofTheme.Amber, true, LofTheme.Amber));

                if (research && snap.BlacklistedManeuverCount > 0)
                    _statusPills.Add((Loc.Tf("course.blacklisted", snap.BlacklistedManeuverCount), LofTheme.Warning, false, null));

                if (snap.GoalCreditReceived && snap.Phase is not (LiveCoursePhase.GoalReached or LiveCoursePhase.Exited))
                    _statusPills.Add((Loc.T("course.goal_passed"), LofTheme.Cyan, false, null));

                ImGui.Dummy(new Vector2(0f, LofTheme.Px(1f)));
                LofWidgets.PillFlow(_statusPills, gap: 6f);

                ImGui.TableNextColumn();
                float colAvail = ImGui.GetContentRegionAvail().X;
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, colAvail - etaLabelW));
                LofWidgets.Faint(etaLabel);
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, colAvail - etaW));
                LofWidgets.ValueWithUnit(eta, unitSec, etaScale, LofTheme.TextStrong, unitGapPx: 3f, useNumericFont: true);

                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, colAvail - deltaW));
                ImGui.AlignTextToFramePadding();
                LofWidgets.Faint(deltaTag);
                ImGui.SameLine(0f, LofTheme.Px(6f));
                LofWidgets.ValueWithUnit(deltaNum, unitSec, deltaScale, deltaCol, unitGapPx: 1f, useNumericFont: true);

                ImGui.EndTable();
            }

            int phaseIdx = LofUiText.PhaseIndex(snap, out bool finished);
            if (research)
            {
                ImGui.Spacing();
                LofWidgets.PhaseStepper(LofUiText.PhaseLabels(), phaseIdx, finished);
            }

            ImGui.Spacing();
            float frac = finished ? 1f : _splitTracker.MonotonicProgress;
            LofWidgets.GradientBar(frac, ImGui.GetContentRegionAvail().X, height: 6f);

            // Footer line: trophy count (+ server ACK & segment ONLY in ResearchMode), right-aligned localized speed badge
            int totalTrophies = Math.Max(10, snap.DiscoveredTrophyCount);
            string footLeft;
            if (research)
            {
                int segCount = snap.CurrentRoute?.Segments.Count ?? 0;
                string trophyInfo = Loc.Tf("course.trophy_counts", snap.CollectedTrophyCount, totalTrophies, snap.PacketConfirmedCount);
                string segInfo = Loc.Tf("course.segment", Math.Min(snap.CurrentSegmentIndex + 1, Math.Max(segCount, 1)), segCount);
                footLeft = $"{trophyInfo}   {segInfo}";
            }
            else
            {
                footLeft = Loc.Tf("course.trophy_counts_simple", snap.CollectedTrophyCount, totalTrophies);
            }

            ImGui.TextColored(LofTheme.TextMuted, footLeft);

            if (snap.Phase is LiveCoursePhase.WaitingForTrophies or LiveCoursePhase.Active or LiveCoursePhase.InLaunchFlight
                && !string.IsNullOrEmpty(snap.ActiveSpeedStateLabel))
            {
                string spdBadge = LofUiText.LocalizedSpeedBadge(snap, _config.EnableDynamicSpeedRouting);
                Vector4 spdCol = LofUiText.SpeedStateColor(snap, _config.EnableDynamicSpeedRouting);
                float spdW = LofWidgets.PillWidth(spdBadge);
                if (LofWidgets.RightAlignOrWrap(spdW, 10f))
                    ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(2f));
                LofWidgets.Pill(spdBadge, spdCol);
            }
        }
    }

    private void DrawTrophyCard(LiveCourseStateSnapshot snap)
    {
        using (LofWidgets.Card("course_trophies", 10f))
        {
            int total = Math.Max(10, snap.DiscoveredTrophyCount);
            LofWidgets.CardHeader(FontAwesomeIcon.Trophy, Loc.T("course.trophies"));
            ImGui.SameLine(0f, LofTheme.Px(8f));
            ImGui.TextColored(LofTheme.TextMuted, Loc.Tf("course.trophy_counts_simple", snap.CollectedTrophyCount, total));

            string hint = Loc.T("course.token_hint");
            float hw = ImGui.CalcTextSize(hint).X;
            if (LofWidgets.RightAlignOrWrap(hw, 10f))
                LofWidgets.Faint(hint);
            else
                LofWidgets.Faint(hint);

            ImGui.Spacing();
            LofWidgets.TrophyTokens(_splitTracker.GetTrophyTokens(), maxColumns: 5);
            ImGui.Spacing();

            DrawTierShapeLegend(TrophyTierKind.Gold, Loc.T("tier.gold"), LofTheme.TierGold);
            ImGui.SameLine(0f, LofTheme.Px(12f));
            DrawTierShapeLegend(TrophyTierKind.Silver, Loc.T("tier.silver"), LofTheme.TierSilver);
            ImGui.SameLine(0f, LofTheme.Px(12f));
            DrawTierShapeLegend(TrophyTierKind.Bronze, Loc.T("tier.bronze"), LofTheme.TierBronze);
        }
    }

    private static void DrawTierShapeLegend(TrophyTierKind tier, string label, Vector4 color)
    {
        Vector2 pos = ImGui.GetCursorScreenPos();
        float h = ImGui.GetTextLineHeight();
        float r = LofTheme.Px(4.2f);
        LofWidgets.DrawTrophyShape(ImGui.GetWindowDrawList(), new Vector2(pos.X + r, pos.Y + (h * 0.5f)), r, tier, LofTheme.U32(color), filled: true);
        ImGui.Dummy(new Vector2((r * 2f) + LofTheme.Px(5f), h));
        ImGui.SameLine(0f, 0f);
        ImGui.TextColored(LofTheme.TextMuted, label);
    }

    private static void DrawNextManeuverCard(LiveCourseStateSnapshot snap, PrecisionWindowKind precisionKind)
    {
        using (LofWidgets.Card("course_next", 10f))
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

            string kindText = $"{LofUiText.ManeuverLabel(snap, m)} | {LofUiText.SpeedLabel(m.RequiredSpeed)}";
            Vector4 kindCol = LofTheme.EdgeColor(m.EdgeKind);
            float pillW = LofWidgets.PillWidth(kindText);
            LofWidgets.RightAlignOrWrap(pillW, 8f);
            LofWidgets.Pill(kindText, kindCol, filled: true);

            bool hasFlagPill = false;
            if (precisionKind != PrecisionWindowKind.None)
            {
                LofWidgets.Pill(Loc.T("badge.precision"), LofTheme.Amber, filled: true, textColor: LofTheme.Amber);
                hasFlagPill = true;
            }
            if (m.StandDuringStartup)
            {
                if (hasFlagPill)
                    ImGui.SameLine(0f, LofTheme.Px(6f));
                LofWidgets.Pill(Loc.T("course.stand_start"), LofTheme.Info);
            }

            float degErr = m.HeadingErrorRad * (180f / MathF.PI);
            float absDeg = MathF.Abs(degErr);
            Vector4 yawCol = absDeg <= 8f ? LofTheme.Success : (absDeg <= 20f ? LofTheme.Warning : LofTheme.Danger);
            FontAwesomeIcon yawIcon = LofUiText.HeadingDirectionIcon(degErr);

            if (ImGui.BeginTable("##lofnext_stats", 3, ImGuiTableFlags.SizingStretchSame | ImGuiTableFlags.NoSavedSettings))
            {
                ImGui.TableNextRow();
                ImGui.TableNextColumn();
                LofWidgets.Faint(Loc.T("course.runway"));
                LofWidgets.ValueWithUnit($"{m.DistanceToRunwayXZ:F2}", Loc.T("unit.dist"), 1.12f, useNumericFont: true);

                ImGui.TableNextColumn();
                LofWidgets.Faint(Loc.T("course.takeoff"));
                LofWidgets.ValueWithUnit($"{m.DistanceToTakeoffXZ:F2}", Loc.T("unit.dist"), 1.12f, useNumericFont: true);

                ImGui.TableNextColumn();
                LofWidgets.Faint(Loc.T("course.yaw"));
                ImGui.AlignTextToFramePadding();
                LofWidgets.Icon(yawIcon, yawCol);
                ImGui.SameLine(0f, LofTheme.Px(4f));
                LofWidgets.ValueWithUnit($"{absDeg:F1}", "\u00B0", 1.12f, yawCol, unitGapPx: 0f, useNumericFont: true);
                ImGui.EndTable();
            }

            if (m.MaxLiftoffSpeed > 0.1f)
            {
                ImGui.Spacing();
                string label = Loc.T("course.speed_window");
                string range = $"{m.MinLiftoffSpeed:F2} - {m.MaxLiftoffSpeed:F2} {Loc.T("unit.speed")}";
                LofWidgets.Faint(label);
                float rw = ImGui.CalcTextSize(range).X;
                LofWidgets.RightAlignOrWrap(rw, 8f);
                LofWidgets.Faint(range);
                LofWidgets.SpeedBand(m.MinLiftoffSpeed, m.MaxLiftoffSpeed, m.CurrentPlayerSpeedXZ, 8.0f, ImGui.GetContentRegionAvail().X);

                bool inWindow = m.CurrentPlayerSpeedXZ >= m.MinLiftoffSpeed - 0.15f && m.CurrentPlayerSpeedXZ <= m.MaxLiftoffSpeed + 0.15f;
                bool over = m.CurrentPlayerSpeedXZ > m.MaxLiftoffSpeed + 0.25f;
                Vector4 spdCol = inWindow ? LofTheme.Success : (over ? LofTheme.Danger : LofTheme.Warning);
                FontAwesomeIcon spdIcon = inWindow ? FontAwesomeIcon.Check : (over ? FontAwesomeIcon.ArrowDown : FontAwesomeIcon.ArrowUp);

                LofWidgets.Icon(spdIcon, spdCol);
                ImGui.SameLine(0f, LofTheme.Px(5f));
                ImGui.TextColored(spdCol, Loc.Tf("course.current_speed", m.CurrentPlayerSpeedXZ));
            }
        }
    }

    private void DrawSpeedWarningBanner(MovementSpeedWarningKind kind, string id)
    {
        if (kind == MovementSpeedWarningKind.None)
            return;

        bool sprint = kind == MovementSpeedWarningKind.SprintActive;
        Vector4 col = sprint ? LofTheme.Crimson : LofTheme.Amber;
        string title = sprint ? Loc.T("warn.sprint_title") : Loc.T("warn.nojog_title");
        string body = sprint
            ? Loc.Tf("warn.sprint_body", FfxivPhysicsConstants.JogSpeed)
            : Loc.Tf("warn.nojog_body", FfxivPhysicsConstants.JogSpeed);
        LofWidgets.DrawInlineBanner($"warn_{id}", FontAwesomeIcon.ExclamationTriangle, $"{title} - {body}", col);
        ImGui.Dummy(new Vector2(0f, LofTheme.Px(2f)));
    }

    private void DrawRouteLegendCard()
    {
        if (_legendLang != Loc.Active || _legendItems.Count != 6)
        {
            _legendLang = Loc.Active;
            _legendItems.Clear();
            _legendItems.Add((Loc.T("route.walk"), LofTheme.RouteWalk));
            _legendItems.Add((Loc.T("route.jump"), LofTheme.RouteJump));
            _legendItems.Add((Loc.T("route.drop"), LofTheme.RouteDrop));
            _legendItems.Add((Loc.T("route.updraft"), LofTheme.RouteUpdraft));
            _legendItems.Add((Loc.T("route.boost"), LofTheme.RouteBoost));
            _legendItems.Add((Loc.T("route.takeoff_ready"), LofTheme.Lime));
        }

        using (LofWidgets.Card("course_legend", 8f))
        {
            ImGui.AlignTextToFramePadding();
            ImGui.TextColored(LofTheme.TextStrong, Loc.T("disp.legend"));
            ImGui.SameLine(0f, LofTheme.Px(8f));
            ImGui.BeginGroup();
            LofWidgets.PillFlow(_legendItems, gap: 5f);
            ImGui.EndGroup();
        }
    }
}
