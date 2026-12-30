using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

public sealed partial class MainWindow
{
    private void DrawDiagnosticsSection()
    {
        var snap = _liveCoordinator.LatestSnapshot;
        uint territoryId = _clientState.TerritoryType;

        LofWidgets.PageHeader(Loc.T("nav.diagnostics"), Loc.T("page.diagnostics_sub"));

        // Hook grid
        if (BeginGrid("##lofdiag_hooks", 5, 118f))
        {
            ImGui.TableNextColumn();
            HookTile("diag_h_rx", "ZoneRx", _packetCapture.ZoneRxActive, LofUiText.N(_packetCapture.RxHookCallCount));
            ImGui.TableNextColumn();
            HookTile("diag_h_tx", "ZoneTx", _packetCapture.ZoneTxActive, LofUiText.N(_packetCapture.TxHookCallCount));
            ImGui.TableNextColumn();
            HookTile("diag_h_live", "LiveRx", _packetCapture.LiveRxEnabled, _packetCapture.LiveRxEnabled ? Loc.T("status.ok") : Loc.T("status.off"), neutralWhenOff: true);
            ImGui.TableNextColumn();
            HookTile("diag_h_uns", "Unscrambler", _packetCapture.UnscramblerActive, _packetCapture.UnscramblerActive ? Loc.T("status.ok") : Loc.T("status.off"));
            ImGui.TableNextColumn();
            HookTile("diag_h_key", "LiveKey", _packetCapture.ObfuscationOverrideUsed, _packetCapture.ObfuscationOverrideUsed ? Loc.T("status.ok") : Loc.T("diag.unused"), neutralWhenOff: true);
            ImGui.EndTable();
        }

        using (LofWidgets.Card("diag_autopilot", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.TachometerAlt, Loc.T("diag.ap_activity"));
            DrawAutoPilotTimeline();
            ImGui.Spacing();
            DrawReadinessChipRow(_liveCoordinator.IsRouteEngineReady, _liveCoordinator.MoveHooksActive, _packetCapture.ZoneRxActive && snap.PacketTrackingActive);
        }

        if (BeginGrid("##lofdiag_ap_stats", 3, 130f))
        {
            var ap = _liveCoordinator.LatestAutoPilotOutput;
            bool hooksOk = _liveCoordinator.MoveHooksActive;
            ImGui.TableNextColumn();
            float err = ap.LastLandingErrorXZ;
            bool hasLanding = err > 0.0001f || ap.LastLandingErrorY > 0.0001f;
            Vector4 errCol = !hasLanding ? LofTheme.TextFaint : (err <= 0.8f ? LofTheme.Success : (err <= 1.6f ? LofTheme.Warning : LofTheme.Danger));
            StatTile("ap_tile_landing", Loc.T("ap.last_landing"), hasLanding ? $"{err:F2}" : "-", hasLanding ? Loc.T("unit.dist") : "",
                hasLanding ? Loc.Tf("ap.landing_dy", ap.LastLandingErrorY) : Loc.T("ap.no_landing"), errCol);
            ImGui.TableNextColumn();
            StatTile("ap_tile_replans", Loc.T("ap.replans"), $"{snap.ReplanCount}", "",
                snap.BlacklistedManeuverCount > 0 ? Loc.Tf("ap.replans_bl", snap.BlacklistedManeuverCount) : Loc.T("ap.this_session"));
            ImGui.TableNextColumn();
            StatTile("ap_tile_hook", Loc.T("ap.move_hook"), hooksOk ? Loc.T("ap.hook_on") : Loc.T("ap.hook_off"), "",
                _liveCoordinator.LegacyMoveMode ? Loc.T("ap.mode_legacy") : Loc.T("ap.mode_standard"), hooksOk ? LofTheme.Success : LofTheme.Danger);
            ImGui.EndTable();
        }

        using (LofWidgets.Card("diag_env", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Microchip, Loc.T("diag.environment"));

            string kGameVer = Loc.T("diag.game_version");
            string kTerritory = Loc.T("diag.territory");
            string kHookRvas = Loc.T("diag.hook_rvas");
            string kPacketNote = Loc.T("diag.packet_note");
            string kMoveHook = Loc.T("diag.move_hook");
            float envKeyW = MaxKeyWidth(kGameVer, kTerritory, kHookRvas, kPacketNote, kMoveHook);

            if (BeginKeyValueTable("##diag_env_kv", envKeyW))
            {
                KeyValueRow(kGameVer, _packetCapture.GameVersion);
                KeyValueRow(kTerritory, $"{territoryId} ({LofUiText.MapName(territoryId)})");
                if (!string.IsNullOrEmpty(_packetCapture.HookSummary))
                    KeyValueRow(kHookRvas, _packetCapture.HookSummary, wrap: true);
                if (!string.IsNullOrEmpty(_packetCapture.StatusNote))
                    KeyValueRow(kPacketNote, _packetCapture.StatusNote, LofTheme.Warning, wrap: true);
                KeyValueRow(kMoveHook, _liveCoordinator.MoveHookStatus, _liveCoordinator.MoveHooksActive ? LofTheme.TextMuted : LofTheme.Danger, wrap: true);
                ImGui.EndTable();
            }

            ImGui.Spacing();
            if (LofWidgets.Button("##diag_sync", Loc.T("diag.sync_keys"), LofButtonStyle.Default, FontAwesomeIcon.Key))
                _packetCapture.SyncKeysFromLiveDispatcher();
        }

        using (LofWidgets.Card("diag_cache", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Database, Loc.T("diag.cache"));
            ImGui.TextColored(_liveCoordinator.CacheLoaded ? LofTheme.Success : LofTheme.Danger, _liveCoordinator.CacheStatusMessage);
            string reload = Loc.T("diag.reload");
            float rw = LofWidgets.ButtonWidth(reload, FontAwesomeIcon.Sync);
            ImGui.SetNextItemWidth(MathF.Max(LofTheme.Px(120f), ImGui.GetContentRegionAvail().X - rw - LofTheme.Px(8f)));
            if (ImGui.InputText("##diag_cache_path", ref _cachePathInput, 320))
            {
                _config.RuntimeCachePath = _cachePathInput.Trim();
                Save();
            }
            ImGui.SameLine(0f, LofTheme.Px(8f));
            if (LofWidgets.Button("##diag_reload", reload, LofButtonStyle.Default, FontAwesomeIcon.Sync, heightOverride: ImGui.GetFrameHeight()))
                _liveCoordinator.ReloadCache(_cachePathInput.Trim());
        }

        using (LofWidgets.Card("diag_course", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Route, Loc.T("diag.course_internals"));

            string kPhase = Loc.T("diag.phase");
            string kProfile = Loc.T("diag.profile");
            string kPkt = Loc.T("diag.packet_truth");
            string kZeroBake = Loc.T("diag.zerobake");
            string kRoute = Loc.T("diag.route");
            string kSolve = Loc.T("diag.solve");
            string kSpeed = Loc.T("diag.speed_state");
            string kBlack = Loc.T("diag.blacklisted");
            string kStatus = Loc.T("diag.status_note");
            string kClocks = Loc.T("diag.gimmick_clocks");
            float courseKeyW = MathF.Max(
                MaxKeyWidth(kPhase, kProfile, kPkt, kZeroBake, kRoute),
                MaxKeyWidth(kSolve, kSpeed, kBlack, kStatus, kClocks));

            if (BeginKeyValueTable("##diag_course_kv", courseKeyW))
            {
                KeyValueRow(kPhase, snap.Phase.ToString());
                KeyValueRow(kProfile, snap.ActiveProfile.ToString());
                KeyValueRow(kPkt, snap.PacketTrackingActive ? Loc.T("status.ok") : Loc.T("status.off"));
                KeyValueRow(
                    kZeroBake,
                    $"Enabled={_config.UseZeroBakeEngine}  Context={_liveCoordinator.HasZeroBakeContext}  Ready={_liveCoordinator.IsRouteEngineReady}",
                    _liveCoordinator.HasZeroBakeContext ? LofTheme.Lime : LofTheme.TextMuted);
                KeyValueRow(kRoute, Loc.Tf("diag.route_value", snap.CurrentSegmentIndex, snap.CurrentRoute?.Segments.Count ?? 0, snap.CurrentWaypointIndex, snap.ReplanCount));
                KeyValueRow(kSolve, $"{snap.LastSolveMicroseconds:F0} us (max {snap.MaxSolveMicroseconds:F0} us)");
                KeyValueRow(kSpeed, snap.ActiveSpeedStateLabel);
                KeyValueRow(kBlack, $"{snap.BlacklistedManeuverCount}");
                if (snap.GimmickClocks.Count > 0)
                {
                    var sb = new System.Text.StringBuilder(96);
                    for (int i = 0; i < snap.GimmickClocks.Count; i++)
                    {
                        if (i > 0)
                            sb.Append(", ");
                        var c = snap.GimmickClocks[i];
                        float nextSec = c.GetSecondsUntilNextPulse(snap.SessionTimeSec);
                        sb.Append(Loc.Tf("course.clock", c.Param2, nextSec, c.EstimatedPeriodSec));
                    }
                    KeyValueRow(kClocks, sb.ToString(), LofTheme.RouteUpdraft, wrap: true);
                }
                if (!string.IsNullOrEmpty(snap.StatusNote))
                    KeyValueRow(kStatus, snap.StatusNote, wrap: true);
                ImGui.EndTable();
            }
        }

        using (LofWidgets.Card("diag_audit", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Crosshairs, Loc.T("diag.audit"));
            string run = Loc.T("diag.audit_run");
            float bw = LofWidgets.ButtonWidth(run);
            LofWidgets.RightAlignOrWrap(bw, 8f);
            if (LofWidgets.Button("##diag_audit_run", run, heightOverride: ImGui.GetFrameHeight()))
                _liveCoordinator.RunLiveCollisionAudit();
            if (_liveCoordinator.LastCollisionAudit is { } audit)
            {
                ImGui.TextColored(audit.MismatchCount == 0 ? LofTheme.Success : LofTheme.Warning, audit.SummaryText);
                if (!string.IsNullOrEmpty(audit.SavedPath))
                    LofWidgets.MutedWrapped(audit.SavedPath);
            }
            else
            {
                LofWidgets.MutedWrapped(Loc.T("diag.audit_none"));
            }
        }

        using (LofWidgets.Card("diag_trophies", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Trophy, Loc.Tf("diag.tracked", snap.TrackedTrophies.Count));
            if (ImGui.BeginTable("##lof_tracked", 6, ImGuiTableFlags.BordersInnerH | ImGuiTableFlags.RowBg | ImGuiTableFlags.ScrollY | ImGuiTableFlags.NoSavedSettings, new Vector2(-1f, LofTheme.Px(190f))))
            {
                ImGui.TableSetupScrollFreeze(0, 1);
                ImGui.TableSetupColumn(Loc.T("diag.col_order"), ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(48f));
                ImGui.TableSetupColumn(Loc.T("diag.col_slot"), ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(40f));
                ImGui.TableSetupColumn(Loc.T("diag.col_tier"), ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(56f));
                ImGui.TableSetupColumn("EntityId", ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(92f));
                ImGui.TableSetupColumn(Loc.T("diag.col_status"), ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableSetupColumn("AOI", ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(40f));
                ImGui.TableHeadersRow();
                var trophies = snap.TrackedTrophies;
                for (int i = 0; i < trophies.Count; i++)
                {
                    var t = trophies[i];
                    ImGui.TableNextRow();
                    ImGui.TableNextColumn();
                    ImGui.TextUnformatted(t.PlannedVisitOrder > 0 ? $"#{t.PlannedVisitOrder}" : "-");
                    ImGui.TableNextColumn();
                    ImGui.TextUnformatted(t.SlotIndex >= 0 ? $"{t.SlotIndex + 1}" : "?");
                    ImGui.TableNextColumn();
                    ImGui.TextColored(LofTheme.TierColor(t.BaseId), LofUiText.TierLabel(t.BaseId));
                    ImGui.TableNextColumn();
                    ImGui.TextColored(LofTheme.TextMuted, $"0x{t.EntityId:X}");
                    ImGui.TableNextColumn();
                    if (t.Collected)
                    {
                        string s = t.ConfirmedByPacket
                            ? Loc.Tf("diag.status_ack", t.ServerSlotIndex ?? -1, t.CollectedTimeSec ?? 0f)
                            : Loc.Tf("diag.status_fallback", t.CollectedTimeSec ?? 0f);
                        ImGui.TextColored(t.ConfirmedByPacket ? LofTheme.Success : LofTheme.Warning, s);
                    }
                    else
                    {
                        ImGui.TextColored(LofTheme.TextMuted, Loc.Tf("diag.status_pending", t.DiscoveredTimeSec));
                    }
                    ImGui.TableNextColumn();
                    ImGui.TextColored(t.CurrentlyInAoi ? LofTheme.Text : LofTheme.TextFaint, t.CurrentlyInAoi ? "IN" : "OUT");
                }
                ImGui.EndTable();
            }
        }

        using (LofWidgets.Card("diag_player", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.User, Loc.T("diag.player"));
            var p = _captureManager.LivePosition;
            string kPos = Loc.T("diag.position");
            string kSpd = Loc.T("diag.speed");
            string kFlags = Loc.T("diag.flags");
            if (BeginKeyValueTable("##diag_player_kv", MaxKeyWidth(kPos, kSpd, kFlags)))
            {
                KeyValueRow(kPos, $"({p.X:F2}, {p.Y:F2}, {p.Z:F2})  yaw {_captureManager.LiveYawRad:F2}");
                KeyValueRow(kSpd, $"XZ {_captureManager.LiveSpeedXZ:F2}  Vy {_captureManager.LiveVy:F2}");
                KeyValueRow(kFlags, $"Jump={_captureManager.LiveIsJumping}  Walk={_captureManager.LiveIsWalking}  Jog={_captureManager.LiveHasJog}  Sprint={_captureManager.LiveHasSprint}");
                ImGui.EndTable();
            }

            var objs = _captureManager.GetTrackedObjectsSnapshot();
            ImGui.Spacing();
            ImGui.TextColored(LofTheme.TextStrong, Loc.Tf("diag.event_objects", objs.Count));
            if (ImGui.BeginTable("##lof_eventobjs", 6, ImGuiTableFlags.BordersInnerH | ImGuiTableFlags.RowBg | ImGuiTableFlags.ScrollY | ImGuiTableFlags.NoSavedSettings, new Vector2(-1f, LofTheme.Px(170f))))
            {
                ImGui.TableSetupScrollFreeze(0, 1);
                ImGui.TableSetupColumn("EntityId", ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(88f));
                ImGui.TableSetupColumn("BaseId", ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(70f));
                ImGui.TableSetupColumn("Name", ImGuiTableColumnFlags.WidthStretch);
                ImGui.TableSetupColumn("dXZ", ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(52f));
                ImGui.TableSetupColumn("dY", ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(52f));
                ImGui.TableSetupColumn("State", ImGuiTableColumnFlags.WidthFixed, LofTheme.Px(80f));
                ImGui.TableHeadersRow();
                for (int i = 0; i < objs.Count; i++)
                {
                    var o = objs[i];
                    ImGui.TableNextRow();
                    ImGui.TableNextColumn();
                    ImGui.TextColored(LofTheme.TextMuted, $"0x{o.EntityId:X}");
                    ImGui.TableNextColumn();
                    ImGui.TextUnformatted($"{o.BaseId}");
                    ImGui.TableNextColumn();
                    ImGui.TextUnformatted(string.IsNullOrEmpty(o.Name) ? "-" : o.Name);
                    ImGui.TableNextColumn();
                    ImGui.TextUnformatted($"{o.LastDistXZ:F2}");
                    ImGui.TableNextColumn();
                    ImGui.TextUnformatted($"{o.LastDistY:F2}");
                    ImGui.TableNextColumn();
                    ImGui.TextColored(LofTheme.TextFaint, $"{o.EventState}/{o.Visibility}/{o.RenderFlags:X}");
                }
                ImGui.EndTable();
            }
        }
    }

    private static void HookTile(string id, string name, bool ok, string value, bool neutralWhenOff = false)
    {
        using (LofWidgets.Card(id, 9f))
        {
            Vector4 dot = ok ? LofTheme.Success : (neutralWhenOff ? LofTheme.TextFaint : LofTheme.Danger);
            Vector2 pos = ImGui.GetCursorScreenPos();
            float h = ImGui.GetTextLineHeight();
            float r = LofTheme.Px(3.5f);
            ImGui.GetWindowDrawList().AddCircleFilled(new Vector2(pos.X + r, pos.Y + (h * 0.5f)), r, LofTheme.U32(dot), 12);
            ImGui.Dummy(new Vector2(r * 2f, h));
            ImGui.SameLine(0f, LofTheme.Px(6f));
            ImGui.TextColored(LofTheme.TextMuted, name);
            ImGui.TextColored(ok ? LofTheme.TextStrong : LofTheme.TextFaint, value);
        }
    }

    private static float MaxKeyWidth(string a, string b, string c)
        => MathF.Max(ImGui.CalcTextSize(a).X, MathF.Max(ImGui.CalcTextSize(b).X, ImGui.CalcTextSize(c).X));

    private static float MaxKeyWidth(string a, string b, string c, string d)
        => MathF.Max(MaxKeyWidth(a, b, c), ImGui.CalcTextSize(d).X);

    private static float MaxKeyWidth(string a, string b, string c, string d, string e)
        => MathF.Max(MaxKeyWidth(a, b, c, d), ImGui.CalcTextSize(e).X);

    private static bool BeginKeyValueTable(string id, float maxKeyWidth)
    {
        if (!ImGui.BeginTable(id, 2, ImGuiTableFlags.SizingStretchProp | ImGuiTableFlags.NoSavedSettings))
            return false;
        ImGui.TableSetupColumn("K", ImGuiTableColumnFlags.WidthFixed, maxKeyWidth + LofTheme.Px(14f));
        ImGui.TableSetupColumn("V", ImGuiTableColumnFlags.WidthStretch);
        return true;
    }

    private static void KeyValueRow(string key, string value, Vector4? valueColor = null, bool wrap = false)
    {
        ImGui.TableNextRow();
        ImGui.TableNextColumn();
        ImGui.TextColored(LofTheme.TextFaint, key);
        ImGui.TableNextColumn();
        if (wrap)
        {
            ImGui.PushStyleColor(ImGuiCol.Text, valueColor ?? LofTheme.Text);
            ImGui.TextWrapped(value);
            ImGui.PopStyleColor();
        }
        else
        {
            ImGui.TextColored(valueColor ?? LofTheme.Text, value);
        }
    }

    private void DrawReadinessChipRow(bool engineReady, bool hooksOk, bool pktOk)
    {
        float gap = LofTheme.Px(6f);
        string cacheLbl = Loc.T("rail.cache");
        string hookLbl = Loc.T("ap.move_hook");
        string pktLbl = Loc.T("rail.packets");

        DrawReadinessChip(cacheLbl, engineReady,
            engineReady ? (_liveCoordinator.CacheLoaded ? Loc.Tf("rail.cache_value", _liveCoordinator.CacheTableCount) : Loc.T("status.ok"))
                        : (_liveCoordinator.HasZeroBakeContext ? Loc.T("ap.ready_zerobake_building") : Loc.T("status.off")));
        ImGui.SameLine(0f, gap);
        DrawReadinessChip(hookLbl, hooksOk, hooksOk ? Loc.T("ap.hook_on") : Loc.T("ap.hook_off"));
        ImGui.SameLine(0f, gap);
        DrawReadinessChip(pktLbl, pktOk, pktOk ? Loc.T("status.ok") : (_packetCapture.ZoneRxActive ? Loc.T("status.idle") : Loc.T("status.off")));
    }

    private static void DrawReadinessChip(string label, bool ok, string status)
    {
        Vector4 col = ok ? LofTheme.Success : LofTheme.Danger;
        LofWidgets.DotPill($"{label}: {status}", col);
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

        float avail = ImGui.GetContentRegionAvail().X - ww - LofTheme.Px(12f);
        float used = 0f;
        float itemGap = LofTheme.Px(9f);
        DrawTimelineLegendItem(ref used, avail, itemGap, Loc.T("route.walk"), LofTheme.RouteWalk);
        DrawTimelineLegendItem(ref used, avail, itemGap, Loc.T("route.jump"), LofTheme.RouteJump);
        DrawTimelineLegendItem(ref used, avail, itemGap, Loc.T("route.updraft"), LofTheme.RouteUpdraft);
        DrawTimelineLegendItem(ref used, avail, itemGap, Loc.T("route.boost"), LofTheme.RouteBoost);
        DrawTimelineLegendItem(ref used, avail, itemGap, Loc.T("ap.sub.trophydwell"), LofTheme.TextMuted);
        DrawTimelineLegendItem(ref used, avail, itemGap, Loc.T("ap.timeline_paused"), LofTheme.Warning);
        DrawTimelineLegendItem(ref used, avail, itemGap, Loc.T("ap.timeline_stuck"), LofTheme.Danger);
        DrawTimelineLegendItem(ref used, avail, itemGap, Loc.T("ap.timeline_done"), LofTheme.Success);

        if (LofWidgets.RightAlignOrWrap(ww, 8f))
            LofWidgets.Faint(window);
        else
            LofWidgets.Faint(window);
    }

    private static void DrawTimelineLegendItem(ref float used, float maxRowWidth, float gap, string label, Vector4 color)
    {
        float itemW = (LofTheme.Px(4f) * 2f) + LofTheme.Px(5f) + ImGui.CalcTextSize(label).X;
        if (used > 0f && used + gap + itemW <= maxRowWidth)
        {
            ImGui.SameLine(0f, gap);
            used += gap + itemW;
        }
        else
        {
            used = itemW;
        }
        LofWidgets.Legend(label, color);
    }
}
