using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.UI.Theme;

namespace LeapOfFaith.Recorder.UI;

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

        using (LofWidgets.Card("diag_env", 12f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Microchip, Loc.T("diag.environment"));
            ImGui.Spacing();
            KeyValue(Loc.T("diag.game_version"), _packetCapture.GameVersion);
            KeyValue(Loc.T("diag.territory"), $"{territoryId} ({LofUiText.MapName(territoryId)})");
            if (!string.IsNullOrEmpty(_packetCapture.HookSummary))
                KeyValue(Loc.T("diag.hook_rvas"), _packetCapture.HookSummary, wrap: true);
            if (!string.IsNullOrEmpty(_packetCapture.StatusNote))
                KeyValue(Loc.T("diag.packet_note"), _packetCapture.StatusNote, LofTheme.Warning, wrap: true);
            KeyValue(Loc.T("diag.move_hook"), _liveCoordinator.MoveHookStatus, _liveCoordinator.MoveHooksActive ? LofTheme.TextMuted : LofTheme.Danger, wrap: true);

            ImGui.Spacing();
            if (LofWidgets.Button("##diag_sync", Loc.T("diag.sync_keys"), LofButtonStyle.Default, FontAwesomeIcon.Key))
                _packetCapture.SyncKeysFromLiveDispatcher();
        }

        using (LofWidgets.Card("diag_cache", 12f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Database, Loc.T("diag.cache"));
            ImGui.Spacing();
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

        using (LofWidgets.Card("diag_course", 12f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Route, Loc.T("diag.course_internals"));
            ImGui.Spacing();
            KeyValue(Loc.T("diag.phase"), snap.Phase.ToString());
            KeyValue(Loc.T("diag.profile"), snap.ActiveProfile.ToString());
            KeyValue(Loc.T("diag.packet_truth"), snap.PacketTrackingActive ? Loc.T("status.ok") : Loc.T("status.off"));
            KeyValue(Loc.T("diag.route"), Loc.Tf("diag.route_value", snap.CurrentSegmentIndex, snap.CurrentRoute?.Segments.Count ?? 0, snap.CurrentWaypointIndex, snap.ReplanCount));
            KeyValue(Loc.T("diag.solve"), $"{snap.LastSolveMicroseconds:F0} us (max {snap.MaxSolveMicroseconds:F0} us)");
            KeyValue(Loc.T("diag.speed_state"), snap.ActiveSpeedStateLabel);
            KeyValue(Loc.T("diag.blacklisted"), $"{snap.BlacklistedManeuverCount}");
            if (!string.IsNullOrEmpty(snap.StatusNote))
                KeyValue(Loc.T("diag.status_note"), snap.StatusNote, wrap: true);
        }

        using (LofWidgets.Card("diag_audit", 12f))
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

        using (LofWidgets.Card("diag_trophies", 12f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Trophy, Loc.Tf("diag.tracked", snap.TrackedTrophies.Count));
            ImGui.Spacing();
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
                foreach (var t in snap.TrackedTrophies)
                {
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

        using (LofWidgets.Card("diag_player", 12f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.User, Loc.T("diag.player"));
            ImGui.Spacing();
            var p = _captureManager.LivePosition;
            KeyValue(Loc.T("diag.position"), $"({p.X:F2}, {p.Y:F2}, {p.Z:F2})  yaw {_captureManager.LiveYawRad:F2}");
            KeyValue(Loc.T("diag.speed"), $"XZ {_captureManager.LiveSpeedXZ:F2}  Vy {_captureManager.LiveVy:F2}");
            KeyValue(Loc.T("diag.flags"), $"Jump={_captureManager.LiveIsJumping}  Walk={_captureManager.LiveIsWalking}  Jog={_captureManager.LiveHasJog}  Sprint={_captureManager.LiveHasSprint}");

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
                foreach (var o in objs)
                {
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

    private static void KeyValue(string key, string value, Vector4? valueColor = null, bool wrap = false)
    {
        float keyW = LofTheme.Px(120f);
        float start = ImGui.GetCursorPosX();
        ImGui.TextColored(LofTheme.TextFaint, key);
        ImGui.SameLine(start + keyW);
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
}
