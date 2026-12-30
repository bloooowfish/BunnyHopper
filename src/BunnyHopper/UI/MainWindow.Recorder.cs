using System;
using System.Diagnostics;
using System.IO;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using BunnyHopper.Capture;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

public sealed partial class MainWindow
{
    private void DrawResearchSection()
    {
        if (!_config.ResearchMode)
        {
            ImGui.Dummy(new Vector2(0f, LofTheme.Px(28f)));
            float totalAvail = ImGui.GetContentRegionAvail().X;
            float cardW = MathF.Min(LofTheme.Px(460f), MathF.Max(LofTheme.Px(260f), totalAvail - LofTheme.Px(24f)));
            float startX = MathF.Max(0f, (totalAvail - cardW) * 0.5f);
            if (startX > 0f)
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + startX);

            using (LofWidgets.Card("research_locked", 18f, width: cardW))
            {
                float avail = ImGui.GetContentRegionAvail().X;
                float orb = LofTheme.Px(44f);
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, (avail - orb) * 0.5f));
                Vector2 p = ImGui.GetCursorScreenPos();
                Vector2 c = p + new Vector2(orb * 0.5f);
                var draw = ImGui.GetWindowDrawList();
                draw.AddCircleFilled(c, orb * 0.5f, LofTheme.U32(LofTheme.SurfaceHover), 32);
                draw.AddCircle(c, (orb * 0.5f) - 0.5f, LofTheme.U32(LofTheme.BorderStrong), 32, 1.2f);
                ImGui.PushFont(UiBuilder.IconFont);
                string ic = FontAwesomeIcon.Lock.ToIconString();
                Vector2 isz = ImGui.CalcTextSize(ic);
                draw.AddText(c - (isz * 0.5f), LofTheme.U32(LofTheme.TextMuted), ic);
                ImGui.PopFont();
                ImGui.Dummy(new Vector2(orb, orb));

                ImGui.Spacing();
                string title = Loc.T("nav.research");
                Vector2 titleSz = LofWidgets.CalcLargeTextSize(title, 1.2f);
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, (avail - titleSz.X) * 0.5f));
                LofWidgets.LargeText(title, 1.2f, LofTheme.TextStrong);

                ImGui.Spacing();
                ImGui.PushTextWrapPos(ImGui.GetCursorPosX() + avail);
                string msg = Loc.T("nav.lab_locked_msg");
                Vector2 msgSz = ImGui.CalcTextSize(msg, wrapWidth: avail);
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, (avail - msgSz.X) * 0.5f));
                ImGui.TextColored(LofTheme.TextMuted, msg);
                ImGui.PopTextWrapPos();

                ImGui.Spacing();
                ImGui.Spacing();
                string enableBtn = Loc.T("nav.lab_enable_btn");
                float btnW = LofWidgets.ButtonWidth(enableBtn, FontAwesomeIcon.Unlock);
                ImGui.SetCursorPosX(ImGui.GetCursorPosX() + MathF.Max(0f, (avail - btnW) * 0.5f));
                if (LofWidgets.Button("##research_enable", enableBtn, LofButtonStyle.Primary, FontAwesomeIcon.Unlock))
                {
                    _config.ResearchMode = true;
                    Save();
                }
            }
            return;
        }

        if (_researchTabLang != Loc.Active)
        {
            _researchTabLang = Loc.Active;
            _researchTabLabels[0] = Loc.T("nav.recorder");
            _researchTabLabels[1] = Loc.T("nav.diagnostics");
        }

        float segW = MathF.Min(LofTheme.Px(260f), ImGui.GetContentRegionAvail().X);
        LofWidgets.SegmentedControl("##research_subtab", _researchTabLabels, ref _researchSubTab, segW);
        ImGui.Spacing();

        if (_researchSubTab == 0)
            DrawRecorderSection();
        else
            DrawDiagnosticsSection();
    }

    private void DrawRecorderSection()
    {
        uint territoryId = _clientState.TerritoryType;
        bool capturing = _captureManager.IsCapturing;

        LofWidgets.PageHeader(Loc.T("nav.recorder"), Loc.T("page.recorder_sub"));

        using (LofWidgets.Card("rec_status", 11f,
                   border: capturing ? LofTheme.Danger with { W = 0.5f } : null,
                   tint: capturing ? LofTheme.Danger with { W = 0.10f } : null))
        {
            float orb = LofTheme.Px(40f);
            Vector2 p = ImGui.GetCursorScreenPos();
            Vector2 c = p + new Vector2(orb * 0.5f);
            var draw = ImGui.GetWindowDrawList();
            if (capturing)
            {
                float pulse = 0.5f + (0.5f * MathF.Sin((float)ImGui.GetTime() * 4f));
                draw.AddCircleFilled(c, orb * 0.5f, LofTheme.U32(LofTheme.Danger with { W = 0.12f + (0.10f * pulse) }), 32);
                draw.AddCircleFilled(c, LofTheme.Px(7f), LofTheme.U32(LofTheme.Danger), 24);
            }
            else
            {
                draw.AddCircleFilled(c, orb * 0.5f, LofTheme.U32(LofTheme.SurfaceHover), 32);
                draw.AddCircleFilled(c, LofTheme.Px(7f), LofTheme.U32(LofTheme.TextFaint), 24);
            }
            ImGui.Dummy(new Vector2(orb, orb));

            ImGui.SameLine(0f, LofTheme.Px(12f));
            ImGui.BeginGroup();
            LofWidgets.LargeText(capturing ? Loc.T("rec.recording") : Loc.T("rec.idle"), 1.12f, LofTheme.TextStrong);
            string sub = capturing
                ? Path.GetFileName(_captureManager.ActiveSessionDir.TrimEnd('\\', '/'))
                : Loc.T("rec.idle_sub");
            ImGui.TextColored(LofTheme.TextMuted, sub);
            ImGui.EndGroup();

            string action = capturing ? Loc.T("rec.stop") : Loc.T("rec.start");
            FontAwesomeIcon actionIcon = capturing ? FontAwesomeIcon.Save : FontAwesomeIcon.DotCircle;
            float btnW = LofWidgets.ButtonWidth(action, actionIcon);
            string clock = capturing ? LofUiText.FormatClock(_captureManager.ElapsedSec) : string.Empty;
            float clockScale = 1.55f;
            Vector2 clockSz = capturing ? LofWidgets.CalcLargeTextSize(clock, clockScale) : Vector2.Zero;
            float gap = LofTheme.Px(14f);
            float right = clockSz.X + (capturing ? gap : 0f) + btnW;

            bool sameRow = RightAlignBlock(right, gap * 2f);
            float baseY = ImGui.GetCursorPosY();
            float rowH = sameRow ? orb : MathF.Max(clockSz.Y, ImGui.GetFrameHeight());
            if (capturing)
            {
                ImGui.SetCursorPosY(baseY + ((rowH - clockSz.Y) * 0.5f));
                LofWidgets.LargeText(clock, clockScale, LofTheme.TextStrong);
                ImGui.SameLine(0f, gap);
            }
            ImGui.SetCursorPosY(baseY + ((rowH - ImGui.GetFrameHeight()) * 0.5f));
            if (LofWidgets.Button("##rec_action", action, capturing ? LofButtonStyle.Default : LofButtonStyle.Primary, actionIcon))
            {
                if (capturing)
                    _captureManager.StopCapture();
                else
                    _captureManager.StartCapture($"Manual start in T{territoryId}");
            }
        }

        if (BeginGrid("##lofrec_stats", 4, 120f))
        {
            ImGui.TableNextColumn();
            StatTile("rec_t_frames", Loc.T("rec.telemetry"), LofUiText.N(_captureManager.FrameCount));
            ImGui.TableNextColumn();
            StatTile("rec_t_ap", Loc.T("rec.autopilot_log"), LofUiText.N(_captureManager.AutoPilotFrameCount));
            ImGui.TableNextColumn();
            StatTile("rec_t_pkt", Loc.T("rec.packets"), LofUiText.N(_captureManager.PacketCountRx), $"/ {LofUiText.N(_captureManager.PacketCountTx)}");
            ImGui.TableNextColumn();
            StatTile("rec_t_obj", Loc.T("rec.objects"), LofUiText.N(_captureManager.ObjectEventCount));
            ImGui.EndTable();
        }

        using (LofWidgets.Card("rec_options", 10f))
        {
            bool autoLof = _config.AutoCaptureLeapOfFaith;
            if (LofWidgets.SettingRowToggle("rec_auto", Loc.T("rec.opt_auto"), Loc.T("rec.opt_auto_sub"), ref autoLof))
            {
                _config.AutoCaptureLeapOfFaith = autoLof;
                Save();
            }
            LofTheme.SubtleDivider();
            bool capPkts = _config.CaptureZonePackets;
            if (LofWidgets.SettingRowToggle("rec_pkts", Loc.T("rec.opt_packets"), Loc.T("rec.opt_packets_sub"), ref capPkts))
            {
                _config.CaptureZonePackets = capPkts;
                Save();
            }
            LofTheme.SubtleDivider();
            bool autoAudit = _config.AutoAuditLiveCollisionOnEntry;
            if (LofWidgets.SettingRowToggle("rec_audit", Loc.T("rec.opt_audit"), Loc.T("rec.opt_audit_sub"), ref autoAudit))
            {
                _config.AutoAuditLiveCollisionOnEntry = autoAudit;
                Save();
            }
            LofTheme.SubtleDivider();

            ImGui.AlignTextToFramePadding();
            ImGui.TextColored(LofTheme.Text, Loc.T("rec.output"));
            string openLabel = Loc.T("rec.open_folder");
            float openW = LofWidgets.ButtonWidth(openLabel, FontAwesomeIcon.FolderOpen);
            ImGui.SetNextItemWidth(MathF.Max(LofTheme.Px(120f), ImGui.GetContentRegionAvail().X - openW - LofTheme.Px(8f)));
            if (ImGui.InputText("##rec_dir", ref _dirInput, 260))
            {
                _config.OutputDirectory = _dirInput.Trim();
                Save();
            }
            ImGui.SameLine(0f, LofTheme.Px(8f));
            string showDir = !string.IsNullOrEmpty(_captureManager.ActiveSessionDir)
                ? _captureManager.ActiveSessionDir
                : (!string.IsNullOrEmpty(_captureManager.LastSavedDir) ? _captureManager.LastSavedDir : _config.OutputDirectory);
            if (LofWidgets.Button("##rec_open", openLabel, LofButtonStyle.Default, FontAwesomeIcon.FolderOpen, heightOverride: ImGui.GetFrameHeight()) && Directory.Exists(showDir))
                Process.Start(new ProcessStartInfo { FileName = showDir, UseShellExecute = true });

            if (!string.IsNullOrEmpty(_captureManager.LastSavedDir) && !capturing)
            {
                LofWidgets.Faint(Loc.Tf("rec.last_saved", Path.GetFileName(_captureManager.LastSavedDir.TrimEnd('\\', '/'))));
            }
        }

        if (!TelemetryCaptureManager.IsLeapOfFaithTerritory(territoryId))
            LofWidgets.Faint(Loc.T("rec.outside_hint"));
    }
}
