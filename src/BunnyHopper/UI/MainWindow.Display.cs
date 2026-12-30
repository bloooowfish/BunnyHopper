using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

public sealed partial class MainWindow
{
    private void DrawDisplaySection()
    {
        LofWidgets.PageHeader(Loc.T("nav.display"), Loc.T("page.display_sub"));

        if (BeginColumns("##lofdisp_cols", 2, 1.0f, 1.0f))
        {
            ImGui.TableNextColumn();
            using (LofWidgets.Card("disp_guide", 10f))
            {
                LofWidgets.CardHeader(FontAwesomeIcon.LayerGroup, Loc.T("disp.guide_header"));

                bool enableGuide = _config.EnableLiveGuide;
                if (LofWidgets.SettingRowToggle("disp_guide_on", Loc.T("disp.guide"), Loc.T("disp.guide_sub"), ref enableGuide))
                {
                    _config.EnableLiveGuide = enableGuide;
                    Save();
                }
                LofTheme.SubtleDivider();

                bool show3d = _config.Show3DOverlay;
                if (LofWidgets.SettingRowToggle("disp_3d", Loc.T("disp.overlay"), Loc.T("disp.overlay_sub"), ref show3d))
                {
                    _config.Show3DOverlay = show3d;
                    Save();
                }
                LofTheme.SubtleDivider();

                if (_rangeLang != Loc.Active)
                {
                    _rangeLang = Loc.Active;
                    _rangeLabels[0] = Loc.T("disp.range_next");
                    _rangeLabels[1] = Loc.T("disp.range_full");
                }
                int range = _config.ShowAllRemainingLegs ? 1 : 0;
                LofWidgets.SettingRowControl("disp_range", Loc.T("disp.range"), Loc.T("disp.range_sub"), 200f, w =>
                {
                    if (LofWidgets.SegmentedControl("##disp_range_seg", _rangeLabels, ref range, w))
                    {
                        _config.ShowAllRemainingLegs = range == 1;
                        Save();
                    }
                });
                LofTheme.SubtleDivider();

                bool showCues = _config.ShowManeuverCues;
                if (LofWidgets.SettingRowToggle("disp_cues", Loc.T("disp.cues"), Loc.T("disp.cues_sub"), ref showCues))
                {
                    _config.ShowManeuverCues = showCues;
                    Save();
                }
                LofTheme.SubtleDivider();

                bool showLabels = _config.ShowTrophyLabels;
                if (LofWidgets.SettingRowToggle("disp_labels", Loc.T("disp.labels"), null, ref showLabels))
                {
                    _config.ShowTrophyLabels = showLabels;
                    Save();
                }
            }

            ImGui.TableNextColumn();
            using (LofWidgets.Card("disp_lines", 10f))
            {
                LofWidgets.CardHeader(FontAwesomeIcon.SlidersH, Loc.T("disp.overlay"));
                float thickness = _config.OverlayLineThickness;
                LofWidgets.SettingRowControl("disp_thick", Loc.T("disp.line_width"), null, 200f, w =>
                {
                    if (LofWidgets.Slider("##disp_thick_s", ref thickness, 1.0f, 7.0f, v => $"{v:F1}", w))
                    {
                        _config.OverlayLineThickness = MathF.Round(thickness * 10f) / 10f;
                        Save();
                    }
                });
                LofTheme.SubtleDivider();
                float maxDist = _config.OverlayMaxDrawDistance;
                LofWidgets.SettingRowControl("disp_dist", Loc.T("disp.max_dist"), Loc.T("disp.max_dist_sub"), 200f, w =>
                {
                    if (LofWidgets.Slider("##disp_dist_s", ref maxDist, 30f, 250f, v => $"{v:F0} {Loc.T("unit.dist")}", w))
                    {
                        _config.OverlayMaxDrawDistance = MathF.Round(maxDist);
                        Save();
                    }
                });
            }

            using (LofWidgets.Card("disp_hud", 10f))
            {
                LofWidgets.CardHeader(FontAwesomeIcon.WindowMaximize, Loc.T("disp.hud_header"));
                bool showHud = _config.ShowCompactHud;
                if (LofWidgets.SettingRowToggle("disp_hud_on", Loc.T("disp.hud"), Loc.T("disp.hud_sub"), ref showHud))
                {
                    _config.ShowCompactHud = showHud;
                    Save();
                }
                LofTheme.SubtleDivider();
                bool locked = _config.HudLocked;
                if (LofWidgets.SettingRowToggle("disp_hud_lock", Loc.T("disp.hud_lock"), Loc.T("disp.hud_lock_sub"), ref locked))
                {
                    _config.HudLocked = locked;
                    Save();
                }
                LofTheme.SubtleDivider();
                float alpha = _config.HudBackgroundAlpha * 100f;
                LofWidgets.SettingRowControl("disp_hud_alpha", Loc.T("disp.hud_alpha"), null, 200f, w =>
                {
                    if (LofWidgets.Slider("##disp_hud_alpha_s", ref alpha, 30f, 100f, v => $"{v:F0}%", w))
                    {
                        _config.HudBackgroundAlpha = Math.Clamp(MathF.Round(alpha) / 100f, 0.3f, 1f);
                        Save();
                    }
                });
            }
            ImGui.EndTable();
        }

        using (LofWidgets.Card("disp_general", 10f))
        {
            LofWidgets.CardHeader(FontAwesomeIcon.Globe, Loc.T("disp.general_header"));
            int lang = (int)_config.Language;
            LofWidgets.SettingRowControl("disp_lang", Loc.T("disp.language"), Loc.T("disp.language_sub"), 210f, w =>
            {
                if (LofWidgets.SegmentedControl("##disp_lang_seg", LangLabels, ref lang, w))
                {
                    _config.Language = (UiLanguage)lang;
                    Loc.Apply(_config.Language);
                    Save();
                }
            });
            LofTheme.SubtleDivider();
            bool researchMode = _config.ResearchMode;
            if (LofWidgets.SettingRowToggle("disp_research", Loc.T("disp.research_mode"), Loc.T("disp.research_mode_sub"), ref researchMode))
            {
                _config.ResearchMode = researchMode;
                Save();
            }
        }
    }
}
