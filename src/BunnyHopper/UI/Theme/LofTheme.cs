using System;
using System.Collections.Generic;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;

namespace BunnyHopper.UI.Theme;

/// <summary>
/// Leap of Faith BunnyHopper obsidian design tokens (acid-lime to cyan accents on deep obsidian).
/// The same semantic route colors are shared by the ImGui windows and the 3D world overlay.
/// </summary>
public static class LofTheme
{
    public const float RadiusSm = 1f;
    public const float RadiusMd = 2f;
    public const float RadiusLg = 2f;
    public const float RadiusPill = 999f;

    // Surfaces (obsidian)
    public static readonly Vector4 Bg = Hex(0x07080A);
    public static readonly Vector4 Rail = Hex(0x0B0D11);
    public static readonly Vector4 Surface = Hex(0x0F1217);
    public static readonly Vector4 SurfaceHover = Hex(0x161B23);
    public static readonly Vector4 SurfaceActive = Hex(0x232936);
    public static readonly Vector4 Border = Hex(0x232730);
    public static readonly Vector4 BorderStrong = Hex(0x363C49);
    public static readonly Vector4 Input = Hex(0x0A0C10);
    public static readonly Vector4 InputHover = Hex(0x12161E);
    public static readonly Vector4 InputActive = Hex(0x1A202B);
    public static readonly Vector4 ButtonBg = Hex(0x1A202A);
    public static readonly Vector4 ButtonHover = Hex(0x242C3A);
    public static readonly Vector4 ButtonActive = Hex(0x2E384A);

    // Text
    public static readonly Vector4 Text = Hex(0xF4F6F8);
    public static readonly Vector4 TextMuted = Hex(0x8B94A3);
    public static readonly Vector4 TextFaint = Hex(0x7A8291);
    public static readonly Vector4 TextStrong = Hex(0xFFFFFF);
    public static readonly Vector4 Ink = Hex(0x07080A);

    // BunnyHopper accents
    public static readonly Vector4 Lime = Hex(0xC8FF3D);
    public static readonly Vector4 LimeHover = Hex(0xD8FF70);
    public static readonly Vector4 LimeActive = Hex(0xA6D929);
    public static readonly Vector4 LimeSoft = Hex(0xC8FF3D, 0.14f);
    public static readonly Vector4 Cyan = Hex(0x3DE1FF);
    public static readonly Vector4 CyanSoft = Hex(0x3DE1FF, 0.16f);
    public static readonly Vector4 Crimson = Hex(0xFF3D8B);
    public static readonly Vector4 CrimsonSoft = Hex(0xFF3D8B, 0.16f);
    public static readonly Vector4 Amber = Hex(0xFFB020);
    public static readonly Vector4 AmberSoft = Hex(0xFFB020, 0.16f);
    public static readonly Vector4 Goal = Hex(0xE6F7FF);

    // Status & compatibility aliases
    public static readonly Vector4 Success = Hex(0x3DD68C);
    public static readonly Vector4 Warning = Amber;
    public static readonly Vector4 Danger = Crimson;
    public static readonly Vector4 DangerText = Hex(0xFF89B8);
    public static readonly Vector4 Info = Cyan;
    public static readonly Vector4 Sky = Cyan;
    public static readonly Vector4 SkySoft = CyanSoft;
    public static readonly Vector4 Gold = Hex(0xF2B441);
    public static readonly Vector4 GoldHover = Hex(0xFFC861);
    public static readonly Vector4 GoldActive = Hex(0xD99A2B);
    public static readonly Vector4 GoldSoft = Hex(0xF2B441, 0.15f);
    public static readonly Vector4 RowAlt = new(1f, 1f, 1f, 0.025f);

    // Route semantics (6-color separated palette shared by legend + 3D overlay)
    public static readonly Vector4 RouteWalk = Hex(0x3CC8F0);
    public static readonly Vector4 RouteJump = Hex(0xF2B441);
    public static readonly Vector4 RouteDrop = Hex(0xA879FF);
    public static readonly Vector4 RouteUpdraft = Hex(0xFF6FB5);
    public static readonly Vector4 RouteBoost = Hex(0xB6F04A);
    public static readonly Vector4 RouteSteep = Hex(0x3CC8F0);

    // Trophy tiers
    public static readonly Vector4 TierGold = Hex(0xFFD447);
    public static readonly Vector4 TierSilver = Hex(0xC9D6E8);
    public static readonly Vector4 TierBronze = Hex(0xE0915A);

    // Overlay surfaces
    public static readonly Vector4 OverlayCard = Hex(0x07080A, 0.86f);
    public static readonly Vector4 OverlayText = Hex(0xF4F6F8);

    private static readonly Stack<Scope> WindowScopes = new();
    private static Vector2 titleFramePadding;

    public static float Px(float v) => v * ImGuiHelpers.GlobalScale;
    public static Vector2 Px(float x, float y) => new(x * ImGuiHelpers.GlobalScale, y * ImGuiHelpers.GlobalScale);
    public static uint U32(Vector4 c) => ImGui.GetColorU32(c);
    public static Vector4 WithAlpha(Vector4 c, float a) => c with { W = a };

    public static Vector4 ContrastText(Vector4 bg)
    {
        float lum = (0.2126f * bg.X) + (0.7152f * bg.Y) + (0.0722f * bg.Z);
        return lum > 0.45f ? Ink : TextStrong;
    }

    public static Vector4 SegmentColor(RouteSegmentKind kind) => kind switch
    {
        RouteSegmentKind.Walk => RouteWalk,
        RouteSegmentKind.Jump => RouteJump,
        RouteSegmentKind.DropOff => RouteDrop,
        RouteSegmentKind.Updraft => RouteUpdraft,
        RouteSegmentKind.SpeedBoost => RouteBoost,
        _ => TextMuted,
    };

    public static Vector4 EdgeColor(JumpEdgeKind kind) => kind switch
    {
        JumpEdgeKind.DropOff => RouteDrop,
        JumpEdgeKind.Updraft => RouteUpdraft,
        _ => RouteJump,
    };

    public static Vector4 TierColor(uint baseId) => baseId switch
    {
        LeapOfFaithProtocolConstants.GoldTrophyBaseId => TierGold,
        LeapOfFaithProtocolConstants.SilverTrophyBaseId => TierSilver,
        _ => TierBronze,
    };

    public static void PushForWindow()
    {
        titleFramePadding = ImGui.GetStyle().FramePadding;
        var s = new Scope();

        s.Color(ImGuiCol.WindowBg, Bg);
        s.Color(ImGuiCol.ChildBg, Vector4.Zero);
        s.Color(ImGuiCol.PopupBg, Surface);
        s.Color(ImGuiCol.Border, BorderStrong);
        s.Color(ImGuiCol.BorderShadow, Vector4.Zero);
        s.Color(ImGuiCol.Text, Text);
        s.Color(ImGuiCol.TextDisabled, TextFaint);
        s.Color(ImGuiCol.TextSelectedBg, LimeSoft);
        s.Color(ImGuiCol.TitleBg, Rail);
        s.Color(ImGuiCol.TitleBgActive, Rail);
        s.Color(ImGuiCol.TitleBgCollapsed, Rail);

        s.Color(ImGuiCol.FrameBg, Input);
        s.Color(ImGuiCol.FrameBgHovered, InputHover);
        s.Color(ImGuiCol.FrameBgActive, InputActive);
        s.Color(ImGuiCol.CheckMark, Lime);
        s.Color(ImGuiCol.SliderGrab, Lime);
        s.Color(ImGuiCol.SliderGrabActive, LimeHover);

        s.Color(ImGuiCol.Button, ButtonBg);
        s.Color(ImGuiCol.ButtonHovered, ButtonHover);
        s.Color(ImGuiCol.ButtonActive, ButtonActive);
        s.Color(ImGuiCol.Header, LimeSoft);
        s.Color(ImGuiCol.HeaderHovered, SurfaceHover);
        s.Color(ImGuiCol.HeaderActive, SurfaceActive);
        s.Color(ImGuiCol.Separator, Border);
        s.Color(ImGuiCol.SeparatorHovered, BorderStrong);
        s.Color(ImGuiCol.SeparatorActive, Lime);
        s.Color(ImGuiCol.ResizeGrip, Border);
        s.Color(ImGuiCol.ResizeGripHovered, BorderStrong);
        s.Color(ImGuiCol.ResizeGripActive, Lime);

        s.Color(ImGuiCol.TableHeaderBg, SurfaceHover);
        s.Color(ImGuiCol.TableBorderStrong, BorderStrong);
        s.Color(ImGuiCol.TableBorderLight, Border);
        s.Color(ImGuiCol.TableRowBg, Vector4.Zero);
        s.Color(ImGuiCol.TableRowBgAlt, RowAlt);

        s.Color(ImGuiCol.ScrollbarBg, Vector4.Zero);
        s.Color(ImGuiCol.ScrollbarGrab, BorderStrong);
        s.Color(ImGuiCol.ScrollbarGrabHovered, TextFaint);
        s.Color(ImGuiCol.ScrollbarGrabActive, TextMuted);

        s.Var(ImGuiStyleVar.WindowRounding, Px(RadiusLg));
        s.Var(ImGuiStyleVar.FrameRounding, Px(RadiusSm));
        s.Var(ImGuiStyleVar.GrabRounding, Px(RadiusSm));
        s.Var(ImGuiStyleVar.ChildRounding, Px(RadiusMd));
        s.Var(ImGuiStyleVar.PopupRounding, Px(RadiusMd));
        s.Var(ImGuiStyleVar.ScrollbarRounding, Px(RadiusPill));
        s.Var(ImGuiStyleVar.ItemSpacing, Px(8f, 4f));
        s.Var(ImGuiStyleVar.WindowPadding, Px(12f, 8f));
        s.Var(ImGuiStyleVar.ScrollbarSize, Px(10f));
        s.Var(ImGuiStyleVar.FrameBorderSize, 1f);
        s.Var(ImGuiStyleVar.ChildBorderSize, 1f);
        s.Var(ImGuiStyleVar.WindowBorderSize, 1f);

        WindowScopes.Push(s);
    }

    public static void PopForWindow()
    {
        if (WindowScopes.Count > 0)
            WindowScopes.Pop().Dispose();
    }

    public static IDisposable WindowContent() => new FramePaddingScope(Px(8f, 3.5f));

    /// <summary>Draws a 2px Lime to Cyan line under the native title bar.</summary>
    public static void TitleBarAccent()
    {
        Vector2 winPos = ImGui.GetWindowPos();
        Vector2 winSize = ImGui.GetWindowSize();
        var draw = ImGui.GetWindowDrawList();
        draw.PushClipRect(winPos, winPos + winSize, false);
        float padY = WindowScopes.Count > 0 ? titleFramePadding.Y : ImGui.GetStyle().FramePadding.Y;
        float y = winPos.Y + ImGui.GetFontSize() + (padY * 2f);
        draw.AddRectFilledMultiColor(
            new Vector2(winPos.X, y),
            new Vector2(winPos.X + winSize.X, y + Px(2f)),
            U32(Lime),
            U32(Cyan),
            U32(Cyan),
            U32(Lime));
        draw.PopClipRect();
    }

    public static void GradientDivider()
    {
        Vector2 p = ImGui.GetCursorScreenPos();
        float w = MathF.Max(20f, ImGui.GetContentRegionAvail().X);
        float h = Px(1.5f);
        uint from = U32(Lime);
        uint to = U32(Cyan with { W = 0f });
        ImGui.GetWindowDrawList().AddRectFilledMultiColor(p, p + new Vector2(w, h), from, to, to, from);
        ImGui.Dummy(new Vector2(w, h + Px(4f)));
    }

    public static void SubtleDivider()
    {
        float h = Px(4f);
        Vector2 p = ImGui.GetCursorScreenPos();
        float w = MathF.Max(20f, ImGui.GetContentRegionAvail().X);
        float y = MathF.Floor(p.Y + (h * 0.5f)) + 0.5f;
        ImGui.GetWindowDrawList().AddLine(new Vector2(p.X, y), new Vector2(p.X + w, y), U32(Border), 1f);
        ImGui.Dummy(new Vector2(w, h));
    }

    private static Vector4 Hex(uint rgb, float a = 1f) => new(
        ((rgb >> 16) & 0xFF) / 255f,
        ((rgb >> 8) & 0xFF) / 255f,
        (rgb & 0xFF) / 255f,
        a);

    private sealed class FramePaddingScope : IDisposable
    {
        private readonly bool pushed;

        public FramePaddingScope(Vector2 padding)
        {
            if (WindowScopes.Count > 0)
            {
                ImGui.PushStyleVar(ImGuiStyleVar.FramePadding, padding);
                pushed = true;
            }
        }

        public void Dispose()
        {
            if (pushed)
                ImGui.PopStyleVar();
        }
    }

    private sealed class Scope : IDisposable
    {
        private int colors;
        private int vars;

        public void Color(ImGuiCol col, Vector4 value)
        {
            ImGui.PushStyleColor(col, value);
            colors++;
        }

        public void Var(ImGuiStyleVar var, float value)
        {
            ImGui.PushStyleVar(var, value);
            vars++;
        }

        public void Var(ImGuiStyleVar var, Vector2 value)
        {
            ImGui.PushStyleVar(var, value);
            vars++;
        }

        public void Dispose()
        {
            if (colors > 0)
                ImGui.PopStyleColor(colors);
            if (vars > 0)
                ImGui.PopStyleVar(vars);
        }
    }
}
