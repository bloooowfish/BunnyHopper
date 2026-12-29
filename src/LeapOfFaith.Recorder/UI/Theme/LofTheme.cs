using System;
using System.Collections.Generic;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface.Utility;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Recorder.UI.Theme;

/// <summary>
/// Leap of Faith design tokens (Gold Saucer gold to sky gradient on a cool slate base).
/// The same semantic route colors are shared by the ImGui windows and the 3D world overlay.
/// </summary>
public static class LofTheme
{
    public const float RadiusSm = 6f;
    public const float RadiusMd = 8f;
    public const float RadiusLg = 10f;
    public const float RadiusPill = 999f;

    // Surfaces
    public static readonly Vector4 Rail = Hex(0x0C0E12);
    public static readonly Vector4 Bg = Hex(0x121419);
    public static readonly Vector4 Surface = Hex(0x1A1D24);
    public static readonly Vector4 SurfaceHover = Hex(0x222631);
    public static readonly Vector4 SurfaceActive = Hex(0x2A2F3B);
    public static readonly Vector4 Border = Hex(0x272B35);
    public static readonly Vector4 BorderStrong = Hex(0x383D4A);
    public static readonly Vector4 Input = Hex(0x0E1014);
    public static readonly Vector4 InputHover = Hex(0x161920);
    public static readonly Vector4 InputActive = Hex(0x1E222B);
    public static readonly Vector4 ButtonBg = Hex(0x292D38);
    public static readonly Vector4 ButtonHover = Hex(0x353A48);
    public static readonly Vector4 ButtonActive = Hex(0x414757);

    // Text
    public static readonly Vector4 Text = Hex(0xE8EBF0);
    public static readonly Vector4 TextMuted = Hex(0x969DAA);
    public static readonly Vector4 TextFaint = Hex(0x5F6674);
    public static readonly Vector4 TextStrong = Hex(0xFFFFFF);
    public static readonly Vector4 Ink = Hex(0x16130B);

    // Accent (gold to sky)
    public static readonly Vector4 Gold = Hex(0xF2B441);
    public static readonly Vector4 GoldHover = Hex(0xFFC861);
    public static readonly Vector4 GoldActive = Hex(0xD99A2B);
    public static readonly Vector4 GoldSoft = Hex(0xF2B441, 0.15f);
    public static readonly Vector4 Sky = Hex(0x3CC8F0);
    public static readonly Vector4 SkySoft = Hex(0x3CC8F0, 0.14f);

    // Status
    public static readonly Vector4 Success = Hex(0x3DD68C);
    public static readonly Vector4 Warning = Hex(0xF5C542);
    public static readonly Vector4 Danger = Hex(0xE5484D);
    public static readonly Vector4 DangerText = Hex(0xFF8A8D);
    public static readonly Vector4 Info = Hex(0x5EA8FF);
    public static readonly Vector4 RowAlt = new(1f, 1f, 1f, 0.025f);

    // Route semantics (window legend + 3D overlay)
    public static readonly Vector4 RouteWalk = Hex(0x3CC8F0);
    public static readonly Vector4 RouteJump = Hex(0xF2B441);
    public static readonly Vector4 RouteDrop = Hex(0xA879FF);
    public static readonly Vector4 RouteUpdraft = Hex(0x7FD8FF);
    public static readonly Vector4 RouteBoost = Hex(0x35D98A);
    public static readonly Vector4 RouteSteep = Hex(0xF2E640);

    // Trophy tiers
    public static readonly Vector4 TierGold = Hex(0xFFD447);
    public static readonly Vector4 TierSilver = Hex(0xC9D6E8);
    public static readonly Vector4 TierBronze = Hex(0xE0915A);

    // Overlay surfaces
    public static readonly Vector4 OverlayCard = Hex(0x0C0E12, 0.84f);
    public static readonly Vector4 OverlayText = Hex(0xF4F6FA);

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
        s.Color(ImGuiCol.TextSelectedBg, GoldSoft);
        s.Color(ImGuiCol.TitleBg, Rail);
        s.Color(ImGuiCol.TitleBgActive, Rail);
        s.Color(ImGuiCol.TitleBgCollapsed, Rail);

        s.Color(ImGuiCol.FrameBg, Input);
        s.Color(ImGuiCol.FrameBgHovered, InputHover);
        s.Color(ImGuiCol.FrameBgActive, InputActive);
        s.Color(ImGuiCol.CheckMark, Gold);
        s.Color(ImGuiCol.SliderGrab, Gold);
        s.Color(ImGuiCol.SliderGrabActive, GoldHover);

        s.Color(ImGuiCol.Button, ButtonBg);
        s.Color(ImGuiCol.ButtonHovered, ButtonHover);
        s.Color(ImGuiCol.ButtonActive, ButtonActive);
        s.Color(ImGuiCol.Header, GoldSoft);
        s.Color(ImGuiCol.HeaderHovered, SurfaceHover);
        s.Color(ImGuiCol.HeaderActive, SurfaceActive);
        s.Color(ImGuiCol.Separator, Border);
        s.Color(ImGuiCol.SeparatorHovered, BorderStrong);
        s.Color(ImGuiCol.SeparatorActive, Gold);
        s.Color(ImGuiCol.ResizeGrip, Border);
        s.Color(ImGuiCol.ResizeGripHovered, BorderStrong);
        s.Color(ImGuiCol.ResizeGripActive, Gold);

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
        s.Var(ImGuiStyleVar.ItemSpacing, Px(8f, 7f));
        s.Var(ImGuiStyleVar.WindowPadding, Px(14f, 12f));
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

    public static IDisposable WindowContent() => new FramePaddingScope(Px(8f, 5f));

    /// <summary>Draws a 2px gold to sky line under the native title bar.</summary>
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
            U32(Gold),
            U32(Sky),
            U32(Sky),
            U32(Gold));
        draw.PopClipRect();
    }

    public static void GradientDivider()
    {
        Vector2 p = ImGui.GetCursorScreenPos();
        float w = MathF.Max(20f, ImGui.GetContentRegionAvail().X);
        float h = Px(1.5f);
        uint from = U32(Gold);
        uint to = U32(Sky with { W = 0f });
        ImGui.GetWindowDrawList().AddRectFilledMultiColor(p, p + new Vector2(w, h), from, to, to, from);
        ImGui.Dummy(new Vector2(w, h + Px(4f)));
    }

    public static void SubtleDivider()
    {
        ImGui.Dummy(new Vector2(0f, Px(1f)));
        Vector2 p = ImGui.GetCursorScreenPos();
        float w = MathF.Max(20f, ImGui.GetContentRegionAvail().X);
        ImGui.GetWindowDrawList().AddLine(p, new Vector2(p.X + w, p.Y), U32(Border), 1f);
        ImGui.Dummy(new Vector2(w, Px(2f)));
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
