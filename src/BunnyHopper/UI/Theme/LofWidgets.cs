using System;
using System.Collections.Generic;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;
using Dalamud.Interface.Utility;

namespace BunnyHopper.UI.Theme;

public enum LofButtonStyle
{
    Default = 0,
    Primary = 1,
    Danger = 2,
    Ghost = 3,
}

public enum TrophyTierKind
{
    Unknown = 0,
    Bronze = 1,
    Silver = 2,
    Gold = 3,
}

public readonly record struct TrophyToken(
    int Number,
    Vector4 Color,
    bool Collected,
    bool Next,
    bool Pending,
    TrophyTierKind Tier = TrophyTierKind.Unknown);

/// <summary>
/// Custom-drawn ImGui widgets for the Leap of Faith BunnyHopper interface
/// (sharp obsidian cards, skew badges, hold buttons, tabs, disclosures, gauges).
/// </summary>
public static class LofWidgets
{
    private const float HoldFiredSentinel = -999f;

    private static readonly Dictionary<uint, float> CardHeights = [];
    private static readonly List<uint> KeyBuffer = new(64);
    private static float _heightsScale;

    // ---------------------------------------------------------------- text helpers

    public static void Icon(FontAwesomeIcon icon, Vector4 color)
    {
        ImGui.PushFont(UiBuilder.IconFont);
        ImGui.TextColored(color, icon.ToIconString());
        ImGui.PopFont();
    }

    public static Vector2 IconSize(FontAwesomeIcon icon)
    {
        ImGui.PushFont(UiBuilder.IconFont);
        Vector2 s = ImGui.CalcTextSize(icon.ToIconString());
        ImGui.PopFont();
        return s;
    }

    public static void Muted(string text) => ImGui.TextColored(LofTheme.TextMuted, text);

    public static void Faint(string text) => ImGui.TextColored(LofTheme.TextFaint, text);

    public static void MutedWrapped(string text)
    {
        ImGui.PushStyleColor(ImGuiCol.Text, LofTheme.TextMuted);
        ImGui.TextWrapped(text);
        ImGui.PopStyleColor();
    }

    /// <summary>Section title (scaled) with a one-line muted description.</summary>
    public static void PageHeader(string title, string subtitle)
    {
        LargeText(title, 1.3f, LofTheme.TextStrong);
        if (!string.IsNullOrWhiteSpace(subtitle))
        {
            ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(2f));
            MutedWrapped(subtitle);
        }
        ImGui.Dummy(new Vector2(0f, LofTheme.Px(2f)));
    }

    /// <summary>Single-draw-call horizontal gradient inside a rounded rect.</summary>
    public static void GradientRoundedRect(ImDrawListPtr draw, Vector2 min, Vector2 max, Vector4 from, Vector4 to, float rounding, int steps = 16)
    {
        _ = steps;
        float w = max.X - min.X;
        if (w <= 0.5f || max.Y - min.Y <= 0.5f)
            return;

        if (w < (rounding * 2f) + 2f)
        {
            draw.AddRectFilled(min, max, LofTheme.U32(Vector4.Lerp(from, to, 0.5f)), rounding);
            return;
        }

        float baseAlpha = MathF.Min(from.W, to.W);
        int v0 = draw.VtxBuffer.Size;
        draw.AddRectFilled(min, max, LofTheme.U32(new Vector4(1f, 1f, 1f, baseAlpha)), rounding);
        int v1 = draw.VtxBuffer.Size;
        if (v1 > v0)
        {
            ImGuiP.ShadeVertsLinearColorGradientKeepAlpha(
                draw,
                v0,
                v1,
                min,
                new Vector2(max.X, min.Y),
                LofTheme.U32(from),
                LofTheme.U32(to));
        }
    }

    /// <summary>Measures text rendered at the native font tier selected for <paramref name="scale"/>.</summary>
    public static Vector2 CalcLargeTextSize(string text, float scale)
    {
        var fh = LofFonts.SelectForScale(scale);
        if (fh is { Available: true })
        {
            using (fh.Push())
                return ImGui.CalcTextSize(text);
        }
        return ImGui.CalcTextSize(text);
    }

    /// <summary>Draws text using a native-resolution Dalamud font handle so scaled glyphs stay crisp (no bitmap stretch).</summary>
    public static void LargeText(string text, float scale, Vector4 color)
    {
        var fh = LofFonts.SelectForScale(scale);
        if (fh is { Available: true })
        {
            using (fh.Push())
                ImGui.TextColored(color, text);
        }
        else
        {
            ImGui.TextColored(color, text);
        }
    }

    /// <summary>Measures text rendered using the numeric font tier selected for <paramref name="scale"/>.</summary>
    public static Vector2 CalcHeroNumericSize(string text, float scale)
    {
        var fh = LofFonts.SelectNumericForScale(scale);
        if (fh is { Available: true })
        {
            using (fh.Push())
                return ImGui.CalcTextSize(text);
        }
        return CalcLargeTextSize(text, scale);
    }

    /// <summary>Draws crisp hero numeric text using the italic/condensed numeric font handle when available.</summary>
    public static void HeroNumericText(string text, float scale, Vector4 color)
    {
        var fh = LofFonts.SelectNumericForScale(scale);
        if (fh is { Available: true })
        {
            using (fh.Push())
                ImGui.TextColored(color, text);
        }
        else
        {
            LargeText(text, scale, color);
        }
    }

    public static void ValueWithUnit(string value, string unit, float scale = 1.35f, Vector4? color = null, float unitGapPx = 3f, bool useNumericFont = false)
    {
        Vector4 col = color ?? LofTheme.TextStrong;
        float valueLineH;
        if (useNumericFont)
        {
            valueLineH = CalcHeroNumericSize(value, scale).Y;
            HeroNumericText(value, scale, col);
        }
        else
        {
            valueLineH = CalcLargeTextSize(value, scale).Y;
            LargeText(value, scale, col);
        }

        if (!string.IsNullOrEmpty(unit))
        {
            ImGui.SameLine(0f, LofTheme.Px(unitGapPx));
            float y = ImGui.GetCursorPosY();
            ImGui.SetCursorPosY(y + MathF.Max(0f, valueLineH - ImGui.GetFontSize()) - LofTheme.Px(1f));
            ImGui.TextColored(LofTheme.TextMuted, unit);
        }
    }

    // ---------------------------------------------------------------- cards

    public static CardScope Card(string id, float padding = 10f, Vector4? bg = null, Vector4? border = null, Vector4? tint = null, float? width = null)
        => new(id, LofTheme.Px(padding), bg ?? LofTheme.Surface, border ?? LofTheme.Border, tint, width);

    public static void CardHeader(FontAwesomeIcon icon, string title, Vector4? iconColor = null)
    {
        Icon(icon, iconColor ?? LofTheme.Lime);
        ImGui.SameLine(0f, LofTheme.Px(8f));
        ImGui.TextColored(LofTheme.TextStrong, title);
    }

    public static void InvalidateCardHeights() => CardHeights.Clear();

    private static void SyncCardHeightScale()
    {
        float s = MathF.Max(0.25f, ImGuiHelpers.GlobalScale);
        if (_heightsScale <= 0f)
        {
            _heightsScale = s;
            return;
        }

        if (MathF.Abs(s - _heightsScale) > 0.005f)
        {
            float ratio = s / _heightsScale;
            KeyBuffer.Clear();
            foreach (uint k in CardHeights.Keys)
                KeyBuffer.Add(k);
            for (int i = 0; i < KeyBuffer.Count; i++)
            {
                uint k = KeyBuffer[i];
                CardHeights[k] *= ratio;
            }
            _heightsScale = s;
        }
    }

    public sealed class CardScope : IDisposable
    {
        private readonly uint key;
        private readonly float pad;
        private readonly bool drawn;
        private readonly Vector4 bg;
        private readonly Vector4 border;
        private readonly Vector4? tint;
        private readonly Vector2 min;
        private readonly float width;
        private readonly float height;

        public CardScope(string id, float pad, Vector4 bg, Vector4 border, Vector4? tint, float? width = null)
        {
            SyncCardHeightScale();
            this.pad = pad;
            this.bg = bg;
            this.border = border;
            this.tint = tint;
            string label = $"###lofcard_{id}";
            key = ImGui.GetID(label);
            if (!CardHeights.TryGetValue(key, out height))
                height = LofTheme.Px(80f);

            min = ImGui.GetCursorScreenPos();
            float availW = MathF.Max(LofTheme.Px(60f), ImGui.GetContentRegionAvail().X);
            this.width = width.HasValue ? Math.Clamp(width.Value, LofTheme.Px(60f), availW) : availW;

            ImGui.PushStyleColor(ImGuiCol.ChildBg, Vector4.Zero);
            ImGui.PushStyleColor(ImGuiCol.Border, Vector4.Zero);
            ImGui.PushStyleVar(ImGuiStyleVar.ChildRounding, LofTheme.Px(LofTheme.RadiusMd));
            ImGui.PushStyleVar(ImGuiStyleVar.ChildBorderSize, 0f);
            ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, new Vector2(pad));

            drawn = ImGui.BeginChild(
                label,
                new Vector2(this.width, height),
                true,
                ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse | ImGuiWindowFlags.AlwaysUseWindowPadding);

            ImGui.PushStyleColor(ImGuiCol.Border, LofTheme.BorderStrong);
        }

        public void Dispose()
        {
            float measured = height;
            if (drawn)
            {
                measured = MathF.Max(
                    (pad * 2f) + ImGui.GetFrameHeight(),
                    ImGui.GetCursorPosY() - ImGui.GetStyle().ItemSpacing.Y + pad);
                CardHeights[key] = measured;
            }

            ImGui.PopStyleColor();
            ImGui.EndChild();
            ImGui.PopStyleVar(3);
            ImGui.PopStyleColor(2);

            Vector2 max = min + new Vector2(width, measured);
            float rounding = LofTheme.Px(LofTheme.RadiusMd);
            var draw = ImGui.GetWindowDrawList();

            draw.AddRectFilled(min + new Vector2(0f, LofTheme.Px(2f)), max + new Vector2(0f, LofTheme.Px(2f)), LofTheme.U32(new Vector4(0f, 0f, 0f, 0.28f)), rounding);
            draw.AddRectFilled(min, max, LofTheme.U32(bg), rounding);
            if (tint is { } t)
            {
                uint a = LofTheme.U32(t);
                uint z = LofTheme.U32(t with { W = 0f });
                Vector2 inset = new(1f, 1f);
                float washW = MathF.Min(width * 0.65f, width - 2f);
                draw.AddRectFilledMultiColor(min + inset + new Vector2(rounding * 0.5f, 0f), new Vector2(min.X + washW, max.Y - 1f), a, z, z, a);
            }
            draw.AddRect(min, max, LofTheme.U32(border), rounding);
            draw.AddLine(
                new Vector2(min.X + rounding, min.Y + 0.5f),
                new Vector2(max.X - rounding, min.Y + 0.5f),
                LofTheme.U32(new Vector4(1f, 1f, 1f, 0.045f)));

            float delta = measured - height;
            if (MathF.Abs(delta) > 0.5f)
            {
                ImGui.SetCursorPosY(ImGui.GetCursorPosY() + delta - ImGui.GetStyle().ItemSpacing.Y);
                ImGui.Dummy(Vector2.Zero);
            }
        }
    }

    // ---------------------------------------------------------------- banners & disclosure

    public static void DrawInlineBanner(string id, FontAwesomeIcon icon, string text, Vector4 color)
    {
        _ = id;
        float avail = MathF.Max(LofTheme.Px(60f), ImGui.GetContentRegionAvail().X);
        float padX = LofTheme.Px(10f);
        float padY = LofTheme.Px(7f);
        float stripeW = LofTheme.Px(3f);
        Vector2 iconSz = IconSize(icon);
        float textWrapW = MathF.Max(LofTheme.Px(40f), avail - stripeW - (padX * 2f) - iconSz.X - LofTheme.Px(8f));
        Vector2 textSz = ImGui.CalcTextSize(text, wrapWidth: textWrapW);
        float h = MathF.Max(iconSz.Y, textSz.Y) + (padY * 2f);

        Vector2 pos = ImGui.GetCursorScreenPos();
        Vector2 max = pos + new Vector2(avail, h);
        var draw = ImGui.GetWindowDrawList();
        float rr = LofTheme.Px(LofTheme.RadiusSm);

        draw.AddRectFilled(pos, max, LofTheme.U32(color with { W = 0.12f }), rr);
        draw.AddRect(pos, max, LofTheme.U32(color with { W = 0.45f }), rr);
        draw.AddRectFilled(pos, new Vector2(pos.X + stripeW, max.Y), LofTheme.U32(color), rr);

        ImGui.PushFont(UiBuilder.IconFont);
        draw.AddText(
            new Vector2(pos.X + stripeW + padX, pos.Y + ((h - iconSz.Y) * 0.5f)),
            LofTheme.U32(color),
            icon.ToIconString());
        ImGui.PopFont();

        Vector2 textPos = new(pos.X + stripeW + padX + iconSz.X + LofTheme.Px(8f), pos.Y + ((h - textSz.Y) * 0.5f));
        draw.AddText(null, ImGui.GetFontSize(), textPos, LofTheme.U32(LofTheme.Text), text, textWrapW);
        ImGui.Dummy(new Vector2(avail, h));
    }

    public static bool Disclosure(string id, string title, ref bool open, string? badge = null, Vector4? badgeColor = null)
    {
        float avail = MathF.Max(LofTheme.Px(60f), ImGui.GetContentRegionAvail().X);
        float h = MathF.Max(LofTheme.Px(28f), ImGui.GetFrameHeight());
        Vector2 pos = ImGui.GetCursorScreenPos();
        Vector2 size = new(avail, h);

        bool clicked = ImGui.InvisibleButton(id, size);
        if (clicked)
            open = !open;

        bool hovered = ImGui.IsItemHovered();
        if (hovered)
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        var draw = ImGui.GetWindowDrawList();
        float rr = LofTheme.Px(LofTheme.RadiusSm);
        if (hovered || open)
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(hovered ? LofTheme.SurfaceHover : LofTheme.Surface), rr);

        draw.AddLine(
            new Vector2(pos.X, pos.Y + h - 0.5f),
            new Vector2(pos.X + avail, pos.Y + h - 0.5f),
            LofTheme.U32(open ? LofTheme.BorderStrong : LofTheme.Border));

        FontAwesomeIcon chevron = open ? FontAwesomeIcon.ChevronDown : FontAwesomeIcon.ChevronRight;
        string chevStr = chevron.ToIconString();
        Vector2 chevSz = IconSize(chevron);
        ImGui.PushFont(UiBuilder.IconFont);
        draw.AddText(
            new Vector2(pos.X + LofTheme.Px(8f), pos.Y + ((h - chevSz.Y) * 0.5f)),
            LofTheme.U32(open ? LofTheme.Lime : LofTheme.TextMuted),
            chevStr);
        ImGui.PopFont();

        Vector2 titleSz = ImGui.CalcTextSize(title);
        draw.AddText(
            new Vector2(pos.X + LofTheme.Px(26f), pos.Y + ((h - titleSz.Y) * 0.5f)),
            LofTheme.U32(open || hovered ? LofTheme.TextStrong : LofTheme.Text),
            title);

        if (!string.IsNullOrEmpty(badge))
        {
            Vector4 bc = badgeColor ?? LofTheme.Cyan;
            Vector2 bs = ImGui.CalcTextSize(badge);
            float bw = bs.X + LofTheme.Px(12f);
            float bh = bs.Y + LofTheme.Px(2f);
            Vector2 bMin = new(pos.X + avail - bw - LofTheme.Px(6f), pos.Y + ((h - bh) * 0.5f));
            draw.AddRectFilled(bMin, bMin + new Vector2(bw, bh), LofTheme.U32(bc with { W = 0.16f }), LofTheme.Px(LofTheme.RadiusSm));
            draw.AddRect(bMin, bMin + new Vector2(bw, bh), LofTheme.U32(bc with { W = 0.65f }), LofTheme.Px(LofTheme.RadiusSm));
            draw.AddText(new Vector2(bMin.X + LofTheme.Px(6f), bMin.Y + LofTheme.Px(1f)), LofTheme.U32(bc), badge);
        }

        return open;
    }

    // ---------------------------------------------------------------- navigation

    public static bool TopTab(
        string id,
        string label,
        bool selected,
        float height,
        Vector4? dotColor = null,
        string? badge = null,
        Vector4? badgeColor = null,
        bool dimmed = false,
        FontAwesomeIcon? icon = null)
    {
        float padX = LofTheme.Px(12f);
        float iconGap = icon.HasValue ? LofTheme.Px(6f) : 0f;
        Vector2 iconSz = icon.HasValue ? IconSize(icon.Value) : Vector2.Zero;
        Vector2 textSz = ImGui.CalcTextSize(label);
        float badgeW = 0f;
        Vector2 badgeSz = Vector2.Zero;
        if (!string.IsNullOrEmpty(badge))
        {
            badgeSz = ImGui.CalcTextSize(badge);
            badgeW = badgeSz.X + LofTheme.Px(10f) + LofTheme.Px(6f);
        }
        float dotW = dotColor.HasValue ? LofTheme.Px(11f) : 0f;
        float w = (padX * 2f) + iconSz.X + iconGap + textSz.X + badgeW + dotW;

        Vector2 pos = ImGui.GetCursorScreenPos();
        Vector2 size = new(w, height);
        bool clicked = ImGui.InvisibleButton(id, size);
        bool hovered = ImGui.IsItemHovered();
        if (hovered)
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        var draw = ImGui.GetWindowDrawList();
        if (selected)
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(LofTheme.SurfaceHover with { W = 0.7f }));
        else if (hovered)
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(LofTheme.SurfaceHover with { W = 0.4f }));

        float alpha = dimmed && !selected ? 0.52f : 1f;
        Vector4 fg = selected
            ? LofTheme.TextStrong
            : hovered
                ? LofTheme.Text
                : LofTheme.TextMuted with { W = alpha };

        float x = pos.X + padX;
        if (icon.HasValue)
        {
            ImGui.PushFont(UiBuilder.IconFont);
            draw.AddText(
                new Vector2(x, pos.Y + ((height - iconSz.Y) * 0.5f)),
                LofTheme.U32(selected ? LofTheme.Lime : fg),
                icon.Value.ToIconString());
            ImGui.PopFont();
            x += iconSz.X + iconGap;
        }

        draw.AddText(new Vector2(x, pos.Y + ((height - textSz.Y) * 0.5f)), LofTheme.U32(fg), label);
        x += textSz.X;

        if (!string.IsNullOrEmpty(badge))
        {
            x += LofTheme.Px(6f);
            Vector4 bc = badgeColor ?? LofTheme.Lime;
            float bw = badgeSz.X + LofTheme.Px(10f);
            float bh = badgeSz.Y + LofTheme.Px(2f);
            Vector2 bMin = new(x, pos.Y + ((height - bh) * 0.5f));
            draw.AddRectFilled(bMin, bMin + new Vector2(bw, bh), LofTheme.U32(bc with { W = 0.16f }), LofTheme.Px(LofTheme.RadiusSm));
            draw.AddRect(bMin, bMin + new Vector2(bw, bh), LofTheme.U32(bc with { W = 0.65f }), LofTheme.Px(LofTheme.RadiusSm));
            draw.AddText(new Vector2(bMin.X + LofTheme.Px(5f), bMin.Y + LofTheme.Px(1f)), LofTheme.U32(bc), badge);
            x += bw;
        }

        if (dotColor is { } dc)
        {
            Vector2 c = new(x + LofTheme.Px(8f), pos.Y + (height * 0.5f));
            draw.AddCircleFilled(c, LofTheme.Px(3.0f), LofTheme.U32(dc), 12);
        }

        if (selected)
        {
            float barH = LofTheme.Px(2f);
            draw.AddRectFilled(new Vector2(pos.X, pos.Y + height - barH), new Vector2(pos.X + w, pos.Y + height), LofTheme.U32(LofTheme.Lime));
        }

        return clicked;
    }

    public static bool NavItem(string id, FontAwesomeIcon icon, string label, bool selected, float width, Vector4? dotColor = null, string? badge = null, Vector4? badgeColor = null)
    {
        float height = MathF.Max(LofTheme.Px(34f), ImGui.GetTextLineHeight() + LofTheme.Px(14f));
        Vector2 size = new(width, height);
        Vector2 pos = ImGui.GetCursorScreenPos();

        bool clicked = ImGui.InvisibleButton(id, size);
        bool hovered = ImGui.IsItemHovered();
        if (hovered)
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        var draw = ImGui.GetWindowDrawList();
        float rounding = LofTheme.Px(LofTheme.RadiusMd);
        if (selected)
        {
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(LofTheme.LimeSoft), rounding);
            float barX = pos.X + LofTheme.Px(2f);
            draw.AddRectFilled(
                new Vector2(barX, pos.Y + LofTheme.Px(6f)),
                new Vector2(barX + LofTheme.Px(3f), pos.Y + height - LofTheme.Px(6f)),
                LofTheme.U32(LofTheme.Lime),
                LofTheme.Px(LofTheme.RadiusSm));
        }
        else if (hovered)
        {
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(LofTheme.SurfaceHover), rounding);
        }

        Vector4 iconColor = selected ? LofTheme.Lime : (hovered ? LofTheme.Text : LofTheme.TextMuted);
        Vector4 textColor = selected ? LofTheme.TextStrong : (hovered ? LofTheme.Text : LofTheme.TextMuted);

        string iconStr = icon.ToIconString();
        ImGui.PushFont(UiBuilder.IconFont);
        Vector2 iconSize = ImGui.CalcTextSize(iconStr);
        float iconSlot = LofTheme.Px(18f);
        draw.AddText(new Vector2(pos.X + LofTheme.Px(12f) + ((iconSlot - iconSize.X) * 0.5f), pos.Y + ((height - iconSize.Y) * 0.5f)), LofTheme.U32(iconColor), iconStr);
        ImGui.PopFont();

        Vector2 textSize = ImGui.CalcTextSize(label);
        float rightReserve = LofTheme.Px(8f);
        float badgeW = 0f;
        if (!string.IsNullOrEmpty(badge))
        {
            Vector2 bs = ImGui.CalcTextSize(badge);
            badgeW = bs.X + LofTheme.Px(12f);
            rightReserve += badgeW + LofTheme.Px(4f);
        }
        else if (dotColor.HasValue)
        {
            rightReserve += LofTheme.Px(14f);
        }

        draw.PushClipRect(pos, pos + size - new Vector2(rightReserve, 0f), true);
        draw.AddText(new Vector2(pos.X + LofTheme.Px(38f), pos.Y + ((height - textSize.Y) * 0.5f)), LofTheme.U32(textColor), label);
        draw.PopClipRect();

        if (!string.IsNullOrEmpty(badge))
        {
            Vector4 bc = badgeColor ?? LofTheme.Danger;
            Vector2 bs = ImGui.CalcTextSize(badge);
            float bh = bs.Y + LofTheme.Px(2f);
            Vector2 bMin = new(pos.X + width - LofTheme.Px(8f) - badgeW, pos.Y + ((height - bh) * 0.5f));
            Vector2 bMax = bMin + new Vector2(badgeW, bh);
            draw.AddRectFilled(bMin, bMax, LofTheme.U32(bc with { W = 0.16f }), LofTheme.Px(LofTheme.RadiusSm));
            draw.AddRect(bMin, bMax, LofTheme.U32(bc with { W = 0.7f }), LofTheme.Px(LofTheme.RadiusSm));
            draw.AddText(new Vector2(bMin.X + LofTheme.Px(6f), bMin.Y + LofTheme.Px(1f)), LofTheme.U32(bc == LofTheme.Danger ? LofTheme.DangerText : bc), badge);
        }
        else if (dotColor is { } dc)
        {
            Vector2 c = new(pos.X + width - LofTheme.Px(12f), pos.Y + (height * 0.5f));
            draw.AddCircleFilled(c, LofTheme.Px(5f), LofTheme.U32(dc with { W = 0.25f }), 12);
            draw.AddCircleFilled(c, LofTheme.Px(3.2f), LofTheme.U32(dc), 12);
        }

        return clicked;
    }

    public static void StatusLine(string label, string value, Vector4 dotColor, Vector4? valueColor = null, float? width = null, string? tooltip = null)
    {
        float w = width ?? ImGui.GetContentRegionAvail().X;
        Vector2 pos = ImGui.GetCursorScreenPos();
        float h = ImGui.GetTextLineHeight();
        var draw = ImGui.GetWindowDrawList();
        float r = LofTheme.Px(3.5f);
        draw.AddCircleFilled(new Vector2(pos.X + r, pos.Y + (h * 0.5f)), r, LofTheme.U32(dotColor), 12);
        float labelX = pos.X + (r * 2f) + LofTheme.Px(7f);
        float labelEndX = labelX + ImGui.CalcTextSize(label).X + LofTheme.Px(8f);
        draw.AddText(new Vector2(labelX, pos.Y), LofTheme.U32(LofTheme.TextMuted), label);
        Vector2 vs = ImGui.CalcTextSize(value);
        float valueX = MathF.Max(labelEndX, pos.X + w - vs.X);
        draw.PushClipRect(new Vector2(labelEndX, pos.Y - 1f), new Vector2(pos.X + w, pos.Y + h + 1f), true);
        draw.AddText(new Vector2(valueX, pos.Y), LofTheme.U32(valueColor ?? LofTheme.TextStrong), value);
        draw.PopClipRect();
        ImGui.Dummy(new Vector2(w, h));
        if ((!string.IsNullOrEmpty(tooltip) || valueX + vs.X > pos.X + w + 0.5f) && ImGui.IsItemHovered())
            ImGui.SetTooltip(tooltip ?? value);
    }

    /// <summary>
    /// Places a right-aligned block of width <paramref name="blockWidth"/> on the same line if it fits after the
    /// previous item; otherwise leaves the cursor at the start of the next line (left-aligned, no overlap).
    /// </summary>
    public static bool RightAlignOrWrap(float blockWidth, float gap = 8f)
    {
        float lastRight = ImGui.GetItemRectMax().X - ImGui.GetWindowPos().X;
        float targetX = ImGui.GetContentRegionMax().X - blockWidth;
        if (targetX >= lastRight + LofTheme.Px(gap))
        {
            ImGui.SameLine(targetX);
            return true;
        }

        return false;
    }

    // ---------------------------------------------------------------- pills / badges

    public static void Pill(string text, Vector4 color, bool filled = false, Vector4? textColor = null, float fixedWidth = 0f)
    {
        Vector2 ts = ImGui.CalcTextSize(text);
        float padX = LofTheme.Px(8f);
        float padY = LofTheme.Px(2f);
        float w = fixedWidth > 0f ? fixedWidth : ts.X + (padX * 2f);
        Vector2 size = new(w, ts.Y + (padY * 2f));
        Vector2 pos = ImGui.GetCursorScreenPos();
        pos.Y += MathF.Max(0f, (ImGui.GetFrameHeight() - size.Y) * 0.5f);
        ImGui.Dummy(new Vector2(size.X, ImGui.GetFrameHeight()));

        var draw = ImGui.GetWindowDrawList();
        float rr = LofTheme.Px(LofTheme.RadiusSm);
        draw.AddRectFilled(pos, pos + size, LofTheme.U32(color with { W = filled ? 0.22f : 0.12f }), rr);
        draw.AddRect(pos, pos + size, LofTheme.U32(color with { W = 0.72f }), rr);
        float tx = fixedWidth > 0f ? pos.X + ((w - ts.X) * 0.5f) : pos.X + padX;
        draw.AddText(new Vector2(tx, pos.Y + padY), LofTheme.U32(textColor ?? color), text);
    }

    public static void SkewPill(string text, Vector4 bg, Vector4 border, Vector4 textColor, float skewPx = 5f, float fixedWidth = 0f, float? heightOverride = null)
    {
        Vector2 ts = ImGui.CalcTextSize(text);
        float skew = LofTheme.Px(skewPx);
        float padX = LofTheme.Px(9f);
        float h = heightOverride ?? (ts.Y + LofTheme.Px(6f));
        float w = fixedWidth > 0f ? fixedWidth : ts.X + (padX * 2f) + MathF.Abs(skew);
        float slotH = heightOverride ?? MathF.Max(h, ImGui.GetFrameHeight());

        Vector2 pos = ImGui.GetCursorScreenPos();
        float y0 = pos.Y + MathF.Max(0f, (slotH - h) * 0.5f);
        float y1 = y0 + h;
        ImGui.Dummy(new Vector2(w, slotH));

        Vector2 p1 = new(pos.X + skew, y0);
        Vector2 p2 = new(pos.X + w, y0);
        Vector2 p3 = new(pos.X + w - skew, y1);
        Vector2 p4 = new(pos.X, y1);

        var draw = ImGui.GetWindowDrawList();
        draw.AddQuadFilled(p1, p2, p3, p4, LofTheme.U32(bg));
        draw.AddQuad(p1, p2, p3, p4, LofTheme.U32(border), 1f);
        draw.AddText(
            new Vector2(pos.X + ((w - ts.X) * 0.5f), y0 + ((h - ts.Y) * 0.5f)),
            LofTheme.U32(textColor),
            text);
    }

    public static void DotPill(string text, Vector4 color)
    {
        Vector2 ts = ImGui.CalcTextSize(text);
        float padX = LofTheme.Px(8f);
        float padY = LofTheme.Px(2f);
        float dotR = LofTheme.Px(3.5f);
        float gap = LofTheme.Px(6f);
        Vector2 size = new(ts.X + (padX * 2f) + (dotR * 2f) + gap, ts.Y + (padY * 2f));
        Vector2 pos = ImGui.GetCursorScreenPos();
        pos.Y += MathF.Max(0f, (ImGui.GetFrameHeight() - size.Y) * 0.5f);
        ImGui.Dummy(new Vector2(size.X, ImGui.GetFrameHeight()));

        var draw = ImGui.GetWindowDrawList();
        float rr = LofTheme.Px(LofTheme.RadiusSm);
        draw.AddRectFilled(pos, pos + size, LofTheme.U32(color with { W = 0.16f }), rr);
        draw.AddRect(pos, pos + size, LofTheme.U32(color with { W = 0.72f }), rr);
        draw.AddCircleFilled(new Vector2(pos.X + padX + dotR, pos.Y + (size.Y * 0.5f)), dotR, LofTheme.U32(color), 12);
        draw.AddText(new Vector2(pos.X + padX + (dotR * 2f) + gap, pos.Y + padY), LofTheme.U32(LofTheme.TextStrong), text);
    }

    public static void PhaseStepper(IReadOnlyList<string> labels, int activeIndex, bool finished = false)
    {
        for (int i = 0; i < labels.Count; i++)
        {
            if (i > 0)
            {
                ImGui.SameLine(0f, LofTheme.Px(5f));
                ImGui.AlignTextToFramePadding();
                Icon(FontAwesomeIcon.ChevronRight, LofTheme.TextFaint);
                ImGui.SameLine(0f, LofTheme.Px(5f));
            }

            if (i == activeIndex && !finished)
                DotPill(labels[i], LofTheme.Lime);
            else if (i < activeIndex || (finished && i <= activeIndex))
                Pill(labels[i], LofTheme.BorderStrong, textColor: LofTheme.TextMuted);
            else
                Pill(labels[i], LofTheme.Border, textColor: LofTheme.TextFaint);
        }
    }

    // ---------------------------------------------------------------- controls

    public static bool ToggleSwitch(string id, ref bool value)
    {
        float height = ImGui.GetFrameHeight() * 0.74f;
        float width = height * 1.9f;
        Vector2 size = new(width, height);

        Vector2 pos = ImGui.GetCursorScreenPos();
        pos.Y += (ImGui.GetFrameHeight() - height) * 0.5f;
        ImGui.SetCursorScreenPos(pos);

        bool changed = false;
        if (ImGui.InvisibleButton(id, size))
        {
            value = !value;
            changed = true;
        }

        bool hovered = ImGui.IsItemHovered();
        if (hovered)
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        var draw = ImGui.GetWindowDrawList();
        float rr = LofTheme.Px(LofTheme.RadiusSm);
        float pad = LofTheme.Px(2.5f);
        float knobH = height - (pad * 2f);
        float knobW = knobH;

        if (value)
        {
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(hovered ? LofTheme.Lime with { W = 0.28f } : LofTheme.LimeSoft), rr);
            draw.AddRect(pos, pos + size, LofTheme.U32(LofTheme.Lime), rr);
        }
        else
        {
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(hovered ? LofTheme.InputHover : LofTheme.Input), rr);
            draw.AddRect(pos, pos + size, LofTheme.U32(LofTheme.BorderStrong), rr);
        }

        float knobX = value ? pos.X + width - pad - knobW : pos.X + pad;
        draw.AddRectFilled(
            new Vector2(knobX, pos.Y + pad),
            new Vector2(knobX + knobW, pos.Y + pad + knobH),
            LofTheme.U32(value ? LofTheme.Lime : LofTheme.TextFaint),
            rr);
        return changed;
    }

    public static bool SettingRowToggle(string id, string title, string? subtitle, ref bool value, string? badge = null, Vector4? badgeColor = null)
    {
        bool changed = false;
        float switchWidth = (ImGui.GetFrameHeight() * 0.74f * 1.9f) + LofTheme.Px(4f);
        if (!ImGui.BeginTable($"##lofrowt_{id}", 2, ImGuiTableFlags.SizingStretchProp | ImGuiTableFlags.NoSavedSettings))
            return false;

        ImGui.TableSetupColumn("L", ImGuiTableColumnFlags.WidthStretch);
        ImGui.TableSetupColumn("C", ImGuiTableColumnFlags.WidthFixed, switchWidth);
        ImGui.TableNextRow();
        ImGui.TableNextColumn();
        ImGui.AlignTextToFramePadding();
        ImGui.TextColored(LofTheme.Text, title);
        if (ImGui.IsItemClicked())
        {
            value = !value;
            changed = true;
        }
        if (ImGui.IsItemHovered())
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        if (!string.IsNullOrEmpty(badge))
        {
            ImGui.SameLine(0f, LofTheme.Px(7f));
            Pill(badge, badgeColor ?? LofTheme.Warning);
        }

        if (!string.IsNullOrWhiteSpace(subtitle))
        {
            ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(2f));
            MutedWrapped(subtitle);
        }

        ImGui.TableNextColumn();
        if (ToggleSwitch($"##sw_{id}", ref value))
            changed = true;

        ImGui.EndTable();
        return changed;
    }

    public static void SettingRowControl(string id, string title, string? subtitle, float controlWidth, Action<float> drawControl)
    {
        float availW = MathF.Max(LofTheme.Px(200f), ImGui.GetContentRegionAvail().X);
        float cw = MathF.Min(LofTheme.Px(controlWidth), MathF.Max(LofTheme.Px(120f), availW * 0.5f));
        if (!ImGui.BeginTable($"##lofrowc_{id}", 2, ImGuiTableFlags.SizingStretchProp | ImGuiTableFlags.NoSavedSettings))
            return;

        ImGui.TableSetupColumn("L", ImGuiTableColumnFlags.WidthStretch);
        ImGui.TableSetupColumn("C", ImGuiTableColumnFlags.WidthFixed, cw + LofTheme.Px(4f));
        ImGui.TableNextRow();
        ImGui.TableNextColumn();
        ImGui.AlignTextToFramePadding();
        ImGui.TextColored(LofTheme.Text, title);

        ImGui.TableNextColumn();
        ImGui.SetNextItemWidth(cw);
        drawControl(cw);
        ImGui.EndTable();

        if (!string.IsNullOrWhiteSpace(subtitle))
        {
            ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(3f));
            MutedWrapped(subtitle);
        }
    }

    /// <summary>Custom slider: sharp obsidian track, lime-to-cyan fill, crisp knob, value label on the right.</summary>
    public static bool Slider(string id, ref float value, float min, float max, Func<float, string> format, float width)
    {
        float h = ImGui.GetFrameHeight();
        string valText = format(value);
        float valW = MathF.Max(ImGui.CalcTextSize(valText).X, ImGui.CalcTextSize(format(max)).X);
        float gap = LofTheme.Px(10f);
        float trackW = MathF.Max(LofTheme.Px(60f), width - valW - gap);
        Vector2 pos = ImGui.GetCursorScreenPos();

        ImGui.InvisibleButton(id, new Vector2(trackW, h));
        bool hovered = ImGui.IsItemHovered();
        bool active = ImGui.IsItemActive();
        if (hovered || active)
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        float knobW = LofTheme.Px(8f);
        float knobH = LofTheme.Px(14f);
        float x0 = pos.X + (knobW * 0.5f);
        float x1 = pos.X + trackW - (knobW * 0.5f);
        bool changed = false;
        if (active && x1 > x0)
        {
            float t = Math.Clamp((ImGui.GetMousePos().X - x0) / (x1 - x0), 0f, 1f);
            float nv = min + (t * (max - min));
            if (MathF.Abs(nv - value) > 1e-5f)
            {
                value = nv;
                changed = true;
            }
        }

        float tv = max > min ? Math.Clamp((value - min) / (max - min), 0f, 1f) : 0f;
        float cy = pos.Y + (h * 0.5f);
        float th = LofTheme.Px(5f);
        float kx = x0 + (tv * (x1 - x0));
        float rr = LofTheme.Px(LofTheme.RadiusSm);
        var draw = ImGui.GetWindowDrawList();
        draw.AddRectFilled(new Vector2(pos.X, cy - (th * 0.5f)), new Vector2(pos.X + trackW, cy + (th * 0.5f)), LofTheme.U32(LofTheme.SurfaceActive), rr);
        draw.AddRect(new Vector2(pos.X, cy - (th * 0.5f)), new Vector2(pos.X + trackW, cy + (th * 0.5f)), LofTheme.U32(LofTheme.Border), rr);
        GradientRoundedRect(draw, new Vector2(pos.X, cy - (th * 0.5f)), new Vector2(kx, cy + (th * 0.5f)), LofTheme.Lime, Vector4.Lerp(LofTheme.Lime, LofTheme.Cyan, tv), rr);

        Vector2 kMin = new(kx - (knobW * 0.5f), cy - (knobH * 0.5f));
        Vector2 kMax = new(kx + (knobW * 0.5f), cy + (knobH * 0.5f));
        if (hovered || active)
            draw.AddRectFilled(kMin - new Vector2(LofTheme.Px(2f)), kMax + new Vector2(LofTheme.Px(2f)), LofTheme.U32(LofTheme.Lime with { W = 0.22f }), rr);
        draw.AddRectFilled(kMin, kMax, LofTheme.U32(LofTheme.TextStrong), rr);
        draw.AddRect(kMin, kMax, LofTheme.U32(LofTheme.Lime), rr, 0, LofTheme.Px(1.5f));

        ImGui.SameLine(0f, gap);
        ImGui.AlignTextToFramePadding();
        float tw = ImGui.CalcTextSize(valText).X;
        ImGui.SetCursorPosX(ImGui.GetCursorPosX() + (valW - tw));
        ImGui.TextColored(active ? LofTheme.TextStrong : LofTheme.TextMuted, valText);
        return changed;
    }

    public static float PillWidth(string text) => ImGui.CalcTextSize(text).X + (LofTheme.Px(8f) * 2f);

    /// <summary>Pills laid out left-to-right, wrapping to the next line when the row is full.</summary>
    public static void PillFlow(IReadOnlyList<(string Text, Vector4 Color)> items, float gap = 6f)
    {
        float g = LofTheme.Px(gap);
        float avail = ImGui.GetContentRegionAvail().X;
        float used = 0f;
        for (int i = 0; i < items.Count; i++)
        {
            float w = PillWidth(items[i].Text);
            if (i > 0 && used + g + w <= avail)
            {
                ImGui.SameLine(0f, g);
                used += g + w;
            }
            else
            {
                used = w;
            }
            Pill(items[i].Text, items[i].Color);
        }
    }

    /// <summary>Mixed filled/outline pills laid out left-to-right, wrapping cleanly when the row is full.</summary>
    public static void PillFlow(IReadOnlyList<(string Text, Vector4 Color, bool Filled, Vector4? TextColor)> items, float gap = 6f)
    {
        float g = LofTheme.Px(gap);
        float avail = ImGui.GetContentRegionAvail().X;
        float used = 0f;
        for (int i = 0; i < items.Count; i++)
        {
            var item = items[i];
            float w = PillWidth(item.Text);
            if (i > 0 && used + g + w <= avail)
            {
                ImGui.SameLine(0f, g);
                used += g + w;
            }
            else
            {
                used = w;
            }
            Pill(item.Text, item.Color, item.Filled, item.TextColor);
        }
    }

    public static bool SegmentedControl(string id, IReadOnlyList<string> labels, ref int selectedIndex, float width)
    {
        if (labels.Count == 0)
            return false;

        int idx = Math.Clamp(selectedIndex, 0, labels.Count - 1);
        float height = ImGui.GetFrameHeight();
        Vector2 pos = ImGui.GetCursorScreenPos();
        var draw = ImGui.GetWindowDrawList();
        float outerR = LofTheme.Px(LofTheme.RadiusMd);
        float innerR = LofTheme.Px(LofTheme.RadiusSm);

        draw.AddRectFilled(pos, pos + new Vector2(width, height), LofTheme.U32(LofTheme.Input), outerR);
        draw.AddRect(pos, pos + new Vector2(width, height), LofTheme.U32(LofTheme.BorderStrong), outerR);

        float segW = width / labels.Count;
        bool changed = false;
        ImGui.PushID(id);
        for (int i = 0; i < labels.Count; i++)
        {
            Vector2 sMin = new(pos.X + (i * segW) + LofTheme.Px(2f), pos.Y + LofTheme.Px(2f));
            Vector2 sMax = new(pos.X + ((i + 1) * segW) - LofTheme.Px(2f), pos.Y + height - LofTheme.Px(2f));
            ImGui.SetCursorScreenPos(sMin);
            if (ImGui.InvisibleButton($"seg_{i}", sMax - sMin) && idx != i)
            {
                idx = i;
                selectedIndex = i;
                changed = true;
            }

            bool hovered = ImGui.IsItemHovered();
            if (hovered)
                ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

            bool sel = i == idx;
            if (sel)
            {
                draw.AddRectFilled(sMin, sMax, LofTheme.U32(LofTheme.SurfaceActive), innerR);
                draw.AddRect(sMin, sMax, LofTheme.U32(LofTheme.Lime with { W = 0.72f }), innerR);
            }
            else if (hovered)
            {
                draw.AddRectFilled(sMin, sMax, LofTheme.U32(LofTheme.SurfaceHover), innerR);
            }

            Vector2 ts = ImGui.CalcTextSize(labels[i]);
            Vector2 tp = new(sMin.X + MathF.Max(LofTheme.Px(4f), ((sMax.X - sMin.X) - ts.X) * 0.5f), sMin.Y + (((sMax.Y - sMin.Y) - ts.Y) * 0.5f));
            draw.PushClipRect(sMin, sMax, true);
            draw.AddText(tp, LofTheme.U32(sel ? LofTheme.TextStrong : (hovered ? LofTheme.Text : LofTheme.TextMuted)), labels[i]);
            draw.PopClipRect();
        }
        ImGui.PopID();

        ImGui.SetCursorScreenPos(pos);
        ImGui.Dummy(new Vector2(width, height));
        return changed;
    }

    public static float ButtonWidth(string label, FontAwesomeIcon? icon = null, float? height = null)
    {
        _ = height;
        float padX = LofTheme.Px(12f);
        float w = ImGui.CalcTextSize(label).X + (padX * 2f);
        if (icon.HasValue)
            w += IconSize(icon.Value).X + LofTheme.Px(7f);
        return w;
    }

    public static bool Button(string id, string label, LofButtonStyle style = LofButtonStyle.Default, FontAwesomeIcon? icon = null, float width = 0f, bool disabled = false, string? hint = null, float? heightOverride = null)
    {
        float height = heightOverride ?? (ImGui.GetFrameHeight() + LofTheme.Px(2f));
        float padX = LofTheme.Px(12f);
        string iconStr = icon.HasValue ? icon.Value.ToIconString() : string.Empty;
        Vector2 iconSize = icon.HasValue ? IconSize(icon.Value) : Vector2.Zero;
        Vector2 textSize = ImGui.CalcTextSize(label);
        Vector2 hintSize = string.IsNullOrEmpty(hint) ? Vector2.Zero : ImGui.CalcTextSize(hint);
        float iconGap = icon.HasValue ? LofTheme.Px(7f) : 0f;
        float hintGap = string.IsNullOrEmpty(hint) ? 0f : LofTheme.Px(6f);
        float contentW = iconSize.X + iconGap + textSize.X + hintGap + hintSize.X;
        float w = width > 0f ? width : contentW + (padX * 2f);
        Vector2 size = new(w, height);
        Vector2 pos = ImGui.GetCursorScreenPos();

        bool clicked = ImGui.InvisibleButton(id, size) && !disabled;
        bool hovered = ImGui.IsItemHovered() && !disabled;
        bool active = ImGui.IsItemActive() && !disabled;
        if (hovered)
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        (Vector4 bg, Vector4 border, Vector4 fg) = ResolveButtonColors(style, hovered, active, disabled);

        var draw = ImGui.GetWindowDrawList();
        float rr = LofTheme.Px(LofTheme.RadiusSm);
        draw.AddRectFilled(pos, pos + size, LofTheme.U32(bg), rr);
        draw.AddRect(pos, pos + size, LofTheme.U32(border), rr);

        float x = pos.X + ((w - contentW) * 0.5f);
        if (icon.HasValue)
        {
            ImGui.PushFont(UiBuilder.IconFont);
            draw.AddText(new Vector2(x, pos.Y + ((height - iconSize.Y) * 0.5f)), LofTheme.U32(fg), iconStr);
            ImGui.PopFont();
            x += iconSize.X + iconGap;
        }
        draw.AddText(new Vector2(x, pos.Y + ((height - textSize.Y) * 0.5f)), LofTheme.U32(fg), label);
        if (!string.IsNullOrEmpty(hint))
        {
            x += textSize.X + hintGap;
            draw.AddText(new Vector2(x, pos.Y + ((height - hintSize.Y) * 0.5f)), LofTheme.U32(disabled ? LofTheme.TextFaint : fg with { W = 0.55f }), hint);
        }

        return clicked;
    }

    public static bool SkewButton(
        string id,
        string label,
        Vector4 bg,
        Vector4 border,
        Vector4 fg,
        FontAwesomeIcon? icon = null,
        float skewPx = 5f,
        float width = 0f,
        bool disabled = false,
        float? heightOverride = null)
    {
        float height = heightOverride ?? (ImGui.GetFrameHeight() + LofTheme.Px(2f));
        float skew = LofTheme.Px(skewPx);
        float padX = LofTheme.Px(12f);
        string iconStr = icon.HasValue ? icon.Value.ToIconString() : string.Empty;
        Vector2 iconSize = icon.HasValue ? IconSize(icon.Value) : Vector2.Zero;
        Vector2 textSize = ImGui.CalcTextSize(label);
        float iconGap = icon.HasValue ? LofTheme.Px(6f) : 0f;
        float contentW = iconSize.X + iconGap + textSize.X;
        float w = width > 0f ? width : contentW + (padX * 2f) + MathF.Abs(skew);
        Vector2 pos = ImGui.GetCursorScreenPos();

        bool clicked = ImGui.InvisibleButton(id, new Vector2(w, height)) && !disabled;
        bool hovered = ImGui.IsItemHovered() && !disabled;
        bool active = ImGui.IsItemActive() && !disabled;
        if (hovered)
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        if (disabled)
        {
            bg = LofTheme.ButtonBg with { W = 0.45f };
            border = LofTheme.Border;
            fg = LofTheme.TextFaint;
        }
        else if (active)
        {
            bg = Vector4.Lerp(bg, LofTheme.Ink, 0.16f);
        }
        else if (hovered)
        {
            bg = Vector4.Lerp(bg, Vector4.One, 0.10f);
        }

        Vector2 p1 = new(pos.X + skew, pos.Y);
        Vector2 p2 = new(pos.X + w, pos.Y);
        Vector2 p3 = new(pos.X + w - skew, pos.Y + height);
        Vector2 p4 = new(pos.X, pos.Y + height);

        var draw = ImGui.GetWindowDrawList();
        draw.AddQuadFilled(p1, p2, p3, p4, LofTheme.U32(bg));
        draw.AddQuad(p1, p2, p3, p4, LofTheme.U32(border), 1f);

        float x = pos.X + ((w - contentW) * 0.5f);
        if (icon.HasValue)
        {
            ImGui.PushFont(UiBuilder.IconFont);
            draw.AddText(new Vector2(x, pos.Y + ((height - iconSize.Y) * 0.5f)), LofTheme.U32(fg), iconStr);
            ImGui.PopFont();
            x += iconSize.X + iconGap;
        }
        draw.AddText(new Vector2(x, pos.Y + ((height - textSize.Y) * 0.5f)), LofTheme.U32(fg), label);

        return clicked;
    }

    public static bool HoldButton(
        string id,
        string label,
        LofButtonStyle style,
        FontAwesomeIcon? icon,
        float holdSeconds,
        float width = 0f,
        bool disabled = false,
        float? heightOverride = null,
        bool skewed = false,
        float skewPx = 5f)
    {
        float height = heightOverride ?? (ImGui.GetFrameHeight() + LofTheme.Px(2f));
        float skew = skewed ? LofTheme.Px(skewPx) : 0f;
        float padX = LofTheme.Px(12f);
        string iconStr = icon.HasValue ? icon.Value.ToIconString() : string.Empty;
        Vector2 iconSize = icon.HasValue ? IconSize(icon.Value) : Vector2.Zero;
        Vector2 textSize = ImGui.CalcTextSize(label);
        float iconGap = icon.HasValue ? LofTheme.Px(6f) : 0f;
        float contentW = iconSize.X + iconGap + textSize.X;
        float w = width > 0f ? width : contentW + (padX * 2f) + MathF.Abs(skew);
        Vector2 pos = ImGui.GetCursorScreenPos();

        uint stateKey = ImGui.GetID(id);
        ImGui.InvisibleButton(id, new Vector2(w, height));
        bool hovered = ImGui.IsItemHovered() && !disabled;
        bool active = ImGui.IsItemActive() && !disabled;
        if (hovered || active)
            ImGui.SetMouseCursor(ImGuiMouseCursor.Hand);

        var storage = ImGui.GetStateStorage();
        float elapsed = storage.GetFloat(stateKey, 0f);
        bool fired = false;
        float targetHold = MathF.Max(0.05f, holdSeconds);
        float dt = MathF.Max(0f, ImGui.GetIO().DeltaTime);

        if (disabled)
        {
            elapsed = 0f;
        }
        else if (active)
        {
            if (elapsed > HoldFiredSentinel * 0.5f)
            {
                elapsed += dt;
                if (elapsed >= targetHold)
                {
                    fired = true;
                    elapsed = HoldFiredSentinel;
                }
            }
        }
        else
        {
            elapsed = 0f;
        }

        storage.SetFloat(stateKey, elapsed);

        float frac = elapsed > 0f ? Math.Clamp(elapsed / targetHold, 0f, 1f) : (elapsed <= HoldFiredSentinel * 0.5f ? 1f : 0f);
        (Vector4 bg, Vector4 border, Vector4 fg) = ResolveButtonColors(style, hovered, active, disabled);
        Vector4 fillCol = style == LofButtonStyle.Danger ? LofTheme.Crimson with { W = 0.45f } : LofTheme.Lime with { W = 0.42f };

        var draw = ImGui.GetWindowDrawList();
        if (skewed)
        {
            Vector2 p1 = new(pos.X + skew, pos.Y);
            Vector2 p2 = new(pos.X + w, pos.Y);
            Vector2 p3 = new(pos.X + w - skew, pos.Y + height);
            Vector2 p4 = new(pos.X, pos.Y + height);
            draw.AddQuadFilled(p1, p2, p3, p4, LofTheme.U32(bg));
            if (frac > 0.005f)
            {
                float fx = pos.X + (w * frac);
                draw.PushClipRect(pos, new Vector2(fx, pos.Y + height), true);
                draw.AddQuadFilled(p1, p2, p3, p4, LofTheme.U32(fillCol));
                draw.PopClipRect();
            }
            draw.AddQuad(p1, p2, p3, p4, LofTheme.U32(border), 1f);
        }
        else
        {
            float rr = LofTheme.Px(LofTheme.RadiusSm);
            Vector2 max = pos + new Vector2(w, height);
            draw.AddRectFilled(pos, max, LofTheme.U32(bg), rr);
            if (frac > 0.005f)
            {
                draw.PushClipRect(pos, new Vector2(pos.X + (w * frac), max.Y), true);
                draw.AddRectFilled(pos, max, LofTheme.U32(fillCol), rr);
                draw.PopClipRect();
            }
            draw.AddRect(pos, max, LofTheme.U32(border), rr);
        }

        float x = pos.X + ((w - contentW) * 0.5f);
        if (icon.HasValue)
        {
            ImGui.PushFont(UiBuilder.IconFont);
            draw.AddText(new Vector2(x, pos.Y + ((height - iconSize.Y) * 0.5f)), LofTheme.U32(fg), iconStr);
            ImGui.PopFont();
            x += iconSize.X + iconGap;
        }
        draw.AddText(new Vector2(x, pos.Y + ((height - textSize.Y) * 0.5f)), LofTheme.U32(fg), label);

        return fired;
    }

    private static (Vector4 bg, Vector4 border, Vector4 fg) ResolveButtonColors(LofButtonStyle style, bool hovered, bool active, bool disabled)
    {
        if (disabled)
            return (LofTheme.ButtonBg with { W = 0.45f }, LofTheme.Border, LofTheme.TextFaint);

        return style switch
        {
            LofButtonStyle.Primary => (active ? LofTheme.LimeActive : hovered ? LofTheme.LimeHover : LofTheme.Lime, LofTheme.Lime, LofTheme.Ink),
            LofButtonStyle.Danger => (LofTheme.Danger with { W = active ? 0.34f : hovered ? 0.26f : 0.16f }, LofTheme.Danger with { W = 0.78f }, LofTheme.DangerText),
            LofButtonStyle.Ghost => (hovered ? LofTheme.SurfaceHover : Vector4.Zero, hovered ? LofTheme.BorderStrong : LofTheme.Border, LofTheme.Text),
            _ => (active ? LofTheme.ButtonActive : hovered ? LofTheme.ButtonHover : LofTheme.ButtonBg, LofTheme.BorderStrong, LofTheme.Text),
        };
    }

    // ---------------------------------------------------------------- gauges

    public static void GradientBar(float fraction, float width, float height = 6f, Vector4? trackColor = null, Vector4? fromColor = null, Vector4? toColor = null)
    {
        float h = LofTheme.Px(height);
        Vector2 pos = ImGui.GetCursorScreenPos();
        pos.Y += MathF.Max(0f, (ImGui.GetTextLineHeight() - h) * 0.5f);
        var draw = ImGui.GetWindowDrawList();
        float rr = LofTheme.Px(LofTheme.RadiusSm);
        draw.AddRectFilled(pos, pos + new Vector2(width, h), LofTheme.U32(trackColor ?? LofTheme.SurfaceActive), rr);
        float f = Math.Clamp(fraction, 0f, 1f);
        if (f > 0.001f)
        {
            float fw = MathF.Max(h, width * f);
            Vector4 cFrom = fromColor ?? LofTheme.Lime;
            Vector4 cTo = toColor ?? Vector4.Lerp(cFrom, LofTheme.Cyan, f);
            GradientRoundedRect(draw, pos, pos + new Vector2(fw, h), cFrom, cTo, rr);
        }
        ImGui.Dummy(new Vector2(width, MathF.Max(h, ImGui.GetTextLineHeight())));
    }

    /// <summary>Liftoff speed band gauge: green allowed window, white/amber/crimson tick for current speed.</summary>
    public static void SpeedBand(float minSpd, float maxSpd, float current, float scaleMax, float width)
    {
        float h = LofTheme.Px(10f);
        Vector2 pos = ImGui.GetCursorScreenPos();
        pos.Y += LofTheme.Px(3f);
        var draw = ImGui.GetWindowDrawList();
        float rr = LofTheme.Px(LofTheme.RadiusSm);
        draw.AddRectFilled(pos, pos + new Vector2(width, h), LofTheme.U32(LofTheme.Input), rr);

        float x0 = pos.X + (Math.Clamp(minSpd / scaleMax, 0f, 1f) * width);
        float x1 = pos.X + (Math.Clamp(maxSpd / scaleMax, 0f, 1f) * width);
        bool inWindow = current >= minSpd - 0.15f && current <= maxSpd + 0.15f;
        bool over = current > maxSpd + 0.25f;
        Vector4 band = LofTheme.Success;
        draw.AddRectFilled(new Vector2(x0, pos.Y), new Vector2(MathF.Max(x0 + 2f, x1), pos.Y + h), LofTheme.U32(band with { W = 0.35f }), rr);
        draw.AddRect(new Vector2(x0, pos.Y), new Vector2(MathF.Max(x0 + 2f, x1), pos.Y + h), LofTheme.U32(band), rr);

        float cx = pos.X + (Math.Clamp(current / scaleMax, 0f, 1f) * width);
        Vector4 tick = inWindow ? LofTheme.TextStrong : (over ? LofTheme.Danger : LofTheme.Warning);
        draw.AddRectFilled(new Vector2(cx - LofTheme.Px(1.2f), pos.Y - LofTheme.Px(3f)), new Vector2(cx + LofTheme.Px(1.2f), pos.Y + h + LofTheme.Px(3f)), LofTheme.U32(tick), rr);
        ImGui.Dummy(new Vector2(width, h + LofTheme.Px(6f)));
    }

    // ---------------------------------------------------------------- trophies

    public static void DrawTrophyShape(ImDrawListPtr draw, Vector2 center, float radius, TrophyTierKind tier, uint color, bool filled, float thickness = 1.4f)
    {
        switch (tier)
        {
            case TrophyTierKind.Gold:
            {
                float r = radius * 1.08f;
                Vector2 top = new(center.X, center.Y - r);
                Vector2 right = new(center.X + r, center.Y);
                Vector2 bottom = new(center.X, center.Y + r);
                Vector2 left = new(center.X - r, center.Y);
                if (filled)
                    draw.AddQuadFilled(top, right, bottom, left, color);
                else
                    draw.AddQuad(top, right, bottom, left, color, thickness);
                break;
            }
            case TrophyTierKind.Bronze:
            {
                float r = radius * 0.86f;
                Vector2 min = new(center.X - r, center.Y - r);
                Vector2 max = new(center.X + r, center.Y + r);
                if (filled)
                    draw.AddRectFilled(min, max, color, LofTheme.Px(1f));
                else
                    draw.AddRect(min, max, color, LofTheme.Px(1f), 0, thickness);
                break;
            }
            default:
            {
                if (filled)
                    draw.AddCircleFilled(center, radius, color, 16);
                else
                    draw.AddCircle(center, MathF.Max(1f, radius - (thickness * 0.35f)), color, 16, thickness);
                break;
            }
        }
    }

    public static void TrophyTokens(IReadOnlyList<TrophyToken> tokens, float diameter = 26f, int maxColumns = 0)
    {
        if (tokens.Count == 0)
            return;

        float d = LofTheme.Px(diameter);
        float gap = LofTheme.Px(8f);
        float avail = MathF.Max(d, ImGui.GetContentRegionAvail().X);
        int maxPerRow = Math.Max(1, (int)((avail + gap) / (d + gap)));
        if (maxColumns > 0)
            maxPerRow = Math.Min(maxPerRow, maxColumns);
        int rows = (tokens.Count + maxPerRow - 1) / maxPerRow;
        int perRow = (tokens.Count + rows - 1) / rows;

        var draw = ImGui.GetWindowDrawList();
        Vector2 origin = ImGui.GetCursorScreenPos();
        float rad = d * 0.5f;

        for (int i = 0; i < tokens.Count; i++)
        {
            var t = tokens[i];
            int r = i / perRow;
            int c = i % perRow;
            Vector2 center = origin + new Vector2((c * (d + gap)) + rad, (r * (d + gap)) + rad);

            if (t.Next)
            {
                DrawTrophyShape(draw, center, rad + LofTheme.Px(3.0f), t.Tier, LofTheme.U32(LofTheme.Lime), filled: false, thickness: LofTheme.Px(1.8f));
                DrawTrophyShape(draw, center, rad + LofTheme.Px(1.2f), t.Tier, LofTheme.U32(LofTheme.TextStrong with { W = 0.85f }), filled: false, thickness: LofTheme.Px(1.0f));
            }

            string label = t.Number > 0 ? t.Number.ToString() : "?";
            Vector2 ts = ImGui.CalcTextSize(label);
            if (t.Collected)
            {
                DrawTrophyShape(draw, center, rad, t.Tier, LofTheme.U32(t.Color), filled: true);
                draw.AddText(center - (ts * 0.5f), LofTheme.U32(LofTheme.Ink), label);
            }
            else
            {
                uint bgCol = LofTheme.U32(new Vector4(1f, 1f, 1f, t.Pending ? 0.04f : 0.0f));
                DrawTrophyShape(draw, center, rad, t.Tier, bgCol, filled: true);
                DrawTrophyShape(draw, center, rad - 0.5f, t.Tier, LofTheme.U32(t.Color with { W = t.Pending ? 1f : 0.42f }), filled: false, thickness: LofTheme.Px(1.5f));
                draw.AddText(center - (ts * 0.5f), LofTheme.U32(t.Color with { W = t.Pending ? 1f : 0.52f }), label);
            }
        }

        ImGui.Dummy(new Vector2(avail, MathF.Max(d, (rows * (d + gap)) - gap)));
    }

    public static void MiniTrophyDots(IReadOnlyList<TrophyToken> tokens)
    {
        float d = LofTheme.Px(9f);
        float gap = LofTheme.Px(4f);
        Vector2 pos = ImGui.GetCursorScreenPos();
        float y = pos.Y + ((ImGui.GetFrameHeight() - d) * 0.5f);
        var draw = ImGui.GetWindowDrawList();
        float rad = d * 0.5f;

        for (int i = 0; i < tokens.Count; i++)
        {
            var t = tokens[i];
            Vector2 c = new(pos.X + (i * (d + gap)) + rad, y + rad);
            if (t.Next)
            {
                DrawTrophyShape(draw, c, rad + LofTheme.Px(2.4f), t.Tier, LofTheme.U32(LofTheme.Lime), filled: false, thickness: LofTheme.Px(1.4f));
                DrawTrophyShape(draw, c, rad + LofTheme.Px(1.0f), t.Tier, LofTheme.U32(LofTheme.TextStrong with { W = 0.8f }), filled: false, thickness: LofTheme.Px(0.9f));
            }

            if (t.Collected)
                DrawTrophyShape(draw, c, rad, t.Tier, LofTheme.U32(t.Color), filled: true);
            else
                DrawTrophyShape(draw, c, rad, t.Tier, LofTheme.U32(t.Color with { W = t.Pending ? 0.95f : 0.4f }), filled: false, thickness: LofTheme.Px(1.4f));
        }

        ImGui.Dummy(new Vector2(MathF.Max(d, (tokens.Count * (d + gap)) - gap), ImGui.GetFrameHeight()));
    }

    public static void Legend(string label, Vector4 color)
    {
        Vector2 pos = ImGui.GetCursorScreenPos();
        float h = ImGui.GetTextLineHeight();
        float r = LofTheme.Px(4f);
        ImGui.GetWindowDrawList().AddCircleFilled(new Vector2(pos.X + r, pos.Y + (h * 0.5f)), r, LofTheme.U32(color), 12);
        ImGui.Dummy(new Vector2((r * 2f) + LofTheme.Px(5f), h));
        ImGui.SameLine(0f, 0f);
        ImGui.TextColored(LofTheme.TextMuted, label);
    }
}
