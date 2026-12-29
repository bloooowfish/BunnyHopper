using System;
using System.Collections.Generic;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Interface;

namespace LeapOfFaith.Recorder.UI.Theme;

public enum LofButtonStyle
{
    Default = 0,
    Primary = 1,
    Danger = 2,
    Ghost = 3,
}

public readonly record struct TrophyToken(int Number, Vector4 Color, bool Collected, bool Next, bool Pending);

/// <summary>
/// Custom-drawn ImGui widgets for the Leap of Faith plugin (cards, rail navigation, toggles, pills, gauges).
/// </summary>
public static class LofWidgets
{
    private static readonly Dictionary<uint, float> CardHeights = [];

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
        ImGui.Dummy(new Vector2(0f, LofTheme.Px(2f)));
        LargeText(title, 1.3f, LofTheme.TextStrong);
        if (!string.IsNullOrWhiteSpace(subtitle))
        {
            ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(3f));
            MutedWrapped(subtitle);
        }
        ImGui.Dummy(new Vector2(0f, LofTheme.Px(4f)));
    }

    /// <summary>Horizontal gradient inside a rounded rect (stepped clip slices so corners stay rounded). Opaque colors only.</summary>
    public static void GradientRoundedRect(ImDrawListPtr draw, Vector2 min, Vector2 max, Vector4 from, Vector4 to, float rounding, int steps = 16)
    {
        float w = max.X - min.X;
        if (w <= 0.5f || max.Y - min.Y <= 0.5f)
            return;

        if (w < (rounding * 2f) + 2f)
        {
            draw.AddRectFilled(min, max, LofTheme.U32(Vector4.Lerp(from, to, 0.5f)), rounding);
            return;
        }

        for (int i = 0; i < steps; i++)
        {
            float sx0 = min.X + (w * i / steps);
            float sx1 = min.X + (w * (i + 1) / steps) + (i < steps - 1 ? 0.6f : 0f);
            Vector4 c = Vector4.Lerp(from, to, (i + 0.5f) / steps);
            draw.PushClipRect(new Vector2(sx0, min.Y), new Vector2(sx1, max.Y), true);
            draw.AddRectFilled(min, max, LofTheme.U32(c), rounding);
            draw.PopClipRect();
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

    public static void ValueWithUnit(string value, string unit, float scale = 1.35f, Vector4? color = null)
    {
        float valueLineH = CalcLargeTextSize(value, scale).Y;
        LargeText(value, scale, color ?? LofTheme.TextStrong);
        if (!string.IsNullOrEmpty(unit))
        {
            ImGui.SameLine(0f, LofTheme.Px(3f));
            float y = ImGui.GetCursorPosY();
            ImGui.SetCursorPosY(y + MathF.Max(0f, valueLineH - ImGui.GetFontSize()) - LofTheme.Px(1f));
            ImGui.TextColored(LofTheme.TextMuted, unit);
        }
    }

    // ---------------------------------------------------------------- cards

    public static CardScope Card(string id, float padding = 12f, Vector4? bg = null, Vector4? border = null, Vector4? tint = null)
        => new(id, LofTheme.Px(padding), bg ?? LofTheme.Surface, border ?? LofTheme.Border, tint);

    public static void CardHeader(FontAwesomeIcon icon, string title, Vector4? iconColor = null)
    {
        Icon(icon, iconColor ?? LofTheme.GoldHover);
        ImGui.SameLine(0f, LofTheme.Px(8f));
        ImGui.TextColored(LofTheme.TextStrong, title);
    }

    public static void InvalidateCardHeights() => CardHeights.Clear();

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

        public CardScope(string id, float pad, Vector4 bg, Vector4 border, Vector4? tint)
        {
            this.pad = pad;
            this.bg = bg;
            this.border = border;
            this.tint = tint;
            string label = $"###lofcard_{id}";
            key = ImGui.GetID(label);
            if (!CardHeights.TryGetValue(key, out height))
                height = LofTheme.Px(80f);

            min = ImGui.GetCursorScreenPos();
            width = MathF.Max(LofTheme.Px(60f), ImGui.GetContentRegionAvail().X);

            ImGui.PushStyleColor(ImGuiCol.ChildBg, Vector4.Zero);
            ImGui.PushStyleColor(ImGuiCol.Border, Vector4.Zero);
            ImGui.PushStyleVar(ImGuiStyleVar.ChildRounding, LofTheme.Px(LofTheme.RadiusMd));
            ImGui.PushStyleVar(ImGuiStyleVar.ChildBorderSize, 0f);
            ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, new Vector2(pad));

            drawn = ImGui.BeginChild(
                label,
                new Vector2(width, height),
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

            draw.AddRectFilled(min + new Vector2(0f, LofTheme.Px(2f)), max + new Vector2(0f, LofTheme.Px(2f)), LofTheme.U32(new Vector4(0f, 0f, 0f, 0.22f)), rounding);
            draw.AddRectFilled(min, max, LofTheme.U32(bg), rounding);
            if (tint is { } t)
            {
                // Diagonal-ish wash from the left edge: tint -> transparent.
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
                LofTheme.U32(new Vector4(1f, 1f, 1f, 0.05f)));

            float delta = measured - height;
            if (MathF.Abs(delta) > 0.5f)
            {
                ImGui.SetCursorPosY(ImGui.GetCursorPosY() + delta - ImGui.GetStyle().ItemSpacing.Y);
                ImGui.Dummy(Vector2.Zero);
            }
        }
    }

    // ---------------------------------------------------------------- navigation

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
        float rounding = LofTheme.Px(7f);
        if (selected)
        {
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(LofTheme.GoldSoft), rounding);
            float barX = pos.X + LofTheme.Px(2f);
            draw.AddRectFilled(
                new Vector2(barX, pos.Y + LofTheme.Px(7f)),
                new Vector2(barX + LofTheme.Px(3f), pos.Y + height - LofTheme.Px(7f)),
                LofTheme.U32(LofTheme.Gold),
                LofTheme.Px(2f));
        }
        else if (hovered)
        {
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(LofTheme.SurfaceHover), rounding);
        }

        Vector4 iconColor = selected ? LofTheme.GoldHover : (hovered ? LofTheme.Text : LofTheme.TextMuted);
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
            draw.AddRectFilled(bMin, bMax, LofTheme.U32(bc with { W = 0.16f }), bh * 0.5f);
            draw.AddRect(bMin, bMax, LofTheme.U32(bc with { W = 0.7f }), bh * 0.5f);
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

    public static void Pill(string text, Vector4 color, bool filled = false, Vector4? textColor = null)
    {
        Vector2 ts = ImGui.CalcTextSize(text);
        float padX = LofTheme.Px(8f);
        float padY = LofTheme.Px(2f);
        Vector2 size = new(ts.X + (padX * 2f), ts.Y + (padY * 2f));
        Vector2 pos = ImGui.GetCursorScreenPos();
        pos.Y += MathF.Max(0f, (ImGui.GetFrameHeight() - size.Y) * 0.5f);
        ImGui.Dummy(new Vector2(size.X, ImGui.GetFrameHeight()));

        var draw = ImGui.GetWindowDrawList();
        float rr = size.Y * 0.5f;
        draw.AddRectFilled(pos, pos + size, LofTheme.U32(color with { W = filled ? 0.22f : 0.12f }), rr);
        draw.AddRect(pos, pos + size, LofTheme.U32(color with { W = 0.7f }), rr);
        draw.AddText(new Vector2(pos.X + padX, pos.Y + padY), LofTheme.U32(textColor ?? color), text);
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
        float rr = size.Y * 0.5f;
        draw.AddRectFilled(pos, pos + size, LofTheme.U32(color with { W = 0.16f }), rr);
        draw.AddRect(pos, pos + size, LofTheme.U32(color with { W = 0.7f }), rr);
        draw.AddCircleFilled(new Vector2(pos.X + padX + dotR, pos.Y + (size.Y * 0.5f)), dotR, LofTheme.U32(color), 12);
        draw.AddText(new Vector2(pos.X + padX + (dotR * 2f) + gap, pos.Y + padY), LofTheme.U32(LofTheme.TextStrong), text);
    }

    public static void PhaseStepper(IReadOnlyList<string> labels, int activeIndex, bool finished = false)
    {
        for (int i = 0; i < labels.Count; i++)
        {
            if (i > 0)
            {
                ImGui.SameLine(0f, LofTheme.Px(4f));
                ImGui.AlignTextToFramePadding();
                ImGui.TextColored(LofTheme.TextFaint, ">");
                ImGui.SameLine(0f, LofTheme.Px(4f));
            }

            if (i == activeIndex && !finished)
                DotPill(labels[i], LofTheme.Gold);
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
        float radius = height * 0.5f;
        float cy = pos.Y + radius;
        if (value)
        {
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(hovered ? LofTheme.Gold with { W = 0.28f } : LofTheme.GoldSoft), radius);
            draw.AddRect(pos, pos + size, LofTheme.U32(LofTheme.Gold), radius);
        }
        else
        {
            draw.AddRectFilled(pos, pos + size, LofTheme.U32(hovered ? LofTheme.InputHover : LofTheme.Input), radius);
            draw.AddRect(pos, pos + size, LofTheme.U32(LofTheme.BorderStrong), radius);
        }

        float knobR = radius - LofTheme.Px(3f);
        float knobX = value ? pos.X + width - radius : pos.X + radius;
        draw.AddCircleFilled(new Vector2(knobX, cy), knobR, LofTheme.U32(value ? LofTheme.Gold : LofTheme.TextFaint), 16);
        return changed;
    }

    public static bool SettingRowToggle(string id, string title, string? subtitle, ref bool value)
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

        if (!string.IsNullOrWhiteSpace(subtitle))
            MutedWrapped(subtitle);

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

        // Description spans the full row width so it never wraps into a narrow column.
        if (!string.IsNullOrWhiteSpace(subtitle))
        {
            ImGui.SetCursorPosY(ImGui.GetCursorPosY() - LofTheme.Px(3f));
            MutedWrapped(subtitle);
        }
    }

    /// <summary>Custom slider: rounded track, gold-to-sky fill, round knob, value label on the right.</summary>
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

        float knobR = LofTheme.Px(7f);
        float x0 = pos.X + knobR;
        float x1 = pos.X + trackW - knobR;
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
        float th = LofTheme.Px(6f);
        float kx = x0 + (tv * (x1 - x0));
        var draw = ImGui.GetWindowDrawList();
        draw.AddRectFilled(new Vector2(pos.X, cy - (th * 0.5f)), new Vector2(pos.X + trackW, cy + (th * 0.5f)), LofTheme.U32(LofTheme.Input), th * 0.5f);
        draw.AddRect(new Vector2(pos.X, cy - (th * 0.5f)), new Vector2(pos.X + trackW, cy + (th * 0.5f)), LofTheme.U32(LofTheme.Border), th * 0.5f);
        GradientRoundedRect(draw, new Vector2(pos.X, cy - (th * 0.5f)), new Vector2(kx, cy + (th * 0.5f)), LofTheme.Gold, Vector4.Lerp(LofTheme.Gold, LofTheme.Sky, tv), th * 0.5f, 10);

        if (hovered || active)
            draw.AddCircleFilled(new Vector2(kx, cy), knobR + LofTheme.Px(4f), LofTheme.U32(LofTheme.Gold with { W = 0.18f }), 24);
        draw.AddCircleFilled(new Vector2(kx, cy), knobR, LofTheme.U32(LofTheme.OverlayText), 24);
        draw.AddCircle(new Vector2(kx, cy), knobR - 0.5f, LofTheme.U32(LofTheme.Gold), 24, LofTheme.Px(2f));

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
        float outerR = LofTheme.Px(7f);
        float innerR = LofTheme.Px(5f);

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
                draw.AddRect(sMin, sMax, LofTheme.U32(LofTheme.Gold with { W = 0.6f }), innerR);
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

        (Vector4 bg, Vector4 border, Vector4 fg) = style switch
        {
            LofButtonStyle.Primary => (active ? LofTheme.GoldActive : hovered ? LofTheme.GoldHover : LofTheme.Gold, LofTheme.Gold, LofTheme.Ink),
            LofButtonStyle.Danger => (LofTheme.Danger with { W = active ? 0.34f : hovered ? 0.26f : 0.16f }, LofTheme.Danger with { W = 0.75f }, LofTheme.DangerText),
            LofButtonStyle.Ghost => (hovered ? LofTheme.SurfaceHover : Vector4.Zero, hovered ? LofTheme.BorderStrong : LofTheme.Border, LofTheme.Text),
            _ => (active ? LofTheme.ButtonActive : hovered ? LofTheme.ButtonHover : LofTheme.ButtonBg, LofTheme.BorderStrong, LofTheme.Text),
        };
        if (disabled)
        {
            bg = LofTheme.ButtonBg with { W = 0.45f };
            border = LofTheme.Border;
            fg = LofTheme.TextFaint;
        }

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

    // ---------------------------------------------------------------- gauges

    public static void GradientBar(float fraction, float width, float height = 6f)
    {
        float h = LofTheme.Px(height);
        Vector2 pos = ImGui.GetCursorScreenPos();
        pos.Y += MathF.Max(0f, (ImGui.GetTextLineHeight() - h) * 0.5f);
        var draw = ImGui.GetWindowDrawList();
        draw.AddRectFilled(pos, pos + new Vector2(width, h), LofTheme.U32(LofTheme.Input), h * 0.5f);
        float f = Math.Clamp(fraction, 0f, 1f);
        if (f > 0.001f)
        {
            float fw = MathF.Max(h, width * f);
            GradientRoundedRect(draw, pos, pos + new Vector2(fw, h), LofTheme.Gold, Vector4.Lerp(LofTheme.Gold, LofTheme.Sky, f), h * 0.5f);
        }
        ImGui.Dummy(new Vector2(width, MathF.Max(h, ImGui.GetTextLineHeight())));
    }

    /// <summary>Liftoff speed band gauge: green allowed window, white tick for current speed.</summary>
    public static void SpeedBand(float minSpd, float maxSpd, float current, float scaleMax, float width)
    {
        float h = LofTheme.Px(10f);
        Vector2 pos = ImGui.GetCursorScreenPos();
        pos.Y += LofTheme.Px(3f);
        var draw = ImGui.GetWindowDrawList();
        draw.AddRectFilled(pos, pos + new Vector2(width, h), LofTheme.U32(LofTheme.Input), h * 0.5f);

        float x0 = pos.X + (Math.Clamp(minSpd / scaleMax, 0f, 1f) * width);
        float x1 = pos.X + (Math.Clamp(maxSpd / scaleMax, 0f, 1f) * width);
        bool inWindow = current >= minSpd - 0.15f && current <= maxSpd + 0.15f;
        bool over = current > maxSpd + 0.25f;
        Vector4 band = LofTheme.Success;
        draw.AddRectFilled(new Vector2(x0, pos.Y), new Vector2(MathF.Max(x0 + 2f, x1), pos.Y + h), LofTheme.U32(band with { W = 0.35f }), h * 0.5f);
        draw.AddRect(new Vector2(x0, pos.Y), new Vector2(MathF.Max(x0 + 2f, x1), pos.Y + h), LofTheme.U32(band), h * 0.5f);

        float cx = pos.X + (Math.Clamp(current / scaleMax, 0f, 1f) * width);
        Vector4 tick = inWindow ? LofTheme.TextStrong : (over ? LofTheme.Danger : LofTheme.Warning);
        draw.AddRectFilled(new Vector2(cx - LofTheme.Px(1f), pos.Y - LofTheme.Px(3f)), new Vector2(cx + LofTheme.Px(1f), pos.Y + h + LofTheme.Px(3f)), LofTheme.U32(tick), LofTheme.Px(1f));
        ImGui.Dummy(new Vector2(width, h + LofTheme.Px(6f)));
    }

    public static void TrophyTokens(IReadOnlyList<TrophyToken> tokens, float diameter = 26f)
    {
        float d = LofTheme.Px(diameter);
        float gap = LofTheme.Px(7f);
        float avail = ImGui.GetContentRegionAvail().X;
        int perRow = Math.Max(1, (int)((avail + gap) / (d + gap)));
        var draw = ImGui.GetWindowDrawList();
        Vector2 origin = ImGui.GetCursorScreenPos();
        int rows = (tokens.Count + perRow - 1) / perRow;

        for (int i = 0; i < tokens.Count; i++)
        {
            var t = tokens[i];
            int r = i / perRow;
            int c = i % perRow;
            Vector2 center = origin + new Vector2((c * (d + gap)) + (d * 0.5f), (r * (d + gap)) + (d * 0.5f));
            float rad = d * 0.5f;
            if (t.Next)
                draw.AddCircleFilled(center, rad + LofTheme.Px(3.5f), LofTheme.U32(LofTheme.Gold with { W = 0.35f }), 24);

            string label = t.Number > 0 ? t.Number.ToString() : "?";
            Vector2 ts = ImGui.CalcTextSize(label);
            if (t.Collected)
            {
                draw.AddCircleFilled(center, rad, LofTheme.U32(t.Color), 24);
                draw.AddText(center - (ts * 0.5f), LofTheme.U32(LofTheme.Ink), label);
            }
            else
            {
                draw.AddCircleFilled(center, rad, LofTheme.U32(new Vector4(1f, 1f, 1f, t.Pending ? 0.02f : 0.0f)), 24);
                draw.AddCircle(center, rad - 0.75f, LofTheme.U32(t.Color with { W = t.Pending ? 1f : 0.35f }), 24, LofTheme.Px(1.5f));
                draw.AddText(center - (ts * 0.5f), LofTheme.U32(t.Color with { W = t.Pending ? 1f : 0.45f }), label);
            }
        }

        ImGui.Dummy(new Vector2(avail, MathF.Max(d, (rows * (d + gap)) - gap)));
    }

    public static void MiniTrophyDots(IReadOnlyList<TrophyToken> tokens)
    {
        float d = LofTheme.Px(9f);
        float gap = LofTheme.Px(3f);
        Vector2 pos = ImGui.GetCursorScreenPos();
        float y = pos.Y + ((ImGui.GetFrameHeight() - d) * 0.5f);
        var draw = ImGui.GetWindowDrawList();
        for (int i = 0; i < tokens.Count; i++)
        {
            Vector2 c = new(pos.X + (i * (d + gap)) + (d * 0.5f), y + (d * 0.5f));
            if (tokens[i].Collected)
                draw.AddCircleFilled(c, d * 0.5f, LofTheme.U32(tokens[i].Color), 12);
            else
                draw.AddCircle(c, (d * 0.5f) - 0.5f, LofTheme.U32(tokens[i].Color with { W = tokens[i].Pending ? 0.95f : 0.4f }), 12, LofTheme.Px(1.4f));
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
