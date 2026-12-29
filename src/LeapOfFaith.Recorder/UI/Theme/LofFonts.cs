using System;
using Dalamud.Interface;
using Dalamud.Interface.ManagedFontAtlas;

namespace LeapOfFaith.Recorder.UI.Theme;

/// <summary>
/// Manages native-resolution Dalamud font handles (including Korean + icon glyphs) so scaled headings
/// and hero numbers render crisply instead of bilinearly stretching the 1.0x bitmap atlas.
/// </summary>
public static class LofFonts
{
    private static IFontHandle? _medium;
    private static IFontHandle? _large;
    private static IFontHandle? _title;
    private static bool _initialized;

    public static void Initialize(IUiBuilder uiBuilder)
    {
        if (_initialized)
            return;

        _initialized = true;
        try
        {
            float basePx = MathF.Max(12f, uiBuilder.DefaultFontSpec.SizePx);
            var atlas = uiBuilder.FontAtlas;
            _medium = atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk => tk.AddDalamudDefaultFont(MathF.Round(basePx * 1.10f))));
            _large = atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk => tk.AddDalamudDefaultFont(MathF.Round(basePx * 1.22f))));
            _title = atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk => tk.AddDalamudDefaultFont(MathF.Round(basePx * 1.32f))));
        }
        catch
        {
            Dispose();
        }
    }

    public static IFontHandle? SelectForScale(float scale)
    {
        if (scale >= 1.26f)
            return _title;
        if (scale >= 1.15f)
            return _large;
        if (scale > 1.02f)
            return _medium;
        return null;
    }

    public static void Dispose()
    {
        _medium?.Dispose();
        _large?.Dispose();
        _title?.Dispose();
        _medium = null;
        _large = null;
        _title = null;
        _initialized = false;
    }
}
