using System;
using System.IO;
using Dalamud.Interface;
using Dalamud.Interface.ManagedFontAtlas;

namespace BunnyHopper.UI.Theme;

/// <summary>
/// Manages native-resolution Dalamud font handles (including Korean + icon glyphs) plus optional
/// italic/condensed numeric font handles so scaled headings and hero timers render crisply.
/// </summary>
public static class LofFonts
{
    private static readonly ushort[] NumericAsciiGlyphRanges = [0x0020, 0x007E, 0x00B0, 0x00B0, 0x0394, 0x0394, 0];

    private static readonly string[] NumericFontCandidates =
    [
        @"C:\Windows\Fonts\segoeuiz.ttf",
        @"C:\Windows\Fonts\arialbi.ttf",
        @"C:\Windows\Fonts\bahnschrift.ttf",
    ];

    private static IFontHandle? _medium;
    private static IFontHandle? _large;
    private static IFontHandle? _title;
    private static IFontHandle? _hero;
    private static IFontHandle? _numMedium;
    private static IFontHandle? _numLarge;
    private static IFontHandle? _numHero;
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

            _medium = atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk => tk.AddDalamudDefaultFont(-1.10f)));
            _large = atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk => tk.AddDalamudDefaultFont(-1.22f)));
            _title = atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk => tk.AddDalamudDefaultFont(-1.32f)));
            _hero = atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk => tk.AddDalamudDefaultFont(-1.55f)));

            string? numericFontPath = FindNumericFontPath();
            _numMedium = CreateNumericHandle(atlas, numericFontPath, basePx, 1.20f);
            _numLarge = CreateNumericHandle(atlas, numericFontPath, basePx, 1.50f);
            _numHero = CreateNumericHandle(atlas, numericFontPath, basePx, 2.00f);
        }
        catch
        {
            Dispose();
        }
    }

    public static IFontHandle? SelectForScale(float scale)
    {
        if (scale >= 1.45f)
            return _hero ?? _title;
        if (scale >= 1.26f)
            return _title;
        if (scale >= 1.15f)
            return _large;
        if (scale > 1.02f)
            return _medium;
        return null;
    }

    public static IFontHandle? SelectNumericForScale(float scale)
    {
        IFontHandle? handle = scale >= 1.70f
            ? _numHero
            : scale >= 1.32f
                ? _numLarge
                : scale > 1.05f
                    ? _numMedium
                    : null;

        if (handle is { Available: true })
            return handle;

        return SelectForScale(scale);
    }

    public static void Dispose()
    {
        _medium?.Dispose();
        _large?.Dispose();
        _title?.Dispose();
        _hero?.Dispose();
        _numMedium?.Dispose();
        _numLarge?.Dispose();
        _numHero?.Dispose();
        _medium = null;
        _large = null;
        _title = null;
        _hero = null;
        _numMedium = null;
        _numLarge = null;
        _numHero = null;
        _initialized = false;
    }

    private static string? FindNumericFontPath()
    {
        for (int i = 0; i < NumericFontCandidates.Length; i++)
        {
            string path = NumericFontCandidates[i];
            if (File.Exists(path))
                return path;
        }
        return null;
    }

    private static IFontHandle? CreateNumericHandle(IFontAtlas atlas, string? fontPath, float basePx, float scale)
    {
        if (string.IsNullOrEmpty(fontPath))
            return atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk => tk.AddDalamudDefaultFont(-scale)));

        float sizePx = MathF.Max(12f, MathF.Round(basePx * scale));
        try
        {
            return atlas.NewDelegateFontHandle(e => e.OnPreBuild(tk =>
            {
                try
                {
                    if (!File.Exists(fontPath))
                    {
                        tk.AddDalamudDefaultFont(-scale);
                        return;
                    }

                    var cfg = new SafeFontConfig
                    {
                        SizePx = sizePx,
                        GlyphRanges = NumericAsciiGlyphRanges,
                    };
                    tk.AddFontFromFile(fontPath, cfg);
                }
                catch
                {
                    tk.AddDalamudDefaultFont(-scale);
                }
            }));
        }
        catch
        {
            return null;
        }
    }
}
