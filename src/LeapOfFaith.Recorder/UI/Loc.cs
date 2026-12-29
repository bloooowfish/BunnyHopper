using System;
using System.Collections.Generic;
using System.Globalization;
using System.Reflection;
using System.Text.Json;

namespace LeapOfFaith.Recorder.UI;

public enum UiLanguage
{
    English = 0,
    Korean = 1,
}

/// <summary>
/// Minimal JSON-backed localization (English default, Korean optional).
/// Missing keys fall back to English, then to the key itself.
/// </summary>
public static class Loc
{
    private const string ResourcePrefix = "LeapOfFaith.Recorder.Localization.";

    private static readonly Lazy<IReadOnlyDictionary<string, string>> EnglishTable = new(() => LoadTable("en"));
    private static readonly Lazy<IReadOnlyDictionary<string, string>> KoreanTable = new(() => LoadTable("ko"));

    public static UiLanguage Active { get; private set; } = UiLanguage.English;

    public static void Apply(UiLanguage language)
        => Active = Enum.IsDefined(language) ? language : UiLanguage.English;

    public static string T(string key)
    {
        if (string.IsNullOrEmpty(key))
            return string.Empty;

        var table = Active == UiLanguage.Korean ? KoreanTable.Value : EnglishTable.Value;
        if (table.TryGetValue(key, out var value) && !string.IsNullOrEmpty(value))
            return value;

        if (EnglishTable.Value.TryGetValue(key, out var en) && !string.IsNullOrEmpty(en))
            return en;

        return key;
    }

    public static string Tf(string key, params object[] args)
    {
        string template = T(key);
        if (args.Length == 0)
            return template;

        try
        {
            return string.Format(CultureInfo.InvariantCulture, template, args);
        }
        catch (FormatException)
        {
            return template;
        }
    }

    public static IReadOnlyDictionary<string, string> GetTable(UiLanguage language)
        => language == UiLanguage.Korean ? KoreanTable.Value : EnglishTable.Value;

    private static IReadOnlyDictionary<string, string> LoadTable(string code)
    {
        var asm = Assembly.GetExecutingAssembly();
        using var stream = asm.GetManifestResourceStream($"{ResourcePrefix}{code}.json");
        if (stream == null)
            return new Dictionary<string, string>(StringComparer.Ordinal);

        try
        {
            var parsed = JsonSerializer.Deserialize<Dictionary<string, string>>(stream);
            return parsed != null
                ? new Dictionary<string, string>(parsed, StringComparer.Ordinal)
                : new Dictionary<string, string>(StringComparer.Ordinal);
        }
        catch (JsonException)
        {
            return new Dictionary<string, string>(StringComparer.Ordinal);
        }
    }
}
