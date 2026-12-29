using System;

namespace LeapOfFaith.Core.V3;

public enum DtScenarioProfile : byte
{
    Standard = 0,
    LowFps30Inclusive = 1
}

/// <summary>
/// Deterministic, self-contained frame-time (dt) ensemble generators for offline and live
/// Dalamud multi-dt jump synthesis and route certification (zero external file I/O).
/// </summary>
public static class DtScenarioSet
{
    public const int DefaultEdgeScenarioCount = 4;
    public const int DefaultRouteScenarioCount = 12;
    public const int LowFpsEdgeScenarioCount = 6;
    public const int LowFpsRouteScenarioCount = 16;

    public static int GetEdgeScenarioCount(DtScenarioProfile profile) =>
        profile == DtScenarioProfile.LowFps30Inclusive ? LowFpsEdgeScenarioCount : DefaultEdgeScenarioCount;

    public static int GetRouteScenarioCount(DtScenarioProfile profile) =>
        profile == DtScenarioProfile.LowFps30Inclusive ? LowFpsRouteScenarioCount : DefaultRouteScenarioCount;

    public static Func<float, float> CreateEdgeScenario(DtScenarioProfile profile, int index)
    {
        if (profile == DtScenarioProfile.LowFps30Inclusive)
        {
            return (index % 6) switch
            {
                0 => CreateRealistic72HzSpikeStream(seed: 810001 + index * 97, spikeEveryBase: 17, spikeDt: 0.022f),
                1 => CreateJitteredHzStream(seed: 810002 + index * 131, hz: 60.0f, jitterFrac: 0.035f),
                2 => CreateJitteredHzStream(seed: 810003 + index * 163, hz: 130.0f, jitterFrac: 0.05f),
                3 => CreateJitteredHzStream(seed: 810004 + index * 193, hz: 30.0f, jitterFrac: 0.025f),
                4 => CreateJitteredHzStream(seed: 810005 + index * 227, hz: 30.0f, jitterFrac: 0.055f),
                _ => CreateJitteredHzStream(seed: 810006 + index * 257, hz: 42.0f, jitterFrac: 0.05f)
            };
        }

        return (index % 4) switch
        {
            0 => CreateRealistic72HzSpikeStream(seed: 610001 + index * 97, spikeEveryBase: 19, spikeDt: 0.023f),
            1 => CreateJitteredHzStream(seed: 610002 + index * 131, hz: 60.0f, jitterFrac: 0.035f),
            2 => CreateRealistic72HzSpikeStream(seed: 610003 + index * 163, spikeEveryBase: 27, spikeDt: 0.026f),
            _ => CreateJitteredHzStream(seed: 610004 + index * 193, hz: 130.0f, jitterFrac: 0.05f)
        };
    }

    /// <summary>Further independent 60 Hz +-3.5% streams, for candidates that were picked after a first aim failed.</summary>
    public static Func<float, float> CreateExtra60HzStream(int index) =>
        CreateJitteredHzStream(seed: 510007 + index * 7919, hz: 60.0f, jitterFrac: 0.035f);

    public static Func<float, float> CreateRouteScenario(DtScenarioProfile profile, int index)
    {
        if (profile == DtScenarioProfile.LowFps30Inclusive)
        {
            return (index % 6) switch
            {
                0 => CreateRealistic72HzSpikeStream(seed: 910001 + index * 109, spikeEveryBase: 21, spikeDt: 0.024f),
                1 => CreateJitteredHzStream(seed: 910002 + index * 137, hz: 60.0f, jitterFrac: 0.03f),
                2 => CreateJitteredHzStream(seed: 910003 + index * 173, hz: 120.0f, jitterFrac: 0.03f),
                3 => CreateJitteredHzStream(seed: 910004 + index * 211, hz: 30.0f, jitterFrac: 0.02f),
                4 => CreateJitteredHzStream(seed: 910005 + index * 239, hz: 30.0f, jitterFrac: 0.05f),
                _ => CreateJitteredHzStream(seed: 910006 + index * 269, hz: 42.0f, jitterFrac: 0.045f)
            };
        }

        return (index % 6) switch
        {
            0 => CreateRealistic72HzSpikeStream(seed: 710001 + index * 109, spikeEveryBase: 18, spikeDt: 0.023f),
            1 => CreateJitteredHzStream(seed: 710002 + index * 137, hz: 58.5f, jitterFrac: 0.03f),
            2 => CreateJitteredHzStream(seed: 710003 + index * 173, hz: 62.5f, jitterFrac: 0.03f),
            3 => CreateJitteredHzStream(seed: 710004 + index * 211, hz: 90.0f, jitterFrac: 0.035f),
            4 => CreateJitteredHzStream(seed: 710005 + index * 239, hz: 144.0f, jitterFrac: 0.045f),
            _ => CreateRealistic72HzSpikeStream(seed: 710006 + index * 269, spikeEveryBase: 13, spikeDt: 0.027f)
        };
    }

    private static Func<float, float> CreateJitteredHzStream(int seed, float hz, float jitterFrac)
    {
        uint s = (uint)seed;
        if (s == 0) s = 0xA5A5A5A5u;
        return _ =>
        {
            s = s * 1664525u + 1013904223u;
            float u = ((s >> 8) & 0xFFFFFFu) / 16777215f;
            float effHz = hz * (1f + jitterFrac * (2f * u - 1f));
            return Math.Clamp(1f / effHz, 0.002f, 0.083f);
        };
    }

    private static Func<float, float> CreateRealistic72HzSpikeStream(int seed, int spikeEveryBase, float spikeDt)
    {
        uint s = (uint)seed;
        if (s == 0) s = 0x5A5A5A5Au;
        int tick = seed & 15;
        return _ =>
        {
            tick++;
            s = s * 1664525u + 1013904223u;
            float u = ((s >> 8) & 0xFFFFFFu) / 16777215f;
            if (tick % spikeEveryBase == 0)
            {
                float jitterSpike = spikeDt * (0.85f + 0.30f * u);
                return Math.Clamp(jitterSpike, 0.018f, 0.034f);
            }
            float baseDt = (1f / 72.0f) * (0.94f + 0.12f * u);
            return Math.Clamp(baseDt, 0.008f, 0.028f);
        };
    }
}
