using System;
using System.Collections.Generic;
using System.IO;
using System.Numerics;
using System.Text.Json;
using System.Text.Json.Serialization;
using LeapOfFaith.Core.Physics;

namespace LeapOfFaith.Core.Geometry;

public sealed record RecordedFrame(
    float TimeSec,
    float X,
    float Y,
    float Z,
    float YawRad,
    float Vx,
    float Vy,
    float Vz,
    JumpState State,
    ushort TrophyMask)
{
    public Vector3 Position => new(X, Y, Z);
    public Vector3 Velocity => new(Vx, Vy, Vz);
}

public sealed record RecordedRunComparison(
    float DurationHumanSec,
    float DurationSimSec,
    float MeanPositionError,
    float MaxPositionError,
    int HumanTrophyCount,
    int SimTrophyCount);

public sealed class RecordedRun
{
    public string CourseName { get; set; } = string.Empty;
    public uint TerritoryId { get; set; }
    public string VariantCode { get; set; } = string.Empty;
    public string Notes { get; set; } = string.Empty;
    public List<RecordedFrame> Frames { get; set; } = [];

    private static readonly JsonSerializerOptions JsonOpts = new()
    {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() }
    };

    public void SaveJson(string path)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
        File.WriteAllText(path, JsonSerializer.Serialize(this, JsonOpts));
    }

    public static RecordedRun LoadJson(string path)
    {
        string json = File.ReadAllText(path);
        return JsonSerializer.Deserialize<RecordedRun>(json, JsonOpts)
               ?? throw new InvalidDataException($"Could not deserialize RecordedRun from {path}");
    }

    public static RecordedRunComparison CompareAgainstSimulation(RecordedRun human, IReadOnlyList<RecordedFrame> simFrames)
    {
        if (human.Frames.Count == 0 || simFrames.Count == 0)
            return new RecordedRunComparison(0f, 0f, 0f, 0f, 0, 0);

        float sumErr = 0f;
        float maxErr = 0f;
        int simIdx = 0;

        foreach (var hf in human.Frames)
        {
            while (simIdx + 1 < simFrames.Count && simFrames[simIdx + 1].TimeSec <= hf.TimeSec)
                simIdx++;

            Vector3 simPos = simFrames[simIdx].Position;
            if (simIdx + 1 < simFrames.Count && simFrames[simIdx + 1].TimeSec > simFrames[simIdx].TimeSec)
            {
                float alpha = (hf.TimeSec - simFrames[simIdx].TimeSec) /
                              (simFrames[simIdx + 1].TimeSec - simFrames[simIdx].TimeSec);
                simPos = Vector3.Lerp(simPos, simFrames[simIdx + 1].Position, Math.Clamp(alpha, 0f, 1f));
            }

            float err = Vector3.Distance(hf.Position, simPos);
            sumErr += err;
            if (err > maxErr)
                maxErr = err;
        }

        int humanTrophies = BitOperations.PopCount(human.Frames[^1].TrophyMask);
        int simTrophies = BitOperations.PopCount(simFrames[^1].TrophyMask);
        return new RecordedRunComparison(
            human.Frames[^1].TimeSec,
            simFrames[^1].TimeSec,
            sumErr / human.Frames.Count,
            maxErr,
            humanTrophies,
            simTrophies);
    }
}
