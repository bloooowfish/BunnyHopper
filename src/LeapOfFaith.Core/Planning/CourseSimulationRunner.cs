using System.Collections.Generic;
using LeapOfFaith.Core.Geometry;

namespace LeapOfFaith.Core.Planning;

public sealed record SimulationResult(
    bool ReachedGoal,
    int TrophiesCollected,
    int TotalTrophies,
    ushort TrophyMask,
    float TotalTimeSec,
    int ReplanCount,
    string StopReason,
    List<RecordedFrame> Frames,
    List<RouteSegment> ExecutedSegments);
