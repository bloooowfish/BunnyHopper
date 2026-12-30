using System;
using System.Collections.Generic;
using System.Numerics;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

public readonly record struct SolverSplitRow(
    int DisplayOrder,
    int SlotIndex,
    TrophyTierKind Tier,
    bool Collected,
    bool IsCurrent,
    bool HasDelta,
    float DeltaSec,
    bool HasTime,
    float TimeSec);

/// <summary>
/// Tracks live split timing, chronological collected-trophy anchors, monotonic progress,
/// and Zero-Bake leg endpoint segment indices with zero per-frame heap allocations.
/// </summary>
public sealed class SolverSplitTracker
{
    private const int DefaultExpectedTrophies = 10;

    private readonly List<int> _collectedSlots = new(16);
    private readonly List<int> _orderedSlots = new(16);
    private readonly List<int> _uncollectedScratch = new(16);
    private readonly Dictionary<int, float> _collectedTimes = new(16);
    private readonly Dictionary<int, float> _collectedDeltas = new(16);
    private readonly Dictionary<int, TrackedTrophySlot> _slotLookup = new(16);
    private readonly Dictionary<int, int> _slotEndSegments = new(16);
    private readonly List<TrophyToken> _tokens = new(16);
    private readonly List<SolverSplitRow> _allRows = new(16);
    private readonly List<SolverSplitRow> _slidingRows = new(8);

    private uint _territoryId;
    private float _lastSessionTimeSec = -1f;
    private PlannedRoute? _cachedRoute;
    private int _cachedReplanCount = -1;

    private bool _hasBaseline;
    private float _replanBaseTimeSec;
    private float _replanBaseRemainingSec;
    private float _carriedDeltaSec;
    private float _lastSmoothRemainingSec;
    private float _peakProgress;
    private bool _hasExitedSpawn;
    private float _landedTimeSec;
    private Vector3 _landingAnchorPos;
    private bool _runStarted;
    private float _runStartTimeSec;

    // Idempotency key for multiple UI windows calling Update() within the same frame.
    private uint _lastUpdateTerritory;
    private LiveCoursePhase _lastUpdatePhase;
    private float _lastUpdateTimeSec = float.NaN;
    private int _lastUpdateReplanCount = -1;
    private int _lastUpdateCollected = -1;
    private int _lastUpdateTracked = -1;
    private int _lastUpdateSeg = -1;
    private int _lastUpdateWp = -1;
    private float _lastUpdateRemaining = float.NaN;
    private PlannedRoute? _lastUpdateRoute;
    private Vector3 _lastUpdatePlayerPos;
    private float _lastUpdateSpeedXZ = float.NaN;

    public bool IsRunStarted => _runStarted;
    public float RunElapsedSec { get; private set; }
    public float LiveDeltaSec { get; private set; }
    public float MonotonicProgress { get; private set; }
    public float NextManeuverEtaSec { get; private set; }
    public int ActiveLegEndSegmentIndex { get; private set; } = -1;

    public SolverSplitTracker()
    {
    }

    public void Update(LiveCourseStateSnapshot snap)
        => Update(snap, Vector3.Zero, snap.NextManeuver?.CurrentPlayerSpeedXZ ?? 0f);

    public void Update(LiveCourseStateSnapshot snap, Vector3 playerPos, float playerSpeedXZ)
    {
        if (snap.Phase == LiveCoursePhase.Inactive)
        {
            Reset(snap.TerritoryId);
            return;
        }

        if (snap.TerritoryId != _territoryId || (_lastSessionTimeSec >= 0f && snap.SessionTimeSec < _lastSessionTimeSec - 1.0f))
            Reset(snap.TerritoryId);

        if (_lastUpdateTerritory == snap.TerritoryId &&
            _lastUpdatePhase == snap.Phase &&
            _lastUpdateTimeSec == snap.SessionTimeSec &&
            _lastUpdateReplanCount == snap.ReplanCount &&
            _lastUpdateCollected == snap.CollectedTrophyCount &&
            _lastUpdateTracked == snap.TrackedTrophies.Count &&
            _lastUpdateSeg == snap.CurrentSegmentIndex &&
            _lastUpdateWp == snap.CurrentWaypointIndex &&
            _lastUpdateRemaining == snap.RemainingEstimatedSeconds &&
            ReferenceEquals(_lastUpdateRoute, snap.CurrentRoute) &&
            _lastUpdatePlayerPos == playerPos &&
            _lastUpdateSpeedXZ == playerSpeedXZ)
        {
            return;
        }

        _lastUpdateTerritory = snap.TerritoryId;
        _lastUpdatePhase = snap.Phase;
        _lastUpdateTimeSec = snap.SessionTimeSec;
        _lastUpdateReplanCount = snap.ReplanCount;
        _lastUpdateCollected = snap.CollectedTrophyCount;
        _lastUpdateTracked = snap.TrackedTrophies.Count;
        _lastUpdateSeg = snap.CurrentSegmentIndex;
        _lastUpdateWp = snap.CurrentWaypointIndex;
        _lastUpdateRemaining = snap.RemainingEstimatedSeconds;
        _lastUpdateRoute = snap.CurrentRoute;
        _lastUpdatePlayerPos = playerPos;
        _lastUpdateSpeedXZ = playerSpeedXZ;
        float prevSessionTimeSec = _lastSessionTimeSec;
        _lastSessionTimeSec = snap.SessionTimeSec;

        RebuildSlotLookup(snap);

        var route = snap.CurrentRoute;
        bool hasPos = playerPos.LengthSquared() > 1e-4f;
        bool onEntryIsland = hasPos && LeapOfFaithProtocolConstants.IsOnEntrySpawnIsland(
            snap.TerritoryId,
            playerPos,
            snap.EntryLaunchPadPosition,
            out _);

        if (!_hasExitedSpawn && !snap.InLaunchFlight && hasPos && !onEntryIsland)
        {
            _hasExitedSpawn = true;
            _landedTimeSec = snap.SessionTimeSec;
            _landingAnchorPos = playerPos;
        }

        bool routeChanged = !ReferenceEquals(route, _cachedRoute) || snap.ReplanCount != _cachedReplanCount;
        if (routeChanged)
        {
            if (_runStarted && _hasBaseline)
                _carriedDeltaSec = LiveDeltaSec;

            _cachedRoute = route;
            _cachedReplanCount = snap.ReplanCount;
            _replanBaseTimeSec = snap.SessionTimeSec;
            _replanBaseRemainingSec = snap.RemainingEstimatedSeconds;
            _lastSmoothRemainingSec = snap.RemainingEstimatedSeconds;

            if (_runStarted && route != null && snap.RemainingEstimatedSeconds > 0.01f)
                _hasBaseline = true;

            RebuildSlotEndSegments(route);
        }

        if (!_runStarted && _hasExitedSpawn && !snap.InLaunchFlight)
        {
            float dx = playerPos.X - _landingAnchorPos.X;
            float dz = playerPos.Z - _landingAnchorPos.Z;
            float dispSq = (dx * dx) + (dz * dz);
            if ((snap.SessionTimeSec - _landedTimeSec >= 0.08f && playerSpeedXZ > 0.25f) ||
                dispSq >= 0.25f * 0.25f ||
                snap.CollectedTrophyCount > 0)
            {
                _runStarted = true;
                _runStartTimeSec = snap.SessionTimeSec;
                _carriedDeltaSec = 0f;
                LiveDeltaSec = 0f;
                RunElapsedSec = 0f;
                _replanBaseTimeSec = snap.SessionTimeSec;
                _replanBaseRemainingSec = snap.RemainingEstimatedSeconds;
                _lastSmoothRemainingSec = snap.RemainingEstimatedSeconds;
                _hasBaseline = route != null && snap.RemainingEstimatedSeconds > 0.01f;
            }
        }
        else if (_runStarted && !_hasBaseline && route != null && snap.RemainingEstimatedSeconds > 0.01f)
        {
            _hasBaseline = true;
            _replanBaseTimeSec = snap.SessionTimeSec;
            _replanBaseRemainingSec = snap.RemainingEstimatedSeconds;
            _lastSmoothRemainingSec = snap.RemainingEstimatedSeconds;
            _carriedDeltaSec = 0f;
        }

        // Update elapsed run time and live delta relative to solver baseline.
        if (!_runStarted)
        {
            _hasBaseline = false;
            _carriedDeltaSec = 0f;
            LiveDeltaSec = 0f;
            RunElapsedSec = 0f;
            _lastSmoothRemainingSec = snap.RemainingEstimatedSeconds;
        }
        else if (snap.Phase is LiveCoursePhase.GoalReached or LiveCoursePhase.Exited)
        {
            // Freeze elapsed run time and live delta once finished.
        }
        else
        {
            RunElapsedSec = MathF.Max(0f, snap.SessionTimeSec - _runStartTimeSec);
            if (_hasBaseline)
            {
                // Pause AI delta drift while waiting on a periodic Sylphstep red jump mushroom.
                if (!routeChanged && prevSessionTimeSec >= 0f && IsWaitingOnPeriodicUpdraft(snap))
                {
                    float waitDt = Math.Clamp(snap.SessionTimeSec - prevSessionTimeSec, 0f, 0.5f);
                    _replanBaseTimeSec += waitDt;
                }

                float elapsedSinceBase = MathF.Max(0f, snap.SessionTimeSec - _replanBaseTimeSec);
                float estConsumed = _replanBaseRemainingSec - snap.RemainingEstimatedSeconds;
                float delta = _carriedDeltaSec + (elapsedSinceBase - estConsumed);
                LiveDeltaSec = float.IsFinite(delta) ? delta : _carriedDeltaSec;
                _lastSmoothRemainingSec = snap.RemainingEstimatedSeconds;
            }
            else
            {
                LiveDeltaSec = 0f;
            }
        }

        SyncChronologicalCollected(snap);
        RebuildOrderedSlots(route, snap);
        UpdateActiveLegEndSegment(route, snap);
        UpdateMonotonicProgress(route, snap);
        UpdateNextManeuverEta(snap);
        RebuildTokensAndRows(snap);
    }

    public IReadOnlyList<TrophyToken> GetTrophyTokens() => _tokens;

    public IReadOnlyList<SolverSplitRow> GetSlidingSplitRows(int maxRows = 5)
    {
        _slidingRows.Clear();
        if (_allRows.Count == 0 || maxRows <= 0)
            return _slidingRows;

        if (_allRows.Count <= maxRows)
        {
            for (int i = 0; i < _allRows.Count; i++)
                _slidingRows.Add(_allRows[i]);
            return _slidingRows;
        }

        int currentIdx = -1;
        for (int i = 0; i < _allRows.Count; i++)
        {
            if (_allRows[i].IsCurrent)
            {
                currentIdx = i;
                break;
            }
        }

        int start;
        if (currentIdx < 0)
        {
            start = Math.Max(0, _allRows.Count - maxRows);
        }
        else
        {
            int before = Math.Min(2, maxRows / 2);
            start = Math.Clamp(currentIdx - before, 0, _allRows.Count - maxRows);
        }

        int end = Math.Min(_allRows.Count, start + maxRows);
        for (int i = start; i < end; i++)
            _slidingRows.Add(_allRows[i]);

        return _slidingRows;
    }

    private void Reset(uint territoryId)
    {
        _territoryId = territoryId;
        _lastSessionTimeSec = -1f;
        _cachedRoute = null;
        _cachedReplanCount = -1;
        _hasBaseline = false;
        _replanBaseTimeSec = 0f;
        _replanBaseRemainingSec = 0f;
        _carriedDeltaSec = 0f;
        _lastSmoothRemainingSec = 0f;
        _peakProgress = 0f;
        _hasExitedSpawn = false;
        _landedTimeSec = 0f;
        _landingAnchorPos = Vector3.Zero;
        _runStarted = false;
        _runStartTimeSec = 0f;

        _lastUpdateTerritory = territoryId;
        _lastUpdatePhase = LiveCoursePhase.Inactive;
        _lastUpdateTimeSec = float.NaN;
        _lastUpdateReplanCount = -1;
        _lastUpdateCollected = -1;
        _lastUpdateTracked = -1;
        _lastUpdateSeg = -1;
        _lastUpdateWp = -1;
        _lastUpdateRemaining = float.NaN;
        _lastUpdateRoute = null;
        _lastUpdatePlayerPos = Vector3.Zero;
        _lastUpdateSpeedXZ = float.NaN;

        _collectedSlots.Clear();
        _orderedSlots.Clear();
        _uncollectedScratch.Clear();
        _collectedTimes.Clear();
        _collectedDeltas.Clear();
        _slotLookup.Clear();
        _slotEndSegments.Clear();
        _tokens.Clear();
        _allRows.Clear();
        _slidingRows.Clear();

        RunElapsedSec = 0f;
        LiveDeltaSec = 0f;
        MonotonicProgress = 0f;
        NextManeuverEtaSec = 0f;
        ActiveLegEndSegmentIndex = -1;
    }

    private void RebuildSlotLookup(LiveCourseStateSnapshot snap)
    {
        _slotLookup.Clear();
        var trophies = snap.TrackedTrophies;
        for (int i = 0; i < trophies.Count; i++)
        {
            var t = trophies[i];
            if (t.SlotIndex >= 0)
                _slotLookup[t.SlotIndex] = t;
        }
    }

    private void SyncChronologicalCollected(LiveCourseStateSnapshot snap)
    {
        _uncollectedScratch.Clear();
        var trophies = snap.TrackedTrophies;
        for (int i = 0; i < trophies.Count; i++)
        {
            var t = trophies[i];
            if (t.Collected && t.SlotIndex >= 0 && !_collectedTimes.ContainsKey(t.SlotIndex))
                _uncollectedScratch.Add(t.SlotIndex);
        }

        if (_uncollectedScratch.Count == 0)
            return;

        if (_uncollectedScratch.Count > 1)
        {
            _uncollectedScratch.Sort((a, b) =>
            {
                float ta = _slotLookup.TryGetValue(a, out var sa) ? (sa.CollectedTimeSec ?? snap.SessionTimeSec) : snap.SessionTimeSec;
                float tb = _slotLookup.TryGetValue(b, out var sb) ? (sb.CollectedTimeSec ?? snap.SessionTimeSec) : snap.SessionTimeSec;
                int cmp = ta.CompareTo(tb);
                return cmp != 0 ? cmp : a.CompareTo(b);
            });
        }

        for (int i = 0; i < _uncollectedScratch.Count; i++)
        {
            int slot = _uncollectedScratch[i];
            float tSec = _slotLookup.TryGetValue(slot, out var ts) ? (ts.CollectedTimeSec ?? snap.SessionTimeSec) : snap.SessionTimeSec;
            float splitSec = _runStarted ? MathF.Max(0f, tSec - _runStartTimeSec) : 0f;
            _collectedSlots.Add(slot);
            _collectedTimes[slot] = splitSec;
            _collectedDeltas[slot] = LiveDeltaSec;
        }
    }

    private void RebuildOrderedSlots(PlannedRoute? route, LiveCourseStateSnapshot snap)
    {
        _orderedSlots.Clear();

        // Anchor collected trophies first in chronological order (#1..#k).
        for (int i = 0; i < _collectedSlots.Count; i++)
            _orderedSlots.Add(_collectedSlots[i]);

        // Append remaining uncollected trophies in route.TrophyOrder when available.
        if (route != null && route.TrophyOrder.Count > 0)
        {
            for (int i = 0; i < route.TrophyOrder.Count; i++)
            {
                int slot = route.TrophyOrder[i];
                if (slot >= 0 && !_collectedTimes.ContainsKey(slot) && !_orderedSlots.Contains(slot))
                    _orderedSlots.Add(slot);
            }
        }

        // Append any tracked uncollected trophies not present in route.TrophyOrder.
        _uncollectedScratch.Clear();
        var trophies = snap.TrackedTrophies;
        for (int i = 0; i < trophies.Count; i++)
        {
            int slot = trophies[i].SlotIndex;
            if (slot >= 0 && !_collectedTimes.ContainsKey(slot) && !_orderedSlots.Contains(slot))
                _uncollectedScratch.Add(slot);
        }

        if (_uncollectedScratch.Count > 1)
        {
            _uncollectedScratch.Sort((a, b) =>
            {
                int oa = _slotLookup.TryGetValue(a, out var sa) && sa.PlannedVisitOrder > 0 ? sa.PlannedVisitOrder : 1000 + a;
                int ob = _slotLookup.TryGetValue(b, out var sb) && sb.PlannedVisitOrder > 0 ? sb.PlannedVisitOrder : 1000 + b;
                int cmp = oa.CompareTo(ob);
                return cmp != 0 ? cmp : a.CompareTo(b);
            });
        }

        for (int i = 0; i < _uncollectedScratch.Count; i++)
            _orderedSlots.Add(_uncollectedScratch[i]);
    }

    private void RebuildSlotEndSegments(PlannedRoute? route)
    {
        _slotEndSegments.Clear();
        if (route == null || route.Segments.Count == 0 || route.TrophyOrder.Count == 0)
            return;

        var segs = route.Segments;
        int searchStart = 0;

        for (int i = 0; i < route.TrophyOrder.Count; i++)
        {
            int slot = route.TrophyOrder[i];
            if (slot < 0 || _collectedTimes.ContainsKey(slot))
                continue;

            if (!_slotLookup.TryGetValue(slot, out var trophy))
                continue;

            Vector3 targetPos = trophy.Position;
            int bestSeg = -1;
            float bestDistSq = float.MaxValue;

            for (int s = searchStart; s < segs.Count; s++)
            {
                Vector3 endPt = GetSegmentEndpoint(segs[s]);
                float dx = endPt.X - targetPos.X;
                float dy = endPt.Y - targetPos.Y;
                float dz = endPt.Z - targetPos.Z;
                float distSq = (dx * dx) + (dz * dz) + (dy * dy * 0.5f);
                if (distSq < bestDistSq)
                {
                    bestDistSq = distSq;
                    bestSeg = s;
                    if (distSq <= 0.35f * 0.35f)
                        break;
                }
            }

            if (bestSeg >= 0)
            {
                _slotEndSegments[slot] = bestSeg;
                searchStart = Math.Min(segs.Count - 1, bestSeg + 1);
            }
        }
    }

    private void UpdateActiveLegEndSegment(PlannedRoute? route, LiveCourseStateSnapshot snap)
    {
        if (route == null || route.Segments.Count == 0)
        {
            ActiveLegEndSegmentIndex = -1;
            return;
        }

        int lastSeg = route.Segments.Count - 1;
        for (int i = 0; i < _orderedSlots.Count; i++)
        {
            int slot = _orderedSlots[i];
            if (_collectedTimes.ContainsKey(slot))
                continue;

            if (_slotEndSegments.TryGetValue(slot, out int endSeg) && endSeg >= snap.CurrentSegmentIndex)
            {
                ActiveLegEndSegmentIndex = Math.Clamp(endSeg, 0, lastSeg);
                return;
            }
        }

        ActiveLegEndSegmentIndex = lastSeg;
    }

    private void UpdateMonotonicProgress(PlannedRoute? route, LiveCourseStateSnapshot snap)
    {
        if (snap.Phase is LiveCoursePhase.GoalReached or LiveCoursePhase.Exited)
        {
            _peakProgress = 1f;
            MonotonicProgress = 1f;
            return;
        }

        int totalSlots = Math.Max(DefaultExpectedTrophies, _orderedSlots.Count);
        float raw;
        if (route != null && route.Segments.Count > 0)
        {
            float segFrac = Math.Clamp(snap.CurrentSegmentIndex / (float)route.Segments.Count, 0f, 1f);
            float trophyFrac = Math.Clamp(snap.CollectedTrophyCount / (float)Math.Max(1, totalSlots), 0f, 1f);
            raw = Math.Clamp((trophyFrac * 0.72f) + (segFrac * 0.28f), 0f, 0.99f);
        }
        else
        {
            raw = Math.Clamp(snap.CollectedTrophyCount / (float)Math.Max(1, totalSlots), 0f, 0.99f);
        }

        if (raw > _peakProgress)
            _peakProgress = raw;

        MonotonicProgress = _peakProgress;
    }

    private void UpdateNextManeuverEta(LiveCourseStateSnapshot snap)
    {
        if (snap.NextManeuver is not { } m)
        {
            NextManeuverEtaSec = 0f;
            return;
        }

        float dist = MathF.Max(0f, m.DistanceToTakeoffXZ);
        float speed = m.CurrentPlayerSpeedXZ > 1.5f
            ? m.CurrentPlayerSpeedXZ
            : LofUiText.ClassifySpeedState(snap) switch
            {
                SpeedStateKind.Moonspore => FfxivPhysicsConstants.MoonsporeSpeed,
                SpeedStateKind.Sprint => FfxivPhysicsConstants.SprintSpeed,
                SpeedStateKind.Jog => FfxivPhysicsConstants.JogSpeed,
                _ => FfxivPhysicsConstants.RunSpeed,
            };

        NextManeuverEtaSec = dist / MathF.Max(1.0f, speed);
    }

    private void RebuildTokensAndRows(LiveCourseStateSnapshot snap)
    {
        _tokens.Clear();
        _allRows.Clear();

        int currentListIdx = -1;
        for (int i = 0; i < _orderedSlots.Count; i++)
        {
            if (!_collectedTimes.ContainsKey(_orderedSlots[i]))
            {
                currentListIdx = i;
                break;
            }
        }

        for (int i = 0; i < _orderedSlots.Count; i++)
        {
            int slot = _orderedSlots[i];
            bool collected = _collectedTimes.TryGetValue(slot, out float cTime);
            bool hasDelta = _collectedDeltas.TryGetValue(slot, out float cDelta);
            bool isCurrent = i == currentListIdx;

            Vector4 color = LofTheme.TextFaint;
            TrophyTierKind tier = TrophyTierKind.Unknown;
            if (_slotLookup.TryGetValue(slot, out var tracked))
            {
                color = LofTheme.TierColor(tracked.BaseId);
                tier = LofUiText.TrophyTier(tracked.BaseId);
            }

            int displayOrder = i + 1;
            _tokens.Add(new TrophyToken(displayOrder, color, collected, isCurrent, true, tier));

            if (collected)
            {
                _allRows.Add(new SolverSplitRow(displayOrder, slot, tier, true, false, hasDelta, cDelta, true, cTime));
            }
            else if (isCurrent)
            {
                _allRows.Add(new SolverSplitRow(displayOrder, slot, tier, false, true, _runStarted && _hasBaseline, LiveDeltaSec, snap.RemainingEstimatedSeconds > 0f, _lastSmoothRemainingSec));
            }
            else
            {
                _allRows.Add(new SolverSplitRow(displayOrder, slot, tier, false, false, false, 0f, false, 0f));
            }
        }

        for (int i = _orderedSlots.Count; i < DefaultExpectedTrophies; i++)
            _tokens.Add(new TrophyToken(0, LofTheme.TextFaint, false, false, false, TrophyTierKind.Unknown));
    }

    private static bool IsWaitingOnPeriodicUpdraft(LiveCourseStateSnapshot snap)
        => !snap.InLaunchFlight &&
           snap.NextManeuver is { } m &&
           LofUiText.IsPeriodicJumpMushroom(snap, m) &&
           m.DistanceToTakeoffXZ <= 1.5f;

    private static Vector3 GetSegmentEndpoint(RouteSegment seg)
    {
        if (seg.Waypoints.Count > 0)
            return seg.Waypoints[seg.Waypoints.Count - 1];
        if (seg.Maneuver != null)
            return seg.Maneuver.LandingPoint;
        return Vector3.Zero;
    }
}
