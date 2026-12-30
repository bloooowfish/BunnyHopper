using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using Dalamud.Interface;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using BunnyHopper.UI.Theme;

namespace BunnyHopper.UI;

public enum PrecisionWindowKind
{
    None = 0,
    NarrowMidAccel = 1,
    TightAlign = 2,
}

public enum SpeedStateKind
{
    Run = 0,
    Jog = 1,
    Sprint = 2,
    Moonspore = 3,
}

/// <summary>Shared, localized presentation helpers for the main window, HUD, and 3D overlay.</summary>
internal static class LofUiText
{
    private static UiLanguage? _cachedPhaseLang;
    private static string[] _cachedPhaseLabels = [];

    private static readonly List<TrackedTrophySlot> TrophyScratch = new(16);
    private static readonly List<TrophyToken> TokenScratch = new(16);

    public static string MapName(uint territoryId) => territoryId switch
    {
        LeapOfFaithProtocolConstants.BelahdiaTerritoryId => Loc.T("map.belahdia"),
        LeapOfFaithProtocolConstants.NymTerritoryId => Loc.T("map.nym"),
        LeapOfFaithProtocolConstants.SylphstepTerritoryId => Loc.T("map.sylphstep"),
        _ => Loc.Tf("map.territory", territoryId),
    };

    public static string EdgeLabel(JumpEdgeKind kind) => kind switch
    {
        JumpEdgeKind.DropOff => Loc.T("route.drop"),
        JumpEdgeKind.Updraft => Loc.T("route.updraft"),
        _ => Loc.T("route.jump"),
    };

    public static bool IsEntryLaunchPad(LiveCourseStateSnapshot snap, NextManeuverCue cue)
    {
        if (cue.EdgeKind != JumpEdgeKind.Updraft)
            return false;
        if (!LeapOfFaithProtocolConstants.TryGetEntryLaunchPadSpec(snap.TerritoryId, out var padSpec))
            return false;
        Vector3 entryPos = snap.EntryLaunchPadPosition ?? padSpec.DefaultPadPosition;
        float dx = cue.TakeoffPoint.X - entryPos.X;
        float dz = cue.TakeoffPoint.Z - entryPos.Z;
        return (dx * dx) + (dz * dz) <= 8.0f * 8.0f && MathF.Abs(cue.TakeoffPoint.Y - entryPos.Y) <= 4.0f;
    }

    public static bool IsPeriodicJumpMushroom(LiveCourseStateSnapshot snap, NextManeuverCue cue)
        => cue.EdgeKind == JumpEdgeKind.Updraft &&
           snap.TerritoryId == LeapOfFaithProtocolConstants.SylphstepTerritoryId &&
           !IsEntryLaunchPad(snap, cue);

    public static string ManeuverLabel(LiveCourseStateSnapshot snap, NextManeuverCue cue) => cue.EdgeKind switch
    {
        JumpEdgeKind.DropOff => Loc.T("route.drop"),
        JumpEdgeKind.Updraft => IsPeriodicJumpMushroom(snap, cue) ? Loc.T("route.updraft") : Loc.T("route.launch_pad"),
        _ => Loc.T("route.jump"),
    };

    public static string SegmentLabel(RouteSegmentKind kind) => kind switch
    {
        RouteSegmentKind.Walk => Loc.T("route.walk"),
        RouteSegmentKind.Jump => Loc.T("route.jump"),
        RouteSegmentKind.DropOff => Loc.T("route.drop"),
        RouteSegmentKind.Updraft => Loc.T("route.updraft"),
        RouteSegmentKind.SpeedBoost => Loc.T("route.boost"),
        _ => kind.ToString(),
    };

    public static string SpeedLabel(SpeedMode mode) => mode switch
    {
        SpeedMode.Walk => Loc.T("speed.walk"),
        SpeedMode.Run => Loc.T("speed.run"),
        SpeedMode.Jog => Loc.T("speed.jog"),
        SpeedMode.Sprint => Loc.T("speed.sprint"),
        SpeedMode.Moonspore => Loc.T("speed.moonspore"),
        _ => Loc.T("speed.stand"),
    };

    public static string TierLabel(uint baseId) => baseId switch
    {
        LeapOfFaithProtocolConstants.GoldTrophyBaseId => Loc.T("tier.gold"),
        LeapOfFaithProtocolConstants.SilverTrophyBaseId => Loc.T("tier.silver"),
        _ => Loc.T("tier.bronze"),
    };

    public static TrophyTierKind TrophyTier(uint baseId) => baseId switch
    {
        LeapOfFaithProtocolConstants.GoldTrophyBaseId => TrophyTierKind.Gold,
        LeapOfFaithProtocolConstants.SilverTrophyBaseId => TrophyTierKind.Silver,
        LeapOfFaithProtocolConstants.BronzeTrophyBaseId => TrophyTierKind.Bronze,
        _ => TrophyTierKind.Unknown,
    };

    /// <summary>
    /// Verified FFXIV yaw sign convention: HeadingErrorRad = targetHeading - playerHeading; *sumLeft = Sin(delta).
    /// Positive error turns LEFT, negative error turns RIGHT.
    /// </summary>
    public static FontAwesomeIcon HeadingDirectionIcon(float degErr)
    {
        if (degErr > 8f)
            return FontAwesomeIcon.ArrowLeft;
        if (degErr < -8f)
            return FontAwesomeIcon.ArrowRight;
        return FontAwesomeIcon.Check;
    }

    public static JumpEdge? GetManeuverEdge(LiveCourseStateSnapshot snap, NextManeuverCue cue)
    {
        var route = snap.CurrentRoute;
        if (route == null || cue.SegmentIndex < 0 || cue.SegmentIndex >= route.Segments.Count)
            return null;
        return route.Segments[cue.SegmentIndex].Maneuver;
    }

    public static PrecisionWindowKind ClassifyPrecisionWindow(NextManeuverCue cue, JumpEdge? edge)
    {
        if (cue.EdgeKind != JumpEdgeKind.Jump)
            return PrecisionWindowKind.None;

        float cruise = cue.RequiredSpeed switch
        {
            SpeedMode.Sprint => FfxivPhysicsConstants.SprintSpeed,
            SpeedMode.Moonspore => FfxivPhysicsConstants.MoonsporeSpeed,
            SpeedMode.Run => FfxivPhysicsConstants.RunSpeed,
            SpeedMode.Walk => FfxivPhysicsConstants.WalkSpeed,
            _ => FfxivPhysicsConstants.JogSpeed,
        };

        bool hasWin = cue.MinLiftoffSpeed > 0.05f && cue.MaxLiftoffSpeed > cue.MinLiftoffSpeed;
        float winW = hasWin ? (cue.MaxLiftoffSpeed - cue.MinLiftoffSpeed) : 0f;

        if (hasWin && cue.MinLiftoffSpeed > 0.8f && cue.MaxLiftoffSpeed < cruise - 0.5f && winW < 1.85f)
            return PrecisionWindowKind.NarrowMidAccel;

        if (edge?.RequiresPrecisionAlign == true ||
            (hasWin && winW <= 1.25f) ||
            (edge != null && (edge.LandMarginFront > 0f || edge.LandMarginBack > 0f) && MathF.Min(edge.LandMarginFront, edge.LandMarginBack) < 0.25f) ||
            (cue.SafeLateralHalfWidth > 0.01f && cue.SafeLateralHalfWidth < 0.28f))
        {
            return PrecisionWindowKind.TightAlign;
        }

        return PrecisionWindowKind.None;
    }

    public static string SubStateLabel(AutoPilotSubState s) => Loc.T("ap.sub." + s.ToString().ToLowerInvariant());

    public static string SubStateDoingLabel(AutoPilotSubState s) => Loc.T("ap.doing." + s.ToString().ToLowerInvariant());

    public static Vector4 SubStateColor(AutoPilotSubState s) => s switch
    {
        AutoPilotSubState.Walking or AutoPilotSubState.GoalApproach => LofTheme.RouteWalk,
        AutoPilotSubState.AlignRunway or AutoPilotSubState.AccelerateAndJump or AutoPilotSubState.StandStartup or AutoPilotSubState.WaitAirborne or AutoPilotSubState.WaitSprint => LofTheme.RouteJump,
        AutoPilotSubState.ApproachUpdraft or AutoPilotSubState.InLaunchFlight => LofTheme.RouteUpdraft,
        AutoPilotSubState.WaitGimmickCycle => LofTheme.RouteUpdraft,
        AutoPilotSubState.SpeedBoostPad => LofTheme.RouteBoost,
        AutoPilotSubState.TrophyDwell => LofTheme.TextMuted,
        AutoPilotSubState.PausedOnStuck => LofTheme.Danger,
        AutoPilotSubState.PausedOnManualInput or AutoPilotSubState.PausedOnStepComplete => LofTheme.Warning,
        AutoPilotSubState.PausedOnGoal => LofTheme.Success,
        _ => LofTheme.TextFaint,
    };

    /// <summary>Single centralized speed-state classifier used across badges, rail footer, and warnings.</summary>
    public static SpeedStateKind ClassifySpeedState(LiveCourseStateSnapshot snap)
    {
        string raw = snap.ActiveSpeedStateLabel ?? string.Empty;
        if (snap.HasMoonspore || snap.MoonsporeRemainingSec > 0.05f || raw.StartsWith("Moon", StringComparison.OrdinalIgnoreCase))
            return SpeedStateKind.Moonspore;
        if (snap.SprintRemainingSec > 0.05f || raw.StartsWith("Sprint", StringComparison.OrdinalIgnoreCase))
            return SpeedStateKind.Sprint;
        if (raw.StartsWith("Jog", StringComparison.OrdinalIgnoreCase))
            return SpeedStateKind.Jog;
        return SpeedStateKind.Run;
    }

    /// <summary>Color for the active speed state label: Sprint/Moonspore cyan, Jog green, Run warning (legacy) or info (dynamic routing).</summary>
    public static Vector4 SpeedStateColor(LiveCourseStateSnapshot snap, bool dynamicRouting) => ClassifySpeedState(snap) switch
    {
        SpeedStateKind.Moonspore or SpeedStateKind.Sprint => LofTheme.Cyan,
        SpeedStateKind.Jog => LofTheme.Success,
        _ => dynamicRouting ? LofTheme.Info : LofTheme.Warning,
    };

    /// <summary>Compact localized speed label sized for compact rails and strips.</summary>
    public static string CompactSpeedLabel(LiveCourseStateSnapshot snap, bool dynamicRouting)
    {
        return ClassifySpeedState(snap) switch
        {
            SpeedStateKind.Moonspore when snap.MoonsporeRemainingSec > 0.05f => Loc.Tf("move.moonspore_short", snap.MoonsporeRemainingSec),
            SpeedStateKind.Moonspore => Loc.T("speed.moonspore"),
            SpeedStateKind.Sprint when snap.SprintRemainingSec > 0.05f => Loc.Tf("move.sprint_short", snap.SprintRemainingSec),
            SpeedStateKind.Sprint => Loc.T("move.sprint"),
            SpeedStateKind.Jog => Loc.T("move.jog"),
            _ when snap.SprintCooldownRemainingSec > 0.5f => Loc.Tf("move.run_cd_short", snap.SprintCooldownRemainingSec),
            _ => dynamicRouting ? Loc.T("speed.run") : Loc.T("move.no_jog"),
        };
    }

    /// <summary>Concise localized speed badge for the Course Hero pill and compact HUD line.</summary>
    public static string LocalizedSpeedBadge(LiveCourseStateSnapshot snap, bool dynamicRouting)
    {
        return ClassifySpeedState(snap) switch
        {
            SpeedStateKind.Moonspore when snap.MoonsporeRemainingSec > 0.05f => Loc.Tf("course.moonspore", snap.MoonsporeRemainingSec),
            SpeedStateKind.Moonspore => Loc.T("speed.moonspore"),
            SpeedStateKind.Sprint when snap.SprintRemainingSec > 0.05f => Loc.Tf("course.speed_sprint", FfxivPhysicsConstants.SprintSpeed, snap.SprintRemainingSec),
            SpeedStateKind.Sprint => Loc.Tf("course.speed_sprint_short", FfxivPhysicsConstants.SprintSpeed),
            SpeedStateKind.Jog when snap.CanUseSprint => Loc.Tf("course.speed_jog_ready", FfxivPhysicsConstants.JogSpeed),
            SpeedStateKind.Jog => Loc.Tf("course.speed_jog_cd", FfxivPhysicsConstants.JogSpeed, snap.SprintCooldownRemainingSec),
            _ when snap.CanUseSprint && dynamicRouting => Loc.Tf("course.speed_run_ready", FfxivPhysicsConstants.RunSpeed),
            _ when snap.SprintCooldownRemainingSec > 0.05f => Loc.Tf("course.speed_run_cd", FfxivPhysicsConstants.RunSpeed, snap.SprintCooldownRemainingSec),
            _ => dynamicRouting ? Loc.T("speed.run") : Loc.T("move.no_jog"),
        };
    }

    /// <summary>0 entered, 1 identifying, 2 in progress, 3 goal. Returns -1 when inactive.</summary>
    public static int PhaseIndex(LiveCourseStateSnapshot snap, out bool finished)
    {
        finished = false;
        switch (snap.Phase)
        {
            case LiveCoursePhase.WaitingForTrophies:
                return snap.VariantCode == null ? 1 : 2;
            case LiveCoursePhase.Active:
            case LiveCoursePhase.InLaunchFlight:
                return 2;
            case LiveCoursePhase.GoalReached:
            case LiveCoursePhase.Exited:
                finished = true;
                return 3;
            default:
                return -1;
        }
    }

    public static string[] PhaseLabels()
    {
        if (_cachedPhaseLang != Loc.Active || _cachedPhaseLabels.Length != 4)
        {
            _cachedPhaseLang = Loc.Active;
            _cachedPhaseLabels =
            [
                Loc.T("phase.entered"),
                Loc.T("phase.identify"),
                Loc.T("phase.active"),
                Loc.T("phase.goal"),
            ];
        }
        return _cachedPhaseLabels;
    }

    /// <summary>
    /// Zero-LINQ tokens anchored with collected trophies first by CollectedTimeSec,
    /// then uncollected trophies by planned visit order, padded up to <paramref name="expectedCount"/>.
    /// </summary>
    public static List<TrophyToken> BuildTrophyTokens(LiveCourseStateSnapshot snap, int expectedCount = 10)
    {
        TrophyScratch.Clear();
        var src = snap.TrackedTrophies;
        for (int i = 0; i < src.Count; i++)
            TrophyScratch.Add(src[i]);

        TrophyScratch.Sort(static (a, b) =>
        {
            if (a.Collected != b.Collected)
                return a.Collected ? -1 : 1;

            if (a.Collected)
            {
                float ta = a.CollectedTimeSec ?? float.MaxValue;
                float tb = b.CollectedTimeSec ?? float.MaxValue;
                int cmp = ta.CompareTo(tb);
                if (cmp != 0)
                    return cmp;
            }

            int oa = a.PlannedVisitOrder > 0 ? a.PlannedVisitOrder : 1000 + Math.Max(0, a.SlotIndex);
            int ob = b.PlannedVisitOrder > 0 ? b.PlannedVisitOrder : 1000 + Math.Max(0, b.SlotIndex);
            int ordCmp = oa.CompareTo(ob);
            return ordCmp != 0 ? ordCmp : a.SlotIndex.CompareTo(b.SlotIndex);
        });

        int nextIdx = -1;
        for (int i = 0; i < TrophyScratch.Count; i++)
        {
            if (!TrophyScratch[i].Collected)
            {
                nextIdx = i;
                break;
            }
        }

        TokenScratch.Clear();
        for (int i = 0; i < TrophyScratch.Count; i++)
        {
            var t = TrophyScratch[i];
            int number = i + 1;
            TokenScratch.Add(new TrophyToken(number, LofTheme.TierColor(t.BaseId), t.Collected, i == nextIdx, true, TrophyTier(t.BaseId)));
        }

        for (int i = TrophyScratch.Count; i < expectedCount; i++)
            TokenScratch.Add(new TrophyToken(0, LofTheme.TextFaint, false, false, false, TrophyTierKind.Unknown));

        return TokenScratch;
    }

    public static string FormatClock(float seconds)
    {
        if (!float.IsFinite(seconds) || seconds < 0f)
            seconds = 0f;
        int m = (int)(seconds / 60f);
        float s = seconds - (m * 60f);
        return $"{m:00}:{s:00.0}";
    }

    public static string FormatDelta(float deltaSec)
    {
        if (!float.IsFinite(deltaSec))
            deltaSec = 0f;
        string sign = deltaSec > 0.045f ? "+" : (deltaSec < -0.045f ? "-" : "");
        return string.Format(CultureInfo.InvariantCulture, "{0}{1:F1}{2}", sign, MathF.Abs(deltaSec), Loc.T("unit.sec"));
    }

    public static string N(long value) => value.ToString("N0");
}
