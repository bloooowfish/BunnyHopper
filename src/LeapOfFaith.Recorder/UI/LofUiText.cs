using System;
using System.Collections.Generic;
using System.Linq;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Planning;
using LeapOfFaith.Core.Runtime;
using LeapOfFaith.Recorder.UI.Theme;

namespace LeapOfFaith.Recorder.UI;

/// <summary>Shared, localized presentation helpers for the main window, HUD, and 3D overlay.</summary>
internal static class LofUiText
{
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

    public static string SubStateLabel(AutoPilotSubState s) => Loc.T("ap.sub." + s.ToString().ToLowerInvariant());

    public static System.Numerics.Vector4 SubStateColor(AutoPilotSubState s) => s switch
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

    /// <summary>Color for the active speed state label: Sprint/Moonspore sky, Jog green, Run/NoJog warning (legacy) or info (dynamic routing).</summary>
    public static System.Numerics.Vector4 SpeedStateColor(LiveCourseStateSnapshot snap, bool dynamicRouting)
    {
        string label = snap.ActiveSpeedStateLabel ?? string.Empty;
        if (snap.HasMoonspore || label.StartsWith("Sprint", StringComparison.OrdinalIgnoreCase) || label.StartsWith("Moon", StringComparison.OrdinalIgnoreCase))
            return LofTheme.Sky;
        if (label.StartsWith("Jog", StringComparison.OrdinalIgnoreCase))
            return LofTheme.Success;
        return dynamicRouting ? LofTheme.Info : LofTheme.Warning;
    }

    /// <summary>Compact localized speed label sized for the 196px left rail footer.</summary>
    public static string CompactSpeedLabel(LiveCourseStateSnapshot snap, bool dynamicRouting)
    {
        if (snap.HasMoonspore && snap.MoonsporeRemainingSec > 0.05f)
            return Loc.Tf("move.moonspore_short", snap.MoonsporeRemainingSec);
        if (snap.SprintRemainingSec > 0.05f)
            return Loc.Tf("move.sprint_short", snap.SprintRemainingSec);
        string raw = snap.ActiveSpeedStateLabel ?? string.Empty;
        if (raw.StartsWith("Sprint", StringComparison.OrdinalIgnoreCase))
            return Loc.T("move.sprint");
        if (raw.StartsWith("Jog", StringComparison.OrdinalIgnoreCase))
            return Loc.T("move.jog");
        if (snap.SprintCooldownRemainingSec > 0.5f)
            return Loc.Tf("move.run_cd_short", snap.SprintCooldownRemainingSec);
        return dynamicRouting ? Loc.T("speed.run") : Loc.T("move.no_jog");
    }

    /// <summary>Concise localized speed badge for the Course Hero pill and compact HUD line.</summary>
    public static string LocalizedSpeedBadge(LiveCourseStateSnapshot snap, bool dynamicRouting)
    {
        if (snap.HasMoonspore && snap.MoonsporeRemainingSec > 0.05f)
            return Loc.Tf("course.moonspore", snap.MoonsporeRemainingSec);
        string raw = snap.ActiveSpeedStateLabel ?? string.Empty;
        if (snap.SprintRemainingSec > 0.05f)
            return Loc.Tf("course.speed_sprint", snap.SprintRemainingSec);
        if (raw.StartsWith("Sprint", StringComparison.OrdinalIgnoreCase))
            return Loc.T("course.speed_sprint_short");
        if (raw.StartsWith("Jog", StringComparison.OrdinalIgnoreCase))
            return snap.CanUseSprint ? Loc.T("course.speed_jog_ready") : Loc.Tf("course.speed_jog_cd", snap.SprintCooldownRemainingSec);
        if (snap.CanUseSprint && dynamicRouting)
            return Loc.T("course.speed_run_ready");
        if (snap.SprintCooldownRemainingSec > 0.05f)
            return Loc.Tf("course.speed_run_cd", snap.SprintCooldownRemainingSec);
        return dynamicRouting ? Loc.T("speed.run") : Loc.T("move.no_jog");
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

    public static string[] PhaseLabels() =>
    [
        Loc.T("phase.entered"),
        Loc.T("phase.identify"),
        Loc.T("phase.active"),
        Loc.T("phase.goal"),
    ];

    /// <summary>Tokens ordered by planned visit order, padded with placeholders up to 10.</summary>
    public static List<TrophyToken> BuildTrophyTokens(LiveCourseStateSnapshot snap, int expectedCount = 10)
    {
        var ordered = snap.TrackedTrophies
            .OrderBy(t => t.PlannedVisitOrder > 0 ? t.PlannedVisitOrder : 1000 + Math.Max(0, t.SlotIndex))
            .ToList();

        int nextIdx = ordered.FindIndex(t => !t.Collected);
        var list = new List<TrophyToken>(Math.Max(expectedCount, ordered.Count));
        for (int i = 0; i < ordered.Count; i++)
        {
            var t = ordered[i];
            int number = t.PlannedVisitOrder > 0 ? t.PlannedVisitOrder : (t.SlotIndex >= 0 ? t.SlotIndex + 1 : 0);
            list.Add(new TrophyToken(number, LofTheme.TierColor(t.BaseId), t.Collected, i == nextIdx, true));
        }

        for (int i = ordered.Count; i < expectedCount; i++)
            list.Add(new TrophyToken(0, LofTheme.TextFaint, false, false, false));

        return list;
    }

    public static string FormatClock(float seconds)
    {
        if (!float.IsFinite(seconds) || seconds < 0f)
            seconds = 0f;
        int m = (int)(seconds / 60f);
        float s = seconds - (m * 60f);
        return $"{m:00}:{s:00.0}";
    }

    public static string N(long value) => value.ToString("N0");
}
