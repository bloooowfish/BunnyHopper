using System;
using Dalamud.Configuration;
using LeapOfFaith.Recorder.UI;

namespace LeapOfFaith.Recorder;

[Serializable]
public sealed class Configuration : IPluginConfiguration
{
    public int Version { get; set; } = 1;

    public string OutputDirectory { get; set; } = string.Empty;

    public bool AutoCaptureLeapOfFaith { get; set; } = true;

    public bool CaptureZonePackets { get; set; } = true;

    public bool AutoAuditLiveCollisionOnEntry { get; set; } = true;

    public float ProximityRadiusXZ { get; set; } = 2.5f;

    public bool OpenWindowOnStartup { get; set; } = false;

    public bool EnableLiveGuide { get; set; } = true;

    public bool Show3DOverlay { get; set; } = true;

    public bool ShowAllRemainingLegs { get; set; } = true;

    public bool ShowManeuverCues { get; set; } = true;

    public bool ShowTrophyLabels { get; set; } = true;

    public bool AutoLoadRuntimeCache { get; set; } = true;

    public string RuntimeCachePath { get; set; } = string.Empty;

    public float OverlayLineThickness { get; set; } = 3.0f;

    public float OverlayMaxDrawDistance { get; set; } = 120.0f;

    public bool PauseAutoMoveOnManualInput { get; set; } = true;

    public bool AutoMoveWaitForTrophyAck { get; set; } = true;

    public bool EnableDynamicSpeedRouting { get; set; } = true;

    public bool AutoUseSprint { get; set; } = true;

    public bool AutoStartOnEntry { get; set; } = false;

    public bool AutoExitOnGoal { get; set; } = true;

    public bool RequireLegacyMoveMode { get; set; } = true;

    public bool UseClosedLoopJumpDriver { get; set; } = true;

    public bool UseZeroBakeEngine { get; set; } = true;

    public UiLanguage Language { get; set; } = UiLanguage.English;

    public bool ShowCompactHud { get; set; } = true;

    public bool HudLocked { get; set; } = false;

    public float HudBackgroundAlpha { get; set; } = 0.84f;
}
