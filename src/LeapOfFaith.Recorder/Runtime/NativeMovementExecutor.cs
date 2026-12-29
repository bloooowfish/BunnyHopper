using System;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Threading;
using Dalamud.Game.Config;
using Dalamud.Hooking;
using Dalamud.Plugin.Services;
using FFXIVClientStructs.FFXIV.Client.Game;
using FFXIVClientStructs.FFXIV.Client.Game.Control;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Recorder.Runtime;

/// <summary>
/// Hooks FFXIV's native RMIWalk input pipeline to execute AutoPilot steering vectors,
/// walk/run speed toggle, and jump/sprint GeneralAction calls while immediately yielding on user input.
/// </summary>
public sealed unsafe class NativeMovementExecutor : IDisposable
{
    private const string RmiWalkSignature = "E8 ?? ?? ?? ?? 80 7B 3E 00 48 8D 3D";
    private const string RmiWalkIsInputEnabled1Signature = "E8 ?? ?? ?? ?? 84 C0 75 10 38 43 3C";
    private const string RmiWalkIsInputEnabled2Signature = "E8 ?? ?? ?? ?? 84 C0 75 03 88 47 3F";

    private const uint GeneralActionJumpId = 2;
    private const uint GeneralActionSprintId = 4;
    private const long SprintRetryIntervalMs = 200;
    private const long SprintRejectedRetryMs = 50;

    [UnmanagedFunctionPointer(CallingConvention.ThisCall)]
    private delegate byte RmiWalkIsInputEnabledDelegate(void* self);

    [UnmanagedFunctionPointer(CallingConvention.ThisCall)]
    private delegate void RmiWalkDelegate(
        void* self,
        float* sumLeft,
        float* sumForward,
        float* sumTurnLeft,
        byte* haveBackwardOrStrafe,
        byte* a6,
        byte bAdditiveUnk);

    private readonly IPluginLog _log;
    private readonly IObjectTable _objectTable;
    private readonly IGameConfig _gameConfig;

    private readonly RmiWalkIsInputEnabledDelegate? _isInputEnabled1;
    private readonly RmiWalkIsInputEnabledDelegate? _isInputEnabled2;
    private readonly Hook<RmiWalkDelegate>? _rmiWalkHook;

    private volatile bool _legacyMode;
    private volatile bool _hasDesiredMove;
    private int _userInputDetected;
    private volatile bool _lastUserInputDetected;
    private float _lastCameraDirH = float.NaN;
    private float _desiredHeadingRad;

    private bool _controllingWalking;
    private bool _savedIsWalking;
    private long _lastJumpMs;
    private long _lastSprintMs;

    public bool HooksActive => _rmiWalkHook != null && _isInputEnabled1 != null && _isInputEnabled2 != null;
    public bool LegacyMode => _legacyMode;
    public bool IsLegacyMoveMode => _legacyMode;
    public float LastCameraDirH => _lastCameraDirH;
    public bool LastUserInputDetected => _lastUserInputDetected;
    public string StatusNote { get; private set; } = "Initializing";

    public NativeMovementExecutor(
        IPluginLog log,
        ISigScanner sigScanner,
        IGameInteropProvider hookProvider,
        IObjectTable objectTable,
        IGameConfig gameConfig)
    {
        _log = log;
        _objectTable = objectTable;
        _gameConfig = gameConfig;

        _gameConfig.UiControlChanged += OnUiControlChanged;
        UpdateLegacyMode();

        try
        {
            nint rmiWalkAddr = sigScanner.ScanText(RmiWalkSignature);
            nint enabled1Addr = sigScanner.ScanText(RmiWalkIsInputEnabled1Signature);
            nint enabled2Addr = sigScanner.ScanText(RmiWalkIsInputEnabled2Signature);

            _isInputEnabled1 = Marshal.GetDelegateForFunctionPointer<RmiWalkIsInputEnabledDelegate>(enabled1Addr);
            _isInputEnabled2 = Marshal.GetDelegateForFunctionPointer<RmiWalkIsInputEnabledDelegate>(enabled2Addr);
            _rmiWalkHook = hookProvider.HookFromAddress<RmiWalkDelegate>(rmiWalkAddr, RmiWalkDetour);

            StatusNote = $"Hooks ready (RMIWalk=0x{rmiWalkAddr:X})";
            _log.Information($"[NativeMovementExecutor] {StatusNote}");
        }
        catch (Exception ex)
        {
            StatusNote = $"Movement hooks unavailable: {ex.Message}";
            _log.Warning(ex, "[NativeMovementExecutor] Failed to resolve movement signatures; auto-move disabled.");
        }
    }

    public static JumpState ReadNativeJumpState(bool fallbackIsJumping, float vy)
    {
        try
        {
            var nativeLp = Control.GetLocalPlayer();
            if (nativeLp != null)
            {
                // Verified against Character.IsJumping() at 0x1408DD670: Character + 0x200 + 0xC0
                int raw = *(int*)((byte*)nativeLp + 0x2C0);
                if (raw is 0 or 1 or 3 or 4 or 5)
                    return (JumpState)raw;
            }
        }
        catch
        {
            // ignored
        }

        return fallbackIsJumping
            ? (vy > 0.25f ? JumpState.Ascending : JumpState.Falling)
            : JumpState.Grounded;
    }

    public float ReadCurrentCameraDirH()
    {
        try
        {
            var camMgr = CameraManager.Instance();
            var cam = camMgr != null ? camMgr->GetActiveCamera() : null;
            if (cam != null)
            {
                _lastCameraDirH = cam->DirH;
                return cam->DirH;
            }
        }
        catch
        {
            // ignored
        }

        return float.IsNaN(_lastCameraDirH) ? 0f : _lastCameraDirH;
    }

    public void ReadSprintActionState(out bool canUseSprint, out float cooldownRemainingSec)
    {
        canUseSprint = false;
        cooldownRemainingSec = 0f;
        try
        {
            var am = ActionManager.Instance();
            if (am != null)
            {
                uint status = am->GetActionStatus(ActionType.GeneralAction, GeneralActionSprintId);
                canUseSprint = status == 0;
                if (!canUseSprint)
                {
                    int rg = am->GetRecastGroup((int)ActionType.GeneralAction, GeneralActionSprintId);
                    var detail = rg >= 0 ? am->GetRecastGroupDetail(rg) : null;
                    if (detail != null && detail->IsActive)
                    {
                        cooldownRemainingSec = MathF.Max(0.05f, detail->Total - detail->Elapsed);
                    }
                    else
                    {
                        float recastTotal = am->GetRecastTime(ActionType.GeneralAction, GeneralActionSprintId);
                        float recastElapsed = am->GetRecastTimeElapsed(ActionType.GeneralAction, GeneralActionSprintId);
                        if (recastTotal > 0.01f && recastElapsed >= 0f && recastElapsed < recastTotal)
                        {
                            cooldownRemainingSec = MathF.Max(0.05f, recastTotal - recastElapsed);
                        }
                        else
                        {
                            uint baseStatus = am->GetActionStatus(
                                ActionType.GeneralAction,
                                GeneralActionSprintId,
                                checkRecastActive: false,
                                checkCastingActive: false);
                            if (baseStatus == 0)
                                cooldownRemainingSec = MathF.Max(0.05f, am->AnimationLock);
                        }
                    }
                }
            }
        }
        catch
        {
            // ignored
        }
    }

    public bool ConsumeUserInputDetected() =>
        Interlocked.Exchange(ref _userInputDetected, 0) != 0;

    public void ApplyOutput(AutoPilotMode mode, AutoPilotOutput output, bool betweenAreas, bool occupiedInEvent)
    {
        if (!HooksActive || mode == AutoPilotMode.Off || betweenAreas || occupiedInEvent)
        {
            ReleaseControl();
            return;
        }

        if (_rmiWalkHook != null && !_rmiWalkHook.IsEnabled)
        {
            Volatile.Write(ref _userInputDetected, 0);
            _rmiWalkHook.Enable();
        }

        if (!output.WantsControl)
        {
            _hasDesiredMove = false;
            RestoreWalkingFlag();
            return;
        }

        try
        {
            var ctrl = Control.Instance();
            if (ctrl != null)
            {
                if (!_controllingWalking)
                {
                    _savedIsWalking = ctrl->IsWalking;
                    _controllingWalking = true;
                }
                ctrl->IsWalking = output.DesiredSpeed == SpeedMode.Walk;
            }
        }
        catch
        {
            // ignored
        }

        bool moveActive = output.DesiredSpeed != SpeedMode.Stand && output.DesiredDirXZ.LengthSquared() > 1e-4f;
        if (moveActive)
        {
            _desiredHeadingRad = MathF.Atan2(output.DesiredDirXZ.X, output.DesiredDirXZ.Y);
            _hasDesiredMove = true;
        }
        else
        {
            _hasDesiredMove = false;
        }

        long nowMs = Environment.TickCount64;
        if (output.TriggerSprint && nowMs - _lastSprintMs >= SprintRetryIntervalMs)
        {
            try
            {
                var am = ActionManager.Instance();
                if (am != null && am->GetActionStatus(ActionType.GeneralAction, GeneralActionSprintId) == 0)
                {
                    bool accepted = am->UseAction(ActionType.GeneralAction, GeneralActionSprintId);
                    _lastSprintMs = accepted ? nowMs : (nowMs - SprintRetryIntervalMs + SprintRejectedRetryMs);
                }
            }
            catch
            {
                // ignored
            }
        }

        if (output.TriggerJump && nowMs - _lastJumpMs >= 80)
        {
            try
            {
                var am = ActionManager.Instance();
                if (am != null)
                {
                    am->UseAction(ActionType.GeneralAction, GeneralActionJumpId);
                    _lastJumpMs = nowMs;
                }
            }
            catch
            {
                // ignored
            }
        }
    }

    public void ReleaseControl()
    {
        _hasDesiredMove = false;
        _lastUserInputDetected = false;
        Volatile.Write(ref _userInputDetected, 0);
        if (_rmiWalkHook != null && _rmiWalkHook.IsEnabled)
            _rmiWalkHook.Disable();
        RestoreWalkingFlag();
    }

    public void Dispose()
    {
        ReleaseControl();
        _gameConfig.UiControlChanged -= OnUiControlChanged;
        _rmiWalkHook?.Dispose();
    }

    private void RestoreWalkingFlag()
    {
        if (!_controllingWalking)
            return;

        try
        {
            var ctrl = Control.Instance();
            if (ctrl != null)
                ctrl->IsWalking = _savedIsWalking;
        }
        catch
        {
            // ignored
        }
        _controllingWalking = false;
    }

    private void RmiWalkDetour(
        void* self,
        float* sumLeft,
        float* sumForward,
        float* sumTurnLeft,
        byte* haveBackwardOrStrafe,
        byte* a6,
        byte bAdditiveUnk)
    {
        _rmiWalkHook!.Original(self, sumLeft, sumForward, sumTurnLeft, haveBackwardOrStrafe, a6, bAdditiveUnk);

        bool manual = *sumLeft != 0f || *sumForward != 0f || *sumTurnLeft != 0f;
        _lastUserInputDetected = manual;
        if (manual)
        {
            Volatile.Write(ref _userInputDetected, 1);
            return;
        }

        if (!_hasDesiredMove || bAdditiveUnk != 0)
            return;

        if (_isInputEnabled1!(self) == 0 || _isInputEnabled2!(self) == 0)
            return;

        try
        {
            var camMgr = CameraManager.Instance();
            var cam = camMgr != null ? camMgr->GetActiveCamera() : null;
            if (cam != null)
                _lastCameraDirH = cam->DirH;
            bool useLegacy = _legacyMode && cam != null && cam->ControlMode != CameraControlMode.FirstPerson;

            if (useLegacy)
            {
                float refDir = cam->DirH + MathF.PI;
                float delta = NormalizeAngleRad(_desiredHeadingRad - refDir);
                *sumLeft = MathF.Sin(delta);
                *sumForward = MathF.Cos(delta);
                *haveBackwardOrStrafe = 0;
            }
            else
            {
                var lp = _objectTable.LocalPlayer;
                if (lp == null)
                    return;

                LeapOfFaith.Core.Control.VelocityLagCompensator.ComputeStandardModeInputs(
                    _desiredHeadingRad,
                    lp.Rotation,
                    out float sl,
                    out float sf,
                    out float st,
                    out byte bs);
                *sumLeft = sl;
                *sumForward = sf;
                *sumTurnLeft = st;
                *haveBackwardOrStrafe = bs;
            }
        }
        catch
        {
            // ignored inside hook
        }
    }

    private void OnUiControlChanged(object? sender, ConfigChangeEvent evt) => UpdateLegacyMode();

    private void UpdateLegacyMode()
    {
        _legacyMode = _gameConfig.UiControl.TryGetUInt("MoveMode", out uint mode) && mode == 1;
    }

    private static float NormalizeAngleRad(float angle)
    {
        while (angle > MathF.PI)
            angle -= MathF.Tau;
        while (angle < -MathF.PI)
            angle += MathF.Tau;
        return angle;
    }
}
