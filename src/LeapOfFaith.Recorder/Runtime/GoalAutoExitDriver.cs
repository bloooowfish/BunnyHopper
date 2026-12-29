using System;
using System.Numerics;
using Dalamud.Game.ClientState.Objects.Types;
using Dalamud.Plugin.Services;
using FFXIVClientStructs.FFXIV.Client.Game.Control;
using FFXIVClientStructs.FFXIV.Client.Game.Object;
using FFXIVClientStructs.FFXIV.Client.UI;
using FFXIVClientStructs.FFXIV.Component.GUI;
using LeapOfFaith.Core.Physics;
using LeapOfFaith.Core.Runtime;

namespace LeapOfFaith.Recorder.Runtime;

/// <summary>
/// Interacts with the Leap of Faith Goal EventObject (BaseId 2009601) and confirms the
/// SelectYesno exit dialog after AutoPilot completes a course run so MGP rewards are claimed
/// and the player exits the duty automatically.
/// </summary>
internal sealed unsafe class GoalAutoExitDriver
{
    private const float GoalSettleDelaySec = 0.45f;
    private const float InteractRangeXZ = 2.60f;
    private const float MaxGoalSearchDist = 6.00f;
    private const float InteractRetryCooldownSec = 0.70f;
    private const float YesNoVisibleDelaySec = 0.14f;
    private const float YesNoRetryCooldownSec = 0.65f;
    private const float YesNoWindowSec = 5.00f;
    private const float PostYesInteractSuppressWindowSec = 4.50f;
    private const float ResultVisibleDelaySec = 0.16f;
    private const float ResultRetryCooldownSec = 0.65f;
    private const float PostResultClickSuppressWindowSec = 4.50f;
    private const int MaxInteractAttempts = 6;

    private bool _armed;
    private bool _completed;
    private float _goalReachedTimeSec;
    private float _lastInteractAttemptSec = -100f;
    private bool _interactSent;
    private bool _yesConfirmed;
    private float _yesVisibleSinceSec = -1f;
    private float _lastYesClickSec = -100f;
    private bool _resultExitClicked;
    private float _resultVisibleSinceSec = -1f;
    private float _lastResultClickSec = -100f;
    private int _interactAttempts;

    public bool IsActive => _armed && !_completed;
    public string StatusText { get; private set; } = string.Empty;

    public void Reset()
    {
        _armed = false;
        _completed = false;
        _goalReachedTimeSec = 0f;
        _lastInteractAttemptSec = -100f;
        _interactSent = false;
        _yesConfirmed = false;
        _yesVisibleSinceSec = -1f;
        _lastYesClickSec = -100f;
        _resultExitClicked = false;
        _resultVisibleSinceSec = -1f;
        _lastResultClickSec = -100f;
        _interactAttempts = 0;
        StatusText = string.Empty;
    }

    public void Arm(float timeSec)
    {
        if (_armed || _completed)
            return;
        _armed = true;
        _completed = false;
        _goalReachedTimeSec = timeSec;
        _lastInteractAttemptSec = -100f;
        _interactSent = false;
        _yesConfirmed = false;
        _yesVisibleSinceSec = -1f;
        _lastYesClickSec = -100f;
        _resultExitClicked = false;
        _resultVisibleSinceSec = -1f;
        _lastResultClickSec = -100f;
        _interactAttempts = 0;
        StatusText = "Waiting to claim Goal...";
    }

    public void Tick(
        float timeSec,
        uint territoryId,
        in LiveCourseStateSnapshot courseSnap,
        IObjectTable objectTable,
        IGameGui gameGui,
        bool betweenAreas,
        bool occupiedInEvent,
        bool isJumping,
        NativeMovementExecutor movementExecutor)
    {
        if (!_armed || _completed || courseSnap.Phase != LiveCoursePhase.GoalReached)
            return;

        if (!LeapOfFaithProtocolConstants.IsLeapOfFaithTerritory(territoryId))
        {
            Reset();
            return;
        }

        if (betweenAreas)
        {
            _completed = true;
            movementExecutor.ReleaseControl();
            StatusText = "Exiting duty...";
            return;
        }

        if (movementExecutor.ConsumeUserInputDetected())
        {
            movementExecutor.ReleaseControl();
            Reset();
            return;
        }

        AtkUnitBase* resultUnit = gameGui.GetAddonByName<AtkUnitBase>(LeapOfFaithProtocolConstants.MountainClimbingResultAddonName);
        if (resultUnit != null &&
            resultUnit->IsVisible &&
            resultUnit->UldManager.LoadedState == AtkLoadState.Loaded)
        {
            movementExecutor.ReleaseControl();
            var node = resultUnit->GetNodeById(LeapOfFaithProtocolConstants.MountainClimbingResultExitNodeId);
            var compNode = node != null ? node->GetAsAtkComponentNode() : null;
            AtkComponentButton* exitButton = compNode != null &&
                                             compNode->Component != null &&
                                             compNode->Component->GetComponentType() == ComponentType.Button
                ? (AtkComponentButton*)compNode->Component
                : null;
            if (exitButton != null && exitButton->IsEnabled)
            {
                if (_resultVisibleSinceSec < 0f)
                    _resultVisibleSinceSec = timeSec;

                if (timeSec - _resultVisibleSinceSec >= ResultVisibleDelaySec &&
                    timeSec - _lastResultClickSec >= ResultRetryCooldownSec)
                {
                    if (TryClickButton(resultUnit, exitButton))
                    {
                        _resultExitClicked = true;
                        _lastResultClickSec = timeSec;
                        StatusText = "Clicking results exit...";
                    }
                }
            }
            else
            {
                _resultVisibleSinceSec = -1f;
            }

            return;
        }

        _resultVisibleSinceSec = -1f;

        if (_interactSent && timeSec - _lastInteractAttemptSec <= YesNoWindowSec)
        {
            var yesno = gameGui.GetAddonByName<AddonSelectYesno>("SelectYesno");
            if (yesno != null)
            {
                var unit = (AtkUnitBase*)yesno;
                bool visibleReady = unit->IsVisible &&
                                    unit->UldManager.LoadedState == AtkLoadState.Loaded &&
                                    yesno->YesButton != null &&
                                    yesno->YesButton->IsEnabled;
                if (visibleReady)
                {
                    movementExecutor.ReleaseControl();
                    if (_yesVisibleSinceSec < 0f)
                        _yesVisibleSinceSec = timeSec;

                    if (timeSec - _yesVisibleSinceSec >= YesNoVisibleDelaySec &&
                        timeSec - _lastYesClickSec >= YesNoRetryCooldownSec)
                    {
                        if (TryClickButton(unit, yesno->YesButton))
                        {
                            _yesConfirmed = true;
                            _lastYesClickSec = timeSec;
                            StatusText = "Confirmed duty exit";
                        }
                    }
                    return;
                }
            }

            _yesVisibleSinceSec = -1f;
        }

        if (LeapOfFaithProtocolConstants.ShouldHoldAfterGoalExitConfirm(_yesConfirmed, timeSec - _lastYesClickSec, PostYesInteractSuppressWindowSec))
        {
            movementExecutor.ReleaseControl();
            StatusText = "Confirmed duty exit";
            return;
        }

        if (LeapOfFaithProtocolConstants.ShouldHoldAfterResultExitClick(_resultExitClicked, timeSec - _lastResultClickSec, PostResultClickSuppressWindowSec))
        {
            movementExecutor.ReleaseControl();
            StatusText = "Exiting duty...";
            return;
        }

        if (timeSec - _goalReachedTimeSec < GoalSettleDelaySec || isJumping)
        {
            movementExecutor.ReleaseControl();
            return;
        }

        var lp = objectTable.LocalPlayer;
        if (lp == null)
        {
            movementExecutor.ReleaseControl();
            return;
        }

        IGameObject? bestGoal = null;
        float bestDistSq = MaxGoalSearchDist * MaxGoalSearchDist;
        foreach (var obj in objectTable.EventObjects)
        {
            if (obj == null ||
                obj.BaseId != LeapOfFaithProtocolConstants.GoalBaseId ||
                !LeapOfFaithProtocolConstants.IsValidGoalPosition(obj.Position) ||
                !obj.IsTargetable ||
                obj.Address == nint.Zero)
            {
                continue;
            }

            float dSq = Vector3.DistanceSquared(lp.Position, obj.Position);
            if (dSq <= bestDistSq)
            {
                bestDistSq = dSq;
                bestGoal = obj;
            }
        }

        if (bestGoal == null)
        {
            movementExecutor.ReleaseControl();
            return;
        }

        Vector2 toGoalXZ = new(bestGoal.Position.X - lp.Position.X, bestGoal.Position.Z - lp.Position.Z);
        float dGoalXZ = toGoalXZ.Length();
        if (dGoalXZ > InteractRangeXZ)
        {
            if (!occupiedInEvent)
            {
                var walkOut = new AutoPilotOutput(
                    WantsControl: true,
                    DesiredDirXZ: toGoalXZ / dGoalXZ,
                    DesiredSpeed: SpeedMode.Walk,
                    TriggerJump: false,
                    TriggerSprint: false,
                    RequestReplan: false,
                    SubState: AutoPilotSubState.GoalApproach,
                    ActiveSegmentIndex: courseSnap.CurrentSegmentIndex,
                    ActiveWaypointIndex: courseSnap.CurrentWaypointIndex,
                    LastLandingErrorXZ: 0f,
                    LastLandingErrorY: 0f,
                    StatusText: "Moving closer to Goal...");
                movementExecutor.ApplyOutput(AutoPilotMode.Continuous, walkOut, betweenAreas, occupiedInEvent);
                StatusText = "Moving closer to Goal...";
            }
            return;
        }

        movementExecutor.ReleaseControl();
        if (!occupiedInEvent &&
            timeSec - _lastInteractAttemptSec >= InteractRetryCooldownSec &&
            _interactAttempts < MaxInteractAttempts)
        {
            var ts = TargetSystem.Instance();
            if (ts != null)
            {
                ts->InteractWithObject((GameObject*)bestGoal.Address, false);
                _interactSent = true;
                _lastInteractAttemptSec = timeSec;
                _interactAttempts++;
                StatusText = "Claiming Goal & exiting...";
            }
        }
    }

    private static bool TryClickButton(AtkUnitBase* unit, AtkComponentButton* button)
    {
        if (unit == null || button == null || button->OwnerNode == null)
            return false;

        var evt = button->OwnerNode->AtkEventManager.Event;
        for (int i = 0; evt != null && i < 64; i++, evt = evt->NextEvent)
        {
            if (evt->State.EventType != AtkEventType.ButtonClick ||
                evt->Listener != (AtkEventListener*)unit)
            {
                continue;
            }

            var copy = *evt;
            copy.NextEvent = null;
            copy.State.ReturnFlags = 0;
            copy.State.StateFlags = 0;
            AtkEventData data = default;
            evt->Listener->ReceiveEvent(AtkEventType.ButtonClick, unchecked((int)evt->Param), &copy, &data);
            return true;
        }

        var val = new AtkValue { Type = AtkValueType.Int, Int = 0 };
        unit->FireCallback(1, &val, true);
        return true;
    }
}
