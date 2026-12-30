using System;
using System.Numerics;
using Dalamud.Bindings.ImGui;
using Dalamud.Plugin.Services;
using FFXIVClientStructs.FFXIV.Component.GUI;

namespace BunnyHopper.UI;

/// <summary>
/// Tracks FFXIV native HUD chrome (hotbars, minimap, duty list) at 3 Hz so overlays and HUD bars
/// stay clear of game UI without per-frame addon scanning.
/// </summary>
public sealed class GameHudLayoutTracker
{
    private const double PollIntervalSec = 0.33;

    private static readonly string[] HotbarAddonNames =
    [
        "_ActionBar",
        "_ActionBar01",
        "_ActionBar02",
        "_ActionBar03",
        "_ActionBarEx",
        "_ParameterWidget",
    ];

    private readonly IGameGui _gameGui;
    private double _lastPollTime = double.NegativeInfinity;
    private bool _hasHotbarTop;
    private float _hotbarTopY;

    public Vector4 MinimapRect { get; private set; }
    public Vector4 DutyListRect { get; private set; }

    public GameHudLayoutTracker(IGameGui gameGui)
    {
        _gameGui = gameGui;
    }

    public unsafe void Update(Vector2 vpPos, Vector2 vpSize)
    {
        double now = ImGui.GetTime();
        if (now - _lastPollTime < PollIntervalSec && _lastPollTime >= 0.0)
            return;

        _lastPollTime = now;

        float bottomMinY = float.PositiveInfinity;
        float bottomCutoffY = vpPos.Y + (vpSize.Y * 0.45f);
        for (int i = 0; i < HotbarAddonNames.Length; i++)
        {
            if (TryGetAddonRect(HotbarAddonNames[i], vpPos, vpSize, out var r) && r.Y >= bottomCutoffY)
            {
                if (r.Y < bottomMinY)
                    bottomMinY = r.Y;
            }
        }

        if (float.IsFinite(bottomMinY))
        {
            _hasHotbarTop = true;
            _hotbarTopY = bottomMinY;
        }
        else
        {
            _hasHotbarTop = false;
            _hotbarTopY = vpPos.Y + (vpSize.Y * 0.84f);
        }

        MinimapRect = TryGetAddonRect("_NaviMap", vpPos, vpSize, out var mini) ? mini : Vector4.Zero;
        DutyListRect = TryGetAddonRect("_ToDoList", vpPos, vpSize, out var duty) ? duty : Vector4.Zero;
    }

    public float GetHotbarTopY(Vector2 vpPos, Vector2 vpSize)
    {
        if (!_hasHotbarTop)
            return vpPos.Y + (vpSize.Y * 0.84f);

        return Math.Clamp(_hotbarTopY, vpPos.Y + (vpSize.Y * 0.45f), vpPos.Y + vpSize.Y);
    }

    public Vector4 GetSafeOverlayRect(Vector2 vpPos, Vector2 vpSize)
    {
        float marginX = MathF.Max(12f, vpSize.X * 0.01f);
        float marginTop = MathF.Max(12f, vpSize.Y * 0.015f);
        float minX = vpPos.X + marginX;
        float minY = vpPos.Y + marginTop;
        float maxX = vpPos.X + vpSize.X - marginX;
        float maxY = GetHotbarTopY(vpPos, vpSize) - marginTop;

        if (MinimapRect.Z > MinimapRect.X && MinimapRect.W > MinimapRect.Y)
        {
            // Reserve minimap column when it sits on the right side near the top.
            if (MinimapRect.X > vpPos.X + (vpSize.X * 0.65f) && MinimapRect.Y < vpPos.Y + (vpSize.Y * 0.35f))
                maxX = MathF.Min(maxX, MinimapRect.X - marginX);
        }

        if (DutyListRect.Z > DutyListRect.X && DutyListRect.W > DutyListRect.Y)
        {
            // Reserve duty list when it hugs the upper-right edge.
            if (DutyListRect.X > vpPos.X + (vpSize.X * 0.65f) && DutyListRect.Y < vpPos.Y + (vpSize.Y * 0.50f))
                maxX = MathF.Min(maxX, DutyListRect.X - marginX);
        }

        if (maxX <= minX)
            maxX = vpPos.X + vpSize.X - marginX;
        if (maxY <= minY)
            maxY = vpPos.Y + (vpSize.Y * 0.84f);

        return new Vector4(minX, minY, maxX, maxY);
    }

    public bool OverlapsNativeChrome(Vector4 rect)
    {
        if (RectsOverlap(rect, MinimapRect))
            return true;
        if (RectsOverlap(rect, DutyListRect))
            return true;
        if (_hasHotbarTop && rect.W > _hotbarTopY)
            return true;
        return false;
    }

    private static bool RectsOverlap(Vector4 a, Vector4 b)
    {
        if (a.Z <= a.X || a.W <= a.Y || b.Z <= b.X || b.W <= b.Y)
            return false;

        return a.X < b.Z && a.Z > b.X && a.Y < b.W && a.W > b.Y;
    }

    private unsafe bool TryGetAddonRect(string name, Vector2 vpPos, Vector2 vpSize, out Vector4 rect)
    {
        rect = Vector4.Zero;
        try
        {
            AtkUnitBase* unit = _gameGui.GetAddonByName<AtkUnitBase>(name);
            if (unit == null || !unit->IsVisible || unit->UldManager.LoadedState != AtkLoadState.Loaded)
                return false;

            float w = unit->GetScaledWidth(true);
            float h = unit->GetScaledHeight(true);
            if ((w <= 1f || h <= 1f) && unit->RootNode != null)
            {
                float scale = unit->Scale > 0.01f ? unit->Scale : 1f;
                w = unit->RootNode->Width * scale;
                h = unit->RootNode->Height * scale;
            }

            if (w < 8f || h < 8f || w > vpSize.X * 1.1f || h > vpSize.Y * 1.1f)
                return false;

            float minX = vpPos.X + unit->X;
            float minY = vpPos.Y + unit->Y;
            rect = new Vector4(minX, minY, minX + w, minY + h);
            return true;
        }
        catch
        {
            return false;
        }
    }
}
