using System;
using Dalamud.Game.Command;
using Dalamud.Interface.Windowing;
using Dalamud.IoC;
using Dalamud.Plugin;
using Dalamud.Plugin.Services;
using BunnyHopper.Capture;
using BunnyHopper.Runtime;
using BunnyHopper.UI;
using BunnyHopper.UI.Theme;

namespace BunnyHopper;

public sealed class Plugin : IDalamudPlugin
{
    private const string CommandName = "/bhcap";
    private const string GuideCommandName = "/bh";

    internal static string PluginVersion { get; } =
        typeof(Plugin).Assembly.GetName().Version?.ToString() ?? "0.2.0.0";

    [PluginService] internal static IDalamudPluginInterface PluginInterface { get; private set; } = null!;
    [PluginService] internal static ICommandManager CommandManager { get; private set; } = null!;
    [PluginService] internal static IChatGui ChatGui { get; private set; } = null!;
    [PluginService] internal static IPluginLog Log { get; private set; } = null!;
    [PluginService] internal static IFramework Framework { get; private set; } = null!;
    [PluginService] internal static IClientState ClientState { get; private set; } = null!;
    [PluginService] internal static IObjectTable ObjectTable { get; private set; } = null!;
    [PluginService] internal static ICondition Condition { get; private set; } = null!;
    [PluginService] internal static IGameInteropProvider GameInteropProvider { get; private set; } = null!;
    [PluginService] internal static ISigScanner SigScanner { get; private set; } = null!;
    [PluginService] internal static IGameGui GameGui { get; private set; } = null!;
    [PluginService] internal static IGameConfig GameConfig { get; private set; } = null!;
    [PluginService] internal static IDataManager DataManager { get; private set; } = null!;

    private readonly Configuration _config;
    private readonly WindowSystem _windowSystem = new("BunnyHopper");
    private readonly ZonePacketCapture _packetCapture;
    private readonly TelemetryCaptureManager _captureManager;
    private readonly LivePrototypeCoordinator _liveCoordinator;
    private readonly WorldOverlayRenderer _overlayRenderer;
    private readonly MainWindow _mainWindow;
    private readonly HudWindow _hudWindow;

    public Plugin()
    {
        _config = PluginInterface.GetPluginConfig() as Configuration ?? new Configuration();
        if (string.IsNullOrWhiteSpace(_config.OutputDirectory))
            _config.OutputDirectory = System.IO.Path.Combine(PluginInterface.GetPluginConfigDirectory(), "captures");
        Loc.Apply(_config.Language);
        LofFonts.Initialize(PluginInterface.UiBuilder);

        _packetCapture = new ZonePacketCapture(Log, SigScanner, GameInteropProvider);
        _captureManager = new TelemetryCaptureManager(
            Log,
            Framework,
            ClientState,
            ObjectTable,
            Condition,
            _config,
            _packetCapture);

        _liveCoordinator = new LivePrototypeCoordinator(
            Log,
            Framework,
            ClientState,
            ObjectTable,
            Condition,
            SigScanner,
            GameInteropProvider,
            GameConfig,
            GameGui,
            DataManager,
            _config,
            _packetCapture,
            _captureManager);

        _overlayRenderer = new WorldOverlayRenderer(
            _config,
            GameGui,
            ClientState,
            ObjectTable,
            _liveCoordinator);

        _mainWindow = new MainWindow(
            _config,
            ClientState,
            _packetCapture,
            _captureManager,
            _liveCoordinator,
            () => PluginInterface.SavePluginConfig(_config));
        _mainWindow.IsOpen = _config.OpenWindowOnStartup;

        _hudWindow = new HudWindow(_config, ClientState, _liveCoordinator, () => _mainWindow.IsOpen = true);

        _windowSystem.AddWindow(_mainWindow);
        _windowSystem.AddWindow(_hudWindow);

        PluginInterface.UiBuilder.Draw += OnDraw;
        PluginInterface.UiBuilder.OpenMainUi += ToggleWindow;
        PluginInterface.UiBuilder.OpenConfigUi += ToggleWindow;

        CommandManager.AddHandler(CommandName, new CommandInfo(OnCommand)
        {
            HelpMessage = "Toggle BunnyHopper window, or use '/bhcap start' / '/bhcap stop'."
        });

        CommandManager.AddHandler(GuideCommandName, new CommandInfo(OnGuideCommand)
        {
            HelpMessage = "Toggle BunnyHopper live guide UI, or use '/bh overlay|hud|replan|reload|step|auto|stop'."
        });

        Log.Information(
            $"[BunnyHopper] Loaded v{PluginVersion}. ZoneRx={_packetCapture.ZoneRxActive}, ZoneTx={_packetCapture.ZoneTxActive}, Unscrambler={_packetCapture.UnscramblerActive}, CacheLoaded={_liveCoordinator.CacheLoaded}, Territory={ClientState.TerritoryType}");

        if (_config.AutoCaptureLeapOfFaith && TelemetryCaptureManager.IsLeapOfFaithTerritory(ClientState.TerritoryType))
            _captureManager.StartCapture($"Immediate start on plugin load in T{ClientState.TerritoryType}");
    }

    public void Dispose()
    {
        CommandManager.RemoveHandler(GuideCommandName);
        CommandManager.RemoveHandler(CommandName);
        PluginInterface.UiBuilder.Draw -= OnDraw;
        PluginInterface.UiBuilder.OpenMainUi -= ToggleWindow;
        PluginInterface.UiBuilder.OpenConfigUi -= ToggleWindow;
        _windowSystem.RemoveAllWindows();

        _liveCoordinator.Dispose();
        _captureManager.Dispose();
        _packetCapture.Dispose();
        LofFonts.Dispose();
    }

    private void OnDraw()
    {
        _overlayRenderer.Draw();
        _windowSystem.Draw();
    }

    private void ToggleWindow() => _mainWindow.IsOpen = !_mainWindow.IsOpen;

    private void OnCommand(string command, string args)
    {
        string sub = args.Trim().ToLowerInvariant();
        switch (sub)
        {
            case "start":
                if (_captureManager.StartCapture($"Command '/bhcap start' in T{ClientState.TerritoryType}"))
                    ChatGui.Print($"[BunnyHopper] Capture started: {_captureManager.ActiveSessionDir}");
                else
                    ChatGui.Print("[BunnyHopper] Already capturing.");
                break;
            case "stop":
                string saved = _captureManager.StopCapture();
                ChatGui.Print(string.IsNullOrEmpty(saved)
                    ? "[BunnyHopper] No active capture."
                    : $"[BunnyHopper] Saved capture -> {saved}");
                break;
            case "open":
                _mainWindow.IsOpen = true;
                break;
            default:
                ToggleWindow();
                break;
        }
    }

    private void OnGuideCommand(string command, string args)
    {
        string sub = args.Trim().ToLowerInvariant();
        switch (sub)
        {
            case "overlay":
                _config.Show3DOverlay = !_config.Show3DOverlay;
                PluginInterface.SavePluginConfig(_config);
                ChatGui.Print($"[BunnyHopper] 3D overlay: {(_config.Show3DOverlay ? "ON" : "OFF")}");
                break;
            case "replan":
                _liveCoordinator.ForceReplan();
                ChatGui.Print("[BunnyHopper] Forced route replan.");
                break;
            case "reload":
                bool ok = _liveCoordinator.ReloadCache(_config.RuntimeCachePath);
                ChatGui.Print($"[BunnyHopper] Cache reload: {(ok ? _liveCoordinator.CacheStatusMessage : "FAILED")}");
                break;
            case "step":
                if (!_liveCoordinator.MoveHooksActive)
                    ChatGui.Print("[BunnyHopper] Movement hooks unavailable.");
                else
                {
                    _liveCoordinator.StartAutoStep();
                    ChatGui.Print("[BunnyHopper] Auto-step started (single maneuver).");
                }
                break;
            case "auto":
                if (_liveCoordinator.AutoPilotMode != LeapOfFaith.Core.Runtime.AutoPilotMode.Off)
                {
                    _liveCoordinator.StopAutoMove("Command /bh auto toggle off");
                    ChatGui.Print("[BunnyHopper] Auto-run stopped.");
                }
                else if (!_liveCoordinator.MoveHooksActive)
                {
                    ChatGui.Print("[BunnyHopper] Movement hooks unavailable.");
                }
                else
                {
                    _liveCoordinator.StartAutoContinuous();
                    ChatGui.Print("[BunnyHopper] Auto-run started.");
                }
                break;
            case "stop":
                _liveCoordinator.StopAutoMove("Command /bh stop");
                ChatGui.Print("[BunnyHopper] Auto-move stopped.");
                break;
            case "hud":
                _config.ShowCompactHud = !_config.ShowCompactHud;
                PluginInterface.SavePluginConfig(_config);
                ChatGui.Print($"[BunnyHopper] Compact HUD: {(_config.ShowCompactHud ? "ON" : "OFF")}");
                break;
            default:
                ToggleWindow();
                break;
        }
    }
}
