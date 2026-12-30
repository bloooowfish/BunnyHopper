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
    private readonly SolverSplitTracker _splitTracker;
    private readonly GameHudLayoutTracker _hudLayout;
    private readonly WorldOverlayRenderer _overlayRenderer;
    private readonly MainWindow _mainWindow;
    private readonly HudWindow _hudWindow;
    private readonly HudTimingBarWindow _hudTimingWindow;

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

        _splitTracker = new SolverSplitTracker();
        _hudLayout = new GameHudLayoutTracker(GameGui);

        _overlayRenderer = new WorldOverlayRenderer(
            _config,
            GameGui,
            ClientState,
            ObjectTable,
            _liveCoordinator,
            _hudLayout);

        _mainWindow = new MainWindow(
            _config,
            ClientState,
            _packetCapture,
            _captureManager,
            _liveCoordinator,
            _splitTracker,
            () => PluginInterface.SavePluginConfig(_config));
        _mainWindow.IsOpen = _config.OpenWindowOnStartup;

        _hudWindow = new HudWindow(
            _config,
            ClientState,
            _liveCoordinator,
            _splitTracker,
            () => _mainWindow.IsOpen = true);

        _hudTimingWindow = new HudTimingBarWindow(
            _config,
            ClientState,
            _liveCoordinator,
            _splitTracker,
            _hudLayout);

        _windowSystem.AddWindow(_mainWindow);
        _windowSystem.AddWindow(_hudWindow);
        _windowSystem.AddWindow(_hudTimingWindow);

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
                    ChatGui.Print(Loc.Tf("chat.cap_started", _captureManager.ActiveSessionDir));
                else
                    ChatGui.Print(Loc.T("chat.cap_already"));
                break;
            case "stop":
                string saved = _captureManager.StopCapture();
                ChatGui.Print(string.IsNullOrEmpty(saved)
                    ? Loc.T("chat.cap_none")
                    : Loc.Tf("chat.cap_saved", saved));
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
                ChatGui.Print(Loc.T(_config.Show3DOverlay ? "chat.overlay_on" : "chat.overlay_off"));
                break;
            case "replan":
                _liveCoordinator.ForceReplan();
                ChatGui.Print(Loc.T("chat.replan"));
                break;
            case "reload":
                bool ok = _liveCoordinator.ReloadCache(_config.RuntimeCachePath);
                ChatGui.Print(ok
                    ? Loc.Tf("chat.reload", _liveCoordinator.CacheStatusMessage)
                    : Loc.T("chat.reload_failed"));
                break;
            case "step":
                if (!_liveCoordinator.MoveHooksActive)
                    ChatGui.Print(Loc.T("chat.hooks_unavail"));
                else
                {
                    _liveCoordinator.StartAutoStep();
                    ChatGui.Print(Loc.T("chat.step_started"));
                }
                break;
            case "auto":
                if (_liveCoordinator.AutoPilotMode != LeapOfFaith.Core.Runtime.AutoPilotMode.Off)
                {
                    _liveCoordinator.StopAutoMove("Command /bh auto toggle off");
                    ChatGui.Print(Loc.T("chat.auto_stopped"));
                }
                else if (!_liveCoordinator.MoveHooksActive)
                {
                    ChatGui.Print(Loc.T("chat.hooks_unavail"));
                }
                else
                {
                    _liveCoordinator.StartAutoContinuous();
                    ChatGui.Print(Loc.T("chat.auto_started"));
                }
                break;
            case "stop":
                _liveCoordinator.StopAutoMove("Command /bh stop");
                ChatGui.Print(Loc.T("chat.auto_stopped"));
                break;
            case "hud":
                _config.ShowCompactHud = !_config.ShowCompactHud;
                PluginInterface.SavePluginConfig(_config);
                ChatGui.Print(Loc.T(_config.ShowCompactHud ? "chat.hud_on" : "chat.hud_off"));
                break;
            default:
                ToggleWindow();
                break;
        }
    }
}
