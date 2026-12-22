using System;
using System.Threading;
using HarmonyLib;
using Shared.Config;
using Shared.Logging;
using Shared.Patches;
using Shared.Plugin;
using VRage.FileSystem;
using VRage.Game;
using VRage.Plugins;

// Define assembly version when compiled by Magnetar
#if !LOCAL_BUILD
using System.Reflection;

[assembly: AssemblyVersion("1.0.0.0")]
[assembly: AssemblyFileVersion("1.0.0.0")]

#endif

namespace AiFlightImprovements;

// ReSharper disable once UnusedType.Global
public class Plugin : IPlugin, ICommonPlugin
{
    public const string Name = "AiFlightImprovements";

    public static Plugin Instance { get; private set; }

    public long Tick { get; private set; }
    private static bool failed;

    public IPluginLogger Log => Logger;
    private static readonly IPluginLogger Logger = new PluginLogger(Name);

    public IPluginConfig Config => config;

    // Discovered by the Quasar agent: a public, non-indexed property whose
    // declared type derives from PluginSdk.Config.PluginConfig (se-dev-plugin-sdk
    // Discovery.md). The name "PluginConfig" wins priority when several qualify.
    public PluginConfig PluginConfig => config;

    private PluginConfig config;
    private Harmony m_harmony;

    [System.Runtime.CompilerServices.MethodImpl(
        System.Runtime.CompilerServices.MethodImplOptions.NoInlining
    )]
    public void Init(object gameInstance)
    {
#if DEBUG
        // Allow the debugger some time to connect once the plugin assembly is loaded
        Thread.Sleep(100);
#endif

        Instance = this;

        Log.Info("Loading");

        try
        {
            config = PluginConfig.Load(Logger);

            var gameVersion = MyFinalBuildConstants.APP_VERSION_STRING.ToString();
            Common.SetPlugin(this, gameVersion, MyFileSystem.UserDataPath);

            GameAccess.Validate(Logger, config.VerboseLogging);
            if (!GameAccess.FreezeGuardReady)
                Log.Warning(null, "FreezeGuard disabled: required private members missing (game version mismatch?)");
            if (!GameAccess.StallGuardReady)
                Log.Warning(null, "StallGuard disabled: required private members missing (game version mismatch?)");
            if (!GameAccess.SmoothThrustReady)
                Log.Warning(null, "SmoothFlight disabled: required private members missing (game version mismatch?)");

            m_harmony = new Harmony(Name);
            if (!PatchHelpers.HarmonyPatchAll(Logger, m_harmony))
            {
                failed = true;
                return;
            }

            Log.Info(
                "Features: Enabled={0}, SmoothFlight={1}, StallGuard={2}, StallGuardPlayActionsOnVanillaSkip={3}, DockingAssist={4}, FreezeGuard={5}, LoopStallWatchdog={6}, RecorderOrientationTracking={7}",
                config.Enabled, config.SmoothFlight, config.StallGuard,
                config.StallGuardPlayActionsOnVanillaSkip, config.DockingAssist, config.FreezeGuard,
                config.LoopStallWatchdog, config.RecorderOrientationTracking
            );
            Log.Debug("Successfully loaded");
        }
        catch (Exception ex)
        {
            Log.Critical(ex, "Failed to initialize");
            failed = true;
        }
    }

    public void Dispose()
    {
        try
        {
            // Undo this plugin's Harmony patches so a reload/unload leaves no dangling
            // prefixes on game methods. The id argument is required (review 2026-12-21,
            // hub PR #262): UnpatchAll() with a null harmonyID matches EVERY owner in
            // Harmony 2.x and would unpatch all plugins on the server, not only this
            // one's. Guarded because Dispose may run during teardown.
            m_harmony?.UnpatchAll(m_harmony.Id);
            m_harmony = null;
            // Stop the config save timer so an unloaded plugin never fires a stray
            // config write (Gemini audit 2026-12-22).
            config?.DisposeSaveTimer();
        }
        catch (Exception ex)
        {
            Log.Critical(ex, "Dispose failed");
        }

        Instance = null;
    }

    public void Update()
    {
        if (failed)
            return;

        try
        {
            CustomUpdate();
            Tick++;
        }
        catch (Exception e)
        {
            Log.Critical(e, "Update failed");
            failed = true;
        }
    }

    private void CustomUpdate()
    {
        config?.ReloadIfChanged(Logger);
        PatchHelpers.PatchUpdates();
    }
}
