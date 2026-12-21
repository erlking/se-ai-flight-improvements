using System.Diagnostics.CodeAnalysis;
using HarmonyLib;
using Sandbox.Game.EntityComponents;
using Sandbox.Game.Multiplayer;
using Shared.Config;
using Shared.Logging;
using Shared.Tools;
using VRage.Utils;

namespace AiFlightImprovements.Patches;

// The vanilla delayed-waypoint-action execution in UpdateAfterSimulation10 has no
// exception handling: if the toolbar chain throws (e.g. ActionToolbar[0] on an empty
// toolbar), m_delayedAction is never cleared and UpdateAutopilot early-returns forever
// (its guard: m_terminalBlock == null || !IsWorking || !AutoPilotEnabled || m_delayedAction != null).
// This prefix clears a delayed action whose activation time has long passed without
// being executed, so flight resumes instead of freezing at the waypoint.
[SuppressMessage("ReSharper", "UnusedType.Global")]
[SuppressMessage("ReSharper", "UnusedMember.Local")]
[HarmonyPatch(typeof(MyAutopilotComponent))]
public static class FreezeGuardPatch
{
    private static IPluginConfig Config => Shared.Plugin.Common.Config;
    private static IPluginLogger Log => Shared.Plugin.Common.Logger;

    [HarmonyPrefix]
    [HarmonyPatch("UpdateAfterSimulation10")]
    [EnsureCode("b922003b")]
    private static void UpdateAfterSimulation10Prefix(MyAutopilotComponent __instance)
    {
        IPluginConfig config = Config;
        if (config == null || !config.Enabled)
            return;

        // Janitor hook: this 10 Hz tick keeps running while the AP is idle/disabled (the
        // premise FreezeGuard itself relies on), so it is the right place to release a
        // DockingAssist takeover the AP lifecycle can no longer see - a weld completed by
        // a recorded action, or an abandoned approach, would otherwise leave the damper
        // vref set until some later path happens to overwrite it.
        if (config.DockingAssist && Sync.IsServer)
        {
            // Owned-terminal hold driver: stopping the recorder playback empties the
            // waypoint list and vanilla then stops calling UpdateThrust on the AP
            // component, so the UpdateThrust-driven hold died with it (drone drifted
            // to a stop at the dock pose with residual aim flailing, 15:27-15:32).
            // This 10 Hz tick survives an empty path, so the assist keeps driving the
            // mate from here until weld or abort.
            try { DockingAssist.TryHoldOwned(__instance, config); }
            catch (System.Exception ex) { Log.Error(ex, "DockingAssist hold error"); }
            try { DockingAssist.Janitor(__instance); }
            catch (System.Exception ex) { Log.Error(ex, "DockingAssist janitor error"); }
        }

        // Loop stall watchdog: same 10 Hz tick, same server gate - a stranded, idle,
        // unmated grid near a connector gets its landing recorder replayed so an
        // unattended loop recovers instead of dying silently.
        if (config.LoopStallWatchdog && Sync.IsServer)
        {
            try { LoopStallWatchdog.Tick(__instance, config); }
            catch (System.Exception ex) { Log.Error(ex, "LoopStallWatchdog error"); }
        }

        if (!config.FreezeGuard || !GameAccess.FreezeGuardReady)
            return;

        try
        {
            object action = GameAccess.DelayedAction.GetValue(__instance);
            if (action == null)
                return;
            object activationRaw = GameAccess.DelayedActionActivationTime.GetValue(__instance);
            if (!(activationRaw is System.DateTime activation) || activation == default)
                return;
            if (System.DateTime.UtcNow <= activation.AddMilliseconds(config.FreezeGuardMarginMs))
                return;

            GameAccess.DelayedAction.SetValue(__instance, null);
            if (GameAccess.DelayedActionItems != null)
                GameAccess.DelayedActionItems.SetValue(__instance, null);

            long frozenMs = (long)(System.DateTime.UtcNow - activation).TotalMilliseconds;
            Log.Warning(null, "FreezeGuard: cleared stale delayed action (pending {0} ms past activation); autopilot unfrozen.", frozenMs);
        }
        catch (System.Exception ex)
        {
            Log.Error(ex, "FreezeGuard error");
        }
    }
}
