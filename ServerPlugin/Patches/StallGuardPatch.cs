using System.Diagnostics.CodeAnalysis;
using System.Runtime.CompilerServices;
using HarmonyLib;
using Sandbox.Game.Entities;
using Sandbox.Game.EntityComponents;
using Sandbox.Game.Multiplayer;
using Sandbox.ModAPI.Ingame;
using Shared.Config;
using Shared.Logging;
using Shared.Tools;
using VRage.Utils;
using VRageMath;

namespace AiFlightImprovements.Patches;

// Waypoint stall watchdog for recorder-driven flight.
//
// Recorded waypoints all have ForceRotation=true, and in precision mode the autopilot
// requires the remaining angle to drop below 0.2 rad before it may thrust toward (or
// advance past) a waypoint — while simultaneously backing off toward the previous
// waypoint when misaligned. Near the destination (e.g. a connector docking point) this
// can deadlock: the drone hovers/oscillates a few meters from the connector forever,
// vanilla stuck-detection either never fires (because the drone keeps moving) or skips
// the waypoint silently without playing its action.
//
// This postfix tracks per-component progress toward the current waypoint and, when the
// drone has made no meaningful progress near it for the configured timeout, force-advances
// the waypoint WITH its action (connector Lock etc.), so the path completes and the
// recorder stops cleanly instead of hanging. Before abandoning it first clears docking
// mode (precision-retreat recovery). Disabled by default: force-advancing abandons the
// approach and fights terminal docking — prefer DockingAssist for connector approaches.
//
// Scope (deliberately narrow): only recorder-driven paths (WaypointsFromPathRecorder),
// never combat AI drones (AutomaticBehaviour == null), never WorkArea mode.
[SuppressMessage("ReSharper", "UnusedType.Global")]
[SuppressMessage("ReSharper", "UnusedMember.Local")]
[HarmonyPatch(typeof(MyAutopilotComponent))]
public static class StallGuardPatch
{
    private static IPluginConfig Config => Shared.Plugin.Common.Config;
    private static IPluginLogger Log => Shared.Plugin.Common.Logger;

    private sealed class State
    {
        public MyAutopilotWaypoint Waypoint;
        public int WaypointCount;
        public long WindowStartMs;
        public double StartDist;
        public double MinDist;
        public bool DockingCleared;
    }

    // Minimum distance improvement (current OR best-so-far) over a window that counts
    // as "closing". Below it the drone is treated as stalled (hover or settled
    // oscillation); above it even a slow precision approach keeps its window.
    private const double MinClosureM = 0.25;

    private static readonly ConditionalWeakTable<MyAutopilotComponent, State> States =
        new ConditionalWeakTable<MyAutopilotComponent, State>();

    [HarmonyPostfix]
    [HarmonyPatch("UpdateAutopilot")]
    [EnsureCode("fa447c92")]
    private static void UpdateAutopilotPostfix(MyAutopilotComponent __instance)
    {
        IPluginConfig config = Config;
        if (config == null || !config.Enabled || !config.StallGuard || !GameAccess.StallGuardReady)
            return;
        if (!Sync.IsServer)
            return;
        if (!__instance.WaypointsFromPathRecorder)
            return;
        if (__instance.AutomaticBehaviour != null)
            return;
        FlightMode mode = __instance.CurrentFlightMode;
        if (mode == FlightMode.WorkArea || mode == FlightMode.Circle || mode == FlightMode.Patrol)
            return;
        if (!(bool)__instance.AutoPilotEnabled)
            return;

        MyAutopilotWaypoint waypoint = __instance.CurrentWaypoint;
        if (waypoint == null)
            return;

        try
        {
            Vector3D target = waypoint.RelatedCoordsOriginal;
            double dist = Vector3D.Distance(target, __instance.ReferencePosition);
            long now = System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;
            int count = __instance.Waypoints.Count;

            if (!States.TryGetValue(__instance, out State state))
            {
                state = new State();
                States.Add(__instance, state);
                Reset(state, waypoint, count, dist, now);
                return;
            }

            if (state.Waypoint != waypoint || state.WaypointCount != count)
            {
                Reset(state, waypoint, count, dist, now);
                return;
            }

            // Real progress toward the waypoint: restart the observation window.
            if (dist < state.MinDist - 0.75)
            {
                state.MinDist = dist;
                state.StartDist = dist;
                state.WindowStartMs = now;
                return;
            }

            if (now - state.WindowStartMs < config.StallGuardTimeoutMs)
                return;

            // Far from the waypoint: legitimate long/slow transit, keep waiting.
            if (dist > config.StallGuardRadiusM)
            {
                state.WindowStartMs = now;
                return;
            }

            // Intervention criterion: neither the current distance nor the best distance
            // reached during the window improved by at least MinClosureM. A drone still
            // closing - even slowly, e.g. a careful precision approach - keeps its window;
            // hover and settled oscillation do not close.
            if (state.StartDist - state.MinDist > MinClosureM || state.StartDist - dist > MinClosureM)
            {
                state.WindowStartMs = now;
                return;
            }

            int index = __instance.Waypoints.IndexOf(waypoint);

            // Stale-waypoint guard (mirrors StuckSkipActionPatch.AdvanceWaypointPrefix): during a
            // path-switch transient CurrentWaypoint can still reference a waypoint already removed
            // from the list (IndexOf == -1). Force-advancing it — or clearing docking mode for it —
            // acts on the PREVIOUS path's state at the wrong moment. Observed on the testing server:
            // a force-advance on waypoint -1/3 (climbRatio 0.00) replayed a stale action mid-approach
            // and knocked the drone into the ground. Only act on waypoints still part of the active
            // path; otherwise back off and let the (new) path be re-tracked from a fresh window.
            if (index < 0)
            {
                Reset(state, waypoint, count, dist, now);
                return;
            }

            bool dockingMode = GameAccess.GetDockingModeEnabled(__instance);
            bool minHeightAlign = GameAccess.GetMinHeightAlignmentEnabled(__instance);
            float climbRatio = GameAccess.GetMinHeightClimbRatio(__instance);

            // Precision-mode retreat deadlock recovery: with docking mode ON and a
            // ForceRotation waypoint at index > 0, vanilla tightens the course-correction
            // gate to 0.2 rad AND thrusts back toward the previous waypoint while
            // misaligned, so the drone oscillates meters short of the connector forever
            // (stuck-detection never fires because it keeps moving). Clear docking mode
            // first - looser gate, no retreat branch - and give the approach a fresh
            // window; only force-advance if it stalls again.
            if (!state.DockingCleared && GameAccess.GetDockingModeEnabled(__instance))
            {
                state.DockingCleared = true;
                __instance.IsDockingModeEnabled = false;
                Log.Info(null, "StallGuard: cleared docking mode to break precision retreat (waypoint {0}/{1}, dist {2:F1} m, minHeightAlign={3}, climbRatio={4:F2}); force-advance only if still stalled.",
                    index, count, dist, minHeightAlign, climbRatio);
                Reset(state, waypoint, count, dist, now);
                return;
            }

            __instance.AdvanceWaypoint(reportRemoval: true, playAction: true);

            long stalledMs = now - state.WindowStartMs;
            Log.Info(null, "StallGuard: force-advanced waypoint {0}/{1} (dist {2:F1} m, no progress for {3:F1} s, dockingMode={4}, SmoothFlightCfg={5}, minHeightAlign={6}, climbRatio={7:F2}) — playing waypoint action.",
                index, count, dist, stalledMs / 1000.0, dockingMode, config.SmoothFlight, minHeightAlign, climbRatio);

            Reset(state, waypoint, count, dist, now);
        }
        catch (System.Exception ex)
        {
            Log.Error(ex, "StallGuard error");
        }
    }

    private static void Reset(State state, MyAutopilotWaypoint waypoint, int count, double dist, long now)
    {
        state.Waypoint = waypoint;
        state.WaypointCount = count;
        state.WindowStartMs = now;
        state.StartDist = dist;
        state.MinDist = dist;
        state.DockingCleared = false;
    }
}
