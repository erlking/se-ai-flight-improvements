using System.Diagnostics.CodeAnalysis;
using HarmonyLib;
using Sandbox.Game.Entities;
using Sandbox.Game.EntityComponents;
using Sandbox.Game.Multiplayer;
using Shared.Config;
using Shared.Logging;
using Shared.Tools;
using VRage.Utils;
using VRageMath;

namespace AiFlightImprovements.Patches;

// Vanilla stuck-detection skip calls AdvanceWaypoint(reportRemoval: true, playAction: false)
// for grid autopilots, silently dropping the waypoint's recorded toolbar action (connector
// Lock, etc.). For recorder-driven paths this plugin restores the action so the recorded
// behavior still happens when a waypoint gets skipped.
//
// RC-entity autopilots are excluded: vanilla already passes playAction:true for them in
// the stuck-skip path, and OnRemoveWaypoints suppresses the action on purpose for them —
// flipping those would play actions when waypoints are removed/cancelled.
//
// Only connector-like grab targets are irrelevant here: ANY recorded action on a
// skipped waypoint is replayed (including block-settings toggles). If a recorder path
// carries non-grab actions, disable StallGuardPlayActionsOnVanillaSkip to keep skips
// side-effect free.
[SuppressMessage("ReSharper", "UnusedType.Global")]
[SuppressMessage("ReSharper", "UnusedMember.Local")]
[HarmonyPatch(typeof(MyAutopilotComponent))]
public static class StuckSkipActionPatch
{
    private static IPluginConfig Config => Shared.Plugin.Common.Config;
    private static IPluginLogger Log => Shared.Plugin.Common.Logger;

    // Vanilla's min-progress-rate stuck detector skips a waypoint when the drone crawls toward
    // it in precision (PRE) mode - even though it is essentially there and still closing. The
    // skip drops the waypoint's recorded action (the chain trigger). Within this radius AND
    // still closing, suppress the skip so the drone flies on to the waypoint and triggers the
    // action itself. 8.0 m covers the observed false positives (skip telemetry 2026-12-20:
    // dist 0.5-6.6 m, closing +0.3 m/s, PRE=True); the closing>0 gate keeps genuine stalls
    // (not closing in) from being suppressed.
    private const double CloseSuppressRadiusM = 8.0;

    [HarmonyPrefix]
    [HarmonyPatch("AdvanceWaypoint")]
    [EnsureCode("561f041b")]
    private static bool AdvanceWaypointPrefix(MyAutopilotComponent __instance, ref bool playAction)
    {
        IPluginConfig config = Config;
        if (config == null || !config.Enabled)
            return true;
        if (!Sync.IsServer)
            return true;

        // While the docking assist is actively engaging the final waypoint, suppress the
        // vanilla stuck-skip entirely: returning false from this prefix cancels the whole
        // AdvanceWaypoint call, so the waypoint is NOT changed out from under the assist
        // (a skip there disengages the takeover and aborts the approach). The age bound in
        // IsEngagedOnCurrentRecently keeps a stalled takeover from hanging the path forever.
        // Independent of StallGuardPlayActionsOnVanillaSkip — this is an assist behavior.
        if (!playAction
            && __instance.WaypointsFromPathRecorder
            && !(__instance.Entity is Sandbox.ModAPI.IMyRemoteControl)
            && config.DockingAssist
            && DockingAssist.IsEngagedOnCurrentRecently(__instance, 60000))
            return false;

        // False-positive stuck-skip suppression (2026-12-20): vanilla skips a waypoint when the
        // drone crawls toward it in PRE mode - even though it is essentially there and still
        // closing (telemetry: dist 0.5-1.9 m, closing +0.3 m/s, PRE=True). The skip drops the
        // waypoint's recorded action (the chain trigger), stranding the loop. Within
        // CloseSuppressRadiusM AND still closing, let the drone fly on to the waypoint instead -
        // it triggers the action itself on arrival. Genuine stalls (not closing / farther out)
        // still skip, and StallGuardPlayActionsOnVanillaSkip restores their action below.
        if (!playAction
            && __instance.WaypointsFromPathRecorder
            && !(__instance.Entity is Sandbox.ModAPI.IMyRemoteControl)
            && IsCloseAndClosing(__instance, out double suppressDist, out double suppressClosing)
            && suppressDist <= CloseSuppressRadiusM
            && suppressClosing > 0.0)
            return false;

        // Root-cause instrumentation (logging only, no behavior change): capture the grid's
        // state at every stuck-skip that is NOT suppressed by the docking assist, so far-out
        // skips can be classified as "slow but still closing on the waypoint" (a min-progress-
        // rate false positive worth suppressing) vs "genuinely stuck / moving away" (a skip the
        // drone actually needs). closing > 0 means the velocity vector points toward the
        // waypoint; spd ~ 0 with closing ~ 0 means parked/mated; closing < 0 means moving away.
        if (!playAction
            && __instance.WaypointsFromPathRecorder
            && !(__instance.Entity is Sandbox.ModAPI.IMyRemoteControl))
        {
            LogSkipTelemetry(__instance);
        }

        if (!config.StallGuardPlayActionsOnVanillaSkip)
            return true;
        if (playAction)
            return true;
        if (!__instance.WaypointsFromPathRecorder)
            return true;
        if (__instance.Entity is Sandbox.ModAPI.IMyRemoteControl)
            return true;

        MyAutopilotWaypoint waypoint = __instance.CurrentWaypoint;
        if (waypoint == null || waypoint.Actions == null)
            return true;

        // Stale-waypoint guard: during a path-switch transient (e.g. a recorder path starts
        // playing right after an undock) CurrentWaypoint can still reference a waypoint that
        // was already removed from the list — Waypoints.IndexOf returns -1. Restoring the
        // action of such a waypoint replays the PREVIOUS path's action at the wrong moment
        // (observed on the testing server: a connector Lock replayed ~12 s after undock,
        // which confused the automation chain and contributed to a mid-air flight excursion).
        // Only restore actions for waypoints that are still part of the active path.
        if (__instance.Waypoints == null || __instance.Waypoints.IndexOf(waypoint) < 0)
            return true;

        playAction = true;
        MyAutopilotWaypoint skipped = __instance.CurrentWaypoint;
        Log.Info(null, "StuckSkipAction: vanilla stuck-skip on waypoint {0}/{1}, restored its action (dist {2:F1} m).",
            __instance.Waypoints.IndexOf(skipped), __instance.Waypoints.Count,
            skipped != null ? Vector3D.Distance(skipped.RelatedCoordsOriginal, __instance.ReferencePosition) : -1.0);
        return true;
    }

    // Distance + closing-rate to the current waypoint, for the false-positive skip suppression.
    // Never throws (a fault here must not block the skip decision).
    private static bool IsCloseAndClosing(MyAutopilotComponent instance, out double dist, out double closing)
    {
        dist = double.MaxValue;
        closing = 0.0;
        try
        {
            MyAutopilotWaypoint wp = instance.CurrentWaypoint;
            if (wp == null)
                return false;
            Vector3D wpPos = wp.RelatedCoordsOriginal;
            Vector3D refPos = instance.ReferencePosition;
            dist = Vector3D.Distance(wpPos, refPos);
            var block = GameAccess.GetBlockRef(instance);
            var grid = block?.CubeGrid;
            object physics = grid != null ? GameAccess.GetPhysics(grid) : null;
            Vector3D vel = physics != null ? GameAccess.GetLinearVelocity(physics) : Vector3D.Zero;
            Vector3D toWp = wpPos - refPos;
            double toWpLen = toWp.Length();
            closing = toWpLen > 1.0E-06 ? Vector3D.Dot(vel, toWp) / toWpLen : 0.0;
            return true;
        }
        catch
        {
            return false;
        }
    }

    // Telemetry-only helper: logs the grid's velocity / closing-rate / distance at a stuck-skip.
    // Wrapped in try/catch and never alters control flow — a telemetry fault must not affect the
    // skip decision. Safe to remove once the root-cause fix lands.
    private static void LogSkipTelemetry(MyAutopilotComponent instance)
    {
        try
        {
            MyAutopilotWaypoint wp = instance.CurrentWaypoint;
            if (wp == null) return;

            Vector3D wpPos = wp.RelatedCoordsOriginal;
            Vector3D refPos = instance.ReferencePosition;
            double dist = Vector3D.Distance(wpPos, refPos);

            var block = GameAccess.GetBlockRef(instance);
            var grid = block?.CubeGrid;
            object physics = grid != null ? GameAccess.GetPhysics(grid) : null;
            Vector3D vel = physics != null ? GameAccess.GetLinearVelocity(physics) : Vector3D.Zero;
            double spd = vel.Length();

            Vector3D toWp = wpPos - refPos;
            double toWpLen = toWp.Length();
            double closing = toWpLen > 1.0E-06 ? Vector3D.Dot(vel, toWp) / toWpLen : 0.0;

            // Angle (deg) between the velocity vector and the direction to the waypoint:
            // 0 = heading straight at it, 180 = heading straight away. -1 = unknown (near-stopped).
            double ang = -1.0;
            if (toWpLen > 1.0E-06 && spd > 1.0E-03)
            {
                double cos = Vector3D.Dot(vel, toWp) / (spd * toWpLen);
                if (cos > 1.0) cos = 1.0; else if (cos < -1.0) cos = -1.0;
                ang = System.Math.Acos(cos) * (180.0 / System.Math.PI);
            }

            // PRE / docking-mode state at the skip instant - tests the "precision-mode retreat
            // while off-course" hypothesis for the diverging+crawling mountain-approach stalls.
            bool pre = GameAccess.GetDockingModeEnabled(instance);

            int idx = instance.Waypoints != null ? instance.Waypoints.IndexOf(wp) : -1;
            int count = instance.Waypoints != null ? instance.Waypoints.Count : -1;

            Log.Info(null, "StuckSkipTele: wp {0}/{1} dist={2:F1} spd={3:F2} closing={4:F2} ang={5:F0} PRE={6} dpos=({7:F0},{8:F0},{9:F0}) wpos=({10:F0},{11:F0},{12:F0})",
                idx, count, dist, spd, closing, ang, pre,
                refPos.X, refPos.Y, refPos.Z, wpPos.X, wpPos.Y, wpPos.Z);
        }
        catch
        {
            // Telemetry must never break the skip path.
        }
    }
}
