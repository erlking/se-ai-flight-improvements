using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using HarmonyLib;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Cube;
using Sandbox.Game.Entities.Planet;
using Sandbox.Game.EntityComponents;
using Sandbox.Game.GameSystems;
using Sandbox.Game.Multiplayer;
using Sandbox.ModAPI.Ingame;
using Shared.Config;
using Shared.Logging;
using Shared.Tools;
using VRage.Utils;
using VRageMath;

namespace AiFlightImprovements.Patches;

// Vanilla UpdateThrust is bang-bang: full thrust when "time to target > time to stop"
// and speed is below the limit, otherwise zero thrust. Near the speed limit (or near
// successive waypoints) this produces permanent accelerate/decelerate oscillation.
//
// This prefix replaces it (when enabled and applicable) with a proportional velocity
// controller driven through the game's DAMPENER channel (AutoPilotDampeningReferenceVelocity),
// NOT the sign-only AutoPilotControlThrust:
//   - cruise at the speed limit in open space, following a comfortable braking curve
//     (v = sqrt(2*a*d)) into EVERY waypoint (gentler decel on intermediate ones, the
//     final-waypoint brake decel on the last) plus an alignment gate, so waypoints are
//     passed as turns instead of orbits at cruise speed,
//   - cancel lateral velocity (drift damping — the dampener drives v toward v_ref),
//   - gravity compensation comes free from the dampener (F = -2m(v-v_ref) - m*g), so no
//     separate feed-forward is needed and hovering settles instead of bobbing.
//
// Why not AutoPilotControlThrust: ComputeAiThrust consumes it SIGN-ONLY (the commanded
// magnitude cancels — any non-zero per-axis sign delivers the full available thrust), so a
// proportional value written there degenerates to bang-bang and chops the fore/aft thrusters
// at the speed limit. The dampener channel is a true proportional velocity controller and is
// the same proven path DockingAssist uses.
//
// Vanilla behavior is kept when collision avoidance modified the path (the plugin also
// releases its damper vref at that handoff, so CA's brake/redirect actually actuates —
// a stale cruise vref would otherwise cancel CA's emergency-brake semantics), a combat AI
// is active (AutomaticBehaviour, the grid's combat-AI state, or a custom movement
// function), or the drone is in WorkArea mode. Precision (docking) mode is NOT
// skipped: vanilla docking braking is coast-only
// (it cuts thrust near the target but never counter-thrusts), which slams the drone into
// the target once stalls are resolved; the proportional controller below brakes softly
// instead. Any internal error falls back to vanilla.
[SuppressMessage("ReSharper", "UnusedType.Global")]
[SuppressMessage("ReSharper", "UnusedMember.Local")]
[HarmonyPatch(typeof(MyAutopilotComponent))]
public static class SmoothThrustPatch
{
    private static long m_lastErrorLogMs = long.MinValue / 2;

    // Write log of the dampener reference velocity this plugin last commanded per autopilot,
    // so a stale vref can be released (ownership-scoped) when flight ends or the feature is
    // turned off. Without this the dampener keeps crawling the grid toward the last reference
    // after the path finished (observed: drone creeping away from the connector post-landing).
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<MyAutopilotComponent, DriveState> s_drives =
        new System.Runtime.CompilerServices.ConditionalWeakTable<MyAutopilotComponent, DriveState>();

    // Skip-reason diagnostics: which early-return gate swallowed a tick (rate-limited
    // per drone). The recurring "smoothing silent on bad legs" reports kept bouncing
    // between gate theories; this names the gate in the log instead of guessing.
    private sealed class SkipLogEntry
    {
        public long Ms;
    }

    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<MyAutopilotComponent, SkipLogEntry> s_skipLogMs =
        new System.Runtime.CompilerServices.ConditionalWeakTable<MyAutopilotComponent, SkipLogEntry>();

    // LookAtPosition ownership (review 2026-12-21, hub PR #262): combat AI aims through
    // the same public channel (MyAiBlockSystem.SetLookAtPosition) and PB scripts set it
    // via IMyFlightMovementBlock.LookAtPosition; the old every-tick LookAtPosition=null
    // wipe destroyed both. Track the value THIS plugin wrote and only clear it while it
    // is still there - same ownership scoping as the dampener vref in s_drives.
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<MyAutopilotComponent, LookAtWrite> s_lookAtWrites =
        new System.Runtime.CompilerServices.ConditionalWeakTable<MyAutopilotComponent, LookAtWrite>();

    private sealed class LookAtWrite
    {
        public Vector3D? Value;
    }

    private static void LogSkip(MyAutopilotComponent instance, string reason)
    {
        if (Config == null || !Config.VerboseLogging) return;
        long now = System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;
        if (!s_skipLogMs.TryGetValue(instance, out SkipLogEntry entry))
        {
            entry = new SkipLogEntry();
            s_skipLogMs.Add(instance, entry);
        }
        if (now - entry.Ms < 10000) return;
        entry.Ms = now;
        Log.Info("SmoothThrust: smoothing skipped this tick ({0})", reason);
    }

    // Combat-AI detection (review 2026-12-21, hub PR #262; refined 2026-12-22).
    // Yield SmoothFlight only when the grid's combat AI is genuinely taking the
    // autopilot over, distinguished by block role:
    //  - OFFENSIVE combat block + AI Behavior ON: it exists to seek and engage, so it
    //    owns the autopilot as soon as it is activated -> skip immediately.
    //  - DEFENSIVE combat block + AI Behavior ON: cargo drones keep one for flee /
    //    request-assistance, so it must coexist with mission flight and take over only
    //    when it actually locks a target or evades. That is exactly what
    //    MyAiBlockSystem.CombatStateActive tracks - the combat components call
    //    SetCombatState(true) on target lock / flee waypoints (SearchEnemyComponent
    //    .OnTargetChanged, GenerateNextFleeAwayWaypoints) and SetCombatState(false)
    //    once the enemy is gone -> skip only while that latch is set.
    // A combat block that is merely powered with AI Behavior OFF is never the active
    // component (GetActiveAiComponent(Combat) returns null), so it no longer suppresses
    // smoothing on its own. Null-safe: no grid / grid systems / AI block system -> false.
    internal static bool IsGridCombatActive(MyAutopilotComponent instance)
    {
        try
        {
            MyCubeGrid grid = GameAccess.GetBlockRef(instance)?.CubeGrid;
            var aiBlockSystem = grid?.GridSystems?.AiBlockSystem;
            if (aiBlockSystem == null)
                return false;
            // Only an activated (AI Behavior ON) Combat component can drive; null when no
            // combat block is activated. Cast to the concrete component to reach .Entity.
            var combat = aiBlockSystem.GetActiveAiComponent(VRage.Game.ModAPI.MyAiBlockType.Combat) as MyAiBlockComponent;
            if (combat?.Entity == null)
                return false;
            if (combat.Entity is IMyOffensiveCombatBlock)
                return true;   // offensive + AI Behavior ON -> owns the autopilot
            return aiBlockSystem.CombatStateActive;   // defensive -> only while locking/fleeing
        }
        catch
        {
            // Fail CLOSED: if the combat state cannot be read, stand smoothing down
            // rather than risk flying through a combat AI we could not verify
            // (respect-combat-AI guideline, hub PR #262). Smoothing resumes on the
            // next tick once the read succeeds, so a transient read error costs at
            // most one vanilla tick instead of overriding combat AI.
            return true;
        }
    }

    private sealed class DriveState
    {
        public Vector3D Vref;
        // Low-passed unit direction toward the current waypoint (flip-flop damper).
        public Vector3D DirSmooth;
        public long Ms;
        public long LastLookaheadLogMs;
        public long SatSinceMs;
        public long SatLogMs;
        public long LastCmdLogMs;
    }

    private static IPluginConfig Config => Shared.Plugin.Common.Config;
    private static IPluginLogger Log => Shared.Plugin.Common.Logger;

    [HarmonyPrefix]
    [HarmonyPatch("UpdateThrust")]
    [EnsureCode("dbd850f9")]
    private static bool UpdateThrustPrefix(
        MyAutopilotComponent __instance,
        Vector3D delta,
        double maxSpeed,
        double stoppingTimeMultiplier,
        bool isCollisionAvoidance)
    {
        IPluginConfig config = Config;
        if (config == null || !config.Enabled)
            return true;
        if (!Sync.IsServer)
            return true;
        // Private AP references do not survive a world load; repair before vanilla uses them.
        if (GameAccess.RepairAutoPilotRefs(__instance, out string apRefNote))
            Log.Info(null, "GameAccess: repaired auto-pilot references after world load (" + apRefNote + ").");
        // Docking assist takes priority over smoothing and is independent of it (it must
        // work even when SmoothFlight is disabled). When it takes over it has already set
        // the dampener reference velocity, so skip vanilla UpdateThrust.
        if (config.DockingAssist)
        {
            if (DockingAssist.TryDock(__instance, config))
                return false;
        }
        else
        {
            // Feature disabled (possibly mid-approach): release only a takeover THIS
            // plugin owns (engaged or driven moments ago) — never a vref set by someone
            // else (e.g. character-riding dampening references) on a grid we never took
            // over. Ownership-scoped so external vref users are never stomped.
            DockingAssist.ReleaseIfOwned(__instance);
        }
        // Docking-mode bypass: PRE/docking mode on -> stand down and hand the leg to
        // vanilla bang-bang + PRE + DockingAssist + guards (the validated docking stack).
        // SmoothFlight stays for traversal (PRE off): traversal legs are where proportional
        // control shines at speed, while every SmoothFlight stall observed 2026-12-18
        // (align-gate deadlock, flip-flop livelock, PRE-retreat slip=124 deg) happened
        // with PRE on. ReleaseStaleDriveVref clears the plugin-owned vref on the PRE-on
        // edge so vanilla never fights a stale dampener reference.
        if (!config.SmoothFlight || !GameAccess.SmoothThrustReady
            || (config.SmoothFlightBypassInDockingMode && GameAccess.GetDockingModeEnabled(__instance)))
        {
            ReleaseStaleDriveVref(__instance);
            return true;
        }
        // The old blanket handoff ("CA modified the path -> release vref, return") is
        // gone: it disabled the braking curve, stop margin, recede brake and endgame
        // hold on exactly the collision-avoidance-on legs that need them (observed:
        // slow climbs away from tracked waypoints and 40 m/s handoff passages on every
        // CA-on leg, e.g. recorder legs whose wp action turns CA on). The failure it
        // guarded against - a frozen cruise vref cancelling CA's emergency brake -
        // cannot occur here: the vref is recomputed every tick from the CA-modified
        // delta and the (CA-reduced) maxSpeed via min(maxSpeed, curve), so the command
        // decelerates smoothly toward CA's limit instead of holding the old speed.
        if (GameAccess.CustomMovementFunction.GetValue(__instance) != null)
        {
            LogSkip(__instance, "custom movement function");
            ReleaseStaleDriveVref(__instance);
            return true;
        }
        if (__instance.CurrentFlightMode == FlightMode.WorkArea)
        {
            LogSkip(__instance, "work area mode");
            ReleaseStaleDriveVref(__instance);
            return true;
        }
        if (__instance.AutomaticBehaviour != null)
        {
            LogSkip(__instance, "automatic behaviour active");
            ReleaseStaleDriveVref(__instance);
            return true;
        }
        // Combat gate, part 2 (review 2026-12-21, hub PR #262; refined 2026-12-22):
        // AutomaticBehaviour is hard-coded null on AI flight blocks (MyFlightMovementBlock,
        // DS 1.211.19), so AI combat drones slipped through - Offensive Hit-and-Run /
        // Circle-Orbit fly FlightMode.OneWay with no custom movement function and their
        // thrust goes through this controller. IsGridCombatActive catches them: an
        // offensive combat block with AI Behavior ON, or a defensive one while it is
        // actually locking/fleeing (MyAiBlockSystem.CombatStateActive). A defensive block
        // merely powered with AI Behavior OFF (cargo-drone flee/assist) no longer skips.
        if (IsGridCombatActive(__instance))
        {
            LogSkip(__instance, "combat AI task active");
            // Release the cruise vref before handing the dampener channel to the combat
            // AI (Gemini audit 2026-12-22): a stale cruise reference otherwise keeps
            // drifting the grid toward the old waypoint while combat flies.
            ReleaseStaleDriveVref(__instance);
            return true;
        }

        MyEntityThrustComponent thrust = __instance.ThrustComp;
        if (thrust == null || !thrust.Enabled)
        {
            LogSkip(__instance, "thrust component disabled");
            return true;
        }

        MyAutopilotWaypoint waypoint = __instance.CurrentWaypoint;
        if (waypoint == null)
        {
            // Playback ended / waypoints cleared: release a vref this plugin commanded moments
            // ago so the dampener does not keep drifting the grid toward a stale reference.
            // (The endgame brake hold that used to live here was removed: its remembered
            // waypoint belonged to the PREVIOUS leg, so between legs it braked the ship down
            // onto the old weld point - a commanded ground touch observed at agl 2 right
            // after departure. The transit curve, stop margin, recede brake and the
            // speed-aware assist engage cover the terminal without remembering stale points.)
            LogSkip(__instance, "no current waypoint");
            ReleaseStaleDriveVref(__instance);
            return true;
        }

        try
        {
            MyTerminalBlock block = GameAccess.GetBlockRef(__instance);
            MyCubeGrid grid = block?.CubeGrid;
            // SmoothFlightPlayerOnly: keep vanilla flight for grids not owned by a known human
            // player (NPC / mod / faction ships). Ownership resolves via the player identity
            // registry; an owner that does not resolve is treated as not-a-player.
            if (config.SmoothFlightPlayerOnly && !IsGridPlayerOwned(grid))
            {
                LogSkip(__instance, "grid not player owned");
                return true;
            }
            object physics = GameAccess.GetPhysics(grid);
            if (physics == null)
            {
                LogSkip(__instance, "no physics");
                return true;
            }

            double mass = GameAccess.GetMass(physics);
            if (mass <= 0.0)
                return true;

            Vector3D gridVelocity = GameAccess.GetLinearVelocity(physics);
            Vector3D targetVelocity = Vector3D.Zero;
            if (waypoint.RelatedEntity is MyCubeBlock targetBlock)
            {
                object targetPhysics = GameAccess.GetPhysics(targetBlock.CubeGrid);
                if (targetPhysics != null)
                    targetVelocity = GameAccess.GetLinearVelocity(targetPhysics);
            }
            Vector3D relativeVelocity = gridVelocity - targetVelocity;

            double dist = delta.Length();
            if (double.IsNaN(dist) || double.IsInfinity(dist))
                return true;

            // Desired speed along the target direction. Brake on the final waypoint of
            // any non-circling path (Circle/Patrol never end); vanilla docking braking is
            // coast-only, so the curve is what makes landings soft.
            //
            // The approach curve applies to EVERY waypoint, not just the final one: crossing
            // an intermediate waypoint at cruise speed makes the turn radius (v^2/a_lat)
            // exceed the miss distance, so the drone orbits the waypoint instead of passing
            // it (observed on the testing server: 8-156 m swings around wp0 at limit 30,
            // never entering the arrival radius). The gentler intermediate curve bleeds speed
            // before each waypoint so the pass is a turn, not an orbit.
            double desiredSpeed = maxSpeed;
            FlightMode mode = __instance.CurrentFlightMode;
            List<MyAutopilotWaypoint> waypoints = __instance.Waypoints;
            bool isLast = waypoints.Count > 0 && waypoints[waypoints.Count - 1] == waypoint;
            bool terminalDock = __instance.WaypointsFromPathRecorder
                && IsTerminalDockApproach(waypoints, block.PositionComp.GetPosition());
            // Recorder dock approach - whole final leg, any distance: the recorded geometry
            // belongs to vanilla + the plain assist, the profile that docked perfectly in
            // the older builds. Feasible-stop planning on a recorded approach changes the
            // arrival geometry and attitude history - observed: the whole landing approach
            // at the old base flown angled (yaw off the connector) while only the 250 m
            // terminal zone was exempt. Traversal legs (incl. 'base near') keep the
            // honest feasible-stop curve.
            bool recorderDockLeg = isLast && __instance.WaypointsFromPathRecorder
                && waypoints.Count > 0 && HasDockAction(waypoints[waypoints.Count - 1]);

            // Recorded-orientation tracking (user rule): recorder paths carry deliberately
            // dense waypoints (tight-space docking / starts), so the ship sits inside the
            // current wp's radius essentially always and vanilla UpdateGyro's radius
            // early-return freezes attitude for the whole phase - the recorded orientations
            // (ForceRotation, index>0) never get enforced and the entry pose sticks through
            // the landing. The PRE switch (docking mode) is the user's gate: PRE on = the
            // recording is authoritative, path AND attitude; PRE off = attitude doesn't
            // matter (vanilla free attitude, nose along travel - flip-and-burn thrust
            // directions stay vanilla's). Re-aim via the public LookAtPosition hook at a
            // point along the current wp's recorded forward - defeats the freeze and tracks
            // the recording. Basic routes keep vanilla's free attitude (banked turns are
            // fine there). DockingAssist's connector aim owns LookAt once it engages the
            // terminal mate.
            bool recorderPre = __instance.WaypointsFromPathRecorder
                && (GameAccess.GetDockingModeEnabled(__instance)
                    || GameAccess.GetPreciseRotationEnabled(__instance))
                && config.RecorderOrientationTracking;
            if (!DockingAssist.IsEngaged(__instance))
            {
                if (recorderPre)
                {
                    Vector3D recFwd = waypoint.RelativeMatrix != MatrixD.Zero
                        ? waypoint.RelativeMatrix.Forward
                        : (dist > 1.0E-06 ? delta / dist : Vector3D.Forward);
                    Vector3D recLookAt = waypoint.RelatedCoordsOriginal + recFwd * RecorderLookAheadM;
                    __instance.LookAtPosition = recLookAt;
                    if (!s_lookAtWrites.TryGetValue(__instance, out LookAtWrite lookAt))
                    {
                        lookAt = new LookAtWrite();
                        s_lookAtWrites.Add(__instance, lookAt);
                    }
                    lookAt.Value = recLookAt;
                }
                else if (s_lookAtWrites.TryGetValue(__instance, out LookAtWrite staleLookAt)
                    && __instance.LookAtPosition == staleLookAt.Value)
                {
                    // Only clear an aim point this plugin wrote last and nobody has
                    // replaced since: a combat-AI or PB-scripted LookAtPosition differs
                    // and belongs to its owner (review 2026-12-21, hub PR #262).
                    __instance.LookAtPosition = null;
                    s_lookAtWrites.Remove(__instance);
                }
            }

            if (dist > 1.0E-06 && mode != FlightMode.Circle && mode != FlightMode.Patrol)
            {
            double decel = isLast ? config.SmoothFlightBrakeDecel : config.SmoothFlightApproachDecel;
                // Feasible-profile planning: the curve may not promise more deceleration
                // than the ship demonstrates (measured saturation ~3.2-3.4 m/s^2 through
                // 25-60 m/s; see ShedDecelMps2). Trace: 100 -> 64.6 m/s
                // over ~17 s = 2.1 m/s^2 at high speed, while the curve planned with 4-5
                // (config) or 10.4 (physical authority): command and reality diverged
                // wider and wider approaching the waypoint (desSpd 25 vs actSpd 64.6 at
                // 81 m, desSpd 8 vs actSpd 61 at 18 m) and the ship arrived hot, overshot,
                // and hit the ground - twice per cycle on the return leg.
                // Scope: traversal legs only - the final leg of a recorder dock list keeps
                // the config brake it was tuned with (recorderDockLeg above).
                if (!recorderDockLeg)
                    decel = Math.Min(decel, ShedDecelMps2);
                if (!__instance.WaypointsFromPathRecorder)
                {
                    // === AI Basic (non-recorder) role-specific waypoint profiles ===
                    // Verified against the DS 1.211.19 MyAutopilotComponent decompile:
                    //  - arrival is distance-only (IsInStoppingDistance: dist <
                    //    GetWaypointAdvanceDistance, no speed gate), so a fly-through
                    //    still triggers the point;
                    //  - OneWay advances the waypoint index without popping the list,
                    //    so wpIdx==0 is the start, isLast is the end, and the full path
                    //    is visible for the turn-angle lookahead below;
                    //  - the middle/start arrival radius is small (GridSize*3 or the
                    //    configured threshold). That is why braking to 0 at the 6 m stop
                    //    margin + the 1 m/s velocity-gated floor made the drone crawl and
                    //    chatter into every point.
                    // Start/middle waypoints are now flown through at a turn-limited pass
                    // speed (never a full stop); the final waypoint decelerates smoothly
                    // to a low-speed arrival. The backward-pass stoppability bound + the
                    // cross-track guard keep the pass inside the turn radius / arrival
                    // sphere so points are not missed - the orbit lesson above still
                    // applies: this is a turn, not a cruise. Recorder paths (else branch)
                    // keep the existing profile byte-for-byte.
                    int wpIdx = waypoints.IndexOf(waypoint);
                    bool isEndWp = isLast;
                    bool isStartWp = wpIdx == 0 && !isEndWp;
                    if (!isEndWp)
                    {
                        // Start / middle: fly through at vPass (turn-angle limited, with a
                        // lower bound from downstream stoppability). The curve targets vPass
                        // at the point instead of 0 - no stop margin, no creep floor.
                        double vPass = ComputeBasicPassSpeed(
                            waypoints, wpIdx, block.PositionComp.GetPosition(), decel, isStartWp, config);
                        desiredSpeed = Math.Min(maxSpeed, Math.Sqrt(vPass * vPass + 2.0 * decel * dist));

                        // Cross-track guard: if the lateral drift is too large to cancel
                        // before reaching the point, cap the speed so the drone can still
                        // enter the (small) arrival sphere instead of missing it wide.
                        if (vPass > 0.0)
                        {
                            Vector3D dirUnit = delta / dist;
                            double vAlong = Vector3D.Dot(relativeVelocity, dirUnit);
                            double vLat = (relativeVelocity - dirUnit * vAlong).Length();
                            if (vLat > 0.75)
                            {
                                double latBrakeCap = (dist * decel) / (1.5 * vLat);
                                desiredSpeed = Math.Min(desiredSpeed, Math.Max(config.SmoothFlightBasicMiddleMinPassMps, latBrakeCap));
                            }
                        }
                    }
                    else
                    {
                        // End waypoint: decelerate to a stop - no coast-through, no 1 m/s
                        // velocity-gated chatter. Brake to ~0 over (dist - stopMargin), then hold
                        // a steady position-based creep (no velocity gate) inside the activation
                        // band so the ship closes the last metres and vanilla's reach-trigger
                        // fires at ~creep speed. DockingAssist takes over on dock legs (SmoothThrust
                        // yields to it) and recorder paths use their own profile, so this branch is
                        // the AI Basic transit end with no handoff. The far-range cap stays as the
                        // backstop against the historical hot arrivals (40-61 m/s ground slams on
                        // the return leg).
                        double endMargin = Math.Max(0.5, config.SmoothFlightBasicEndStopMarginM);
                        double endCreep = Math.Max(0.1, config.SmoothFlightBasicEndCreepMps);
                        double vBrake = Math.Sqrt(2.0 * decel * Math.Max(0.0, dist - endMargin));
                        desiredSpeed = Math.Min(maxSpeed, vBrake);
                        double endNearCap = dist < 60.0 ? 15.0 : (dist < 120.0 ? 25.0 : double.MaxValue);
                        desiredSpeed = Math.Min(desiredSpeed, endNearCap);
                        if (dist <= endMargin + 4.0)
                            desiredSpeed = Math.Min(maxSpeed, Math.Max(desiredSpeed, endCreep));
                    }
                }
                else
                {
                    // === Recorder path: existing profile, unchanged ===
                    // Stop margin: v = sqrt(2*a*d) makes the stopping distance exactly the
                    // remaining distance, so any deceleration lag crosses the waypoint and the
                    // ship gets pulled back (observed: 40 m/s passages at the basic-mission
                    // handoff waypoint). Braking against d - margin leaves the ship stopped
                    // short of the point, with the align/hold logic creeping it on.
                    desiredSpeed = Math.Min(maxSpeed, Math.Sqrt(2.0 * decel * Math.Max(0.0, dist - WaypointStopMarginM)));

                    // Near-waypoint speed caps: the sqrt curve assumes the brake tracks it
                    // instantly; with the MaxAccel cap (12 m/s^2) and the turn needed to
                    // face a waypoint behind, late braking saturates and the ship arrives
                    // fast anyway (observed: 61 m/s at 118 m agl turning into a ground slam
                    // past the basic handoff on a return leg). Band the approach speed so
                    // arrival is slow regardless of tracking lag.
                    double nearCap = dist < 25.0 ? 8.0 : (dist < 60.0 ? 15.0 : (dist < 120.0 ? 25.0 : double.MaxValue));
                    desiredSpeed = Math.Min(desiredSpeed, nearCap);

                    // Creep-on floor: the stop margin must not become a hard stop short of
                    // the waypoint. Waypoint toolbar actions and the recorder/assist reach
                    // triggers fire on REACH, so halting margin metres out freezes the ship
                    // in front of the point with its actions never firing (observed: drone
                    // frozen before the basic handoff waypoint). Once nearly stopped inside
                    // margin + 4 m, creep onto the point at 1 m/s.
                    if (dist <= WaypointStopMarginM + 4.0 && relativeVelocity.Length() < 1.0)
                        desiredSpeed = Math.Max(desiredSpeed, 1.0);
                }

                // Passed-and-receding brake: once the ship is clearly moving AWAY from the
                // current waypoint (overshot it), the sqrt curve above would grow again with
                // the growing distance and yank the ship back along a dive - observed as a
                // near-ground slam past the near-base waypoint followed by the return flight.
                // Zero the target speed instead and let the velocity error kill the excess
                // speed in place; the align gate then creeps the ship back on point once the
                // heading has caught up.
                if (relativeVelocity.LengthSquared() > 0.25)
                {
                    double recedeDot = Vector3D.Dot(
                        VRageMath.Vector3.Normalize(relativeVelocity),
                        delta / dist);
                    if (recedeDot < -0.2)
                        desiredSpeed = 0.0;
                }

                // Alignment gate: hold speed down while the grid is not yet moving toward the
                // waypoint (just turned around, orbiting, or playback started from a parked
                // pose) so the heading can catch up before thrust builds. Without this a drone
                // at high limit accelerates into a wide orbit around the waypoint and never
                // closes on it. Floor 0.2 keeps a slow creep instead of a full stop.
                if (relativeVelocity.LengthSquared() > 0.25)
                {
                    double align = Vector3D.Dot(
                        VRageMath.Vector3.Normalize(relativeVelocity),
                        delta / dist);
                    if (align < 1.0)
                        desiredSpeed *= Math.Max(0.2, align);
                }
            }

            // Per-component drive state, acquired early so the terrain-lookahead log below
            // can rate-limit per drone; Vref/Ms are stamped once the command is written.
            if (!s_drives.TryGetValue(__instance, out DriveState drive))
            {
                drive = new DriveState();
                s_drives.Add(__instance, drive);
            }

            // Waypoint flip-flop damper: dense recorder waypoints sit close enough that a
            // creeping ship can alternate CurrentWaypoint between adjacent points; each flip
            // inverts delta and the stop curve / align gates amplify it into the observed
            // forward-backward-forward oscillation (and a backwards push into the ground at
            // the terminal wp). Low-pass the unit direction and pause speed commands
            // mid-transition so a flip cannot command an instant 180 deg thrust reversal.
            Vector3D desiredVelocity;
            if (dist > 1.0E-06)
            {
                Vector3D dir = delta / dist;
                if (drive.DirSmooth.LengthSquared() < 0.5)
                    drive.DirSmooth = dir;
                else
                {
                    double dot = Vector3D.Dot(drive.DirSmooth, dir);
                    drive.DirSmooth = Vector3D.Normalize(drive.DirSmooth * 0.85 + dir * 0.15);
                    if (dot < 0.5)
                        // Transition CREEP instead of pause: a hard zero here stalls the drone
                        // whenever the flip is skip-driven — vanilla stuck-skip advances the
                        // waypoint, delta flips >60 deg, the command zeroes, the drone stops,
                        // vanilla sees "stuck" and skips again: livelock until the path is
                        // consumed (observed 2026-12-18 19:34 and 19:44 UTC on the mission
                        // path, twice, identical signature: desSpd=10 desVel~0.4 actSpd~0.4).
                        // A slow creep in the low-passed direction keeps progress going while
                        // DirSmooth converges (~1-2 s, then full speed resumes), and still
                        // caps the fast-orbit reversal the damper was written for.
                        desiredSpeed = Math.Min(desiredSpeed, 1.5);
                }
                // Turn-stall rescue (low-speed re-alignment creep): when the grid is slow and
                // NOT closing on the current waypoint - just turned, or misaligned after a
                // waypoint flip - the recede brake + align gate strangle desiredSpeed toward 0
                // while the drone is still far from the point, and the creep-on floor above only
                // rescues within ~10 m. A drone misaligned at 55-100 m then deadlocks (observed
                // turn stalls: actSpd 0.5, dist frozen, desSpd demanding 4-12, desVel ~0.3).
                // At low speed there is no wide-orbit risk (the align gate's whole purpose), so
                // guarantee a creep toward the waypoint to let the heading catch up; once closing,
                // the normal approach curve takes over. DirSmooth keeps the creep reversal-safe.
                // Last word before desiredVelocity, so it floors every throttling gate above.
                if (relativeVelocity.Length() < 2.5 && dist > WaypointStopMarginM + 4.0)
                {
                    double alignNow = relativeVelocity.LengthSquared() > 0.04
                        ? Vector3D.Dot(VRageMath.Vector3.Normalize(relativeVelocity), dir)
                        : 0.0;
                    if (alignNow < 0.6)
                        desiredSpeed = Math.Max(desiredSpeed, 2.0);
                }
                desiredVelocity = drive.DirSmooth * desiredSpeed;
            }
            else
                desiredVelocity = Vector3D.Zero;

            // Min-height climb as a world velocity offset (climb at climbRatio x cruise speed).
            // Transit-only terrain avoidance: on the final leg the recorded pose and
            // DockingAssist own the geometry, and a climb vector (observed: ratio 0.855 along
            // a mostly-up vector on the testing drone) lifts the ship above the connector
            // during the terminal leg and defeats the dock.
            //
            // The terrain lookahead additionally stands down inside the terminal dock zone
            // (see IsTerminalDockApproach): with only an isLast gate the proactive climb stays
            // on through the whole recorded descent (wp 2/3 on a 3-wp approach), floats the
            // ship above the connector line, and then releases at the final wp - the drone
            // arrives high and nose-down and drops onto the connector (observed on the
            // testing drone after the capability fix made the lookahead actually fire).
            Vector3D climbVelocity = Vector3D.Zero;
            // Terminal suppression is a recorder-leg concept: recorder blocks own the
            // precision/docking geometry (DockingAssist engages only on recorder
            // provenance anyway), while basic-mission blocks are traversal routes whose
            // handoff waypoint is not a dock - suppressing lookahead there would blind the
            // terrain channel on exactly the long legs that need it.
            // Hoisted out of the climb gate so the dive protection below can use them.
            float rawLookahead = 0f;
            float lookaheadRatio = 0f;
            float capability = 1f;
            double corridorM = 0.0;
            float minAglM = float.MaxValue;
            // Gravity direction shared by the climb channel and the dive protection below
            // (hoisted so both use one query per tick). Zero outside natural gravity wells
            // (deep space, planetless worlds): the lookahead then skips its heightmap
            // sampling entirely and the descent clamp stands down (Gemini audit 2026-12-22).
            Vector3D gravityUp = GameAccess.GetGravityUp(__instance);
            bool hasGravityWell = gravityUp.LengthSquared() > 0.5;
            // Speed gate: below ClimbChannelMinSpeedMps the approach curve (and
            // DockingAssist once engaged) own the geometry. A band/lookahead climb
            // fighting a slow descent closes into a limit cycle: observed as ~5 s
            // bobbing (agl 7-11 m) that held the drone short of an intermediate
            // waypoint below the min-height band, so the final Lock waypoint was
            // never reached and the assist never engaged.
            // The isLast exemption (final waypoint means dock, no terrain look) applies
            // ONLY inside the recorder terminal dock zone: single-waypoint basic-mission
            // legs trip isLast too, and with it the whole lookahead - dive protection
            // depends on it - leaving every basic leg terrain-blind (command trace:
            // minAgl 3.4e38, raw 0.00, full-speed descent onto the handoff hillside,
            // two ground hits after the revert restored this gate).
            if ((!isLast || !terminalDock) && gridVelocity.Length() >= ClimbChannelMinSpeedMps)
            {
                float climbRatio = 0f;
                Vector3D climbUp = Vector3D.Zero;
                if (GameAccess.GetMinHeightAlignmentEnabled(__instance))
                {
                    float bandRatio = GameAccess.GetMinHeightClimbRatio(__instance);
                    if (bandRatio > 0f)
                    {
                        climbRatio = bandRatio;
                        climbUp = GameAccess.GetMinHeightClimbUp(__instance);
                    }
                }

                // Terrain lookahead: proactive climb when terrain rises into the flight line.
                // The reactive vanilla band only engages within max(15 m, 0.3 x MH) AGL — under
                // a second of warning at cruise speed (observed: mountain strike at 80 m/s,
                // MH=25, CA on). The lookahead takes over the climb channel only when it demands
                // more than the band; both share one offset so they never stack.

                if (hasGravityWell && config.SmoothFlightTerrainLookahead && !terminalDock)
                {
                    // Corridor follows the recorded path from the current waypoint on.
                    // Per-call locals: SE ticks grids on worker threads and a shared
                    // list Clear-ed by one grid mid-sampling in another threw get_Item
                    // out of range - the 203 fallbacks/hour that made basic legs blind.
                    var pathPts = new List<Vector3D>();
                    int wpIdx = waypoints.IndexOf(waypoint);
                    if (wpIdx >= 0)
                    {
                        int wpCount = waypoints.Count;
                        for (int i = wpIdx; i < wpCount; i++)
                        {
                            if (i >= waypoints.Count)
                                break;
                            pathPts.Add(waypoints[i].RelatedCoordsOriginal);
                        }
                    }
                    rawLookahead = ComputeTerrainLookaheadRatio(
                        block, pathPts, gridVelocity.Length(), config,
                        out corridorM, out minAglM);
                    if (rawLookahead > 0f)
                    {
                        // Thrust-aware gating: geometry cannot know whether the climb is
                        // deliverable — scale it down at marginal thrust-to-weight and drop it
                        // entirely at the ceiling so CA's brake gets the decision to itself.
                        capability = ComputeClimbCapabilityFactor(__instance, physics, mass);
                        lookaheadRatio = rawLookahead * capability;
                    }
                }
                if (lookaheadRatio > climbRatio && hasGravityWell)
                {
                    climbRatio = lookaheadRatio;
                    climbUp = gravityUp;
                }

                if (climbRatio > 0f && climbUp.LengthSquared() > 0.5)
                    climbVelocity = climbUp * (climbRatio * maxSpeed);

                if (config.VerboseLogging && lookaheadRatio > 0.05f && minAglM < float.MaxValue)
                {
                    long nowMs = System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;
                    if (nowMs - drive.LastLookaheadLogMs > 5000)
                    {
                        drive.LastLookaheadLogMs = nowMs;
                        Log.Info("SmoothThrust: terrain lookahead climb (ratio {0:F2}, min AGL ahead {1:F0} m, corridor {2:F0} m)",
                            lookaheadRatio, minAglM, corridorM);
                    }
                }

                // Saturation diagnostic (ground truth, VerboseLogging): high terrain demand
                // while the drone is not actually climbing = thrust-limited. The static
                // capability gate cannot see atmosphere-density loss at altitude, so measure
                // the outcome instead: after 3 s sustained, log once per 30 s per drone.
                if (config.VerboseLogging && rawLookahead >= 0.75f)
                {
                    Vector3D diagUp = climbUp.LengthSquared() > 0.5 ? climbUp : GameAccess.GetGravityUp(__instance);
                    double climbRate = Vector3D.Dot(gridVelocity, diagUp);
                    long satNowMs = System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;
                    if (climbRate < 1.0)
                    {
                        if (drive.SatSinceMs == 0L)
                            drive.SatSinceMs = satNowMs;
                        if (satNowMs - drive.SatSinceMs >= 3000 && satNowMs - drive.SatLogMs >= 30000)
                        {
                            drive.SatLogMs = satNowMs;
                            Log.Info("SmoothThrust: terrain demand unsatisfiable (raw {0:F2}, capability {1:F2}, climb {2:F1} m/s) - thrust-limited; CA brake is the remaining response",
                                rawLookahead, capability, climbRate);
                        }
                    }
                    else
                    {
                        drive.SatSinceMs = 0L;
                    }
                }
                else if (drive.SatSinceMs != 0L)
                {
                    drive.SatSinceMs = 0L;
                }
            }

            // Dive protection: scale the commanded descent by the lookahead corridor's
            // clearance. The climb bias (ratio x maxSpeed, ramp depth max(4*buffer,100))
            // is far weaker than a steep re-entry dive rate (observed: agl 228 -> 2 in
            // 10 s ending in a ground strike 215 m short of the waypoint, lookahead
            // demand only ~0.1 while descending ~22 m/s). When the corridor ahead sits
            // close to the ground, do not command descent faster than the clearance:
            // factor 1.0 when clear (minAgl >= buffer), 0 when scraping (minAgl ~2).
            // Recorded paths climb away from the ground after their low segments, so
            // full descent resumes once the corridor clears - no hover deadlock.
            // Sentinel semantics: minAgl == float.MaxValue means no corridor sample returned
            // terrain data. It is NOT an inside-geometry signal (that reads back NEGATIVE -
            // probe: pos+X*5000 inside the mountain returns -974), and it is also the
            // INITIALIZED value whenever the lookahead never ran this tick: the climb-channel
            // speed gate (>= ClimbChannelMinSpeedMps) and the terminal-dock exemption both
            // skip ComputeTerrainLookaheadRatio. Reading that uninitialized sentinel as blind
            // deadlocked a slow drone (2026-12-18 22:44 UTC): it decelerates below the gate
            // near a waypoint, the lookahead stops running, minAgl stays MaxValue, terrainBlind
            // latches, and the descent clamp below zeroes the commanded descent - forever
            // (desSpd 4-12 vs desVel ~0.4, dist frozen)
            // until vanilla stuck-skips the whole path away. Gate on corridorM, which ONLY
            // ComputeTerrainLookaheadRatio sets: blind means a real corridor was sampled and
            // EVERY sample came back no-data. A genuine fetch failure on a live corridor still
            // clamps - the 09:47-09:48 slope approach (15 m/s, minAgl at sentinel, raw 0) had a
            // corridor and every sample blind - so ground-strike protection is preserved.
            bool terrainBlind = config.SmoothFlightTerrainLookahead
                && corridorM > 1e-6 && minAglM == float.MaxValue;
            // Gravity-direction descent clamp (review 2026-12-21, hub PR #262): world -Y is
            // not "down" off the test planet - the old desiredVelocity.Y scaling clamped
            // arbitrary horizontal/upward components near terrain everywhere else, and in a
            // planetless world every heightmap sample is blind, so any -Y motion within
            // 250 m of a waypoint was zeroed. Scale the descent component along the actual
            // gravity direction instead, and skip the whole clamp (descent scaling AND the
            // blind speed cap) when there is no gravity well: GetGravityUp returns Zero
            // off-planet (natural-gravity query - Gemini audit 2026-12-22 made that true;
            // the old PlanetCoordInformation read faked +Y up off-planet).
            if (hasGravityWell && (rawLookahead > 0f || terrainBlind))
            {
                Vector3D down = -gravityUp;
                double descentMps = Vector3D.Dot(desiredVelocity, down);
                if (descentMps > 0.0)
                {
                    float bufM = (float)Math.Max(config.SmoothFlightTerrainClearanceM, 0.0);
                    float clearFactor = terrainBlind
                        ? (dist < 250.0 ? 0.0f : 1.0f)
                        : (float)Math.Clamp((minAglM - 2.0) / Math.Max(bufM - 2.0, 1.0), 0.0, 1.0);
                    // Remove only the fraction (1 - clearFactor) of the descent component;
                    // horizontal and upward motion is untouched whatever the world axis.
                    desiredVelocity = desiredVelocity - down * (descentMps * (1.0 - clearFactor));
                }
            }
            // Blind speed cap (Gemini audit 2026-12-22): the old form assigned
            // desiredSpeed AFTER desiredVelocity had already been computed from it
            // (desiredVelocity = DirSmooth * desiredSpeed above), so the 12 m/s cap never
            // touched the commanded velocity - it only skewed the command trace. Cap the
            // velocity magnitude itself; desiredSpeed stays in sync for the trace.
            if (hasGravityWell && terrainBlind && dist < 120.0)
            {
                if (desiredSpeed > 12.0)
                    desiredSpeed = 12.0;
                double desVelLen = desiredVelocity.Length();
                if (desVelLen > 12.0)
                    desiredVelocity *= 12.0 / desVelLen;
            }

            Vector3D velocityError = desiredVelocity - relativeVelocity;
            Vector3D accelCommand = velocityError * config.SmoothFlightGain;
            double accelLength = accelCommand.Length();
            if (accelLength > config.SmoothFlightMaxAccel)
                accelCommand *= config.SmoothFlightMaxAccel / accelLength;

            // === Actuation: the game's DAMPENER channel, not the sign-only APctl ===
            // ComputeAiThrust consumes AutoPilotControlThrust SIGN-ONLY — the commanded magnitude
            // cancels out ((maxThrust*dir) * maxThrust/(maxThrust*dir) == maxThrust) — so writing a
            // proportional value there degenerates to bang-bang and chops the fore/aft thrusters at
            // the speed limit. With APctl == 0 the dampener delivers, gravity already compensated:
            //     F = -2*m*(v - v_ref) - m*g
            // Solving F = m*accelCommand - m*g for v_ref gives v_ref = v + accelCommand/2, so the
            // dampener reproduces exactly the accelCommand above (gain, max-accel clamp, braking
            // curve, moving-target velocity) as a smooth proportional velocity — the same proven
            // path DockingAssist uses.
            Vector3D vref = gridVelocity + accelCommand * 0.5 + climbVelocity;
            if (double.IsNaN(vref.X) || double.IsNaN(vref.Y) || double.IsNaN(vref.Z))
                return true;

            __instance.AutoPilotControlThrust = Vector3.Zero;
            thrust.AutoPilotDampeningReferenceVelocity =
                new Vector3((float)vref.X, (float)vref.Y, (float)vref.Z);

            drive.Vref = vref;
            drive.Ms = System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;

            // 1 Hz command trace, grid-tagged: results-level telemetry left every dive and
            // overshoot ambiguous, and two grids' streams got conflated before the tag.
            long cmdNow = System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;
            if (config.VerboseLogging && cmdNow - drive.LastCmdLogMs >= 1000)
            {
                drive.LastCmdLogMs = cmdNow;
                Vector3D cmdUp = GameAccess.GetGravityUp(__instance);
                double vertV = gridVelocity.LengthSquared() > 0.01
                    ? Vector3D.Dot(gridVelocity, cmdUp) / gridVelocity.Length()
                    : 0.0;
                // Attitude telemetry: nose vs. waypoint bearing (noseOff) and nose vs.
                // velocity (slip), degrees. The angled old-base approach reports here: a
                // straight approach holds noseOff small all the way in; a yawed one shows
                // the divergence growing before the connector.
                double noseOff = -1.0, slip = -1.0;
                Vector3D fwd = block != null ? block.PositionComp.WorldMatrixRef.Forward : Vector3D.Zero;
                double recOff = -1.0;
                if (fwd.LengthSquared() > 0.5)
                {
                    if (dist > 1.0E-06)
                        noseOff = Math.Acos(Math.Clamp(Vector3D.Dot(fwd, delta / dist), -1.0, 1.0)) * 180.0 / Math.PI;
                    if (gridVelocity.LengthSquared() > 0.01)
                        slip = Math.Acos(Math.Clamp(Vector3D.Dot(fwd, gridVelocity / gridVelocity.Length()), -1.0, 1.0)) * 180.0 / Math.PI;
                    if (waypoint.RelativeMatrix != MatrixD.Zero)
                        recOff = Math.Acos(Math.Clamp(Vector3D.Dot(fwd, waypoint.RelativeMatrix.Forward), -1.0, 1.0)) * 180.0 / Math.PI;
                }
                Log.Info("SmoothThrust: cmd grid={0} dist={1:F0} desSpd={2:F1} actSpd={3:F1} vertV={4:F1} minAgl={5:F0} raw={6:F2} lr={7:F2} noseOff={8:F0} slip={9:F0} recOff={10:F0} cv={11:F1} desVel={12} vref={13} pre={14} look={15} pre2={16}",
                    grid?.DisplayName, dist, desiredSpeed, gridVelocity.Length(), vertV, minAglM, rawLookahead, lookaheadRatio, noseOff, slip, recOff,
                    thrust != null ? thrust.AutoPilotDampeningReferenceVelocity.Length() : -1.0, desiredVelocity, vref,
                    GameAccess.GetDockingModeEnabled(__instance) ? 1 : 0,
                    DockingAssist.IsEngaged(__instance) ? "da" : (recorderPre ? "hook" : "vanilla"),
                    GameAccess.GetPreciseRotationEnabled(__instance) ? 1 : 0);
            }

            // Wake a dormant grid so the solver does not skip the thrust we are about to command
            // (queued forces are active-only). No-op when already awake; the cruise keeps it awake.
            if (grid.Physics != null && !grid.Physics.IsActive)
                grid.ActivatePhysics();

            return false;
        }
        catch (Exception ex)
        {
            long now = System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;
            if (now - m_lastErrorLogMs > 5000)
            {
                m_lastErrorLogMs = now;
                Log.Error(ex, "SmoothThrust falling back to vanilla");
            }
            return true;
        }
    }

    // Release a dampener reference velocity this plugin commanded within the last 5 s, but only
    // if the component still holds exactly that value (never stomp a foreign vref, e.g. a
    // character-riding dampening reference). Called when flight ends or smoothing is disabled.
    private static void ReleaseStaleDriveVref(MyAutopilotComponent instance)
    {
        try
        {
            if (!s_drives.TryGetValue(instance, out DriveState drive))
                return;
            s_drives.Remove(instance);
            long now = System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;
            if (now - drive.Ms > 5000)
                return;
            MyEntityThrustComponent thrust = instance.ThrustComp;
            if (thrust == null)
                return;
            Vector3D current = new Vector3D(
                thrust.AutoPilotDampeningReferenceVelocity.X,
                thrust.AutoPilotDampeningReferenceVelocity.Y,
                thrust.AutoPilotDampeningReferenceVelocity.Z);
            if ((current - drive.Vref).LengthSquared() < 1.0E-04)
                thrust.AutoPilotDampeningReferenceVelocity = Vector3.Zero;
        }
        catch
        {
            // Never let cleanup throw into the autopilot tick.
        }
    }

    // --- Terrain lookahead (proactive transit climb) ---

    private const float LookaheadMaxRatio = 0.85f;

    // Distance short of a waypoint the approach curve aims to be stopped at, so any
    // deceleration lag ends in a creep-on rather than a cross-and-return.
    private const double WaypointStopMarginM = 6.0;

    // Terminal dock zone: inside this radius of the final waypoint the terrain lookahead
    // stands down. The recorded terminal descent passes ~1 m above the ground by design and
    // DockingAssist owns the last metres; a proactive climb here only lifts the ship above
    // the connector line (see the climb-channel comment at the call site).
    private const double TerminalDockSuppressM = 250.0;

    // Look-ahead point distance for the recorded-orientation hook (m): facing a point far
    // along the recorded forward reproduces the recorded attitude without the gyro chasing
    // the wp position itself.
    private const double RecorderLookAheadM = 150.0;

    // Along-track deceleration the ship actually demonstrates - one measured value,
    // not banded. 2026-12-18 trace measurement (the test drone, 15 passes of the
    // ~2.9 km loop legs): saturated braking holds ~3.2-3.4 m/s^2 through 25-60 m/s -
    // constant while the velocity error quadrupled, i.e. thrust-limited, not control-
    // limited; above 60 a 2.5 m/s^2 curve tracked exactly (100 -> 60 over 16 s). The
    // old bands promised 4.0 below 60 against that ~3.2 reality: the ship fell behind
    // the curve, stalled 4 s / 240 m at the 60 m/s boundary (2.5 <-> 4.0 flipped the
    // command between brake and accelerate regimes while the ship sat at 60), and
    // arrived at the long leg's waypoint at 24-28 m/s against a commanded 8 - every
    // pass (the short leg only worked because it entered at 86, not 100). Plan the one
    // verified-trackable number at every speed: honest 2000 m stop from 100 m/s, no
    // boundary chatter. Legs shorter than ~2 km at cruise 100 cannot stop fully -
    // that is geometry, not planning; the near-waypoint caps remain as a backstop.
    private const double ShedDecelMps2 = 2.5;

    // Below this grid speed the climb channel (vanilla min-height band re-applied as an
    // offset, plus the terrain lookahead) stands down: at hover-to-approach speeds the
    // recorded path and DockingAssist own the geometry, and a climb offset fighting a
    // slow descent produces a vertical limit cycle instead of terrain safety.
    private const double ClimbChannelMinSpeedMps = 5.0;

    // --- AI Basic (non-recorder) waypoint-traversal tunables ---
    // The pass-speed / stop tunables live in the plugin config (Shared/Config/PluginConfig.cs,
    // SmoothFlightBasic* options) so they surface in the Quasar plugin-configuration UI and
    // hot-reload without a restart. Defaults: middle ceiling 35 m/s, hairpin floor 6 m/s,
    // start coast 10 m/s, turn budget 6 s, end stop margin 2 m, end creep 1 m/s. The turn-angle
    // limit + backward-pass stoppability + cross-track guard are the real anti-orbit safety.

    // Turn-angle-limited pass speed for an AI Basic (non-recorder) start/middle waypoint.
    // A backward pass from the final waypoint (v=0) propagates the stoppability bound
    // backwards, so the pass speed never promises more than the ship can bleed off before
    // the next turn or the final stop. At each waypoint the turn limits the speed via
    // |dV| = 2*v*sin(theta/2) <= decel * timeBudget. Feasible on DS 1.211.19: the OneWay
    // autopilot keeps the full waypoint list intact (index-advanced, never popped) and
    // RelatedCoordsOriginal is valid world coordinates (the terrain lookahead already reads
    // it). Returns 0.0 for the final waypoint (brake to stop) or a bad index.
    private static double ComputeBasicPassSpeed(
        List<MyAutopilotWaypoint> waypoints, int wpIdx, Vector3D shipPos, double decel, bool isStart, IPluginConfig config)
    {
        int lastIdx = waypoints.Count - 1;
        if (wpIdx < 0 || wpIdx >= lastIdx)
            return 0.0;

        double vNext = 0.0;
        for (int k = lastIdx - 1; k >= wpIdx; k--)
        {
            Vector3D wk = waypoints[k].RelatedCoordsOriginal;
            Vector3D wNext = waypoints[k + 1].RelatedCoordsOriginal;
            Vector3D wPrev = k == wpIdx ? shipPos : waypoints[k - 1].RelatedCoordsOriginal;

            Vector3D inVec = wk - wPrev;
            Vector3D outVec = wNext - wk;
            double inLen = inVec.Length();
            double outLen = outVec.Length();

            double vCorner = config.SmoothFlightBasicMiddleMaxPassMps;
            if (inLen > 1.0 && outLen > 1.0)
            {
                double cosTheta = Math.Clamp(Vector3D.Dot(inVec / inLen, outVec / outLen), -1.0, 1.0);
                double theta = Math.Acos(cosTheta);
                double sinHalf = Math.Sin(theta * 0.5);
                if (sinHalf > 1.0E-3)
                    vCorner = (decel * config.SmoothFlightBasicTurnTimeBudgetS) / (2.0 * sinHalf);
                // Quasar and hand-edited configs can set the two bounds independently.
                // Normalize them so min > max cannot throw and disable smoothing.
                double minPass = Math.Min(config.SmoothFlightBasicMiddleMinPassMps, config.SmoothFlightBasicMiddleMaxPassMps);
                double maxPass = Math.Max(config.SmoothFlightBasicMiddleMinPassMps, config.SmoothFlightBasicMiddleMaxPassMps);
                vCorner = Math.Clamp(vCorner, minPass, maxPass);
            }

            if (k == wpIdx && isStart)
                vCorner = Math.Min(vCorner, config.SmoothFlightBasicStartPassMps);

            double vStopForNext = Math.Sqrt(vNext * vNext + 2.0 * decel * outLen);
            vNext = Math.Min(vCorner, vStopForNext);
        }
        return vNext;
    }

    // True when the remaining recorded path ends on a docking waypoint (a toolbar action
    // with ActionId Lock/SwitchLock, exactly what the recorder captures for a connector
    // mate) and the ship is inside the terminal dock zone. Departure legs and transit
    // missions (no Lock action on the final wp) never match, so their lookahead is
    // untouched; cruise descents farther out than the zone keep the proactive avoidance.
    private static bool IsTerminalDockApproach(List<MyAutopilotWaypoint> waypoints, Vector3D shipPos)
    {
        if (waypoints == null || waypoints.Count == 0) return false;
        MyAutopilotWaypoint last = waypoints[waypoints.Count - 1];
        if (last == null) return false;
        if (Vector3D.Distance(shipPos, last.RelatedCoordsOriginal) > TerminalDockSuppressM) return false;
        return HasDockAction(last);
    }

    private static bool HasDockAction(MyAutopilotWaypoint wp)
    {
        try
        {
            var actions = wp.Actions;
            if (actions == null) return false;
            foreach (var item in actions)
            {
                if (item == null) continue;
                System.Type t = item.GetType();
                if (t.Name != "MyToolbarItemTerminalBlock") continue;
                System.Reflection.PropertyInfo actionProp = t.GetProperty("ActionId");
                if (actionProp == null) continue;
                string actionId = actionProp.GetValue(item) as string;
                if (actionId == "Lock" || actionId == "SwitchLock") return true;
            }
        }
        catch
        {
            // A malformed action list must never break thrust control; treat as no dock intent.
        }
        return false;
    }
    private const double LookaheadMinCorridorM = 60.0;
    private const double LookaheadMaxCorridorM = 2500.0;

    // Sample the planet heightmap along the flight line (delta — the path intent, including
    // any vanilla min-height tilt). MyPlanets.GetHeightFromSurface is a signed radial
    // clearance (heightmap cubemap fetch minus planet radius): positive above terrain,
    // negative inside it, float.MaxValue when no planet is in range.
    //
    // Obstruction semantics: demand starts when a sample's clearance drops below the graze
    // buffer (terrain rising to within buffer metres of the flight line) and ramps to full
    // over max(4 x buffer, 100 m) of depth below it; the most intrusive sample wins, so a
    // peak entering the corridor starts the climb early. Deliberately NOT an absolute
    // corridor ceiling — designed descents and low waypoints keep their altitude profile.
    // Capped at 0.85 x cruise speed: a climb, not a vertical launch.
    //
    // Corridor = current speed x lookahead seconds, clamped to [60, 2500] m: warning
    // distance scales with speed, shrinks as the drone brakes near waypoints, and stays
    // short while hovering, so precise maneuvering is not fought. Sample spacing adapts
    // (~150 m, 5-16 samples) so narrow peaks are not missed on long high-speed corridors.
    // Samples ride delta, so once the climb tilts the path upward the intrusions resolve
    // themselves. The up-vector is resolved by the caller only when this demand wins the
    // climb channel. minAglM/corridorM are diagnostic out-params for the verbose log.
    // Terrain lookahead over the RECORDED PATH, not a straight line: the corridor is the
    // polyline from the block through the upcoming waypoints, clamped to the configured
    // horizon and to the remaining path length - it never extends straight past the end of
    // the path. A straight-line corridor pierces rising terrain behind/below a designed
    // descent (observed 2026-12-17: the recorded terminal approach dives toward a connector
    // on a hillside; the straight extension ran up to 101 m inside the hill, pinning the
    // demand at max and hover-fighting the descent for minutes). Following the path keeps
    // the semantics "terrain rises into the FLIGHT LINE": a designed descent around/along
    // terrain is not an obstruction, a path that truly dives into terrain still is.
    private static float ComputeTerrainLookaheadRatio(
        MyTerminalBlock block, List<Vector3D> pathPoints, double speed,
        IPluginConfig config, out double corridorM, out float minAglM)
    {
        corridorM = 0.0;
        minAglM = float.MaxValue;
        if (block == null || pathPoints == null || pathPoints.Count == 0)
            return 0f;
        MyPlanets planets = MyPlanets.Static;
        if (planets == null)
            return 0f;

        Vector3D pos = block.PositionComp.GetPosition();
        double want = Math.Clamp(speed * config.SmoothFlightTerrainLookaheadSec,
            LookaheadMinCorridorM, LookaheadMaxCorridorM);

        // Polyline: block position -> current waypoint -> onward, with cumulative length.
        // Local, never static: see the caller comment about worker-thread races.
        var m_poly = new List<Vector3D>();
        m_poly.Add(pos);
        m_poly.Add(pathPoints[0]);
        double reach = Vector3D.Distance(pos, pathPoints[0]);
        for (int i = 1; i < pathPoints.Count; i++)
        {
            reach += Vector3D.Distance(pathPoints[i - 1], pathPoints[i]);
            m_poly.Add(pathPoints[i]);
        }
        // The corridor ends with the path: no straight-line extension beyond its end.
        corridorM = Math.Min(want, reach);
        if (corridorM <= 1.0E-06)
            return 0f;

        float buffer = (float)Math.Max(config.SmoothFlightTerrainClearanceM, 0.0);
        float rampDepth = Math.Max(buffer * 4f, 100f);
        int samples = Math.Clamp((int)(corridorM / 150.0), 5, 16);

        float worst = 0f;
        int segIdx = 0;
        double segStart = 0.0;
        for (int k = 1; k <= samples; k++)
        {
            double target = corridorM * k / samples;
            while (segIdx < m_poly.Count - 2
                && target > segStart + Vector3D.Distance(m_poly[segIdx], m_poly[segIdx + 1]))
            {
                segStart += Vector3D.Distance(m_poly[segIdx], m_poly[segIdx + 1]);
                segIdx++;
            }
            double segLen = Vector3D.Distance(m_poly[segIdx], m_poly[segIdx + 1]);
            double t = segLen > 1.0E-06 ? (target - segStart) / segLen : 0.0;
            if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
            Vector3D sample = Vector3D.Lerp(m_poly[segIdx], m_poly[segIdx + 1], t);
            float agl;
            try
            {
                agl = planets.GetHeightFromSurface(sample);
            }
            catch
            {
                continue; // planet query threw at this sample: skip it, keep the corridor
            }
            if (agl > 1e30f) // no planet data at this point (vanilla sentinel: float.MaxValue)
                continue;
            if (agl < minAglM)
                minAglM = agl;
            if (agl < buffer)
            {
                float demand = (float)Math.Min(1.0, (buffer - agl) / rampDepth);
                if (demand > worst)
                    worst = demand;
            }
        }
        return worst * LookaheadMaxRatio;
    }


    // Thrust-aware climb gating: the lookahead is geometry-only and cannot know the drone's
    // climb capability. Compare max upward thrust against weight:
    //   climbAccel = maxThrustUp / mass - |g|
    //   <= 0  -> ceiling: suppress demand (factor 0). The per-axis clamp makes a pinned
    //            vertical axis harmless, but at the ceiling the honest response is CA's
    //            brake — gating hands the decision over instead of straining.
    //   > 0   -> scale by climbAccel / |g| so the commanded climb stays an achievable
    //            target (T/W 2 -> full demand, T/W 1.2 -> 0.2).
    // maxThrustUp = sum over every thruster of its max force projected onto world-up: exact
    // for ANY attitude and thruster layout. (An earlier local-Y-axis-total read mis-rated
    // grids whose lift comes from off-axis thrusters — observed on the testing server: a
    // Z-up cargo drone read 332 kN of its 970 kN up-thrust, a false ceiling that suppressed
    // all demand.) The projection is static capability — it does NOT include the
    // atmosphere-density multiplier applied at force-computation time; that case shows up as
    // the empirical saturation log instead. Fail-open: anything unknown -> 1 (no gate).
    private static float ComputeClimbCapabilityFactor(MyAutopilotComponent instance, object physics, double mass)
    {
        try
        {
            MyEntityThrustComponent thrust = instance.ThrustComp;
            MyCubeGrid grid = GameAccess.GetBlockRef(instance)?.CubeGrid;
            if (thrust == null || grid == null || mass <= 0.0)
                return 1f;
            Vector3D up = GameAccess.GetGravityUp(instance);
            if (up.LengthSquared() < 0.5)
                return 1f;
            Vector3D gravity = GameAccess.GetGravity(physics);
            double gLen = gravity.Length();
            if (gLen < 0.01)
                return 1f; // no meaningful gravity: any thrust climbs
            Matrix world = grid.PositionComp.WorldMatrixRef;
            double upThrust = 0.0;
            foreach (MySlimBlock slim in grid.CubeBlocks)
            {
                if (slim.FatBlock is MyThrust th)
                {
                    Vector3D force = Vector3D.TransformNormal(
                        new Vector3D(th.ThrustForce.X, th.ThrustForce.Y, th.ThrustForce.Z), world);
                    double along = Vector3D.Dot(force, up);
                    if (along > 0.0)
                        upThrust += along;
                }
            }
            double climbAccel = upThrust / mass - gLen;
            if (climbAccel <= 0.0)
                return 0f;
            return (float)Math.Min(1.0, climbAccel / gLen);
        }
        catch
        {
            return 1f;
        }
    }

    // True when the grid is owned by at least one known human player. Used by
    // SmoothFlightPlayerOnly so SmoothThrust leaves NPC / mod / faction ships on vanilla flight.
    // Ownership is by player IdentityId (MyCubeGrid.BigOwners/SmallOwners). We test each owner's
    // Steam id via MyAPIGateway.Players.TryGetSteamId, which resolves real players whether they
    // are connected right now or offline (a player's ship keeps smooth flight after they log off,
    // and co-op partners are covered too); NPC / mod / faction identities have no Steam id (0).
    // Fail-closed: any error, or a missing registry, means "not verifiably player-owned", so the
    // grid is left alone.
    private static bool IsGridPlayerOwned(MyCubeGrid grid)
    {
        if (grid == null)
            return false;
        try
        {
            VRage.Game.ModAPI.IMyPlayerCollection players = Sandbox.ModAPI.MyAPIGateway.Players;
            if (players == null)
                return false;
            var bigOwners = grid.BigOwners;
            if (bigOwners != null)
                foreach (long owner in bigOwners)
                    if (players.TryGetSteamId(owner) != 0)
                        return true;
            var smallOwners = grid.SmallOwners;
            if (smallOwners != null)
                foreach (long owner in smallOwners)
                    if (players.TryGetSteamId(owner) != 0)
                        return true;
            return false;
        }
        catch
        {
            return false;
        }
    }
}
