using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Diagnostics.CodeAnalysis;
using System.Reflection;
using System.Runtime.CompilerServices;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Cube;
using Sandbox.Game.EntityComponents;
using Sandbox.Game.GameSystems;
using Shared.Config;
using Shared.Logging;
using VRageMath;

namespace AiFlightImprovements.Patches;

// Loop stall watchdog.
//
// An unattended recorder-path loop dies silently when a leg ends with the drone
// stranded: unmated, hovering, autopilot idle, timer spent, and nothing that re-kicks.
//
// Stranding modes covered (all observed in the field 2026-12-17..19):
//
//  1. NEAR strand: a wedged terminal approach released the takeover and left the drone
//     hovering metres short of the connector - unmated, idle, NO path loaded, parked next
//     to a connector. Re-kick by replaying the landing recorder.
//
//  2. FAR strand / divergence (mountain approach): the vanilla autopilot climbs and drifts
//     away from the connector at crawl speed while the movement-based stuck detector
//     watches it "move" and never skips. The drone bleeds 700-1000 m out with its recorder
//     path STILL LOADED. Two sub-modes, with different remedies (2026-12-19/20 evidence):
//     - Diverging-but-alive: the drone crawls away (1.5-3 m/s, ang > 90 deg, closing < 0).
//       Caught EARLY by the convergence guard below (distance-to-waypoint trend, not
//       movement - the vanilla detector is blind to a slow climb-away).
//     - Paralyzed: idle, vel ~ 0, thrust dead (AP delta=0 hold + attitude-thruster dead
//       zones, 2026-12-16). Only a physical impulse recovers it.
//
//  3. Outside path domain: the drone is stranded FAR from every waypoint of the loaded
//     recorder path (> PathDomainM). Restarting that local path does NOT help - the AP
//     must re-capture a short local path from a bad position/angle and re-enters the same
//     divergence (far-strand restarts were 0/12 effective on 2026-12-19). The remedy the
//     operator validated (2026-12-20): enable the grid's AI Basic mission task - the basic
//     path is map-spanning (cruise, PRE off) and brings the drone home from anywhere,
//     where the local landing path + DockingAssist finish the mate.
//
// Recovery ladder (per grid, per stranding episode):
//   - within the path domain  -> replay the failing/nearest landing recorder (StopPlay+Play)
//   - outside the path domain -> stop the playing recorder (frees the one-active-Task slot;
//     a playing recorder reasserts its Task and overrides the mission - 2026-12-18) and
//     enable the AI Basic mission task: the active one if any, else the one whose mission
//     endpoint is closest to the drone (best-effort reflection), else the last basic-mission
//     block in block order.
//   - after MaxTaskInterventions task-level attempts without recovery -> escalate to a
//     Physics.ApplyImpulse (~ImpulseDeltaVMps toward the current waypoint / nearest
//     connector / gravity-up): the only remedy proven against the paralysis mode
//     (2026-12-16). The ladder resets after a quiet EpisodeResetMs window.
//
// This watchdog rides the same 10 Hz UpdateAfterSimulation10 tick as the DockingAssist
// janitor. Bounded and conservative: cooldown-gated, never while mated, never while
// DockingAssist owns the terminal, and the far branches only when the grid is slow AND no
// connector is within FarStrandRadiusM.
[SuppressMessage("ReSharper", "UnusedType.Global")]
[SuppressMessage("ReSharper", "UnusedMember.Local")]
public static class LoopStallWatchdog
{
    private static readonly ConditionalWeakTable<MyAutopilotComponent, State> States =
        new ConditionalWeakTable<MyAutopilotComponent, State>();

    // Per-grid fire dedupe. A grid can expose more than one MyAutopilotComponent, each with
    // its own State, so the per-component cooldown alone does not stop two of them from
    // firing for the same grid within a millisecond (observed 2026-12-19 17:42:57: two
    // far-strand restarts 1 ms apart for 'cargo drone'). Gate recoveries on a grid-keyed
    // cooldown shared by every autopilot component riding that grid.
    private static readonly ConditionalWeakTable<MyCubeGrid, GridKick> GridKicks =
        new ConditionalWeakTable<MyCubeGrid, GridKick>();

    private sealed class GridKick
    {
        public long LastKickMs;
        public long LastImpulseMs;
        // Task-level interventions (recorder replay / basic-task enable) inside the current
        // stranding episode. At MaxTaskInterventions the ladder escalates to an impulse.
        public int TaskAttempts;
    }

    private static IPluginLogger Log => Shared.Plugin.Common.Logger;

    // A stranded grid counts as hovering, not flying.
    private const double StrandedSpeedMps = 1.5;
    // A mateable foreign connector within this radius means the loop has a target here.
    private const double ConnectorScanRadiusM = 25.0;
    // Neighbor-grid prefilter for the (throttled) near-strand connector scan.
    private const double GridScanRadiusM = 200.0;
    // Far strand: the near branch only re-kicks a grid parked within ConnectorScanRadiusM of a
    // connector. Beyond that radius an idle, unmated, non-DA grid is stranded - it is not docked,
    // not approaching and not moving. Covers mid-air divergence strands (700-1000 m out) and
    // near-base strands alike (e.g. hovering ~100 m short of a connector after a leg). Aligned
    // with the near-strand radius so the two branches tile the distance axis with no gap.
    private const double FarStrandRadiusM = ConnectorScanRadiusM;
    // Neighbor-grid prefilter for the (throttled) far-strand connector scan. Comfortably larger
    // than FarStrandRadiusM so any connector that is genuinely near is found and measured.
    private const double FarStrandScanRadiusM = 600.0;
    private const long KickCooldownMs = 600000; // 10 min between near-branch kicks per component
    private const long ScanIntervalMs = 5000;

    // === Convergence guard (early divergence detection) ===
    // The vanilla stuck detector is movement-based: a drone crawling AWAY from its waypoint at
    // 1.5-3 m/s registers as "making progress" and is never skipped (2026-12-19: 12 minutes of
    // silent climb-away to ~900 m before the skip fired at vmag ~ 1). This guard watches the
    // distance-to-current-waypoint TREND instead: a sustained monotonic growth while slow is a
    // divergence, caught at ~100-150 m out instead of ~900 m.
    private const double ConvMaxSpeedMps = 4.0;      // divergence crawl band upper bound
    private const long ConvSampleMs = 2000;          // sample cadence
    private const long ConvWindowMs = 25000;         // trend window
    private const int ConvMinSamples = 8;            // >= ~14 s of evidence before firing
    private const double ConvGrowM = 20.0;           // net distance growth over the window
    private const double ConvRegressTolM = 5.0;      // any larger drop-back resets the window
    private const double ConvMinStartDistM = 40.0;   // terminal-zone noise belongs to DA/near branch

    // === Recovery ladder ===
    // A drone farther than this from EVERY waypoint of the loaded path is outside the path's
    // domain: replaying that local path from here re-enters the divergence (0/12 far-strand
    // restarts, 2026-12-19). The basic-mission task is the macro recovery instead.
    private const double PathDomainM = 150.0;
    // Distance (m) from the nearest connector below which an idle, taskless drone counts as
    // "just undocked" (advance to the other base) rather than "short of a base" (replay the
    // landing recorder to mate). Undock pushes the drone ~25-35 m off the connector; a finished
    // basic mission ends ~110-180 m short, so 80 m separates the two cleanly. Added 2026-12-20.
    private const double UndockedNearConnM = 80.0;
    private const int MaxTaskInterventions = 2;      // task-level attempts before impulse escalation
    private const long InterventionCooldownMs = 90000;   // between task-level interventions (per grid)
    private const long ImpulseCooldownMs = 120000;       // between impulse escalations (per grid)
    private const double ImpulseDeltaVMps = 5.0;         // proven against the paralysis mode (2026-12-16)
    private const long EpisodeResetMs = 300000;          // 5 min quiet -> ladder resets

    private sealed class State
    {
        // Armed once a live path was observed this session; a parked-from-spawn grid is
        // never "rescued".
        public long MissionSeenMs;
        // Start of the current continuous near-stranded window (0 = not stranded).
        public long StallSinceMs;
        // Start of the current continuous far-stranded (divergence) window (0 = not stranded).
        public long FarStallSinceMs;
        public long LastKickMs;
        public long LastScanMs;
        public bool ScanResult;
        // Far-strand scan throttle + result.
        public long LastFarScanMs;
        public double NearestConnDistM;
        public Vector3D NearestConnPos;
        public bool HasNearestConnPos;
        // Convergence-guard window: samples of (time, distance-to-current-waypoint) while the
        // guard's gates hold. Reset on waypoint change, speed change, or any larger drop-back.
        public object ConvWp;
        public long LastConvSampleMs;
        public readonly List<(long Ms, double Dist)> ConvSamples = new List<(long, double)>();
    }

    public static void Tick(MyAutopilotComponent instance, IPluginConfig config)
    {
        try
        {
            if (!States.TryGetValue(instance, out State state))
            {
                state = new State();
                States.Add(instance, state);
            }

            // Autopilot-enabled gate (review 2026-12-21, hub PR #262): the watchdog used
            // to act on any parked grid carrying a path recorder, even one a player is
            // flying manually or that never flew at all. Only grids whose autopilot is
            // still enabled are eligible; the far branch additionally requires a flight
            // seen this session (MissionSeenMs below).
            if (!IsAutopilotEnabled(instance))
            {
                state.StallSinceMs = 0;
                state.FarStallSinceMs = 0;
                ResetConvWindow(state);
                return;
            }

            // DockingAssist owning the terminal is not "stranded": playback is stopped
            // (zero waypoints), the drone is unmated and slow BY DESIGN - the exact
            // stranded signature. Without this guard the watchdog replayed the landing
            // recorder into the base mid-mate (16:06 crash) and fought the handoff.
            if (DockingAssist.IsEngaged(instance))
            {
                state.StallSinceMs = 0;
                state.FarStallSinceMs = 0;
                ResetConvWindow(state);
                return;
            }

            MyTerminalBlock block = GameAccess.GetBlockRef(instance);
            MyCubeGrid grid = block?.CubeGrid;
            if (grid == null)
                return;

            // Never touch combat drones, active AI behaviours or WorkArea tasks (Gemini
            // audit 2026-12-22): a grid doing any of those is not a stranded loop,
            // whatever its recorder history. CombatStateActive is the same flag the
            // smooth-flight combat gate uses.
            if (instance.AutomaticBehaviour != null
                || instance.CurrentFlightMode == Sandbox.ModAPI.Ingame.FlightMode.WorkArea
                || grid.GridSystems?.AiBlockSystem?.CombatStateActive == true)
            {
                state.StallSinceMs = 0;
                state.FarStallSinceMs = 0;
                ResetConvWindow(state);
                return;
            }

            var waypoints = instance.Waypoints;
            bool waypointsLoaded = waypoints != null && waypoints.Count > 0;
            // Session-history arming requires a RECORDER path (Gemini audit 2026-12-22,
            // Viktor's "limit it to grids it saw flying a recorder path this session"):
            // a grid that only ever flew a basic-mission/GPS route never earned a
            // recorder replay.
            if (waypointsLoaded && instance.WaypointsFromPathRecorder && state.MissionSeenMs == 0)
                state.MissionSeenMs = NowMs();

            // Mated = docked = healthy loop state (or a deliberate park: both are fine).
            foreach (MySlimBlock slim in grid.CubeBlocks)
            {
                if (slim.FatBlock is MyShipConnector c && c.Other != null)
                {
                    state.StallSinceMs = 0;
                    state.FarStallSinceMs = 0;
                    ResetConvWindow(state);
                    ResetLadder(grid);
                    return;
                }
            }

            object physics = GameAccess.GetPhysics(grid);
            double spd = physics != null ? GameAccess.GetLinearVelocity(physics).Length() : 0.0;
            long nowMs = NowMs();
            long delayMs = (long)(config.LoopStallWatchdogDelaySec * 1000.0);

            // Connector scan (throttled): needed by the far branch (spd <= StrandedSpeedMps)
            // and by the convergence guard (spd < ConvMaxSpeedMps).
            bool convCandidate = waypointsLoaded && spd < ConvMaxSpeedMps;
            if (spd <= StrandedSpeedMps || convCandidate)
            {
                if (state.LastFarScanMs == 0 || nowMs - state.LastFarScanMs >= ScanIntervalMs)
                {
                    state.LastFarScanMs = nowMs;
                    ScanNearestConnector(grid, out state.NearestConnDistM, out state.NearestConnPos, out state.HasNearestConnPos);
                }
            }
            bool farFromConnectors = state.NearestConnDistM > FarStrandRadiusM;

            // === CONVERGENCE GUARD (early divergence, crawl speed) ===
            // Fires while the drone is still MOVING away (1.5-3 m/s), long before the far
            // branch's idle window matures - and while the AP is still healthy enough for a
            // task-level remedy to work. Does not return: the far branch may act later; the
            // per-grid cooldowns stop double-firing.
            // The convergence guard is a recovery path too: never resurrect a grid
            // that has not flown a recorder path during this plugin session.
            if (state.MissionSeenMs != 0 && convCandidate && farFromConnectors && instance.CurrentWaypoint != null)
                ConvergenceGuard(instance, config, grid, state, nowMs, spd);
            else
                ResetConvWindow(state);

            // === FAR strand (any idle stranding beyond the near-strand radius) ===
            // Slow AND no connector within the near-strand radius: the grid is not docked, not
            // approaching and not moving, so it is stranded. Covers mid-air divergence strands
            // (700-1000 m out, recorder path still loaded) and near-base strands alike (e.g.
            // hovering ~100 m short of a connector after a leg). The recorder path is often still
            // loaded, so this runs before the near branch's "path loaded = alive" gate. Like the
            // near branch it requires MissionSeen (review 2026-12-21, hub PR #262): a grid that
            // never flew a path this session is a legitimate park, not a stranding - the old
            // history-free variant replayed recorders on ANY parked grid carrying one (a drone
            // parked on open ground took off by itself after two idle minutes). The sustained
            // window plus the mated/DA/moving exclusions keep it off normal flight; between-legs
            // pauses are brief and near.
            if (spd <= StrandedSpeedMps)
            {
                if (farFromConnectors)
                {
                    // Session-history gate: only grids the plugin saw flying a path this
                    // session are eligible for the far-strand recovery.
                    if (state.MissionSeenMs == 0)
                    {
                        state.FarStallSinceMs = 0;
                        return;
                    }
                    // Near-strand window is irrelevant while far from every connector.
                    state.StallSinceMs = 0;
                    if (state.FarStallSinceMs == 0)
                        state.FarStallSinceMs = nowMs;
                    if (nowMs - state.FarStallSinceMs >= delayMs)
                        RecoverClassified(instance, config, grid, state, nowMs, "far strand (idle)");
                    return;
                }
                state.FarStallSinceMs = 0;
                // A connector is near: the stranding episode is over (mating in progress or a
                // leg pause at a base). Reset the escalation ladder; fall through to the
                // near-strand branch below.
                ResetLadder(grid);
            }
            else
            {
                state.FarStallSinceMs = 0;
            }

            // === NEAR strand (existing behavior) ===
            // Requires a path observed this session: a grid parked near a connector that never
            // flew is a legitimate park, not a stranding, so it is never rescued.
            if (state.MissionSeenMs == 0)
                return;
            // A loaded path means the loop is alive: re-arm the stranded window.
            if (waypointsLoaded)
            {
                state.StallSinceMs = 0;
                return;
            }
            if (spd > StrandedSpeedMps)
            {
                state.StallSinceMs = 0;
                return;
            }

            // Connector proximity, scanned on a throttle: the scan walks neighboring
            // grids and is too expensive for every 10 Hz tick.
            if (state.LastScanMs == 0 || nowMs - state.LastScanMs >= ScanIntervalMs)
            {
                state.LastScanMs = nowMs;
                state.ScanResult = HasNearbyForeignConnector(grid);
            }
            if (!state.ScanResult)
            {
                state.StallSinceMs = 0;
                return;
            }

            if (state.StallSinceMs == 0)
                state.StallSinceMs = nowMs;
            if (nowMs - state.StallSinceMs < delayMs)
                return;
            if (state.LastKickMs != 0 && nowMs - state.LastKickMs < KickCooldownMs)
                return;

            MyTerminalBlock recorder = FindLandingRecorder(grid);
            if (recorder == null)
                return;

            double strandedSec = (nowMs - state.StallSinceMs) / 1000.0;
            state.LastKickMs = nowMs;
            state.StallSinceMs = 0;

            Log.Info(null, "LoopStallWatchdog: grid '{0}' stranded unmated and idle near a connector for {1:F0} s - replaying landing recorder '{2}'.",
                grid.DisplayName, strandedSec, recorder.CustomName != null ? recorder.CustomName.ToString() : "?");

            object comp = recorder.GetType().GetProperty("PathRecorderComponent")?.GetValue(recorder);
            if (comp == null)
                return;
            // Never double-play: a recorder already playing is not stranded.
            object playing = comp.GetType().GetProperty("IsPlaying")?.GetValue(comp);
            if (playing is bool p && p)
                return;
            comp.GetType().GetMethod("Play")?.Invoke(comp, null);
        }
        catch
        {
            // The watchdog must never break the tick it rides on.
        }
    }

    // Convergence guard: sample distance-to-current-waypoint while slow; a sustained
    // monotonic growth (>= ConvGrowM over >= ConvWindowMs, no larger drop-back) while the
    // flight block still claims to be moving to that waypoint is the divergence signature
    // (climb-away crawl, 2026-12-19 captures). Fires the classified recovery immediately -
    // while the AP is still healthy enough for a task-level remedy to work.
    private static void ConvergenceGuard(MyAutopilotComponent instance, IPluginConfig config, MyCubeGrid grid, State state, long nowMs, double spd)
    {
        MyAutopilotWaypoint wp = instance.CurrentWaypoint;
        if (state.ConvWp != null && !ReferenceEquals(state.ConvWp, wp))
            ResetConvWindow(state); // waypoint changed (skip/advance): new baseline
        if (state.ConvWp == null)
        {
            state.ConvWp = wp;
            state.LastConvSampleMs = nowMs;
            state.ConvSamples.Clear();
        }
        if (nowMs - state.LastConvSampleMs < ConvSampleMs)
            return;
        state.LastConvSampleMs = nowMs;

        Vector3D wpPos = wp.RelatedCoordsOriginal;
        double dist = Vector3D.Distance(wpPos, instance.ReferencePosition);

        // Drop-back larger than the tolerance = re-approaching, not diverging: restart.
        if (state.ConvSamples.Count > 0 && dist < state.ConvSamples[state.ConvSamples.Count - 1].Dist - ConvRegressTolM)
        {
            ResetConvWindow(state);
            state.ConvWp = wp;
            state.LastConvSampleMs = nowMs;
        }

        state.ConvSamples.Add((nowMs, dist));
        while (state.ConvSamples.Count > 0 && nowMs - state.ConvSamples[0].Ms > ConvWindowMs)
            state.ConvSamples.RemoveAt(0);

        if (state.ConvSamples.Count < ConvMinSamples)
            return;
        double firstDist = state.ConvSamples[0].Dist;
        double grow = dist - firstDist;
        if (grow < ConvGrowM || firstDist < ConvMinStartDistM)
            return;

        double spanSec = (nowMs - state.ConvSamples[0].Ms) / 1000.0;
        Log.Info(null, "LoopStallWatchdog: grid '{0}' diverging from waypoint ({1:F0} m out, +{2:F0} m over {3:F0} s at {4:F1} m/s crawl) - convergence guard firing.",
            grid.DisplayName, dist, grow, spanSec, spd);
        ResetConvWindow(state);
        RecoverClassified(instance, config, grid, state, nowMs, "divergence crawl");
    }

    private static void ResetConvWindow(State state)
    {
        state.ConvWp = null;
        state.LastConvSampleMs = 0;
        state.ConvSamples.Clear();
    }

    private static void ResetLadder(MyCubeGrid grid)
    {
        if (GridKicks.TryGetValue(grid, out GridKick gk))
            gk.TaskAttempts = 0;
    }

    // Classified far-strand recovery. The remedy depends on WHERE the drone is relative to
    // its loaded path (see header): inside the path domain a recorder replay is the proven
    // micro-remedy; outside it, the local path cannot be re-captured usefully and the AI
    // Basic mission task is the macro recovery (operator-validated 2026-12-20). After
    // MaxTaskInterventions task-level attempts without recovery, escalate to a physical
    // impulse (the paralysis-mode remedy, 2026-12-16).
    private static void RecoverClassified(MyAutopilotComponent instance, IPluginConfig config, MyCubeGrid grid, State state, long nowMs, string reason)
    {
        // Loop-drone identification: every loop configuration carries path recorders (the
        // loop's path source). Random parked grids / NPC ships that happen to carry basic
        // -mission blocks are NOT loop drones - the far branch and the convergence guard
        // must never intervene on them (2026-12-20: two NPC grids - 'Factorum Guard Drone'
        // and 'M2-Barrage', no recorders but one basic-mission block each - got their basic
        // tasks enabled after a restart and started flying foreign missions; the old
        // code silently no-oped on them because it required a landing recorder).
        // Keep the session-history gate in the recovery method as well as at the
        // convergence call site. A recorder block alone does not make a grid a loop drone.
        if (state.MissionSeenMs == 0 || !HasPathRecorder(grid))
            return;

        // Per-grid dedupe (see GridKicks): another autopilot component on this grid may have
        // started a recovery moments ago.
        if (!GridKicks.TryGetValue(grid, out GridKick gk))
        {
            gk = new GridKick();
            GridKicks.Add(grid, gk);
        }
        // Episode reset: a long quiet window means the ladder starts fresh.
        if (gk.LastKickMs != 0 && nowMs - gk.LastKickMs >= EpisodeResetMs)
            gk.TaskAttempts = 0;

        // Cheap gates FIRST: once the far window is mature this runs every tick, and the
        // re-verification below walks the entity graph - it must not run during a cooldown.
        bool impulseBranch = config.LoopStallWatchdogImpulseEscalation && gk.TaskAttempts >= MaxTaskInterventions;
        if (impulseBranch)
        {
            if (gk.LastImpulseMs != 0 && nowMs - gk.LastImpulseMs < ImpulseCooldownMs)
                return;
        }
        else if (gk.LastKickMs != 0 && nowMs - gk.LastKickMs < InterventionCooldownMs)
        {
            return;
        }

        // Re-verify before acting. The cached far reading can be stale: a transient neighbor-grid
        // enumeration miss during the 17:42 weld/mate transition logged "nearest
        // double.MaxValue" for a grid actually welded 5 m from a connector. A fresh mated check
        // plus a fresh scan decide this kick, not the cached window.
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            if (slim.FatBlock is MyShipConnector c && c.Other != null)
            {
                state.FarStallSinceMs = 0;
                Log.Info(null, "LoopStallWatchdog: grid '{0}' mated at far-strand re-check - not stranded, skipping recovery.",
                    grid.DisplayName);
                return;
            }
        }
        ScanNearestConnector(grid, out double confirmDist, out Vector3D confirmPos, out bool hasConfirmPos);
        if (confirmDist <= FarStrandRadiusM)
        {
            state.FarStallSinceMs = 0;
            Log.Info(null, "LoopStallWatchdog: grid '{0}' far-strand re-check found a connector at {1:F1} m - not stranded, skipping recovery.",
                grid.DisplayName, confirmDist);
            return;
        }

        // === Impulse escalation (task-level remedies exhausted) ===
        if (impulseBranch)
        {
            TryImpulseTowardGoal(instance, grid, gk, state, nowMs, reason);
            return;
        }

        // === Classify: inside vs outside the loaded path's domain ===
        Vector3D dronePos = grid.PositionComp.WorldMatrixRef.Translation;
        double minPathDist = MinDistanceToPath(instance, dronePos);

        if (minPathDist > PathDomainM)
        {
            // Outside the path domain (no path loaded, or far from the loaded one). Two sub-cases,
            // told apart by distance to the nearest connector:
            //   - close (< UndockedNearConnM): the drone just undocked from a base it welded at;
            //     the loop must ADVANCE to the other base -> enable the basic mission whose
            //     destination is farthest away (ChooseBasicMission rule 2).
            //   - far: the drone finished a leg and idles SHORT of a base (a basic mission's GPS
            //     endpoint sits ~110-180 m short of the connector); the loop must complete the
            //     MATE here -> fall through to the landing-recorder replay below.
            // Observed 2026-12-20: without this split the recovery re-enabled the "to base"
            // mission at the old base every cycle, stranding the shuttle in a round-trip loop.
            bool nearConn = state.HasNearestConnPos && state.NearestConnDistM < UndockedNearConnM;
            if (nearConn)
            {
                BasicCandidate chosen = ChooseBasicMission(grid, dronePos, out string rule, out string chosenName);
                // Enabling an ALREADY-active task is a no-op that leaves the drone pathless;
                // fall through to the replay in that case instead of returning.
                if (chosen != null && !chosen.Active)
                {
                    // Stop the playing recorder FIRST - a playing recorder reasserts its Task and
                    // overrides the basic mission (one active Task component per grid, 2026-12-18).
                    // Only when a mission enable is actually about to run (review 2026-12-21,
                    // hub PR #262): with no mission block there is no Task slot to free.
                    if (GameAccess.StopPathRecorderPlayback(grid, out string stoppedName, out string stopNote))
                        Log.Info(null, "LoopStallWatchdog: stopped recorder playback '{0}' to free the Task slot ({1}).", stoppedName, stopNote);

                    if (SetAiActivated(chosen.AiComponent, true))
                    {
                        gk.TaskAttempts++;
                        gk.LastKickMs = nowMs;
                        state.FarStallSinceMs = 0;
                        Log.Info(null, "LoopStallWatchdog: grid '{0}' undocked near a connector ({1} m) - enabled AI Basic task '{2}' (rule: {3}) to advance the loop.",
                            grid.DisplayName, state.NearestConnDistM.ToString("F0"), chosenName, rule);
                        return;
                    }
                }
                // No basic-mission block (or activation failed): fall through to the replay.
            }
            // Far from connectors (or advance unavailable): fall through to the landing replay to
            // complete the mate at the base the drone is short of.
        }

        // === In-domain (or fallback): replay the failing / nearest landing recorder ===
        MyTerminalBlock target = FindPlayingRecorder(grid);
        string how = "failing (still playing)";
        if (target == null)
        {
            target = FindNearestLandingRecorder(grid);
            how = "nearest landing";
        }
        if (target == null)
            return;
        // Deactivate any active basic mission once a replay is guaranteed to run (review
        // 2026-12-21, hub PR #262 - the old order deactivated missions even when no
        // recorder was found and the recovery then no-oped): a played recorder and an
        // active mission fight over the single Task slot (observed 2026-12-20: five
        // divergence kicks right after a landing replay with the mission still active).
        DeactivateBasicMissions(grid);

        object comp = target.GetType().GetProperty("PathRecorderComponent")?.GetValue(target);
        if (comp == null)
            return;
        var ct = comp.GetType();
        ct.GetMethod("StopPlay")?.Invoke(comp, null);
        ct.GetMethod("Play")?.Invoke(comp, null);

        gk.TaskAttempts++;
        gk.LastKickMs = nowMs;
        state.FarStallSinceMs = 0;

        string distStr = confirmDist == double.MaxValue
            ? "no connector within scan range"
            : "nearest " + confirmDist.ToString("F0") + " m";
        Log.Info(null, "LoopStallWatchdog: grid '{0}' stranded ({1}, {2} path-domain position) - replaying {3} recorder '{4}' (task attempt {5}/{6}).",
            grid.DisplayName, reason, minPathDist > PathDomainM ? "far" : "near", how,
            target.CustomName != null ? target.CustomName.ToString() : "?", gk.TaskAttempts, MaxTaskInterventions);
    }

    // Loop-drone identification helper (see RecoverClassified): at least one path recorder.
    private static bool HasPathRecorder(MyCubeGrid grid)
    {
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            if (slim.FatBlock != null && slim.FatBlock.GetType().Name == "MyPathRecorderBlock")
                return true;
        }
        return false;
    }

    // Autopilot-enabled gate (review 2026-12-21, hub PR #262): MyAutopilotComponent
    // exposes the AP on/off state as a public Sync<bool> field with an implicit bool
    // conversion; an unreadable value (null field, unexpected state) counts as
    // disabled - the watchdog never acts on a grid it cannot verify.
    private static bool IsAutopilotEnabled(MyAutopilotComponent instance)
    {
        try
        {
            return (bool)instance.AutoPilotEnabled;
        }
        catch
        {
            return false;
        }
    }

    // Deactivate all basic-mission tasks so a recorder replay owns the single Task slot.
    private static void DeactivateBasicMissions(MyCubeGrid grid)
    {
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            MyCubeBlock fat = slim.FatBlock;
            if (fat == null || fat.GetType().Name != "MyBasicMissionBlock")
                continue;
            object ai = ResolveAiComponent(fat);
            if (ai != null && GetBool(ai, "IsActivated"))
            {
                SetAiActivated(ai, false);
                var mtb = fat as MyTerminalBlock;
                Log.Info(null, "LoopStallWatchdog: deactivated basic mission '{0}' to free the Task slot for the replay.",
                    mtb != null && mtb.CustomName != null ? mtb.CustomName.ToString() : "?");
            }
        }
    }

    // Distance formatting that survives the no-path sentinel (MinDistanceToPath returns
    // double.MaxValue - F0 formatting expands it into 300+ digits of log noise).
    private static string FormatDist(double d)
    {
        if (double.IsNaN(d) || d >= double.MaxValue)
            return "with no path loaded";
        return d.ToString("F0") + " m";
    }

    // Physical unstuck: the paralysis mode (AP delta=0 hold + attitude-thruster dead zones,
    // 2026-12-16; far-strand restarts 0/12 against it, 2026-12-19) ignores every task-level
    // remedy. An impulse toward the goal (current waypoint, else nearest connector, else
    // gravity-up) is the proven recovery. Mass-scaled to ImpulseDeltaVMps; applied at the
    // grid position (no torque).
    private static void TryImpulseTowardGoal(MyAutopilotComponent instance, MyCubeGrid grid, GridKick gk, State state, long nowMs, string reason)
    {
        object physics = GameAccess.GetPhysics(grid);
        if (physics == null)
            return;
        double mass = GameAccess.GetMass(physics);
        if (mass <= 0.0)
            return;

        Vector3D dronePos = grid.PositionComp.WorldMatrixRef.Translation;
        Vector3D dir = Vector3D.Zero;
        bool hasDir = false;
        string goal = "gravity-up";
        MyAutopilotWaypoint wp = instance.CurrentWaypoint;
        if (wp != null)
        {
            Vector3D toWp = wp.RelatedCoordsOriginal - dronePos;
            if (toWp.LengthSquared() > 1.0E-12)
            {
                dir = Vector3D.Normalize(toWp);
                hasDir = true;
                goal = "current waypoint";
            }
        }
        if (!hasDir && state.HasNearestConnPos)
        {
            Vector3D toConn = state.NearestConnPos - dronePos;
            if (toConn.LengthSquared() > 1.0E-12)
            {
                dir = Vector3D.Normalize(toConn);
                hasDir = true;
                goal = "nearest connector";
            }
        }
        if (!hasDir)
        {
            Vector3D up = GameAccess.GetGravityUp(instance);
            if (up.LengthSquared() > 0.5)
            {
                dir = Vector3D.Normalize(up);
                hasDir = true;
                goal = "gravity-up";
            }
        }
        if (!hasDir)
            return;

        // Wake a sleeping body: queued forces/impulses are active-only.
        if (grid.Physics != null && !grid.Physics.IsActive)
            grid.ActivatePhysics();

        Vector3 impulse = new Vector3(
            (float)(dir.X * mass * ImpulseDeltaVMps),
            (float)(dir.Y * mass * ImpulseDeltaVMps),
            (float)(dir.Z * mass * ImpulseDeltaVMps));
        Vector3 pos = new Vector3((float)dronePos.X, (float)dronePos.Y, (float)dronePos.Z);

        MethodInfo method = null;
        bool twoArgs = false;
        Type vec3 = typeof(Vector3);
        Type vec3d = typeof(Vector3D);
        // ApplyImpulse lives on the grid's physics body - MyPhysicsBody.ApplyImpulse
        // (Vector3 impulse, Vector3D pos) - NOT on the grid itself. The original search ran
        // against the physics type but required the 2nd param to be Vector3 (it is Vector3D),
        // so it never matched; the first fix then searched the grid hierarchy (wrong type).
        // Search the physics object's hierarchy, accept (Vector3) or (Vector3, Vector3D).
        for (Type t = physics.GetType(); t != null; t = t.BaseType)
        {
            foreach (MethodInfo cand in t.GetMethods(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.DeclaredOnly))
            {
                if (cand.Name != "ApplyImpulse")
                    continue;
                ParameterInfo[] ps = cand.GetParameters();
                if (ps.Length != 1 && ps.Length != 2)
                    continue;
                Type p0 = ps[0].ParameterType.IsByRef ? ps[0].ParameterType.GetElementType() : ps[0].ParameterType;
                if (p0 != vec3)
                    continue;
                if (ps.Length == 2)
                {
                    Type p1 = ps[1].ParameterType.IsByRef ? ps[1].ParameterType.GetElementType() : ps[1].ParameterType;
                    if (p1 == vec3 || p1 == vec3d)
                    {
                        method = cand;
                        twoArgs = true;
                        break;
                    }
                }
                else if (method == null)
                {
                    method = cand;
                    twoArgs = false;
                }
            }
            if (method != null && twoArgs)
                break;
        }
        if (method == null)
        {
            Log.Warning(null, "LoopStallWatchdog: no ApplyImpulse overload found on the grid physics - impulse escalation unavailable.");
            return;
        }

        try
        {
            object[] args;
            if (!twoArgs)
            {
                args = new object[] { impulse };
            }
            else
            {
                Type p1t = method.GetParameters()[1].ParameterType;
                if (p1t.IsByRef) p1t = p1t.GetElementType();
                // Application point = the grid's world position (center of mass) so the
                // impulse produces no torque - the author's documented intent.
                args = p1t == vec3d ? new object[] { impulse, dronePos } : new object[] { impulse, pos };
            }
            method.Invoke(physics, args);
        }
        catch
        {
            return;
        }

        gk.LastImpulseMs = nowMs;
        gk.TaskAttempts = 0; // fresh ladder for the post-impulse episode
        state.FarStallSinceMs = 0;
        Log.Info(null, "LoopStallWatchdog: grid '{0}' still stranded after {1} task interventions ({2}) - applying {3:F1} m/s impulse toward the {4} ({5:F0} kg * {3:F1} m/s).",
            grid.DisplayName, MaxTaskInterventions, reason, ImpulseDeltaVMps, goal, mass * ImpulseDeltaVMps);
    }

    // Minimum distance from the drone to any waypoint of the AP's loaded path. Used to decide
    // inside vs outside the path's domain (a far drone cannot usefully re-capture a local path).
    private static double MinDistanceToPath(MyAutopilotComponent instance, Vector3D dronePos)
    {
        try
        {
            List<MyAutopilotWaypoint> waypoints = instance.Waypoints;
            if (waypoints == null || waypoints.Count == 0)
                return double.MaxValue;
            double min = double.MaxValue;
            for (int i = 0; i < waypoints.Count; i++)
            {
                MyAutopilotWaypoint wp = waypoints[i];
                if (wp == null)
                    continue;
                double d = Vector3D.Distance(wp.RelatedCoordsOriginal, dronePos);
                if (d < min)
                    min = d;
            }
            return min;
        }
        catch
        {
            return double.MaxValue;
        }
    }

    // === AI Basic mission task selection (operator directive 2026-12-20: "the last one
    // active or closest") ===

    private sealed class BasicCandidate
    {
        public MyCubeBlock Block;
        public object AiComponent;
        public bool Active;
        public bool HasEndpoint;
        public Vector3D Endpoint;
        public string Name;
    }

    // Choose the basic-mission task to enable, in order of preference:
    //   1. the currently active one (the loop's current mission - at most one Task component
    //      is active per grid, so "the last active one" is unambiguous);
    //   2. the one whose mission endpoint is closest to the drone (best-effort reflection over
    //      the mission's waypoints - paths enumerate start->end, so the last waypoint-ish
    //      object found is the endpoint);
    //   3. the last basic-mission block in block order (the operator's field-validated
    //      fallback).
    // Returns null when the grid carries no resolvable basic-mission block.
    private static BasicCandidate ChooseBasicMission(MyCubeGrid grid, Vector3D dronePos, out string rule, out string chosenName)
    {
        rule = "?";
        chosenName = "?";
        var candidates = new List<BasicCandidate>();
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            MyCubeBlock fat = slim.FatBlock;
            if (fat == null || fat.GetType().Name != "MyBasicMissionBlock")
                continue;
            object ai = ResolveAiComponent(fat);
            if (ai == null)
                continue;
            var cand = new BasicCandidate
            {
                Block = fat,
                AiComponent = ai,
                Active = GetBool(ai, "IsActivated"),
                Name = (fat as MyTerminalBlock)?.CustomName?.ToString() ?? fat.GetType().Name,
            };
            cand.HasEndpoint = TryGetMissionEndPoint(fat, out Vector3D end);
            if (cand.HasEndpoint)
                cand.Endpoint = end;
            candidates.Add(cand);
        }
        if (candidates.Count == 0)
            return null;

        // Rule 1: the active one.
        foreach (BasicCandidate c in candidates)
        {
            if (c.Active)
            {
                rule = "active AI Basic task";
                chosenName = c.Name;
                return c;
            }
        }

        // Rule 2: FARTHEST mission endpoint. With no basic task active the drone has finished a
        // leg and is idle; the loop must ADVANCE to the OTHER base, so pick the mission whose
        // destination is farthest away (the base the drone is NOT at). Picking the CLOSEST
        // endpoint - as this rule used to - re-selects the mission for the base the drone is
        // already at (its endpoint is the spot-X idle point ~110 m short of the connector),
        // stranding the shuttle in a round-trip loop (observed 2026-12-20). Only when at least
        // two endpoints resolved (a single one says nothing about relative distance).
        int resolved = 0;
        foreach (BasicCandidate c in candidates)
            if (c.HasEndpoint)
                resolved++;
        if (resolved >= 2)
        {
            BasicCandidate best = null;
            double bestDist = -1.0;
            foreach (BasicCandidate c in candidates)
            {
                if (!c.HasEndpoint)
                    continue;
                double d = Vector3D.Distance(c.Endpoint, dronePos);
                if (d > bestDist)
                {
                    bestDist = d;
                    best = c;
                }
            }
            if (best != null)
            {
                rule = "farthest mission endpoint (" + bestDist.ToString("F0") + " m) - advance the loop";
                chosenName = best.Name;
                return best;
            }
        }

        // Rule 3: last in block order.
        BasicCandidate last = candidates[candidates.Count - 1];
        rule = "last basic-mission block";
        chosenName = last.Name;
        return last;
    }

    // Resolve the MyAiBlockComponent on an AI-capable block. The Components container is
    // declared as IMyEntityComponentContainer; its runtime type (MyEntityComponentContainer)
    // is NEITHER generic NOR IEnumerable-implementing - two reflection probes failed silently
    // on 2026-12-20 (generic-argument probing returned nothing; `is IEnumerable` was false -
    // SeMcp's working `foreach` is pattern-based duck typing, not interface enumeration).
    // The interface itself declares TryGet<T>(out T) (SeMcp probes bind through it), and
    // MyAiBlockComponent lives in Sandbox.Game.EntityComponents - already imported here.
    // Resolve the container reflectively (no compile-time dependency on where Components is
    // declared), then bind through the interface. Every failure mode returns null silently.
    private static object ResolveAiComponent(MyCubeBlock block)
    {
        try
        {
            object comps = null;
            const BindingFlags flags = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.DeclaredOnly;
            for (Type t = block.GetType(); t != null; t = t.BaseType)
            {
                PropertyInfo pp = t.GetProperty("Components", flags);
                if (pp != null && pp.CanRead)
                {
                    comps = pp.GetValue(block, null);
                    break;
                }
                FieldInfo fp = t.GetField("Components", flags);
                if (fp != null)
                {
                    comps = fp.GetValue(block);
                    break;
                }
            }
            if (comps is VRage.Game.Components.Interfaces.IMyEntityComponentContainer container)
            {
                if (container.TryGet<MyAiBlockComponent>(out MyAiBlockComponent ai) && ai != null)
                    return ai;
            }
            return null;
        }
        catch
        {
            return null;
        }
    }

    private static bool GetBool(object instance, string propertyName)
    {
        try
        {
            object v = instance.GetType().GetProperty(propertyName)?.GetValue(instance, null);
            return v is bool b && b;
        }
        catch
        {
            return false;
        }
    }

    private static bool SetAiActivated(object aiComponent, bool value)
    {
        try
        {
            PropertyInfo p = aiComponent.GetType().GetProperty("IsActivated");
            if (p == null || !p.CanWrite)
                return false;
            p.SetValue(aiComponent, value, null);
            return true;
        }
        catch
        {
            return false;
        }
    }

    // Resolve a basic-mission block's destination waypoint. Verified live 2026-12-20: the
    // destination lives in the block's MyBasicMissionAutopilot component's m_waypoints list -
    // the LAST waypoint's RelatedCoordsOriginal is the mission endpoint, readable even while
    // the mission is inactive. The old reflection-BFS below never resolved it in the field, so
    // rule 2 never fired and rule 3 always picked the last block in block order - stranding the
    // old-base<->mountain shuttle at the base it was already at. Try the direct path first,
    // then fall back to the BFS. Never throws out.
    private static bool TryGetMissionEndPoint(object block, out Vector3D coords)
    {
        coords = default;
        if (TryGetMissionEndPointDirect(block, out coords))
            return true;
        return TryGetMissionEndPointBfs(block, out coords);
    }

    // Direct path: block.Components -> MyBasicMissionAutopilot (matched by type name; the SE
    // type may be internal, so no compile-time dependency) -> m_waypoints (last item) ->
    // RelatedCoordsOriginal. The container's runtime type is not IEnumerable at compile time
    // but exposes a public GetEnumerator, invoked reflectively here.
    private static bool TryGetMissionEndPointDirect(object block, out Vector3D coords)
    {
        coords = default;
        try
        {
            if (block == null)
                return false;
            object comps = null;
            const BindingFlags flags = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.DeclaredOnly;
            for (Type t = block.GetType(); t != null; t = t.BaseType)
            {
                PropertyInfo pp = t.GetProperty("Components", flags);
                if (pp != null && pp.CanRead)
                {
                    comps = pp.GetValue(block, null);
                    break;
                }
                FieldInfo fp = t.GetField("Components", flags);
                if (fp != null)
                {
                    comps = fp.GetValue(block);
                    break;
                }
            }
            if (comps == null)
                return false;
            object autopilot = null;
            MethodInfo ge = comps.GetType().GetMethod("GetEnumerator");
            if (ge != null)
            {
                object en = ge.Invoke(comps, null);
                MethodInfo moveNext = en?.GetType().GetMethod("MoveNext");
                PropertyInfo cur = en?.GetType().GetProperty("Current");
                while (en != null && moveNext != null && (bool)moveNext.Invoke(en, null))
                {
                    object c = cur?.GetValue(en, null);
                    if (c != null && c.GetType().Name == "MyBasicMissionAutopilot")
                    {
                        autopilot = c;
                        break;
                    }
                }
            }
            if (autopilot == null)
                return false;
            FieldInfo wf = autopilot.GetType().GetField("m_waypoints", BindingFlags.NonPublic | BindingFlags.Instance);
            var list = wf?.GetValue(autopilot) as System.Collections.IList;
            if (list == null || list.Count == 0)
                return false;
            object lastWp = list[list.Count - 1];
            object cr = lastWp?.GetType().GetProperty("RelatedCoordsOriginal")?.GetValue(lastWp);
            if (cr is Vector3D v)
            {
                coords = v;
                return true;
            }
            return false;
        }
        catch
        {
            return false;
        }
    }

    // Best-effort fallback: bounded BFS (depth-capped, iteration-capped) from the block through
    // mission-ish members into waypoint-ish objects, returning the last waypoint coordinates
    // found. SE's mission internals are not a stable public surface, so this may find nothing.
    private static bool TryGetMissionEndPointBfs(object block, out Vector3D coords)
    {
        coords = default;
        try
        {
            if (block == null)
                return false;
            var visited = new HashSet<object>(ReferenceEqualityComparer.Instance);
            var queue = new Queue<(object Item, bool FromBlock)>();
            queue.Enqueue((block, true));
            int dequeued = 0;
            bool found = false;
            while (queue.Count > 0 && dequeued < 150)
            {
                (object Item, bool FromBlock) entry = queue.Dequeue();
                dequeued++;
                object o = entry.Item;
                if (o == null || !visited.Add(o))
                    continue;
                Type t = o.GetType();
                string tn = t.Name;
                // Waypoint-ish object: read its coordinates, do not descend into it.
                if (tn.IndexOf("Waypoint", StringComparison.OrdinalIgnoreCase) >= 0
                    || tn.IndexOf("Vertex", StringComparison.OrdinalIgnoreCase) >= 0
                    || tn.IndexOf("Point", StringComparison.OrdinalIgnoreCase) >= 0)
                {
                    if (TryReadVectorMember(o, out Vector3D c))
                    {
                        coords = c;
                        found = true;
                    }
                    continue;
                }
                if (IsSimpleType(t) || o is string)
                    continue;
                foreach (MemberInfo m in GetInstanceMembers(t))
                {
                    object v;
                    try
                    {
                        v = m is PropertyInfo p ? p.GetValue(o, null) : ((FieldInfo)m).GetValue(o);
                    }
                    catch
                    {
                        continue;
                    }
                    if (v == null)
                        continue;
                    // At block level only follow mission-ish members (avoid wandering into
                    // the grid/entity graph); inside a mission, follow everything.
                    if (entry.FromBlock
                        && m.Name.IndexOf("Mission", StringComparison.OrdinalIgnoreCase) < 0
                        && v.GetType().Name.IndexOf("Mission", StringComparison.OrdinalIgnoreCase) < 0)
                        continue;
                    if (v is System.Collections.IEnumerable en && !(v is string))
                    {
                        int n = 0;
                        foreach (object item in en)
                        {
                            if (item != null)
                                queue.Enqueue((item, false));
                            if (++n >= 24)
                                break;
                        }
                    }
                }
            }
            return found;
        }
        catch
        {
            return false;
        }
    }

    private static bool TryReadVectorMember(object o, out Vector3D coords)
    {
        coords = default;
        bool found = false;
        try
        {
            foreach (MemberInfo m in GetInstanceMembers(o.GetType()))
            {
                Type mt = m is PropertyInfo p ? p.PropertyType : ((FieldInfo)m).FieldType;
                // Vector-ish member: VRage.Math vectors, or any "*Vector*"-named type
                // (object-builder vector structs) - values convert via ToVector3D.
                if (mt != typeof(Vector3D) && mt != typeof(Vector3)
                    && mt.Name.IndexOf("Vector", StringComparison.OrdinalIgnoreCase) < 0)
                    continue;
                object v;
                try
                {
                    v = m is PropertyInfo p2 ? p2.GetValue(o, null) : ((FieldInfo)m).GetValue(o);
                }
                catch
                {
                    continue;
                }
                if (ToVector3D(v, out Vector3D c))
                {
                    coords = c;
                    found = true;
                    // Prefer the canonical waypoint coordinate members; keep scanning for them.
                    string mn = m.Name;
                    if (mn == "RelatedCoordsOriginal" || mn == "Coords" || mn == "Position")
                        return true;
                }
            }
        }
        catch
        {
        }
        return found;
    }

    private static bool ToVector3D(object v, out Vector3D result)
    {
        result = default;
        if (v is Vector3D d)
        {
            result = d;
            return true;
        }
        if (v is Vector3 f3)
        {
            result = new Vector3D(f3.X, f3.Y, f3.Z);
            return true;
        }
        if (v == null)
            return false;
        // Any other vector-ish struct (object-builder vectors, game math types): read X/Y/Z
        // reflectively.
        Type t = v.GetType();
        PropertyInfo px = t.GetProperty("X");
        PropertyInfo py = t.GetProperty("Y");
        PropertyInfo pz = t.GetProperty("Z");
        if (px == null || py == null || pz == null)
            return false;
        try
        {
            double x = Convert.ToDouble(px.GetValue(v, null));
            double y = Convert.ToDouble(py.GetValue(v, null));
            double z = Convert.ToDouble(pz.GetValue(v, null));
            result = new Vector3D(x, y, z);
            return true;
        }
        catch
        {
            return false;
        }
    }

    private static bool IsSimpleType(Type t)
    {
        return t.IsPrimitive || t.IsEnum || t == typeof(string)
            || t == typeof(DateTime) || t == typeof(TimeSpan)
            || t == typeof(Vector3) || t == typeof(Vector3D)
            || t == typeof(decimal);
    }

    private static IEnumerable<MemberInfo> GetInstanceMembers(Type t)
    {
        var seen = new HashSet<string>();
        for (Type ct = t; ct != null && ct != typeof(object); ct = ct.BaseType)
        {
            const BindingFlags flags = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.DeclaredOnly;
            foreach (MemberInfo m in ct.GetMembers(flags))
            {
                if (m is PropertyInfo || m is FieldInfo)
                {
                    string key = m.DeclaringType?.Name + "." + m.Name;
                    if (seen.Add(key))
                        yield return m;
                }
            }
        }
    }

    // The recorder currently playing - the path the autopilot is executing. During a
    // divergence strand this is the failing approach path.
    private static MyTerminalBlock FindPlayingRecorder(MyCubeGrid grid)
    {
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            if (slim.FatBlock == null || slim.FatBlock.GetType().Name != "MyPathRecorderBlock")
                continue;
            try
            {
                object comp = slim.FatBlock.GetType().GetProperty("PathRecorderComponent")?.GetValue(slim.FatBlock);
                if (comp == null)
                    continue;
                object playing = comp.GetType().GetProperty("IsPlaying")?.GetValue(comp);
                if (playing is bool p && p)
                    return slim.FatBlock as MyTerminalBlock;
            }
            catch
            {
                // A malformed recorder never blocks the search for another.
            }
        }
        return null;
    }

    // The landing recorder (path ends on Lock/SwitchLock) whose connector is nearest the grid.
    private static MyTerminalBlock FindNearestLandingRecorder(MyCubeGrid grid)
    {
        Vector3D dronePos = grid.PositionComp.WorldMatrixRef.Translation;
        MyTerminalBlock best = null;
        double bestDist = double.MaxValue;
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            if (slim.FatBlock == null || slim.FatBlock.GetType().Name != "MyPathRecorderBlock")
                continue;
            try
            {
                object comp = slim.FatBlock.GetType().GetProperty("PathRecorderComponent")?.GetValue(slim.FatBlock);
                if (comp == null)
                    continue;
                System.Reflection.FieldInfo wf = comp.GetType().GetField("Waypoints");
                var list = wf?.GetValue(comp) as System.Collections.IList;
                if (list == null || list.Count == 0)
                    continue;
                object last = list[list.Count - 1];
                var actions = last.GetType().GetProperty("Actions")?.GetValue(last) as System.Collections.IEnumerable;
                bool isLanding = false;
                if (actions != null)
                {
                    foreach (object item in actions)
                    {
                        if (item == null)
                            continue;
                        System.Reflection.PropertyInfo ap = item.GetType().GetProperty("ActionId");
                        string aid = ap?.GetValue(item) as string;
                        if (aid == "Lock" || aid == "SwitchLock")
                        {
                            isLanding = true;
                            break;
                        }
                    }
                }
                if (!isLanding)
                    continue;
                if (last.GetType().GetProperty("Coords")?.GetValue(last) is Vector3D wpPos)
                {
                    double d = Vector3D.Distance(wpPos, dronePos);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        best = slim.FatBlock as MyTerminalBlock;
                    }
                }
            }
            catch
            {
                // A malformed recorder never blocks the search for another.
            }
        }
        return best;
    }

    // Minimum distance from the grid to any foreign connector, scanning neighbor grids within
    // FarStrandScanRadiusM, plus the position of that nearest connector (impulse fallback).
    // Distance is double.MaxValue when none is found (i.e. truly far).
    private static void ScanNearestConnector(MyCubeGrid grid, out double nearest, out Vector3D nearestPos, out bool hasPos)
    {
        Vector3D pos = grid.PositionComp.WorldMatrixRef.Translation;
        nearest = double.MaxValue;
        nearestPos = default;
        hasPos = false;
        foreach (var e in MyEntities.GetEntities())
        {
            if (!(e is MyCubeGrid other) || other == grid)
                continue;
            if (Vector3D.Distance(other.PositionComp.WorldMatrixRef.Translation, pos) > FarStrandScanRadiusM)
                continue;
            foreach (MySlimBlock slim in other.CubeBlocks)
            {
                if (slim.FatBlock is MyShipConnector c)
                {
                    double d = Vector3D.Distance(c.PositionComp.WorldMatrixRef.Translation, pos);
                    if (d < nearest)
                    {
                        nearest = d;
                        nearestPos = c.PositionComp.WorldMatrixRef.Translation;
                        hasPos = true;
                    }
                }
            }
        }
    }

    // The recorder whose recorded path ends on a mate-intending toolbar action.
    private static MyTerminalBlock FindLandingRecorder(MyCubeGrid grid)
    {
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            if (slim.FatBlock == null || slim.FatBlock.GetType().Name != "MyPathRecorderBlock")
                continue;
            try
            {
                object comp = slim.FatBlock.GetType().GetProperty("PathRecorderComponent")?.GetValue(slim.FatBlock);
                if (comp == null)
                    continue;
                System.Reflection.FieldInfo wf = comp.GetType().GetField("Waypoints");
                var list = wf?.GetValue(comp) as System.Collections.IList;
                if (list == null || list.Count == 0)
                    continue;
                object last = list[list.Count - 1];
                var actions = last.GetType().GetProperty("Actions")?.GetValue(last) as System.Collections.IEnumerable;
                if (actions == null)
                    continue;
                foreach (object item in actions)
                {
                    if (item == null)
                        continue;
                    System.Reflection.PropertyInfo ap = item.GetType().GetProperty("ActionId");
                    string aid = ap?.GetValue(item) as string;
                    if (aid == "Lock" || aid == "SwitchLock")
                        return slim.FatBlock as MyTerminalBlock;
                }
            }
            catch
            {
                // A malformed recorder never blocks the search for another.
            }
        }
        return null;
    }

    private static bool HasNearbyForeignConnector(MyCubeGrid grid)
    {
        Vector3D pos = grid.PositionComp.WorldMatrixRef.Translation;
        foreach (var e in MyEntities.GetEntities())
        {
            if (!(e is MyCubeGrid other) || other == grid)
                continue;
            if (Vector3D.Distance(other.PositionComp.WorldMatrixRef.Translation, pos) > GridScanRadiusM)
                continue;
            foreach (MySlimBlock slim in other.CubeBlocks)
            {
                if (slim.FatBlock is MyShipConnector c
                    && Vector3D.Distance(c.PositionComp.WorldMatrixRef.Translation, pos) <= ConnectorScanRadiusM)
                    return true;
            }
        }
        return false;
    }

    private static long NowMs() =>
        Stopwatch.GetTimestamp() * 1000 / Stopwatch.Frequency;
}