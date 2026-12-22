using System.ComponentModel;

namespace Shared.Config;

public interface IPluginConfig : INotifyPropertyChanged
{
    // Master switch: when false, all patches become no-ops
    bool Enabled { get; set; }

    // --- Smooth flight (replaces bang-bang thrust with proportional control) ---
    // Inactive when collision avoidance modified the path, the drone is a combat AI
    // drone, or in WorkArea mode. Precision (docking) mode is smoothed too.
    bool SmoothFlight { get; set; }

    // Bypass smooth flight while precision (docking/PRE) mode is on: traversal legs
    // (PRE off) get proportional control; docking legs (PRE on) fall back to vanilla
    // bang-bang + DockingAssist + guards. Default ON.
    bool SmoothFlightBypassInDockingMode { get; set; }

    // Velocity gain (1/s). Higher = snappier speed tracking, lower = smoother.
    double SmoothFlightGain { get; set; }

    // Comfortable deceleration (m/s^2) used for the final-waypoint approach curve.
    double SmoothFlightBrakeDecel { get; set; }

    // Gentler deceleration (m/s^2) used for the approach curve on intermediate waypoints,
    // so every waypoint is passed as a turn instead of an orbit at cruise speed.
    double SmoothFlightApproachDecel { get; set; }

    // Cap on commanded acceleration (m/s^2).
    double SmoothFlightMaxAccel { get; set; }

    // --- AI Basic (non-recorder) waypoint traversal ---
    // Speed policy for plain AI Basic paths (WaypointsFromPathRecorder == false); recorder
    // paths keep their own profile. Middle waypoints are flown through at a turn-limited
    // pass speed, the start waypoint gets a gentle coast, and the end waypoint decelerates
    // to a stop (no coast-through). All hot-reloadable.

    // Ceiling on a middle waypoint's fly-through pass speed (m/s).
    double SmoothFlightBasicMiddleMaxPassMps { get; set; }

    // Floor on a tight-hairpin pass speed (m/s) when the backward stoppability pass would
    // otherwise demand an unrealistically slow cornering speed.
    double SmoothFlightBasicMiddleMinPassMps { get; set; }

    // Pass-speed cap (m/s) for the first (start) waypoint - a gentle coast, not a hard stop.
    double SmoothFlightBasicStartPassMps { get; set; }

    // Turn time budget (s) used to limit per-waypoint cornering speed on fly-through legs.
    double SmoothFlightBasicTurnTimeBudgetS { get; set; }

    // End waypoint: distance (m) short of the waypoint where deceleration reaches ~0 before
    // the final creep closes the gap.
    double SmoothFlightBasicEndStopMarginM { get; set; }

    // End waypoint: steady creep speed (m/s) inside the stop margin that closes the last
    // metres so vanilla's reach-trigger fires at ~this speed (no velocity-gated chatter).
    double SmoothFlightBasicEndCreepMps { get; set; }

    // Restrict smooth flight to player-owned grids. When true, a grid is only smoothed if at
    // least one of its owners resolves to a known human player, so NPC / mod / faction ships
    // (e.g. patrolling escorts) keep vanilla flight. When false (default), any safe autopilot
    // grid is smoothed regardless of owner (the historical behavior).
    bool SmoothFlightPlayerOnly { get; set; }

    // --- Terrain lookahead (proactive transit climb, part of smooth flight) ---
    // Sample the planet height along the flight line and add a proportional climb when
    // terrain rises into it (obstruction semantics — designed descents and low waypoints
    // are not fought). Complements the reactive vanilla min-height band with warning
    // distance at speed. Transit legs only: skipped on the final waypoint and while
    // collision avoidance has the path.
    bool SmoothFlightTerrainLookahead { get; set; }

    // Lookahead horizon (seconds of travel); corridor = current speed x this, clamped
    // to 60-2500 m. Warning distance comes from this corridor.
    double SmoothFlightTerrainLookaheadSec { get; set; }
    bool DockAssistGroundPopRetry { get; set; }
    bool DockAssistTerminalYawGate { get; set; }

    // Graze buffer (m): demand starts when terrain is within this distance of the flight
    // line, ramps to full over max(4x buffer, 100 m) of depth below it.
    double SmoothFlightTerrainClearanceM { get; set; }
    bool RecorderOrientationTracking { get; set; }

    bool LoopStallWatchdog { get; set; }

    double LoopStallWatchdogDelaySec { get; set; }

    // Loop-stall watchdog last-resort recovery tier: a mass-scaled physical impulse to wake a
    // paralysis-mode grid after the task-level remedies are exhausted. Default OFF (conservative).
    bool LoopStallWatchdogImpulseEscalation { get; set; }

    // --- Waypoint stall watchdog ---
    // Force-advances a recorder waypoint (playing its action, e.g. connector Lock)
    // when the drone has made no progress near it for the timeout duration.
    bool StallGuard { get; set; }

    // No-progress duration (ms) before force-advancing.
    int StallGuardTimeoutMs { get; set; }

    // Only act when within this distance (m) of the current waypoint.
    double StallGuardRadiusM { get; set; }

    // Also play waypoint actions when vanilla stuck-detection skips a waypoint
    // (vanilla skips them silently; this restores them for recorder paths).
    bool StallGuardPlayActionsOnVanillaSkip { get; set; }

    // --- Terminal docking assist ---
    // Takes over the final approach to a connector so the vanilla autopilot's
    // precision-retreat oscillation (which deadlocks meters short of the connector)
    // cannot start. Drives the DOCKING CONNECTOR — not the position-reference block —
    // onto the target with a retreat-free proportional controller, then fires the
    // connector Connect once it has detected and is within lock distance.
    bool DockingAssist { get; set; }

    // Engage only when the grid is within this distance (m) of the final waypoint.
    double DockingAssistTriggerRadiusM { get; set; }

    // Bailout radius (m): while engaged, release the takeover if the grid drifts
    // beyond this distance from the final waypoint. Runaway backstop — hysteresis
    // otherwise holds the takeover regardless of distance. Clamped to at least
    // the trigger radius.
    double DockingAssistBailoutRadiusM { get; set; }

    // Maximum closing speed (m/s) toward the docking target.
    double DockingAssistApproachSpeedMps { get; set; }

    // Fire Connect once the docking connector is within this distance (m) of a
    // detected target connector (and not already locked).
    double DockingAssistLockDistanceM { get; set; }

    // Whether DockingAssist fires the connector Connect itself to complete the weld
    // once a target is detected and within lock distance. True (default): the plugin
    // guarantees the lock — Connect is idempotent, a no-op if SE's detection-range
    // auto-dock or a recorded waypoint action already welded. False: approach only;
    // leave the lock to SE, a recorded waypoint action, or an in-game EventController.
    bool DockingAssistAutoLock { get; set; }
    // Enforce the first waypoint's recorded orientation from path start (vanilla only
    // enforces recorded orientation from index 1 on, so the pose carried into wp0 sticks
    // through the first leg). Independent of DockingAssist.

    // --- Delayed action freeze guard ---
    // Clears a waypoint action that was queued but never executed (the vanilla
    // toolbar chain can throw and leave the autopilot frozen permanently).
    bool FreezeGuard { get; set; }

    // Grace period (ms) past the activation time before clearing.
    int FreezeGuardMarginMs { get; set; }

    // Extra log lines (member resolution, state resets, skip restores).
    bool VerboseLogging { get; set; }
}
