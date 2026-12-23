using System;
using System.Runtime.CompilerServices;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Cube;
using Sandbox.Game.EntityComponents;
using Sandbox.Game.GameSystems;
using Sandbox.Game.Multiplayer;
using Sandbox.ModAPI.Ingame;
using Shared.Config;
using Shared.Logging;
using VRageMath;

namespace AiFlightImprovements.Patches;

// Terminal connector-docking assist.
//
// Vanilla recorder-driven approaches deadlock meters short of a connector: recorded
// waypoints carry ForceRotation, and near the destination the autopilot alternates
// between "align" and "back off toward the previous waypoint" (precision retreat), so
// the drone oscillates and the connector never reaches detection range. When enabled,
// this takes over the final leg: on the LAST waypoint of a recorder path, within
// DockingAssistTriggerRadiusM, it drives the DOCKING CONNECTOR — not the
// position-reference block — onto the target, compensating the connector's offset from
// the reference so the lever arm cannot misplace it. Once the connector has detected a
// target and is within DockingAssistLockDistanceM, it fires Connect.
//
// Engagement is hysteretic: the radius only gates the FIRST takeover on a waypoint. From
// then on it stays engaged on that waypoint until the connector locks or the autopilot
// leaves the final waypoint. Without this, the arrival retreat-momentum carries the drone
// back outside the radius, it disengages, vanilla retreat resumes, and it never closes.
// The hold is bounded by a bailout radius: if the grid ever ends up far outside the
// trigger zone, the takeover is released and vanilla resumes, so a control fault can
// never fly the drone away indefinitely.
//
// Actuation: the game's own autopilot dampener channel (proven by decompiling 1.211).
//
//   * MyAutopilotComponent.AutoPilotControlThrust is consumed SIGN-ONLY. In
//     MyEntityThrustComponent.ComputeAiThrust the per-axis command magnitude cancels
//     itself out of the delivered thrust (vector8*vector10 == available max regardless
//     of the commanded ratio), so APctl is bang-bang: any non-zero per-axis sign drives
//     the full gravity-compensated available maximum on that axis. Magnitude-based
//     closed-loop trims on APctl therefore cannot work — observed as the "engage kick"
//     that fled the dock at ~26 m/s^2 (~800 kN on a 30 t drone).
//
//   * With APctl == Vector3.Zero the same ComputeAiThrust reduces to the dampener term
//     only: F = -2*m*(v - v_ref) - m*g, i.e. net acceleration = -2*(v - v_ref) — a
//     gravity-compensated analog velocity controller with gain 2/s, applied through the
//     game's own battle-tested force path (queued AddForce at the center of mass,
//     applied right before the solver step). AutoPilotDampeningReferenceVelocity is a
//     public property, and the dampeners are un-disableable by design (the APctl setter
//     re-arms them on every write; the property's own accessors force it true).
//
//   * Raw MyPhysicsBody.AddForce with applyImmediately:true — the previous approach —
//     is a phase error: the game only ever applies forces from MyPhysics.Simulate()'s
//     QueuedForces dequeue (right before the solver); an immediate call from the
//     update phase lands after the step and is dropped (and a world-space position
//     passed where the local CoM belongs adds a garbage lever arm). It also correlates
//     with grids sticking in a frozen, force-free coast state. Do not reintroduce it.
//
// So the controller only has to produce a desired WORLD velocity each tick (approach
// profile toward the connector); the game converts it to exact, gravity-compensated
// thrust. No trim integrator, no thrust estimates, no physics reflection: the command
// -> force mapping is the game's own and needs no learning. vref is cleared on every
// takeover end (bailout, lock, waypoint change, error, feature disabled) so a stale
// reference velocity can never keep driving the grid after the assist lets go.
//
// Invoked from SmoothThrustPatch.UpdateThrustPrefix (single UpdateThrust hook, so this
// and smoothing never fight over AutoPilotControlThrust). Scope mirrors the other
// autopilot features: recorder paths only, never combat AI, never WorkArea, never a
// custom movement function. Any internal error falls back to vanilla (returns false).
internal static class DockingAssist
{
    private const double BrakeDecel = 0.5;
    private const long ConnectRetryMs = 1500;
    private const long VerboseLogMs = 2000;

    // Terminal two-phase threshold: while the connector-target error still has more than
    // this much perpendicular (off-axis) component AND some axial component, cancel the
    // perpendicular part first so the closing move stays on the mating axis.
    private const double AlignPerpThresholdM = 0.5;

    // Contact stall detector: gap must shrink at least this much per check window, and the
    // window itself is this long. Thrust above 1 kN distinguishes "jammed on structure"
    // from "nothing is happening".
    private const long StallCheckMs = 6000;
    private const double StallShrinkToleranceM = 0.15;
    private const double StallThrustN = 1000.0;

    // Hold-and-retry on a contact stall: bounded back-off + re-approach before the
    // graceful-miss release. An unattended loop beats a stranded one; the hold timeout
    // is raised to match (engage-to-release can now span several retry cycles).
    private const int TerminalMaxRetries = 3;
    private const long TerminalBackoffMs = 1500;
    private const double TerminalBackoffSpeedMps = 1.0;

    // Post-path hold: how long the assist keeps driving a mid-mate takeover after the
    // recorder path ended (waypoint gone), waiting for the weld to land. Bounded so a
    // hopeless geometry can never keep the drone pressed against a base indefinitely.
    private const long HoldMaxMs = 120000;

    // Standoff distance on the target connector's axis where the axis-align phase parks
    // the ship before the axial close begins.
    private const double TerminalAxisStandoffM = 8.0;

    // The axis-align standoff and the yaw-rotation phase were invented against HOT
    // arrivals (wedge at 3.3 m). With feasible-stop planning the drone now arrives slow,
    // and those phases themselves caused the observed regressions: closing from the wrong
    // side of the connector plane and a 90-deg yaw that survived the rotation phase
    // (vanilla AP attitude control fights the nudge). Disabled behind this flag; the
    // terminal phase is plain closing along the recorded approach again. Re-enable only
    // with evidence that wedge-on-slow-arrival returns.
    private const bool TerminalAlignPhases = false;

    private static IPluginLogger Log => Shared.Plugin.Common.Logger;

    private sealed class State
    {
        public long LastConnectMs;
        public long LastVerboseMs;
        public long LastDbgMs;
        public MyAutopilotWaypoint EngagedWaypoint;
        public long EngagedSinceMs;
        public long LastDriveMs;

        // Undetected docking target on a neighboring grid (found by proximity to the
        // final waypoint), used to aim the connector before SE detection fires.
        public MyShipConnector DockTarget;

        // Ship-side connector chosen for this engagement (the one nearest the aim target).
        // Cached so the pick cannot flip mid-approach as the grid rotates.
        public MyShipConnector Pick;

        // Ship-side connector named by the recorded final waypoint's toolbar action
        // ("connector 2 - Lock"); resolved once per engagement, deterministic.
        public MyShipConnector Intended;
        // The connector the engagement actually picked; HoldTerminal keeps driving on it
        // even when neither the recorded Lock intent nor a proximity re-scan can find it
        // (the drone's own connector sits meters off the base-side waypoint, outside the
        // re-scan radius - a connector-null release there ping-ponged the handoff).
        public MyShipConnector HeldConnector;

        // ActionId (Lock/SwitchLock) that named the intended connector - diagnostics only.
        public string IntendedActionId;

        // Cached position of the engaged final waypoint. Survives the path ending (the
        // waypoint object goes away with it) so the post-path hold can keep aiming.
        public Vector3D EngagedWpPos;

        // One-shot post-path-hold diagnostic.
        public bool HoldLogged;

        // One-shot axis-align diagnostic.
        public bool AlignLogged;
        public long LastYawLogMs;

        // One-shot takeover diagnostics (intended-connector line + axis-opposition warning).
        public bool TakeoverLogged;

        // Contact stall detector state (gap sample per StallCheckMs window).
        public long LastStallMs;
        public double LastStallDist;

        // Hold-and-retry: attempts consumed on hull-contact stalls and the end timestamp
        // of the current backoff window (0 = not backing off).
        public int RetryAttempts;
        // Ground-pop retry state: final stall on a grounded block climbs clear once, then
        // re-approaches; a second stall releases to vanilla as before.
        public long PopUntilMs;
        public bool GroundPopped;
        // Terminal yaw gate: first-hold timestamp of the current engage; the gate stands
        // down after 15 s so a grounded ship that cannot rotate is never held forever.
        public long YawGateStartMs;
        // Nose-vs-target-bearing angle in degrees, refreshed every drive tick; the weld
        // attempt refuses to fire while the ship is misaligned (a 103 deg-off Connect
        // produced a constraint that could not hold - "welded" then instantly apart).
        public double LastNoseOffDeg;
        // Yaw-gate rotation tracking: best angle seen since engage and when it last
        // improved; a 6 s plateau while far off triggers the mating-frame snap.
        public double BestYawAngle = 99.0;
        public long LastYawImproveMs;
        // Set when the engage-time dot check found intended and aim-target connector
        // axes not opposed: the engage releases WITHOUT pressing in (2026-12-20: a
        // misaligned arrival cannot mate - Connect fires forever at 1.75-2.00 m with
        // Other=null, the stall/backoff/ground-pop grind ran 2+ hours on 2026-12-19).
        public bool MisalignedEngage;
        // Misaligned-release cooldown: no re-engagement before this timestamp. The
        // playback stop that empties the path is queued on the main thread and can lag
        // a tick or two (and the prefix may run on a worker thread); if it ever fails,
        // this bounds the engage/release cycle instead of ping-ponging at tick rate.
        public long MisalignedReleaseUntilMs;
        // Name of the path recorder whose playback the assist stopped for the terminal
        // mate; re-triggered on an aborted release (never after a weld - the loop's own
        // connector event starts the next leg and a second playback would tug-of-war).
        public string RecorderStopped;
        // True while a deferred stop/resume is queued on the main thread. The toggle may
        // not run from the UpdateThrust prefix: parallel UpdateAutopilot reads the same
        // component on worker threads and an NRE there killed the server (14:56:02).
        public bool BlockYieldQueued;
        // EnsurePlaybackStopped re-check queue state (Gemini audit 2026-12-22): the
        // handoff contract's re-stop is main-thread dispatched like the initial stop,
        // with a queue flag + 500 ms throttle so a re-triggered playback cannot spam
        // the main-thread queue from the 10 Hz tick.
        public bool EnsureStopQueued;
        public long LastEnsureStopMs;
        // 1 Hz drive-trace stamp (terminal law was a telemetry blind spot while driving:
        // the short-range dbg lines never fired at standoff, so the 08:33 stall window
        // recorded nothing but the stall detector's own lines).
        public long LastTraceMs;
        public long RetryBackoffUntilMs;
    }

    private static readonly ConditionalWeakTable<MyAutopilotComponent, State> States =
        new ConditionalWeakTable<MyAutopilotComponent, State>();

    // Another flight task must take priority over an existing docking takeover. The
    // non-recorder check is limited to a loaded path: an empty path is the normal
    // signature of this assist's own recorder handoff and must keep holding.
    private static bool HasForeignTask(MyAutopilotComponent instance)
    {
        if (SmoothThrustPatch.IsGridCombatActive(instance)) return true;
        if (instance.AutomaticBehaviour != null) return true;
        if (instance.CurrentFlightMode == FlightMode.WorkArea) return true;
        if (GameAccess.CustomMovementFunction.GetValue(instance) != null) return true;

        var waypoints = instance.Waypoints;
        return !instance.WaypointsFromPathRecorder && waypoints != null && waypoints.Count > 0;
    }

    private static bool ReleaseIfForeignTask(MyAutopilotComponent instance, State state)
    {
        if (state.EngagedWaypoint == null || !HasForeignTask(instance)) return false;
        // The new task owns the autopilot; do not restart the old recorder over it.
        Release(state, instance, false);
        return true;
    }

    // Returns true when docking took over (the caller must skip vanilla UpdateThrust).
    // Returns false to fall through to vanilla/smoothing.
    public static bool TryDock(MyAutopilotComponent instance, IPluginConfig config)
    {
        try
        {
            // Combat AI must also prevent a new takeover, not only release an old one.
            if (SmoothThrustPatch.IsGridCombatActive(instance))
            {
                if (States.TryGetValue(instance, out State combatState)
                    && combatState.EngagedWaypoint != null)
                    Release(combatState, instance, false);
                return false;
            }

            // Other flight tasks take priority over an existing takeover.
            if (States.TryGetValue(instance, out State foreignTaskState)
                && ReleaseIfForeignTask(instance, foreignTaskState))
                return false;

            // Mid-mate hold takes priority over every gate below: SE disables the AP the
            // moment the path ends, so the !AutoPilotEnabled gate would otherwise hide a
            // takeover that is still closing (and leave its vref behind). Evaluate the
            // hold first; when a live path is loaded (new leg or waypoint hiccup) fall
            // through - the normal path hands over and clears the old takeover's vref.
            if (States.TryGetValue(instance, out State earlyHold) && earlyHold.EngagedWaypoint != null)
            {
                MyAutopilotWaypoint holdWp = instance.CurrentWaypoint;
                System.Collections.Generic.List<MyAutopilotWaypoint> holdList = instance.Waypoints;
                bool onLiveFinalWp = holdWp != null && holdList != null && holdList.Count > 0
                    && holdList[holdList.Count - 1] == holdWp;
                bool pathLoaded = holdList != null && holdList.Count > 0;
                if (!onLiveFinalWp && !pathLoaded)
                    return HoldTerminal(instance, config, earlyHold);
            }

            // Misaligned-release cooldown (see State.MisalignedReleaseUntilMs): a misaligned
            // arrival released without pressing in must not re-engage at tick rate while the
            // queued playback stop is still in flight - or at all, if it ever fails.
            if (States.TryGetValue(instance, out State cooldownState)
                && cooldownState.MisalignedReleaseUntilMs > NowMs())
                return false;

            if (!instance.WaypointsFromPathRecorder)
            {
                // Stopping the recorder playback for the terminal mate clears the path
                // source and flips this flag - an engaged DA-owned terminal must survive
                // its own handoff instead of being released (and re-triggering playback)
                // in a ping-pong. Hold the same closing law until weld or abort.
                if (States.TryGetValue(instance, out State ownHold) &&
                    ownHold.EngagedWaypoint != null && ownHold.RecorderStopped != null)
                    return HoldTerminal(instance, config, ownHold);
                return false;
            }
            if (instance.AutomaticBehaviour != null) return false;
            if (instance.CurrentFlightMode == FlightMode.WorkArea) return false;
            if (!(bool)instance.AutoPilotEnabled) return false;
            if (GameAccess.CustomMovementFunction.GetValue(instance) != null) return false;

            MyAutopilotWaypoint waypoint = instance.CurrentWaypoint;
            if (waypoint == null)
            {
                // Path ended (waypoints cleared) - but a takeover may still be mid-mate:
                // the recorder's arrival radius on the final waypoint can fire before SE
                // detection or the recorded Lock action completes the weld (observed:
                // closing abandoned at 2.4-3.5 m and the weld only landed because the
                // stale vref happened to press the drone onto the base). Hold the same
                // closing law until the weld lands, the drone bails out, or the hold
                // times out - then release cleanly. Never hold without an active
                // engagement, and never touch a vref this takeover did not set.
                if (!States.TryGetValue(instance, out State hold) || hold.EngagedWaypoint == null)
                    return false;
                return HoldTerminal(instance, config, hold);
            }

            System.Collections.Generic.List<MyAutopilotWaypoint> waypoints = instance.Waypoints;
            if (waypoints.Count == 0 || waypoints[waypoints.Count - 1] != waypoint) return false;

            MyTerminalBlock block = GameAccess.GetBlockRef(instance);
            MyCubeGrid grid = block?.CubeGrid;
            if (grid == null) return false;

            if (!States.TryGetValue(instance, out State state))
            {
                state = new State();
                States.Add(instance, state);
            }

            Vector3D refPos = instance.ReferencePosition;
            Vector3D waypointPos = waypoint.RelatedCoordsOriginal;

            // The recorded final waypoint's toolbar action can name the connector the path
            // intends to lock ("connector 2 - Lock"): deterministic, and immune to a second
            // connector sitting nearer the waypoint. Resolved once per engagement.
            if (state.Intended == null || state.Intended.CubeGrid != grid)
                state.Intended = ResolveIntendedConnector(grid, waypoint, state);
            MyShipConnector intended = state.Intended;

            MyShipConnector connector = intended ?? FindDockingConnector(grid, waypointPos);
            if (connector == null) return false;

            // Engagement gate: take over only when the path actually intends a mate - the
            // final waypoint's recorded toolbar action names a connector with Lock or
            // SwitchLock (Unlock is un-mate intent and never counts), or a constraint
            // already exists mid-mate. Without this, ANY recorder leg whose final waypoint
            // sits near a dock connector gets "helpfully" closed back onto it: observed on
            // the two-base test loop, a departure leg (no Lock action) had the assist fly
            // the drone BACK onto the base it had just left and re-weld it there, trapping
            // the loop until the next disconnect.
            if (intended == null && connector.Other == null) return false;

            // Release the assist once the docking job is done. "Done" = the connector is fully
            // welded (IsConnected). With auto-lock OFF, SE's constraint alone (IsLocked) is enough
            // to hand off — SE's detection-range auto-dock, a recorded waypoint action, or an
            // in-game EventController finishes the weld. With auto-lock ON we hold engagement until
            // welded so MaybeLock can fire Connect to complete it.
            IMyShipConnector scripted = connector as IMyShipConnector;
#pragma warning disable CS0618 // IsLocked is obsolete, but Status has no direct "locked" sentinel here
            bool welded = scripted != null && scripted.IsConnected;
            bool seHasIt = scripted != null && scripted.IsLocked && !config.DockingAssistAutoLock;
#pragma warning restore CS0618
            if (welded || seHasIt)
            {
                Release(state, instance);
                return false;
            }

            // Hysteresis: the trigger radius only gates the FIRST takeover on a waypoint.
            // Once engaged, stay engaged on it regardless of distance (until lock/waypoint
            // change) so arrival retreat-momentum cannot bounce us back to vanilla — but
            // bound the hold with a bailout radius so a control fault can never fly the
            // drone away indefinitely.
            double distToWp = Vector3D.Distance(waypointPos, refPos);
            if (state.EngagedWaypoint != waypoint)
            {
                // Release OUR previous takeover (if any) before re-evaluating. Never
                // touch a vref we did not set — external users (e.g. character-riding
                // dampening references) own theirs.
                if (state.EngagedWaypoint != null) ClearVref(instance);
                state.EngagedWaypoint = null;
                if (distToWp > config.DockingAssistTriggerRadiusM) return false;

                // Speed-aware engage: closing inside the engage radius faster than the
                // assist can stop only overshoots and touches down (observed: 60 m/s
                // passages at the basic-mission handoff waypoint followed by a ground
                // strike). Require the ship to be stoppable inside ~80% of the remaining
                // distance at the assist's braking capability before taking over; until
                // then the smoothing curve/hold brakes first and the assist engages once
                // slow enough to close cleanly.
                object engagePhysics = GameAccess.GetPhysics(grid);
                if (engagePhysics != null)
                {
                    Vector3D engageVel = GameAccess.GetLinearVelocity(engagePhysics);
                    double engageStopDist = engageVel.LengthSquared() / (2.0 * 8.0);
                    if (engageStopDist > distToWp * 0.8) return false;
                }

                // Defensive guards against stale takeovers: a completed mission's final
                // waypoint can be re-targeted by the autopilot — observed minutes after a
                // weld (drone still docked) and seconds after a launch disconnect (drone
                // climbing away) — re-engaging the assist on a stale 1/1 waypoint list.
                // A genuine terminal approach is an UNMATED grid CLOSING on the waypoint;
                // once takeover lands, the engaged hold below is unaffected by either.
                if (IsMatedAnywhere(grid)) return false;
                object takeoverPhysics = GameAccess.GetPhysics(grid);
                if (takeoverPhysics != null)
                {
                    Vector3D vel = GameAccess.GetLinearVelocity(takeoverPhysics);
                    Vector3D toWp = waypointPos - refPos;
                    double toWpLen = toWp.Length();
                    if (toWpLen > 1.0E-06 && Vector3D.Dot(vel, toWp) <= 0.05 * toWpLen)
                        return false; // not closing on the waypoint (stationary or moving away)
                }

                state.EngagedWaypoint = waypoint;
                state.HeldConnector = connector;
                state.EngagedWpPos = waypointPos;
                state.EngagedSinceMs = NowMs();
                state.LastDriveMs = NowMs();
                state.DockTarget = null;
                state.Pick = null;
                state.Intended = null;
                state.TakeoverLogged = false;
                state.HoldLogged = false;
                state.AlignLogged = false;
                state.LastStallMs = 0;
                state.RetryAttempts = 0;
                state.RetryBackoffUntilMs = 0;
                state.GroundPopped = false;
                state.PopUntilMs = 0;
                state.YawGateStartMs = 0;
                state.BestYawAngle = 99.0;
                state.LastYawImproveMs = NowMs();
                state.MisalignedEngage = false;
                state.LastEnsureStopMs = 0;
                // Attitude aim baseline: vanilla UpdateGyro early-returns (freezes the
                // attitude) inside the current waypoint's radius, and the recorder only
                // enforces recorded orientations at index > 0 - so whatever pose the ship
                // carries into the path sticks through the terminal creep (observed: whole
                // landing phase crab-walked at the course-change angle, hull on the wrong
                // side of the connector). LookAtPosition disables that freeze and aims the
                // nose; refined to the intended connector once resolved, cleared by Release.
                instance.LookAtPosition = waypointPos;
                Log.Info(null, "DockingAssist: engaging final approach (wp {0}/{1}, {2:F1} m out, approach {3:F2} m/s).",
                    waypoints.IndexOf(waypoint) + 1, waypoints.Count, distToWp, config.DockingAssistApproachSpeedMps);
            }
            else if (distToWp > Math.Max(config.DockingAssistBailoutRadiusM, config.DockingAssistTriggerRadiusM))
            {
                Release(state, instance);
                Log.Info(null, "DockingAssist: disengaging ({0:F0} m out exceeds the bailout radius; handing back to vanilla).", distToWp);
                return false;
            }

            MyEntityThrustComponent thrust = instance.ThrustComp;
            if (thrust == null || !thrust.Enabled)
            {
                Release(state, instance);
                return false;
            }

            // Aim at the ACTUAL dock connector, not just the waypoint: the recorded final
            // waypoint can sit a couple of meters from the connector, and SE only lets two
            // connectors detect (and then Connect) once they are genuinely close. Scan
            // neighboring grids for the connector nearest the waypoint and use it as the
            // aiming target until SE detection supplies one. Only runs while engaged.
            MyShipConnector aimTarget = connector.Other ?? FindNearbyDockTarget(grid, waypointPos, state, intended);

            // No recorded intent and no constraint yet: pick the ship-side connector that can
            // actually mate with the aim target (nearest IT), not merely nearest the waypoint.
            if (intended == null && connector.Other == null && aimTarget != null)
                connector = ChooseConnectorAimedAtTarget(grid, aimTarget, state);

            if (!state.TakeoverLogged)
            {
                state.TakeoverLogged = true;
                if (intended != null)
                {
                    Log.Info(null, "DockingAssist: intended connector resolved from the recorded waypoint action ({0}); keying the approach to it.",
                        state.IntendedActionId ?? "?");
                    if (aimTarget != null)
                    {
                        double dot = Vector3D.Dot(intended.PositionComp.WorldMatrixRef.Forward, aimTarget.PositionComp.WorldMatrixRef.Forward);
                        state.MisalignedEngage = dot > -0.3;
                        if (dot > -0.3)
                        {
                            // Misaligned arrival (2026-12-19/20 evidence): the axes meet ~90 deg
                            // off - Connect fires every 1.5 s at 1.75-2.00 m but never locks
                            // (Other=null), the gap freezes, and the stall/backoff/ground-pop
                            // grind ran 2+ hours on a geometry that can never mate. Release
                            // WITHOUT pressing in. When the watchdog is enabled, stop playback
                            // on the main thread so it can replay a fresh approach. With the
                            // watchdog off, leave the recorder running: releasing the assist
                            // must hand control back to vanilla rather than strand a pathless drone.
                            Log.Info(null, "DockingAssist: intended and target connector axes not opposed (dot {0:F2}) - misaligned arrival; releasing without pressing in.", dot);
                            MyCubeGrid misalignGrid = grid;
                            state.MisalignedReleaseUntilMs = NowMs() + 30000;
                            if (config.LoopStallWatchdog)
                            {
                                GameAccess.InvokeOnMainThread(() =>
                                {
                                    try
                                    {
                                        if (GameAccess.StopPathRecorderPlayback(misalignGrid, out string stopName, out string stopNote))
                                            Log.Info(null, "DockingAssist: stopped recorder playback '{0}' for the misaligned release ({1}); the watchdog replays a fresh approach.", stopName, stopNote);
                                    }
                                    catch { }
                                }, "AiFlightImprovements.DA.MisalignedReleaseStop");
                            }
                            Release(state, instance, false);
                            return false;
                        }
                        // Nose aim: the intended connector - the original design ("refined
                        // to the intended connector once resolved" above). The aim is
                        // grid-relative and stays stable through the terminal creep;
                        // DriveTerminal closes onto the mate independently, so the nose
                        // does not need to track it. Aiming at the world-fixed mate
                        // connector instead (Gemini audit 5d3568d) made the autopilot
                        // track that bearing while closing and yaw-oscillate (nose-off
                        // sweeping to 169 deg), freezing the gap into the stall /
                        // ground-pop recovery. Test-server bisection, 15 mountain
                        // sessions each: intended aim 15/15 welded, 0 pop-clear, nose-off
                        // max 134; target-side aim popped and swung to 169. Only this aim
                        // line is reverted - 5d3568d's ensure-stop dispatch and Connect
                        // guard are kept.
                        instance.LookAtPosition = (intended ?? aimTarget).PositionComp.WorldMatrixRef.Translation;
                    }
                }
            }

            // Queue the terminal handoff only after the alignment check. In particular,
            // a misaligned release with the watchdog off must leave recorder playback
            // running so vanilla can continue the approach. Yield the AI flight block for
            // the terminal window: the block flies through this same block-owned AP
            // component's damper channel, so two writers would cancel on one vref.
            if (state.RecorderStopped == null && !state.BlockYieldQueued)
            {
                state.BlockYieldQueued = true;
                MyCubeGrid yieldGrid = GameAccess.GetBlockRef(instance)?.CubeGrid;
                if (yieldGrid == null)
                {
                    state.BlockYieldQueued = false;
                }
                else
                {
                    // Stop the path source, not the flight behavior: with no waypoints
                    // the block's behavior idles exactly like a post-mate block (the
                    // normal state the game handles), so nothing in the parallel flight
                    // stack gets torn down - deactivating the behavior mid-flight instead
                    // spun the stack into a frozen world (15:06-15:08).
                    GameAccess.InvokeOnMainThread(() =>
                    {
                        try
                        {
                            if (state.EngagedWaypoint != null &&
                                GameAccess.StopPathRecorderPlayback(yieldGrid, out string recName, out string note))
                            {
                                state.RecorderStopped = recName;
                                Log.Info(null, "DockingAssist: stopped recorder playback for the terminal mate (" + note + ").");
                            }
                        }
                        finally { state.BlockYieldQueued = false; }
                    }, "AiFlightImprovements.DA.StopPlayback");
                }
            }

            return DriveTerminal(instance, config, state, grid, connector, aimTarget, waypointPos);
        }
        catch (Exception ex)
        {
            // Never leave a stale reference velocity behind on an internal error.
            try { instance.ThrustComp.AutoPilotDampeningReferenceVelocity = Vector3.Zero; } catch { }
            long now = NowMs();
            if (now - m_lastErrorLogMs > 5000)
            {
                m_lastErrorLogMs = now;
                Log.Error(ex, "DockingAssist falling back to vanilla");
            }
            return false;
        }
    }

    private static long m_lastErrorLogMs = long.MinValue / 2;
    private static long m_lastLockLogMs = long.MinValue / 2;

    // Post-path hold: keep driving the same closing law after the recorder path ended
    // (CurrentWaypoint null) while a takeover is still engaged, until the weld lands,
    // the drone bails out of the radius, or HoldMaxMs expires. This is what makes the
    // terminal mate survive the path/arrival-radius race: the recorded Lock action and
    // SE detection can both complete the weld while the assist is still holding, and
    // every exit path releases cleanly (vref cleared) instead of leaving stale drive.
    private static bool HoldTerminal(MyAutopilotComponent instance, IPluginConfig config, State state)
    {
        try
        {
            MyTerminalBlock block = GameAccess.GetBlockRef(instance);
            MyCubeGrid grid = block?.CubeGrid;
            if (grid == null) { Release(state, instance); return false; }

            long held = NowMs() - state.EngagedSinceMs;
            if (held > HoldMaxMs)
            {
                Log.Info(null, "DockingAssist: post-path hold timed out after {0:F0} s; releasing to vanilla.", held / 1000.0);
                Release(state, instance);
                return false;
            }

            MyShipConnector connector = state.HeldConnector ?? state.Intended ?? FindDockingConnector(grid, state.EngagedWpPos);
            if (connector == null) { Release(state, instance); return false; }

            IMyShipConnector scripted = connector as IMyShipConnector;
            bool welded = scripted != null && scripted.IsConnected;
            if (welded)
            {
                Log.Info(null, "DockingAssist: welded during the post-path hold - releasing (vref cleared).");
                Release(state, instance);
                return false;
            }

            MyEntityThrustComponent thrust = instance.ThrustComp;
            if (thrust == null || !thrust.Enabled) { Release(state, instance); return false; }

            double distToWp = Vector3D.Distance(state.EngagedWpPos, instance.ReferencePosition);
            if (distToWp > Math.Max(config.DockingAssistBailoutRadiusM, config.DockingAssistTriggerRadiusM))
            {
                Log.Info(null, "DockingAssist: post-path hold bailout ({0:F0} m from the held waypoint); releasing.", distToWp);
                Release(state, instance);
                return false;
            }

            if (!state.HoldLogged)
            {
                state.HoldLogged = true;
                Log.Info(null, "DockingAssist: path ended mid-mate - holding the approach ({0:F2} m to the connector) until weld, bailout, or timeout.",
                    Vector3D.Distance(connector.PositionComp.WorldMatrixRef.Translation,
                        state.DockTarget != null ? state.DockTarget.PositionComp.WorldMatrixRef.Translation : state.EngagedWpPos));
            }

            MyShipConnector aimTarget = connector.Other ?? FindNearbyDockTarget(grid, state.EngagedWpPos, state, state.Intended);
            return DriveTerminal(instance, config, state, grid, connector, aimTarget, state.EngagedWpPos);
        }
        catch
        {
            ClearVref(instance);
            return false;
        }
    }

    // The terminal closing law: drive the ship-side connector onto the aim target with the
    // two-phase (align perpendicular, then close axially) solver at the approach speed, via
    // the damper vref channel. Shared by the live engagement and the post-path hold.
    // Returns true while driving (caller must skip vanilla), false after a clean release.
    private static bool DriveTerminal(
        MyAutopilotComponent instance, IPluginConfig config, State state,
        MyCubeGrid grid, MyShipConnector connector, MyShipConnector aimTarget, Vector3D waypointPos)
    {
        MyEntityThrustComponent thrust = instance.ThrustComp;
        if (thrust == null || !thrust.Enabled) { Release(state, instance); return false; }

        // Handoff contract: playback must stay stopped while the assist owns the
        // terminal; a re-triggered playback puts a second vref writer on the channel
        // (frozen gap + thrust chatter, observed 17:22-17:24). Stop it again, say so.
        // Main-thread dispatched + throttled (Gemini audit 2026-12-22): DriveTerminal
        // runs on the parallel autopilot worker thread, and EnsurePlaybackStopped
        // mutates m_isPlaying on the recorder component - the same class of
        // worker-thread mutation the initial stop already dispatches (the 14:56:02
        // NRE precedent). The queue flag keeps at most one stop pending; the 500 ms
        // throttle bounds re-queues while the anomaly persists.
        long ensureNowMs = NowMs();
        if (state.RecorderStopped != null
            && !state.EnsureStopQueued
            && ensureNowMs - state.LastEnsureStopMs >= 500)
        {
            MyTerminalBlock lockBlock = GameAccess.GetBlockRef(instance);
            MyCubeGrid lockGrid = lockBlock?.CubeGrid;
            if (lockGrid != null)
            {
                string stoppedRec = state.RecorderStopped;
                state.EnsureStopQueued = true;
                state.LastEnsureStopMs = ensureNowMs;
                GameAccess.InvokeOnMainThread(() =>
                {
                    try
                    {
                        if (state.EngagedWaypoint != null
                            && state.RecorderStopped == stoppedRec
                            && GameAccess.EnsurePlaybackStopped(lockGrid, stoppedRec, out string lockNote))
                        {
                            long ln = NowMs();
                            if (ln - m_lastLockLogMs > 5000)
                            {
                                m_lastLockLogMs = ln;
                                Log.Info(null, "DockingAssist: playback re-triggered during the handoff - stopped again (" + lockNote + ").");
                            }
                        }
                    }
                    catch { }
                    finally { state.EnsureStopQueued = false; }
                }, "AiFlightImprovements.DA.EnsurePlaybackStopped");
            }
        }

        Vector3D refPos = instance.ReferencePosition;
        Vector3D connPos = connector.PositionComp.WorldMatrixRef.Translation;
        Vector3D targetPos = aimTarget != null
            ? aimTarget.PositionComp.WorldMatrixRef.Translation
            : waypointPos;

        // Drive the CONNECTOR onto the target: aim the reference at target - offset.
        Vector3D offset = connPos - refPos;
        Vector3D desiredRefPos = targetPos - offset;

        Vector3D delta = desiredRefPos - refPos;
        double dist = delta.Length();

        // Contact stall detector + hold-and-retry: if the connector-target gap stops
        // shrinking while the solver is clearly pushing, the hull is jammed on structure
        // (observed: a recorded pose whose closing path drives the body into the station).
        // Back off along the aim axis and re-approach a bounded number of times from a
        // fresh contact point before releasing to vanilla - a graceful miss beats welding
        // damage onto the drone, and an unattended loop beats a stranded one.
        double gap = Vector3D.Distance(connPos, targetPos);
        long nowMs = NowMs();

        // Alignment metric for the weld gate: nose vs the target bearing, refreshed every
        // drive tick (the trace block used to compute it only under verbose logging).
        {
            Vector3D fwdAll = grid.PositionComp.WorldMatrixRef.Forward;
            Vector3D toTgt = targetPos - refPos;
            if (toTgt.LengthSquared() > 1.0E-06)
                state.LastNoseOffDeg = Math.Acos(Math.Clamp(Vector3D.Dot(fwdAll, toTgt / toTgt.Length()), -1.0, 1.0)) * 180.0 / Math.PI;
        }

        if (config.VerboseLogging && nowMs - state.LastTraceMs >= 1000)
        {
            state.LastTraceMs = nowMs;
            Vector3D cv = thrust.AutoPilotDampeningReferenceVelocity;
            // Attitude on the terminal window: the plugin cmd trace is skipped while DA
            // drives (TryDock gate), so orientation tracking through the creep was blind
            // exactly there. noseOff = nose vs target bearing, recOff = nose vs the current
            // wp's recorded forward (the hook's target on recorder+PRE legs).
            Vector3D fwd = grid.PositionComp.WorldMatrixRef.Forward;
            double noseOff = -1.0, recOff = -1.0;
            Vector3D toWp = waypointPos - refPos;
            if (toWp.LengthSquared() > 1.0E-06)
                noseOff = Math.Acos(Math.Clamp(Vector3D.Dot(fwd, toWp / toWp.Length()), -1.0, 1.0)) * 180.0 / Math.PI;
            MyAutopilotWaypoint cwp = instance.CurrentWaypoint;
            if (cwp != null && cwp.RelativeMatrix != MatrixD.Zero)
                recOff = Math.Acos(Math.Clamp(Vector3D.Dot(fwd, cwp.RelativeMatrix.Forward), -1.0, 1.0)) * 180.0 / Math.PI;
            Log.Info(null, "DockingAssist: drive gap={0:F2} refWp={1:F2} vref={2:F2} retry={3} backoff={4} noseOff={5:F0} recOff={6:F0}",
                gap, Vector3D.Distance(refPos, waypointPos), cv.Length(),
                state.RetryAttempts, nowMs < state.RetryBackoffUntilMs ? "y" : "n", noseOff, recOff);
        }

        // Ground-pop retry: a final stall with an aligned nose and zero closure is a grounded
        // block (friction against terrain/structure), not hull contact - observed 09:48: noseOff
        // 4 deg, vref commanded, gap frozen at 13.26 m, release to vanilla, drone stranded on
        // the slope. Climb clear for 5 s, then re-approach once from a fresh contact point.
        if (nowMs < state.PopUntilMs)
        {
            Vector3D up = GameAccess.GetGravityUp(instance);
            if (up.LengthSquared() > 0.5)
            {
                up = Vector3D.Normalize(up);
                thrust.AutoPilotDampeningReferenceVelocity =
                    new Vector3((float)(up.X * 2.5), (float)(up.Y * 2.5), (float)(up.Z * 2.5));
                instance.AutoPilotControlThrust = Vector3.Zero;
                state.LastDriveMs = nowMs;
                if (!grid.Physics.IsActive)
                    grid.ActivatePhysics();
                return true;
            }
        }

        // Axis align before closing: approach the target connector along its forward axis.
        // Closing from an off-axis pose wedges the hull against the structure before the
        // connectors mate (observed: gap frozen at ~3.3 m, "hull contact assumed" twice,
        // retries exhausted, manual dock required). While off-axis (approach direction more
        // than ~30 deg from the connector forward) and farther out than the standoff, drive
        // to a standoff point on the axis instead of closing; the vanilla tracking attitude
        // then faces along the axis, so the ship-side connector arrives aimed.
        if (TerminalAlignPhases && aimTarget != null && gap > TerminalAxisStandoffM)
        {
            Vector3D axis = aimTarget.PositionComp.WorldMatrixRef.Forward;
            Vector3D approachDir = refPos - targetPos;
            if (approachDir.LengthSquared() > 1.0E-06)
            {
                approachDir = Vector3D.Normalize(approachDir);
                if (Vector3D.Dot(approachDir, axis) < 0.866)
                {
                    Vector3D standoff = targetPos + axis * TerminalAxisStandoffM;
                    Vector3D toStandoff = standoff - refPos;
                    double standDist = toStandoff.Length();
                    if (standDist > 0.5)
                    {
                        Vector3D standVel = (toStandoff / standDist)
                            * Math.Min(6.0, Math.Sqrt(2.0 * 4.0 * standDist));
                        instance.AutoPilotControlThrust = Vector3.Zero;
                        thrust.AutoPilotDampeningReferenceVelocity =
                            new Vector3((float)standVel.X, (float)standVel.Y, (float)standVel.Z);
                        if (grid.Physics != null && !grid.Physics.IsActive)
                            grid.ActivatePhysics();
                        state.LastDriveMs = nowMs;
                        if (!state.AlignLogged)
                        {
                            state.AlignLogged = true;
                            Log.Info(null, "DockingAssist: off-axis at {0:F1} m - aligning to the connector axis before closing.", gap);
                        }
                        return true;
                    }
                }
            }
        }

        // Yaw alignment before closing: the vanilla tracking attitude follows velocity, so
        // an overshoot/recede leaves the ship facing away from the connector and a
        // near-stationary creep never re-orients it (observed: hovering beside the pier at
        // 0.7 m/s with the wrong yaw, connectors never meeting). Rotate about gravity up
        // until the ship forward lies within ~15 deg of the connector axis, holding
        // position, then close.
        bool yawGateActive = (TerminalAlignPhases || config.DockAssistTerminalYawGate)
            && aimTarget != null
            && gap > 2.5
            && gap < (TerminalAlignPhases ? 40.0 : 15.0)
            && grid.Physics != null
            && nowMs >= state.RetryBackoffUntilMs
            && (state.YawGateStartMs == 0 || nowMs - state.YawGateStartMs < (gap < 4.0 ? 45000 : 15000));
        if (yawGateActive)
        {
            // The engage-time LookAt hook fights the rotation (observed yaw 136 -> 21 ->
            // 103 deg oscillation through alignment); during the gate the attitude is the
            // gate's job alone.
            try { instance.LookAtPosition = null; } catch { }
            Vector3D up = GameAccess.GetGravityUp(instance);
            if (up.LengthSquared() > 0.5)
            {
                up = Vector3D.Normalize(up);
                Vector3D yawAxis = aimTarget.PositionComp.WorldMatrixRef.Forward;
                Vector3D fwd = grid.PositionComp.WorldMatrixRef.Forward;
                Vector3D fwdP = fwd - up * Vector3D.Dot(fwd, up);
                Vector3D axP = yawAxis - up * Vector3D.Dot(yawAxis, up);
                if (fwdP.LengthSquared() > 1.0E-06 && axP.LengthSquared() > 1.0E-06)
                {
                    fwdP = Vector3D.Normalize(fwdP);
                    axP = Vector3D.Normalize(axP);
                    double ang = Math.Acos(Math.Clamp(Vector3D.Dot(fwdP, axP), -1.0, 1.0));
                    if (ang > 0.26)
                    {
                        // Rotation-stall detection: near 180 deg the single-axis torque
                        // sign degenerates and the attitude hold fights it (observed
                        // 169 -> 170 deg over 5 s). If the angle stops improving for
                        // 6 s while still far off, snap onto the mating frame once and
                        // resume closing - a parked misaligned drone never locks.
                        if (ang < state.BestYawAngle - 0.035)
                        {
                            state.BestYawAngle = ang;
                            state.LastYawImproveMs = nowMs;
                        }
                        else if (nowMs - state.LastYawImproveMs > 6000 && state.BestYawAngle > 0.6)
                        {
                            MatrixD snapM = aimTarget.PositionComp.WorldMatrixRef;
                            MatrixD snap = snapM;
                            snap.Translation = grid.PositionComp.WorldMatrixRef.Translation;
                            grid.WorldMatrix = snap;
                            grid.NeedsWorldMatrix = true;
                            grid.Physics.AngularVelocity = Vector3D.Zero;
                            state.BestYawAngle = 99.0;
                            state.LastYawImproveMs = nowMs;
                            Log.Info(null, "DockingAssist: yaw rotation stalled at {0:F0} deg - snapped onto the mating frame.", ang * 180.0 / Math.PI);
                        }
                        // LookAt the target: the vanilla gyro follows it with enough
                        // authority to actually rotate (my angular-velocity nudge was
                        // cancelled by the attitude hold - 18->16 deg over 12 s).
                        try { instance.LookAtPosition = targetPos; } catch { }
                        Vector3D hold = GameAccess.GetLinearVelocity(grid.Physics);
                        thrust.AutoPilotDampeningReferenceVelocity =
                            new Vector3((float)hold.X, (float)hold.Y, (float)hold.Z);
                        instance.AutoPilotControlThrust = Vector3.Zero;
                        state.LastDriveMs = nowMs;
                        if (!grid.Physics.IsActive)
                            grid.ActivatePhysics();
                        if (nowMs - state.LastYawLogMs > 5000)
                        {
                            state.LastYawLogMs = nowMs;
                            Log.Info(null, "DockingAssist: yaw off by {0:F0} deg at gap {1:F1} m - rotating to the connector axis before closing.", ang * 180.0 / Math.PI, gap);
                        }
                        if (state.YawGateStartMs == 0)
                            state.YawGateStartMs = nowMs;
                        return true;
                    }
                }
            }
        }

        if (nowMs < state.RetryBackoffUntilMs)
        {
            Vector3D away = refPos - targetPos;
            if (away.LengthSquared() > 1.0E-06)
            {
                away = Vector3D.Normalize(away);
                Vector3D backoffVel = away * TerminalBackoffSpeedMps;
                instance.AutoPilotControlThrust = Vector3.Zero;
                thrust.AutoPilotDampeningReferenceVelocity =
                    new Vector3((float)backoffVel.X, (float)backoffVel.Y, (float)backoffVel.Z);
                // Wake a dormant grid before driving it (same reason as the closing path:
                // queued forces are active-only, a sleeping body ignores the dampener).
                if (connector.CubeGrid != null && connector.CubeGrid.Physics != null
                    && !connector.CubeGrid.Physics.IsActive)
                    connector.CubeGrid.ActivatePhysics();
                state.LastDriveMs = nowMs;
                return true;
            }
        }

        // Contact assumption is only meaningful close in: a "stall" at mid-gap is the
        // drone holding/rotating, not hull contact. Resetting the tracker out there
        // removed the false backoff fly-away that pulled the drone off a sitting-on-the-
        // connector mate (observed 16:51: stalled at 14.19 m, backed off, re-approached).
        if (gap >= 5.0)
        {
            state.LastStallMs = 0;
            state.LastStallDist = 0.0;
        }

        if (state.LastStallMs == 0 || nowMs - state.LastStallMs >= StallCheckMs)
        {
            if (state.LastStallMs != 0
                && gap > state.LastStallDist - StallShrinkToleranceM
                && thrust.FinalThrust.Length() > StallThrustN)
            {
                int maxRetries = state.MisalignedEngage ? 1 : TerminalMaxRetries;
                if (state.RetryAttempts < maxRetries)
                {
                    state.RetryAttempts++;
                    state.RetryBackoffUntilMs = nowMs + TerminalBackoffMs;
                    state.LastStallMs = 0;
                    state.LastStallDist = 0.0;
                    Log.Info(null, "DockingAssist: stalled at {0:F2} m with thrust applied - hull contact assumed; backing off ~{1:F1} m and re-approaching (retry {2}/{3}).",
                        gap, TerminalBackoffSpeedMps * TerminalBackoffMs / 1000.0, state.RetryAttempts, maxRetries);
                }
                else
                {
                    // Never pop on an engage already flagged axes-not-opposed: the frozen gap
                    // there is a DETECTION failure (connectors ~90 deg off can never mate), not
                    // friction/ground contact - popping just burns cycles on a geometry that can
                    // never mate (2026-12-19 inspection).
                    if (config.DockAssistGroundPopRetry && !state.GroundPopped && !state.MisalignedEngage)
                    {
                        state.GroundPopped = true;
                        state.PopUntilMs = nowMs + 5000;
                        state.RetryAttempts = 0;
                        state.RetryBackoffUntilMs = 0;
                        Log.Info(null, "DockingAssist: final stall at {0:F2} m with thrust applied - grounded block assumed (friction, not hull contact); popping clear 5 s and re-approaching once.", gap);
                        return true;
                    }
                    Log.Info(null, "DockingAssist: stalled at {0:F2} m from the target with thrust applied - assuming hull contact; releasing to vanilla after {1} retries (re-record the final pose or move the target connector).", gap, state.RetryAttempts);
                    Release(state, instance);
                    return false;
                }
            }
            state.LastStallMs = nowMs;
            state.LastStallDist = gap;
        }

        // Two-phase terminal: cancel the perpendicular (off-axis) error first with pure
        // lateral/vertical motion, then close along the mating axis. A single diagonal
        // delta vector drives an off-axis recorded pose into the structure instead of
        // onto the connector; aligning first keeps the closing move on the axis where
        // the connectors can actually meet.
        Vector3D steer = delta;
        if (dist > 1.0E-06 && aimTarget != null)
        {
            Vector3D axis = aimTarget.PositionComp.WorldMatrixRef.Forward;
            double along = Vector3D.Dot(delta, axis);
            Vector3D perp = delta - axis * along;
            if (perp.Length() > AlignPerpThresholdM && Math.Abs(along) > AlignPerpThresholdM)
                steer = perp;
        }

        Vector3D desiredVel = Vector3D.Zero;
        double steerLen = steer.Length();
        if (steerLen > 1.0E-06)
        {
            double approach = Math.Min(config.DockingAssistApproachSpeedMps,
                Math.Sqrt(2.0 * BrakeDecel * dist));
            desiredVel = (steer / steerLen) * approach;
        }

        // === Actuation: the game's damper channel (see header) ===
        // APctl = 0 selects the pure-dampener regime (and re-arms the dampeners,
        // which the APctl setter forces on anyway); vref is the desired world
        // velocity the game's dampeners brake toward. Net acceleration works out
        // to -2*(v - v_ref), gravity fully compensated, thrust clamped to the
        // grid's available maxima by the game itself.
        instance.AutoPilotControlThrust = Vector3.Zero;
        thrust.AutoPilotDampeningReferenceVelocity =
            new Vector3((float)desiredVel.X, (float)desiredVel.Y, (float)desiredVel.Z);

        // Wake a dormant grid before driving it. Thrust forces are queued active-only and
        // the solver skips them while the rigid body is inactive — a grid that fell asleep
        // while parked (Havok auto-deactivation of a still body, or a grid-sleep mod) would
        // otherwise ignore the damper entirely and never start moving. ActivatePhysics is a
        // no-op once the body is awake, and the approach keeps it awake by moving it, so this
        // only ever costs a call on the first tick of a takeover.
        if (grid.Physics != null && !grid.Physics.IsActive)
            grid.ActivatePhysics();

        state.LastDriveMs = NowMs();

        if (config.VerboseLogging)
        {
            long now = NowMs();
            if (now - state.LastVerboseMs > VerboseLogMs)
            {
                state.LastVerboseMs = now;
                Log.Info(null, "DockingAssist: closing (conn<->target {0:F2} m, ref<->wp {1:F1} m, detected {2}).",
                    Vector3D.Distance(connPos, targetPos), Vector3D.Distance(waypointPos, refPos),
                    connector.Other != null ? "yes" : "no");
            }

            if (now - state.LastDbgMs >= 400)
            {
                state.LastDbgMs = now;
                object physics = GameAccess.GetPhysics(grid);
                Vector3D vel = physics != null ? GameAccess.GetLinearVelocity(physics) : Vector3D.Zero;
                Log.Info(null, "DockingAssist: dbg dVel={0:F2} dist={1:F2} vel=({2:F2},{3:F2},{4:F2}) fin=({5:F0},{6:F0},{7:F0}) vref=({8:F2},{9:F2},{10:F2})",
                    desiredVel.Length(), dist, vel.X, vel.Y, vel.Z,
                    thrust.FinalThrust.X, thrust.FinalThrust.Y, thrust.FinalThrust.Z,
                    thrust.AutoPilotDampeningReferenceVelocity.X,
                    thrust.AutoPilotDampeningReferenceVelocity.Y,
                    thrust.AutoPilotDampeningReferenceVelocity.Z);
            }
        }

        MaybeLock(connector, connector as IMyShipConnector, connector.Other, connPos, targetPos, config, state);
        return true;
    }

    // Public so SmoothThrustPatch can release a takeover when the feature is disabled
    // mid-approach (TryDock is not called at all then). Ownership-scoped: only a grid    // this plugin actually engaged (or drove within the last few seconds) is released —
    // a vref belonging to someone else is never touched.
    public static void ReleaseIfOwned(MyAutopilotComponent instance)
    {
        if (!States.TryGetValue(instance, out State state)) return;
        bool engaged = state.EngagedWaypoint != null;
        bool recentlyDrove = state.LastDriveMs != 0 && NowMs() - state.LastDriveMs < 5000;
        if (!engaged && !recentlyDrove) return;
        Release(state, instance);
    }

    public static void ClearVref(MyAutopilotComponent instance)
    {
        try { instance.ThrustComp.AutoPilotDampeningReferenceVelocity = Vector3.Zero; } catch { }
    }

    // Janitor: release a takeover the AP lifecycle can no longer see. MyAutopilotComponent.
    // UpdateAfterSimulation10 keeps ticking at 10 Hz while the AP is idle or disabled
    // (FreezeGuard depends on exactly that), so it is the one hook guaranteed to run after
    // the path ends. Without it, a weld completed by a recorded action - or an abandoned
    // approach - leaves the damper vref set forever: harmless while welded, but a drift
    // hazard the moment the grid is released with no new path to overwrite the vref.
    // Ownership-scoped like ReleaseIfOwned: only grids this plugin engaged/driven recently.
    internal static void Janitor(MyAutopilotComponent instance)
    {
        try
        {
            if (!States.TryGetValue(instance, out State state)) return;
            bool engaged = state.EngagedWaypoint != null;
            bool recentlyDrove = state.LastDriveMs != 0 && NowMs() - state.LastDriveMs < 5000;
            if (!engaged && !recentlyDrove) return;

            MyEntityThrustComponent thrust = instance.ThrustComp;
            if (thrust == null) return;
            Vector3 vref = thrust.AutoPilotDampeningReferenceVelocity;
            if (vref.LengthSquared() < 1.0E-6) return;

            // AP actively flying a path: the vref belongs to normal operation, not stale drive.
            bool apActive = instance.AutoPilotEnabled && instance.Waypoints != null && instance.Waypoints.Count > 0;
            if (apActive) return;

            // DA owns the terminal with the path source stopped: zero waypoints is the
            // handoff's signature, not a stale vref. Releasing here ping-ponged the
            // playback stop/resume every approach (observed 15:19-15:26: stop, +80 ms
            // release, resume).
            if (state.RecorderStopped != null) return;

            // Welded: the mate is done, the vref has no business staying set.
            if (state.Intended != null && state.Intended.Other != null)
            {
                Log.Info(null, "DockingAssist: janitor cleared stale vref after weld (AP idle).");
                Release(state, instance);
                return;
            }

            // Mid-mate press still in progress (near the engaged waypoint, drove within the
            // last 10 s): leave it - the closing or the recorded Lock finishes the mate and
            // the next janitor tick clears once welded.
            bool droveRecently = state.LastDriveMs != 0 && NowMs() - state.LastDriveMs < 10000;
            double distToWp = Vector3D.Distance(state.EngagedWpPos, instance.ReferencePosition);
            if (engaged && distToWp <= 5.0 && droveRecently) return;

            Log.Info(null, "DockingAssist: janitor cleared stale vref (AP idle, no mate in progress).");
            Release(state, instance);
        }
        catch
        {
            // The janitor must never break the tick it rides on.
        }
    }

    // Public guard for the recorded-orientation tracker in SmoothThrustPatch: while
    // DockingAssist drives the terminal mate, its connector aim owns LookAtPosition.
    public static bool IsEngaged(MyAutopilotComponent instance)
    {
        return States.TryGetValue(instance, out State s) && s.EngagedWaypoint != null;
    }

    // Owned-terminal hold driver for tick sources that survive an empty waypoint list.
    // Stopping the recorder playback empties the path and vanilla stops calling
    // UpdateThrust on the AP component, so the UpdateThrust-driven hold dies with it;
    // the 10 Hz UpdateAfterSimulation10 hook keeps ticking and drives from here instead.
    // Ownership-scoped: only an engaged takeover that owns the terminal (playback
    // stopped by the assist) is driven, and every gate inside HoldTerminal still
    // applies (weld, bailout, hold timeout), so a dead hold still releases cleanly.
    public static bool TryHoldOwned(MyAutopilotComponent instance, IPluginConfig config)
    {
        try
        {
            if (config == null || !config.Enabled || !config.DockingAssist) return false;
            if (!Sync.IsServer) return false;
            if (!States.TryGetValue(instance, out State state)) return false;
            if (state.EngagedWaypoint == null || state.RecorderStopped == null) return false;
            if (ReleaseIfForeignTask(instance, state)) return false;
            return HoldTerminal(instance, config, state);
        }
        catch { return false; }
    }

    // resumePlayback=false leaves the recorder stopped. Used for misaligned releases
    // recovered by the watchdog and for foreign tasks that must not restart the old path.
    private static void Release(State state, MyAutopilotComponent instance, bool resumePlayback = true)
    {
        state.EngagedWaypoint = null;
        state.DockTarget = null;
        state.Pick = null;
        state.Intended = null;
        state.TakeoverLogged = false;
        state.EnsureStopQueued = false;
        state.LastEnsureStopMs = 0;
        if (state.RecorderStopped != null)
        {
            MyCubeGrid grid = GameAccess.GetBlockRef(instance)?.CubeGrid;
            string stopped = state.RecorderStopped;
            state.RecorderStopped = null;
            // A welded drone never resumes here: the loop's connector event starts the next
            // leg and a second playback would fight it. An aborted mate does resume.
            if (resumePlayback && grid != null && !IsMatedAnywhere(grid))
            {
                // Diagnostic: name the gate that released an engaged takeover so a
                // ping-pong release can be attributed instead of guessed at.
                string trace = Environment.StackTrace;
                int nl1 = trace.IndexOf('\n');
                int nl2 = nl1 >= 0 ? trace.IndexOf('\n', nl1 + 1) : -1;
                string caller = nl2 > nl1 && nl1 >= 0
                    ? trace.Substring(nl1 + 1, Math.Min(nl2 - nl1 - 1, 160)).Trim()
                    : trace.Trim();
                Log.Info(null, "DockingAssist: release of recorder-owning takeover from " + caller);
                GameAccess.InvokeOnMainThread(() =>
                {
                    try
                    {
                        if (GameAccess.RestorePathRecorderPlayback(grid, stopped, out string note))
                            Log.Info(null, "DockingAssist: re-triggered recorder playback on release (" + note + ").");
                    }
                    catch { }
                }, "AiFlightImprovements.DA.ResumePlayback");
            }
        }
        ClearVref(instance);
        // The aim died with the engagement: hand the attitude back to vanilla (weld done,
        // disengaged, or error - never leave a look-at pressing the nose after us).
        try { instance.LookAtPosition = null; } catch { }
    }

    // True while the assist is actively engaged on the component's current waypoint AND
    // has been actively outputting thrust within the last maxAgeMs. Used to suppress
    // vanilla stuck-skips during the terminal takeover (the skip would change the
    // waypoint out from under the assist). Gating on the live thrust heartbeat — not on
    // when engagement began — survives server-side freezes (a frozen takeover resumes
    // driving and re-arms immediately) while still releasing a takeover that has gone
    // quiet for maxAgeMs, so a dead takeover cannot hang the path forever.
    internal static bool IsEngagedOnCurrentRecently(MyAutopilotComponent instance, long maxAgeMs)
    {
        if (!States.TryGetValue(instance, out State state)) return false;
        if (state.EngagedWaypoint == null || state.EngagedWaypoint != instance.CurrentWaypoint) return false;
        return NowMs() - state.LastDriveMs < maxAgeMs;
    }

    // The recorded final waypoint's toolbar actions name the connector the path intends to
    // lock: a MyToolbarItemTerminalBlock carrying that block's EntityId with a Lock or
    // SwitchLock action — exactly what "connector 2 - Lock" records. Unlock is deliberately
    // excluded: it is un-mate intent, and continuation paths recorded from a welded state
    // carry Unlock actions (observed: engaging on those made the assist fly departure legs
    // back onto the base just left). Resolving it makes the ship-side pick deterministic
    // instead of a proximity guess.
    private static MyShipConnector ResolveIntendedConnector(MyCubeGrid grid, MyAutopilotWaypoint waypoint, State state)
    {
        try
        {
            var actions = waypoint.Actions;
            if (actions == null) return null;
            foreach (var item in actions)
            {
                if (item == null) continue;
                // Match by type name: the block-referencing toolbar action. Resolved by
                // reflection so the pick never depends on a namespace/assembly guess.
                System.Type t = item.GetType();
                if (t.Name != "MyToolbarItemTerminalBlock") continue;
                System.Reflection.PropertyInfo actionProp = t.GetProperty("ActionId");
                System.Reflection.PropertyInfo blockProp = t.GetProperty("BlockEntityId");
                if (actionProp == null || blockProp == null) continue;
                string actionId = actionProp.GetValue(item) as string;
                if (actionId != "Lock" && actionId != "SwitchLock") continue;
                object raw = blockProp.GetValue(item);
                if (raw == null) continue;
                long blockEntityId = System.Convert.ToInt64(raw);
                if (!MyEntities.TryGetEntityById(blockEntityId, out var ent)) continue;
                if (ent is MyShipConnector c && c.CubeGrid == grid)
                {
                    state.IntendedActionId = actionId;
                    return c;
                }
            }
        }
        catch
        {
            // Never let a malformed action list break the assist; fall back to proximity.
        }
        return null;
    }

    // True when any connector on the grid is mated to another grid (the drone is docked).
    private static bool IsMatedAnywhere(MyCubeGrid grid)
    {
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            if (slim.FatBlock is MyShipConnector c && c.Other != null)
                return true;
        }
        return false;
    }

    // Find the docking target on a NEIGHBORING grid: the connector nearest the final
    // waypoint (the approach is recorded toward it). SE detection only fires once the two
    // connectors are genuinely close, so we must aim at the real connector rather than the
    // waypoint (which can sit meters away from it). Cached per engagement; re-validated by
    // proximity so a moving/removed target is re-scanned.
    private static MyShipConnector FindNearbyDockTarget(
        MyCubeGrid droneGrid, Vector3D waypointPos, State state, MyShipConnector facingRef)
    {
        if (state.DockTarget != null && state.DockTarget.CubeGrid != null
            && state.DockTarget.CubeGrid != droneGrid
            && Vector3D.Distance(state.DockTarget.PositionComp.WorldMatrixRef.Translation, waypointPos) < 50.0)
        {
            return state.DockTarget;
        }

        MyShipConnector best = null;
        double bestDist = double.MaxValue;
        MyShipConnector opposed = null;
        double opposedDist = double.MaxValue;
        foreach (var e in MyEntities.GetEntities())
        {
            if (!(e is MyCubeGrid g) || g == droneGrid) continue;
            if (Vector3D.Distance(g.PositionComp.WorldMatrixRef.Translation, waypointPos) > 100.0) continue;
            foreach (MySlimBlock slim in g.CubeBlocks)
            {
                if (slim.FatBlock is MyShipConnector c)
                {
                    double d = Vector3D.Distance(c.PositionComp.WorldMatrixRef.Translation, waypointPos);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        best = c;
                    }
                    if (facingRef != null)
                    {
                        double dot = Vector3D.Dot(c.PositionComp.WorldMatrixRef.Forward, facingRef.PositionComp.WorldMatrixRef.Forward);
                        if (dot < -0.3 && d < opposedDist && d < 50.0)
                        {
                            opposedDist = d;
                            opposed = c;
                        }
                    }
                }
            }
        }

        // Orientation wins over raw proximity when they disagree: a mated pair's connectors
        // face each other, so the base connector whose axis is opposed to the intended one is
        // the mateable one even if another sits a little nearer the waypoint.
        state.DockTarget = opposed ?? best;
        return state.DockTarget;
    }

    // Ship-side connector selection once the aim target is known: drive the connector that
    // can actually mate with the target - the one nearest IT - not the one nearest the
    // waypoint. The waypoint is the recorder/reference block's recorded position and can
    // sit nearer a second, non-docking connector (a ship with both a forward and a
    // down-facing connector used to aim the wrong one at the base, pose it there and never
    // detect). Facing opposition breaks near-ties only (a mated pair's axes are
    // antiparallel); the pick is cached per engagement so it cannot flip mid-approach.
    private static MyShipConnector ChooseConnectorAimedAtTarget(
        MyCubeGrid grid, MyShipConnector aimTarget, State state)
    {
        if (state.Pick != null && state.Pick.CubeGrid == grid)
            return state.Pick;

        Vector3D targetPos = aimTarget.PositionComp.WorldMatrixRef.Translation;
        Vector3D targetFwd = aimTarget.PositionComp.WorldMatrixRef.Forward;
        MyShipConnector best = null;
        double bestDist = double.MaxValue;
        double bestDot = double.MaxValue;
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            if (!(slim.FatBlock is MyShipConnector c)) continue;
            double d = Vector3D.Distance(c.PositionComp.WorldMatrixRef.Translation, targetPos);
            if (best == null || d < bestDist - 0.75)
            {
                best = c;
                bestDist = d;
                bestDot = Vector3D.Dot(c.PositionComp.WorldMatrixRef.Forward, targetFwd);
            }
            else if (d <= bestDist + 0.75)
            {
                double dot = Vector3D.Dot(c.PositionComp.WorldMatrixRef.Forward, targetFwd);
                if (dot < bestDot)
                {
                    best = c;
                    bestDist = d;
                    bestDot = dot;
                }
            }
        }

        state.Pick = best;
        return best;
    }

    // Prefer a connector that already sees a target; otherwise the one nearest the
    // final waypoint (the approach is recorded toward it).
    private static MyShipConnector FindDockingConnector(MyCubeGrid grid, Vector3D waypointPos)
    {
        MyShipConnector nearest = null;
        double nearestDist = double.MaxValue;
        foreach (MySlimBlock slim in grid.CubeBlocks)
        {
            if (!(slim.FatBlock is MyShipConnector connector)) continue;
            if (connector.Other != null) return connector;
            double d = Vector3D.Distance(connector.PositionComp.WorldMatrixRef.Translation, waypointPos);
            if (d < nearestDist)
            {
                nearestDist = d;
                nearest = connector;
            }
        }
        return nearest;
    }

    private static void MaybeLock(
        MyShipConnector connector, IMyShipConnector scripted, MyShipConnector target,
        Vector3D connPos, Vector3D targetPos, IPluginConfig config, State state)
    {
        // Auto-lock OFF: approach only — leave the weld to SE's detection-range auto-dock,
        // a recorded waypoint action, or an in-game EventController.
        if (!config.DockingAssistAutoLock) return;
        // The handoff stops the recorded Lock action, so the assist is the weld's
        // initiator now: Connect() against an in-range counterpart does not need a
        // pre-existing constraint - only distance and alignment matter. The old
        // connector.Other gate made MaybeLock a completer of SE-made constraints only,
        // and with the recorded action stopped nothing ever made the first one
        // (observed 15:27: drone held at the dock pose, never welded).
        if (scripted == null) return;
#pragma warning disable CS0618
        if (scripted.IsConnected) return;
#pragma warning restore CS0618

        double connDist = Vector3D.Distance(connPos, targetPos);
        // Alignment refusal removed by operator request: a drone sitting connector-to-
        // connector flat was spinning in yaw while the guard refused the lock. Let SE
        // attempt the weld from contact; the distance gate still bounds the attempt.
        if (connDist > config.DockingAssistLockDistanceM) return;

        long now = NowMs();
        if (now - state.LastConnectMs < ConnectRetryMs) return;
        state.LastConnectMs = now;

        try
        {
            // Main-thread dispatch (review 2026-12-21, hub PR #262): UpdateThrust runs on
            // the parallel autopilot worker thread, and MyShipConnector.Connect -> Weld
            // removes the constraint, links the grids and calls NotifyBlockAdded on both
            // grids - vanilla ships the equivalent waypoint effects to the main thread via
            // MySandboxGame.Invoke for exactly this reason. Queue the weld there; the
            // ConnectRetryMs gate above still bounds how often a Connect can be queued.
            GameAccess.InvokeOnMainThread(
                () =>
                {
#pragma warning disable CS0618
                    try
                    {
                        // Lifetime guard (Gemini audit 2026-12-22): the connector may
                        // have closed, been marked for close, or been welded by SE's
                        // detection-range auto-dock between queueing and execution.
                        if (!connector.Closed && !connector.MarkedForClose && !scripted.IsConnected)
                            scripted.Connect();
                    }
                    catch (Exception ex) { Log.Error(ex, "DockingAssist: Connect failed"); }
#pragma warning restore CS0618
                },
                "DockingAssist.Connect");
            Log.Info(null, "DockingAssist: queued Connect on the main thread (conn<->target {0:F2} m).", connDist);
        }
        catch (Exception ex)
        {
            Log.Error(ex, "DockingAssist: Connect failed");
        }
    }

    private static long NowMs() =>
        System.Diagnostics.Stopwatch.GetTimestamp() * 1000 / System.Diagnostics.Stopwatch.Frequency;
}
