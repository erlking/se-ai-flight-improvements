using System;
using System.IO;
using System.Threading;
using PluginSdk.Config;
using Shared.Logging;
using VRage.FileSystem;

namespace Shared.Config;

// Configuration declared through the Magnetar PluginSdk: the option attributes
// below drive the Quasar plugin-configuration UI (schema, ranges, descriptions),
// the sparse commented XML file, and the JSON envelope Quasar exchanges with the
// in-process agent. The agent copies remote edits onto this live instance through
// the public setters (firing PropertyChanged), so tuning applies without restart.
//
// File format/persistence is ConfigStorage's (sparse XML, atomic writes); the
// plugin additionally re-saves shortly after any change and reloads the file when
// an admin edits it by hand, so both paths stay in sync.
public class PluginConfig : PluginSdk.Config.PluginConfig, IPluginConfig
{
    public const string FileName = "AiFlightImprovements.cfg";

    public static string ConfigPath
    {
        get
        {
            try
            {
                return Path.Combine(MyFileSystem.UserDataPath, FileName);
            }
            catch
            {
                return FileName;
            }
        }
    }

    [BoolOption("Master switch: when false, all plugin behavior is disabled.")]
    public bool Enabled { get; set => SetField(ref field, value); } = true;

    [BoolOption("Smooth flight: replaces bang-bang thrust with proportional control. Yields to offensive combat AI (AI Behavior ON), and to a defensive block only while it is locking/fleeing - a defensive block with no target, or AI Behavior OFF, does not disable smoothing. Also inactive for custom movement functions or WorkArea mode. Precision (docking) mode is smoothed too by default (SF-PRE); turn SmoothFlightBypassInDockingMode on to run PRE legs vanilla + DockingAssist instead.")]
    public bool SmoothFlight { get; set => SetField(ref field, value); } = true;

    [BoolOption("Bypass smooth flight while precision (docking/PRE) mode is on. Traversal legs (PRE off) keep proportional control - where it shines at speed. Default OFF: PRE legs are smoothed too (SF-PRE), validated 2026-12-20 with 21 consecutive clean dockings + ~35-43% faster cycle, with DockingAssist owning the terminal connector approach. Turn ON to run PRE legs vanilla bang-bang + DockingAssist + guards (the conservative stack) instead. The plugin's dampener reference is released on the PRE-on edge so vanilla never fights a stale vref.")]
    public bool SmoothFlightBypassInDockingMode { get; set => SetField(ref field, value); } = false;

    [DoubleOption(0.05, 10.0, "Velocity gain (1/s). Higher = snappier speed tracking, lower = smoother.")]
    public double SmoothFlightGain { get; set => SetField(ref field, value); } = 3.0;

    [DoubleOption(0.5, 30.0, "Comfortable deceleration (m/s^2) used for the final-waypoint approach curve.")]
    public double SmoothFlightBrakeDecel { get; set => SetField(ref field, value); } = 5.0;

    [DoubleOption(0.5, 30.0, "Gentler deceleration (m/s^2) for the approach curve on intermediate waypoints, so every waypoint is passed as a turn instead of an orbit at cruise speed.")]
    public double SmoothFlightApproachDecel { get; set => SetField(ref field, value); } = 4.0;

    [DoubleOption(1.0, 100.0, "Cap on commanded acceleration (m/s^2).")]
    public double SmoothFlightMaxAccel { get; set => SetField(ref field, value); } = 12.0;

    [DoubleOption(5.0, 60.0, "AI Basic: ceiling on a middle waypoint's fly-through pass speed (m/s). Middle waypoints are flown through at a turn-limited speed up to this cap instead of being stopped at.")]
    public double SmoothFlightBasicMiddleMaxPassMps { get; set => SetField(ref field, value); } = 35.0;

    [DoubleOption(1.0, 20.0, "AI Basic: floor on a tight-hairpin pass speed (m/s) when the backward stoppability pass would otherwise demand an unrealistically slow cornering speed.")]
    public double SmoothFlightBasicMiddleMinPassMps { get; set => SetField(ref field, value); } = 6.0;

    [DoubleOption(1.0, 30.0, "AI Basic: pass-speed cap (m/s) for the first (start) waypoint - a gentle coast through the start, not a hard stop.")]
    public double SmoothFlightBasicStartPassMps { get; set => SetField(ref field, value); } = 10.0;

    [DoubleOption(1.0, 20.0, "AI Basic: turn time budget (s) used to limit per-waypoint cornering speed on fly-through legs (lower = slower, safer corners).")]
    public double SmoothFlightBasicTurnTimeBudgetS { get; set => SetField(ref field, value); } = 6.0;

    [DoubleOption(0.5, 10.0, "AI Basic end waypoint: distance (m) short of the waypoint where deceleration reaches ~0 before the final creep closes the gap. Smaller = stops closer to the point.")]
    public double SmoothFlightBasicEndStopMarginM { get; set => SetField(ref field, value); } = 2.0;

    [DoubleOption(0.2, 5.0, "AI Basic end waypoint: steady creep speed (m/s) inside the stop margin that closes the last metres so vanilla's reach-trigger fires at ~this speed. Lower = closer to a full stop (no coast-through).")]
    public double SmoothFlightBasicEndCreepMps { get; set => SetField(ref field, value); } = 1.0;

    [BoolOption("Restrict smooth flight to player-owned grids. ON: a grid is only smoothed when at least one of its owners resolves to a known human player, so NPC / mod / faction ships keep vanilla flight. OFF (default): any safe autopilot grid is smoothed (historical behavior).")]
    public bool SmoothFlightPlayerOnly { get; set => SetField(ref field, value); } = false;

    [BoolOption("Proactive terrain lookahead: sample the planet height along the flight line and add a proportional climb when terrain rises into it (obstruction semantics — designed descents and low waypoints are not fought). The vanilla min-height alignment only reacts within ~max(15 m, 0.3 x MinHeightAboveTerrain) AGL — under a second of warning at cruise speed. Transit legs only: skipped on the final waypoint (DockingAssist owns the terminal approach) and outside natural gravity wells.")]
    public bool SmoothFlightTerrainLookahead { get; set => SetField(ref field, value); } = true;

    // Operator decision 2026-12-20: default 8 -> 15. The extended mountain route flown at
    // ~100 m/s outran the 800 m corridor while the drone's climb was altitude-thrust-limited;
    // 15 s roughly doubles the warning distance (a 1500 m corridor at 100 m/s). Safe for short
    // legs: the corridor is capped by the remaining recorded-path length, and benign terrain
    // commands nothing, so the established docking loop is unaffected.
    [DoubleOption(2.0, 15.0, "Lookahead horizon (seconds of travel): the flight line sampled ahead = current speed x this value, clamped to 60-2500 m AND capped by the remaining recorded-path length (the corridor follows the path, never a straight extension past its end). Warning distance comes from this corridor - longer = earlier climb.")]
    public double SmoothFlightTerrainLookaheadSec { get; set => SetField(ref field, value); } = 15.0;
    public bool DockAssistGroundPopRetry { get; set => SetField(ref field, value); } = true;
    // Operator decision 2026-12-18: no terminal yaw correction at all. A drone sitting on
    // a connector whose axis matches the mate is rotationally symmetric about that axis -
    // spinning it around gravity-up only scraped it off-axis. Connect as soon as it is in
    // lock range; let SE's constraint torque do any final self-alignment on contact.
    public bool DockAssistTerminalYawGate { get; set => SetField(ref field, value); } = false;

    // Operator decision 2026-12-20: default 15 -> 20. Modest widening of the graze buffer to
    // catch ridges a little sooner on the mountain route, while keeping the trigger-zone and
    // dive-protection effects small enough not to disturb the old loop's low approaches
    // (25 is the practical ceiling before those effects become noticeable).
    [DoubleOption(0.0, 100.0, "Graze buffer (m): climb demand starts when terrain comes within this distance of the flight line and ramps to full over max(4x buffer, 100 m) of depth below it (flight line inside terrain). Climb capped at 85% of cruise speed.")]
    public double SmoothFlightTerrainClearanceM { get; set => SetField(ref field, value); } = 20.0;

    [BoolOption("Recorded-orientation tracking (PRE on): on recorder paths with PRE/docking mode on, keep the nose along the current waypoint's recorded forward via the LookAtPosition hook - defeats vanilla's waypoint-radius attitude freeze, which otherwise sticks the entry pose through the whole dense recorder phase. OFF (default): vanilla free attitude. Turn ON only with a COHERENT recording: contradictory per-waypoint attitudes make the gyro chase flipping targets at creep speed and grind the hull (observed 2026-12-18: rec bounced 142->8->59->70 deg in 9 s, ship ended up on the ground). Re-record the landing path nose-at-connector first.")]
    public bool RecorderOrientationTracking { get; set => SetField(ref field, value); } = false;

    [BoolOption("Loop stall watchdog: when a grid that flew a recorder path this session (autopilot still enabled) sits unmated and idle far from every connector (a stranded loop), replay its landing recorder or enable its AI Basic mission so an unattended loop recovers. Never touches grids that never flew a recorder path this session, combat drones or WorkArea tasks. Default OFF.")]
    public bool LoopStallWatchdog { get; set => SetField(ref field, value); } = false;

    [DoubleOption(30.0, 600.0, "How long (seconds) the stranded condition must persist before the watchdog replays the landing recorder.")]
    public double LoopStallWatchdogDelaySec { get; set => SetField(ref field, value); } = 120.0;

    [BoolOption("Loop-stall watchdog last-resort recovery: after the task-level remedies are exhausted, apply a mass-scaled physical impulse (toward the current waypoint / nearest connector / gravity-up) to wake a paralysis-mode grid. Default OFF - conservative: in 2026-12-20 testing the task-level remedies recovered every stranding (the impulse fired 0 times in 4.3 h). Enable only where the impulse-escalation tier is wanted.")]
    public bool LoopStallWatchdogImpulseEscalation { get; set => SetField(ref field, value); } = false;

    [BoolOption("Waypoint stall watchdog: force-advance a recorder waypoint (playing its action, e.g. connector Lock) when the drone has made no progress near it for the timeout duration. Default OFF — it force-advances (abandons) recorder paths and fights terminal docking; prefer DockingAssist for connector approaches.")]
    public bool StallGuard { get; set => SetField(ref field, value); }

    [IntOption(1000, 120000, "No-progress duration (ms) before force-advancing.")]
    public int StallGuardTimeoutMs { get; set => SetField(ref field, value); } = 8000;

    [DoubleOption(5.0, 1000.0, "Only act when within this distance (m) of the current waypoint.")]
    public double StallGuardRadiusM { get; set => SetField(ref field, value); } = 50.0;

    [BoolOption("Also play waypoint actions when vanilla stuck-detection skips a waypoint (vanilla skips them silently; this restores them for recorder paths).")]
    public bool StallGuardPlayActionsOnVanillaSkip { get; set => SetField(ref field, value); } = true;

    [BoolOption("Terminal docking assist: take over the final approach to a connector and drive the docking connector (not the reference block) onto the target with a retreat-free controller, then fire Connect. Replaces the vanilla precision-retreat oscillation that deadlocks short of the connector.")]
    public bool DockingAssist { get; set => SetField(ref field, value); } = true;

    [DoubleOption(5.0, 50.0, "Engage docking assist within this distance (m) of the final waypoint. Engagement is hysteretic: once taken over it holds until the connector locks or the autopilot leaves the final waypoint, so this radius only gates the first takeover (it must exceed the vanilla retreat-oscillation amplitude or the drone never stays captured).")]
    public double DockingAssistTriggerRadiusM { get; set => SetField(ref field, value); } = 15.0;

    [DoubleOption(30.0, 1000.0, "While engaged, release docking assist if the grid drifts beyond this distance (m) from the final waypoint. Runaway backstop: hysteresis otherwise holds the takeover regardless of distance. Effectively clamped to at least the trigger radius.")]
    public double DockingAssistBailoutRadiusM { get; set => SetField(ref field, value); } = 90.0;

    [DoubleOption(0.1, 3.0, "Maximum closing speed (m/s) toward the docking target.")]
    public double DockingAssistApproachSpeedMps { get; set => SetField(ref field, value); } = 0.75;

    [DoubleOption(0.5, 5.0, "Fire Connect once the docking connector is within this distance (m) of a detected target and not already locked.")]
    public double DockingAssistLockDistanceM { get; set => SetField(ref field, value); } = 2.0;

    [BoolOption("Also fire the connector Connect to complete the lock once a target is detected and within lock distance. Connect is idempotent (a no-op if SE's detection-range auto-dock or a recorded waypoint action already welded), so this is a safety net: ON guarantees the lock from the plugin, OFF leaves locking to SE / a recorded waypoint action / an in-game EventController.")]
    public bool DockingAssistAutoLock { get; set => SetField(ref field, value); } = true;
    // Operator design 2026-12-18 (third): recordings store orientations but the
    // waypoints carry ForceRotation=False, so vanilla skips them. The patch now sets
    // the flag on playing waypoints and lets vanilla's own branch enforce the
    // recordings - single authority, no plugin-vs-plugin fight (earlier imposition
    // attempts hover-spun / thrust-chattered and crashed).

    [BoolOption("Freeze guard: clear a waypoint action that was queued but never executed (the vanilla toolbar chain can throw and leave the autopilot frozen permanently).")]
    public bool FreezeGuard { get; set => SetField(ref field, value); } = true;

    [IntOption(500, 60000, "Grace period (ms) past the activation time before clearing.")]
    public int FreezeGuardMarginMs { get; set => SetField(ref field, value); } = 3000;

    [BoolOption("Extra log lines (member resolution, state resets, skip restores).")]
    public bool VerboseLogging { get; set => SetField(ref field, value); }

    // --- Persistence ---

    private const int SaveDelayMs = 500;

    private IPluginLogger m_log;
    private string m_path;
    private Timer m_saveTimer;
    private bool m_saveTimerDisposed;
    private DateTime m_lastWriteUtc;
    private bool m_hasFile;

    public static PluginConfig Load(IPluginLogger log)
    {
        string path = ConfigPath;
        PluginConfig config;
        try
        {
            // Missing file yields defaults (never throws).
            config = ConfigStorage.LoadXml<PluginConfig>(path);
            log.Info("Config loaded from {0}", path);
        }
        catch (Exception ex)
        {
            log.Error(ex, "Failed to read config {0}; using defaults.", path);
            config = new PluginConfig();
        }

        config.Attach(log, path);

        if (!File.Exists(path))
        {
            try
            {
                string dir = Path.GetDirectoryName(path);
                if (!string.IsNullOrEmpty(dir))
                    Directory.CreateDirectory(dir);
                ConfigStorage.SaveXml(config, path);
                log.Info("Created default config: {0}", path);
            }
            catch (Exception ex)
            {
                log.Info(ex, "Could not create config file; using defaults.");
            }
        }

        return config;
    }

    private void Attach(IPluginLogger log, string path)
    {
        m_log = log;
        m_path = path;
        PropertyChanged += (sender, args) => SaveLater();
        try
        {
            if (File.Exists(path))
            {
                m_lastWriteUtc = File.GetLastWriteTimeUtc(path);
                m_hasFile = true;
            }
        }
        catch
        {
            // Ignore; reload stays disabled until a save creates the file.
        }
    }

    private void SaveLater()
    {
        if (m_saveTimerDisposed)
            return;
        try
        {
            if (m_saveTimer == null)
                m_saveTimer = new Timer(_ => Save());
            m_saveTimer.Change(SaveDelayMs, Timeout.Infinite);
        }
        catch
        {
            // Ignore; the periodic reload below still picks up external edits.
        }
    }

    private void Save()
    {
        try
        {
            ConfigStorage.SaveXml(this, m_path);
            m_lastWriteUtc = File.GetLastWriteTimeUtc(m_path);
            m_hasFile = true;
        }
        catch (Exception ex)
        {
            m_log?.Error(ex, "Config save failed.");
        }
    }

    // Stops the debounced save timer for good (called by Plugin.Dispose so an
    // unloaded/reloaded plugin never fires a stray config write or stays rooted by
    // the timer callback - Gemini audit 2026-12-22).
    public void DisposeSaveTimer()
    {
        m_saveTimerDisposed = true;
        try
        {
            m_saveTimer?.Dispose();
            m_saveTimer = null;
        }
        catch
        {
            // Teardown must never throw.
        }
    }

    // Picks up admin edits to the XML file. Values are copied through the public
    // setters, so unchanged values do not fire PropertyChanged and this never
    // loops against the debounced save above.
    public void ReloadIfChanged(IPluginLogger log)
    {
        if (!m_hasFile)
            return;
        try
        {
            DateTime write = File.GetLastWriteTimeUtc(m_path);
            if (write == m_lastWriteUtc)
                return;
            m_lastWriteUtc = write;
            PluginConfig fresh = ConfigStorage.LoadXml<PluginConfig>(m_path);
            CopyOptionsFrom(fresh);
            log.Info("Config reloaded from {0}", m_path);
        }
        catch (Exception ex)
        {
            log.Info(ex, "Config reload failed.");
        }
    }

    private void CopyOptionsFrom(PluginConfig other)
    {
        Enabled = other.Enabled;
        SmoothFlight = other.SmoothFlight;
        SmoothFlightBypassInDockingMode = other.SmoothFlightBypassInDockingMode;
        SmoothFlightGain = other.SmoothFlightGain;
        SmoothFlightBrakeDecel = other.SmoothFlightBrakeDecel;
        SmoothFlightApproachDecel = other.SmoothFlightApproachDecel;
        SmoothFlightMaxAccel = other.SmoothFlightMaxAccel;
        SmoothFlightBasicMiddleMaxPassMps = other.SmoothFlightBasicMiddleMaxPassMps;
        SmoothFlightBasicMiddleMinPassMps = other.SmoothFlightBasicMiddleMinPassMps;
        SmoothFlightBasicStartPassMps = other.SmoothFlightBasicStartPassMps;
        SmoothFlightBasicTurnTimeBudgetS = other.SmoothFlightBasicTurnTimeBudgetS;
        SmoothFlightBasicEndStopMarginM = other.SmoothFlightBasicEndStopMarginM;
        SmoothFlightBasicEndCreepMps = other.SmoothFlightBasicEndCreepMps;
        SmoothFlightPlayerOnly = other.SmoothFlightPlayerOnly;
        SmoothFlightTerrainLookahead = other.SmoothFlightTerrainLookahead;
        SmoothFlightTerrainLookaheadSec = other.SmoothFlightTerrainLookaheadSec;
        DockAssistGroundPopRetry = other.DockAssistGroundPopRetry;
        DockAssistTerminalYawGate = other.DockAssistTerminalYawGate;
        SmoothFlightTerrainClearanceM = other.SmoothFlightTerrainClearanceM;
        RecorderOrientationTracking = other.RecorderOrientationTracking;
        LoopStallWatchdog = other.LoopStallWatchdog;
        LoopStallWatchdogDelaySec = other.LoopStallWatchdogDelaySec;
        LoopStallWatchdogImpulseEscalation = other.LoopStallWatchdogImpulseEscalation;
        StallGuard = other.StallGuard;
        StallGuardTimeoutMs = other.StallGuardTimeoutMs;
        StallGuardRadiusM = other.StallGuardRadiusM;
        StallGuardPlayActionsOnVanillaSkip = other.StallGuardPlayActionsOnVanillaSkip;
        DockingAssist = other.DockingAssist;
        DockingAssistTriggerRadiusM = other.DockingAssistTriggerRadiusM;
        DockingAssistBailoutRadiusM = other.DockingAssistBailoutRadiusM;
        DockingAssistApproachSpeedMps = other.DockingAssistApproachSpeedMps;
        DockingAssistLockDistanceM = other.DockingAssistLockDistanceM;
        DockingAssistAutoLock = other.DockingAssistAutoLock;
        FreezeGuard = other.FreezeGuard;
        FreezeGuardMarginMs = other.FreezeGuardMarginMs;
        VerboseLogging = other.VerboseLogging;
    }
}
