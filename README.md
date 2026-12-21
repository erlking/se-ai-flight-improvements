# AiFlightImprovements

Magnetar server plugin for Space Engineers (built against DS **1.211.19**, the version
running on the test server) that makes AI Flight Block / AI Recorder Block drone flights more
reliable and smoother.

Structured after the official [CometWorks/server-plugin-template](https://github.com/CometWorks/server-plugin-template)
(server-only variant: `ServerPlugin` + `Shared`, no ClientPlugin target — all patches are
server-side). All patches are Harmony prefix/postfix patches applied at plugin load;
nothing in the game files is modified.

## What it fixes

### 1. Waypoint stall watchdog (`StallGuard`)

Recorded waypoints all carry `ForceRotation = true`. In precision mode the autopilot
requires the remaining rotation angle to drop below 0.2 rad before thrusting toward (or
advancing past) a waypoint, and it *backs off toward the previous waypoint* while
misaligned. Near a destination (e.g. a connector docking point) this can deadlock: the
drone hovers or oscillates a few meters above the connector forever. Vanilla
stuck-detection either never fires (the drone keeps moving) or skips the waypoint
**silently without playing its action** (`AdvanceWaypoint(reportRemoval: true,
playAction: false)`), so the connector Lock never happens and playback just ends.

The watchdog tracks per-drone progress toward the current waypoint. When the drone has
made no meaningful progress near it (default: within 50 m, no 0.75 m improvement, for
8 s), it first **clears precision/docking mode**: with docking mode ON, vanilla tightens
the course-correction gate to 0.2 rad *and* thrusts back toward the previous waypoint
while misaligned, which makes the drone oscillate meters short of a connector forever.
Clearing docking mode loosens the gate and disables the retreat branch, and the watchdog
gives the approach a fresh observation window. Only if the drone stalls *again* after that
does it force-advance the waypoint **with its action**, so the connector Lock plays and the
path completes cleanly.

**Default OFF.** Force-advancing a waypoint abandons the approach and fights terminal
docking — for connector approaches prefer `DockingAssist` (§5), which flies the final
meters instead of giving up on them.

Scope (deliberately narrow): only recorder-driven paths (`WaypointsFromPathRecorder`),
never combat AI drones (`AutomaticBehaviour == null`), never WorkArea/Circle/Patrol mode.

### 2. Stuck-skip action restore (`StallGuardPlayActionsOnVanillaSkip`)

When vanilla stuck-detection skips a waypoint on a recorder path, the recorded toolbar
action (connector Lock, etc.) is now played instead of silently dropped.

### 3. Delayed-action freeze guard (`FreezeGuard`)

The vanilla delayed-action execution in `UpdateAfterSimulation10` has no exception
handling: `ActionToolbar[0]` on an empty toolbar throws, `m_delayedAction` is never
cleared, and `UpdateAutopilot` early-returns **forever** (its guard includes
`m_delayedAction != null`) — the drone freezes at that waypoint permanently. The guard
clears a delayed action whose activation time passed long ago without being executed.

### 4. Smooth flight (`SmoothFlight`)

Vanilla `UpdateThrust` is bang-bang: full thrust when "time to target > time to stop"
and speed is under the limit, otherwise zero. At the speed limit (or between successive
waypoints) this produces permanent accelerate/decelerate oscillation.

The plugin replaces it with a proportional velocity controller:

- cruise at the speed limit toward intermediate waypoints (steering only — no more
  braking at every waypoint),
- follow a comfortable braking curve `v = sqrt(2·a·d)` for the **final** waypoint of
  any path that ends (everything except Circle/Patrol) — smooth arrival, no overshoot,
- cancel lateral velocity (drift damping),
- climb proactively over terrain: a heightmap lookahead samples the flight line ahead
  (speed × `SmoothFlightTerrainLookaheadSec`, adaptive ~150 m spacing) and adds a
  proportional climb when terrain rises into it within the `SmoothFlightTerrainClearanceM`
  graze buffer — obstruction semantics, so designed descents and low waypoints are not
  fought. The reactive vanilla min-height band only engages within ~max(15 m, 0.3·MH)
  AGL, under a second of warning at cruise speed. Climb demand is scaled to what the
  drone's thrust can actually deliver and suppressed at the climb ceiling (CA's brake
  takes the response over). Transit legs only;
  `SmoothFlightTerrainLookahead=false` is the kill switch,
- gravity feed-forward so hovering settles instead of bobbing,
- per-axis available-thrust normalization mirroring vanilla's math.

Vanilla behavior is kept when collision avoidance modified the path — and at that
handoff the plugin releases its damper reference velocity, so CA's brake/redirect
actually actuates (a stale cruise vref would otherwise cancel CA's emergency-brake
semantics and fly the old heading into the obstacle) — for combat AI
 drones (custom movement function), and in WorkArea mode. **Precision (docking) mode is
 smoothed too:** vanilla docking braking is coast-only (thrust cuts near the target but
 is never reversed), which slams the drone into the target once stalls are resolved —
 the curve brakes softly instead. Any internal error falls back to vanilla for that tick.

### 5. Terminal docking assist (`DockingAssist`)

Vanilla precision-mode approaches deadlock meters short of the connector (the
ForceRotation retreat oscillation from §1). `DockingAssist` takes over the final leg:
once the drone is within `DockingAssistTriggerRadiusM` of the path's **last** waypoint it
drives the **docking connector** (not the reference block) onto the target connector with a
retreat-free proportional controller — a `min(v_max, √(2·a·d))` approach profile expressed
as a reference velocity for the game's own gravity-compensated damper channel, so the
delivered thrust is exact and mass-independent — and fires the connector `Connect` once
within `DockingAssistLockDistanceM`.

Engagement is hysteretic (it holds through arrival retreat-momentum until lock or waypoint
change; `DockingAssistBailoutRadiusM` is a runaway backstop). `Connect` is idempotent, so
`DockingAssistAutoLock` (default true) is a safety net: ON guarantees the lock from the
plugin, OFF is approach-only — leaving the lock to SE's detection-range auto-dock, a
recorded waypoint action, or an in-game EventController.

Takeover additionally requires a real mate intent: the final waypoint's recorded toolbar
action must name a connector (`Lock`/`SwitchLock`/`Unlock`), or a constraint must already
exist mid-mate. Without that gate, any recorder leg whose final waypoint happens to sit
near a dock connector — a **departure** leg leaving a base, for instance — gets "helpfully"
closed back onto it, re-welding the drone to the base it just left and trapping the loop
(observed on the two-base test loop; fixed in `f1dccfb`). The terminal close is two-phase:
the perpendicular (off-axis) error is cancelled first with lateral/vertical motion, then
the closing run goes along the mating axis; if the gap stops shrinking while thrust is
high, the assist releases as a contact stall — a graceful miss instead of pressing the
hull into structure.

Scope mirrors the other autopilot features: recorder paths only, never combat AI, never
WorkArea, never a custom movement function.

## Configuration

Declared through **Magnetar PluginSdk** (`PluginSdk.Config`): every option carries a
`*OptionAttribute` with description and range, so the plugin appears in **Quasar's
Plugin configuration page** with a full editor (tooltips, bounded inputs, reset-to-
default). Edits made there are pushed onto the live instance by the in-process Quasar
agent — **they apply immediately, no restart needed**.

File: `<MyFileSystem.UserDataPath>/AiFlightImprovements.cfg` — sparse XML (only
non-default values are written; every option is documented with its description and
default in comments). The plugin re-saves shortly after any change and reloads the file
when it is edited by hand (mtime check on the plugin tick), so GUI edits and hand edits
stay in sync. `Enabled=false` is the master kill switch.

| Key | Default | Meaning |
|-----|---------|---------|
| `Enabled` | `true` | Master switch for all plugin behavior |
| `SmoothFlight` | `true` | Enable thrust smoothing (bang-bang → proportional velocity control) |
| `SmoothFlightGain` | `1.0` | Velocity gain (1/s). Higher = snappier, lower = smoother |
| `SmoothFlightBrakeDecel` | `3.0` | Comfortable deceleration (m/s²) for final approach |
| `SmoothFlightApproachDecel` | `2.0` | Gentler deceleration (m/s²) for the approach curve on intermediate waypoints |
| `SmoothFlightMaxAccel` | `12.0` | Cap on commanded acceleration (m/s²) |
| `SmoothFlightPlayerOnly` | `false` | Restrict smoothing to player-owned grids (NPC / mod / faction ships keep vanilla flight) |
| `SmoothFlightTerrainLookahead` | `true` | Proactive terrain lookahead — climb when terrain rises into the flight line (kill switch if it misbehaves) |
| `SmoothFlightTerrainLookaheadSec` | `8.0` | Lookahead horizon (seconds of travel); corridor = speed × this, clamped 60–2500 m |
| `SmoothFlightTerrainClearanceM` | `15` | Graze buffer (m) around the flight line; demand ramps zero→full over max(4× buffer, 100 m) of depth |
| `StallGuard` | `false` | Waypoint stall watchdog — force-advances (abandons) stalled paths; fights terminal docking, prefer `DockingAssist` |
| `StallGuardTimeoutMs` | `8000` | No-progress duration before intervening |
| `StallGuardRadiusM` | `50` | Only act when within this distance of the waypoint |
| `StallGuardPlayActionsOnVanillaSkip` | `true` | Restore actions on vanilla stuck-skips |
| `DockingAssist` | `true` | Terminal docking assist — flies the final meters to the connector + locks |
| `DockingAssistTriggerRadiusM` | `30` | Engage within this distance of the final waypoint |
| `DockingAssistBailoutRadiusM` | `90` | Release the takeover if the grid drifts beyond this distance (runaway backstop) |
| `DockingAssistApproachSpeedMps` | `0.75` | Maximum closing speed toward the docking target |
| `DockingAssistLockDistanceM` | `2.0` | Fire `Connect` within this distance of a detected target |
| `DockingAssistAutoLock` | `true` | Plugin fires `Connect` to complete the lock (OFF = approach only; lock left to SE / waypoint actions / EventController) |
| `FreezeGuard` | `true` | Clear stale delayed actions |
| `FreezeGuardMarginMs` | `3000` | Grace period past activation time |
| `VerboseLogging` | `false` | Extra log lines (member resolution, skip restores) |

## Project layout

```
AiFlightImprovements/
├── Directory.Build.props          # template auto-detection (Steam/Magnetar)
├── Directory.Build.props.user     # committed local overrides → refs/ + magnetar/ mirrors
├── Version.Build.props            # plugin version (single place)
├── quasar-hub.xml                 # Magnetar hub manifest (dev-folder registration)
├── Shared/                        # shared project (imported by ServerPlugin.csproj)
│   ├── Config/                    #   PluginConfig (PluginSdk options → Quasar GUI) + IPluginConfig
│   ├── Logging/                   #   PluginLogger/IPluginLogger/LogFormatter (template)
│   ├── Patches/PatchHelpers.cs    #   HarmonyPatchAll + EnsureCode.Verify (template)
│   ├── Plugin/                    #   Common/ICommonPlugin (template)
│   └── Tools/                     #   EnsureCode/Hashing/CodeChange (template)
├── ServerPlugin/
│   ├── Plugin.cs                  # IPlugin + ICommonPlugin entry point
│   ├── GameAccess.cs              # cached reflection for non-public game members
│   └── Patches/                   # the four patches (server-only)
├── tools/HashHarness/             # computes EnsureCode IL hashes (see below)
├── refs/                          # DS 1.211.19 assemblies (committed mirror of a DS 1.211.19 install)
└── magnetar/Libraries/MagnetarInterim/  # PluginSdk.dll + 0Harmony.dll (committed mirror)
```

Deviation notes vs the stock template:

- `Directory.Build.props.user` is **committed** (points `Dedicated64` → `refs/`,
  `Magnetar` → `magnetar/`, so the project builds anywhere without a local SE/Magnetar
  install; `refs/` and `magnetar/` are committed DLL mirrors — 0Harmony is byte-identical
  to NuGet Lib.Harmony 2.4.2, the refs/ samples are byte-identical to a DS 1.211.19 install).
- Config uses PluginSdk's `ConfigStorage` (sparse XML) + the Quasar remote-config UI
  instead of the template's `PersistentConfig<T>` (removed as dead code); GUI edits and
  hand edits both apply without a server restart.
- Deployment is the Quasar **dev folder**: this repository *is* the deployment (sync to
  the server, restart via Quasar; Magnetar compiles from source on start). The template's
  `DeployPlugin` MSBuild target and the old `build-and-deploy.sh` (Local-folder scp) were
  removed as obsolete.
- Single `net10.0` target (Interim only): the template's `net48` target was removed — the
  patches are verified against DS 1.211.19 and EnsureCode would refuse them on Legacy
  anyway; `app.config` (Framework binding redirects) went with it.
- No ClientPlugin target: every patch is server-side simulation.

## Patch targets & drift protection

| Patch | Target | Type | EnsureCode hash (1.211.19) |
|-------|--------|------|---------------------------|
| `FreezeGuardPatch` | `MyAutopilotComponent.UpdateAfterSimulation10` | prefix | `b922003b` |
| `StallGuardPatch` | `MyAutopilotComponent.UpdateAutopilot` | postfix | `fa447c92` |
| `StuckSkipActionPatch` | `MyAutopilotComponent.AdvanceWaypoint` | prefix (`ref bool playAction`) | `561f041b` |
| `SmoothThrustPatch` | `MyAutopilotComponent.UpdateThrust` | prefix (skips original when active) | `dbd850f9` |

Every patch method carries an `[EnsureCode("<hash>")]` IL-body-hash allowlist (template
mechanism): at load, `PatchHelpers.HarmonyPatchAll` → `EnsureCode.Verify()` hashes each
patched method in the *running* game assemblies; if any hash differs (game update),
**all patches are refused** and the mismatch is logged — the server keeps running on
vanilla behavior instead of misbehaving. Hashes for the DedicatedServer64 and Magnetar
Preloader copies of 1.211.19 are identical.

Secondary safety net: `GameAccess.Validate` resolves every non-public member the patches
touch at init; anything missing disables only the dependent feature (logged), never the
server.

**After a game update:** recompute the hashes and update the attributes:

```sh
cd tools/HashHarness && ~/.dotnet/dotnet run -c Release -- /path/to/DedicatedServer64
# then update [EnsureCode("...")] in ServerPlugin/Patches/*.cs
```

(If a mismatch ever appears in the DS log anyway, the log line contains the *actual*
hash — paste it into the attribute.)

The hashes cover opcodes, numeric operands and labels — **not** member/type references
(deliberate, for cross-runtime stability): a game update that swaps a field or method
inside a patched method can keep the hash. After an update, also eyeball the IL diff of
the four methods (e.g. with `ilspycmd`), not just the hashes.

## Build & deploy

```sh
~/.dotnet/dotnet build ServerPlugin/ServerPlugin.csproj -c Release   # local verification
```

Deployment is the Quasar dev folder: commit + push, sync the server checkout at
`~/quasar/DevPlugins/AiFlightImprovements`, then restart the DS via Quasar — Magnetar
compiles from source on start (`DebugBuild=true`), so no build artifacts are shipped.

**The dedicated server must be restarted (via Quasar) for the plugin to load.**
Verify in the newest DS log (`grep AiFlightImprovements SpaceEngineersDedicated_*.log`):

```
AiFlightImprovements: Loading
AiFlightImprovements: Config loaded from .../AiFlightImprovements.cfg
AiFlightImprovements: Features: Enabled=True, SmoothFlight=True, DockingAssist=True, StallGuard=False, ...
```

During flight, watchdog interventions are logged as:

```
AiFlightImprovements: StallGuard: force-advanced waypoint (index N, dist X m, no progress for Y s) — playing waypoint action.
```

If the log shows `Detected conflicting code changes` → game version drift; recompute
the hashes (above). If it shows `required private members missing` → member rename;
check `GameAccess` against the new game code.

## Known limitations

- `StallGuard` completes the path and plays the connector action, but does not physically
  fly the drone the last meters if it is dead-stopped outside the connector's docking range.
  For connector approaches prefer `DockingAssist` (§5), which flies the final meters with a
  retreat-free controller; `StallGuard` is a last-resort path completer and defaults to OFF.
- Smoothing is disabled in WorkArea / combat-AI / collision-avoidance contexts by design.
- For connector targets with `ForceRotation` waypoints, keep the block's **align to
  planet gravity** enabled: observed on 1.211.19 that with it off the rotation gate can
  fail to complete and the vanilla approach stalls meters short of the target. `DockingAssist`
  (§5) bypasses this by flying the terminal leg itself, and `StallGuard`'s docking-mode
  clearing also loosens the gate on a stall.
- Smoothing replaces vanilla's per-waypoint `stoppingTimeMultiplier` braking with the
  uniform curve; tune `SmoothFlightBrakeDecel` to taste.
- Waypoint coordinates are the recorded originals: re-record after a target grid moves.
- `FreezeGuardMarginMs` must exceed the largest legitimate waypoint-action delay, else a
  pending action is cleared before it plays.
- StallGuard's docking-mode recovery flips the block's precision toggle off mid-flight
  (the block reads the component flag) — expected, not a desync.
- Stuck-skip action restore replays *any* recorded action of the skipped waypoint
  (including block-settings toggles); if a recorder path carries non-grab actions,
  disable `StallGuardPlayActionsOnVanillaSkip` to keep skips side-effect free.
- PluginSdk is used for configuration only (schema, discovery, storage). Chat commands,
  stats, mission screens and the other SDK surfaces are not used.
