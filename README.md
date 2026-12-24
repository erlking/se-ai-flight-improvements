# AiFlightImprovements

Magnetar server plugin for Space Engineers. The current source targets **DS 1.211.19 /
MagnetarInterim** and **.NET 10 (CoreCLR)**. It makes AI Flight Block and AI Recorder Block
drone flights more reliable and smoother.

The plugin follows the [CometWorks server-plugin template](https://github.com/CometWorks/server-plugin-template),
using the server-only `ServerPlugin` + `Shared` layout. All changes are Harmony prefix/postfix
patches applied when the plugin loads; game files on disk are not modified.

## What it fixes

### 1. Waypoint stall watchdog (`StallGuard`)

`StallGuard` watches recorder-driven waypoints for a lack of meaningful progress. When a
drone remains near a waypoint without closing enough distance for the configured timeout,
it can first clear precision/docking mode and then force-advance the waypoint **with its
recorded action**, allowing a connector Lock or other action to run.

**Default OFF.** Force-advancing abandons the current approach and can fight terminal
docking. For connector approaches, prefer `DockingAssist`, which flies the final approach
instead of giving up on it.

The watchdog is deliberately scoped to recorder-driven paths and excludes WorkArea,
Circle/Patrol, and automatic-behaviour tasks.

### 2. Stuck-skip action restore (`StallGuardPlayActionsOnVanillaSkip`)

When vanilla stuck detection skips a recorder waypoint with `playAction: false`, the patch
restores the waypoint's recorded toolbar action instead of silently dropping it. This keeps
connector Lock and other recorded actions from being lost when vanilla advances a waypoint.

### 3. Delayed-action freeze guard (`FreezeGuard`)

Vanilla delayed waypoint actions can remain queued after an exception, causing the
autopilot to stay frozen. `FreezeGuard` clears a delayed action after its activation time
has passed by more than `FreezeGuardMarginMs`, allowing subsequent updates to continue.

### 4. Smooth flight (`SmoothFlight`)

Vanilla thrust control is bang-bang and can oscillate at speed limits or between waypoints.
The plugin uses the game's dampener reference-velocity channel for proportional control.

Current behavior includes:

- proportional thrust control and lateral drift damping;
- braking curves, near-waypoint speed caps, and creep-on behavior for recorder paths;
- AI Basic start/middle-waypoint fly-through with turn-limited pass speeds, plus a
  smooth final stop and low-speed arrival creep;
- proactive terrain lookahead along the remaining flight path, with natural-gravity and
  thrust-capability gates;
- optional restriction to grids owned by known human players;
- precision/docking-mode smoothing unless `SmoothFlightBypassInDockingMode` is enabled.

Smooth flight yields to custom movement functions, WorkArea mode, automatic behaviour,
and active combat AI. An activated offensive combat block takes priority immediately; a
defensive block takes priority only while locking/fleeing (`CombatStateActive`). A combat-state
read error fails closed for that tick. Internal errors also fall back to vanilla thrust for
that tick.

### 5. Terminal docking assist (`DockingAssist`)

`DockingAssist` takes over the final leg of a recorder path when the path has mate intent
(a `Lock`/`SwitchLock` action) or a connector constraint already exists. It drives the
ship's docking connector onto the target using the game's dampener channel and queues
`Connect()` on the main thread.

The assist has hysteresis, a bailout backstop, contact-stall recovery, and optional
`Connect()` auto-lock. With `DockingAssistAutoLock` off, it performs the approach and leaves
the weld to SE, a recorded action, or an EventController.

The latest handoff behavior also yields to combat AI and other flight tasks. A misaligned
arrival releases the assist without pressing the hull into the target. With
`LoopStallWatchdog` off, recorder playback continues so vanilla can continue; with the
watchdog on, playback can be stopped for a fresh recovery attempt.

Scope is recorder-driven terminal approaches. Combat AI, WorkArea, custom movement, and
new foreign tasks take priority over an existing takeover.

### 6. Loop stall watchdog (`LoopStallWatchdog`)

`LoopStallWatchdog` is an optional last-resort recovery for unattended recorder-path loops.
It is **OFF by default** and only considers grids whose autopilot is enabled and which have
flown a recorder path during the current plugin session. Mated grids, combat/automatic
behaviour, WorkArea tasks, and grids currently owned by `DockingAssist` are excluded.

When a stranded condition persists, the watchdog can replay a landing recorder or enable an
AI Basic mission. Optional impulse escalation can apply a mass-scaled physical impulse after
task-level remedies are exhausted. The default delay before recovery is 120 seconds.

## Configuration

Configuration is declared through **Magnetar PluginSdk**. Options with SDK option attributes
appear in Quasar's plugin-configuration editor with descriptions and ranges. Edits are pushed
to the live plugin and apply without a server restart.

The file is:

`<MyFileSystem.UserDataPath>/AiFlightImprovements.cfg`

It is sparse XML. The plugin saves after changes and reloads the file when its modification
time changes, so GUI and hand edits stay synchronized. `Enabled=false` is the master kill
switch. `Shared/Config/PluginConfig.cs` is authoritative for option descriptions and ranges.

| Key | Default | Meaning |
|-----|---------|---------|
| `Enabled` | `true` | Master switch for all plugin behavior |
| `SmoothFlight` | `true` | Enable proportional smooth flight |
| `SmoothFlightBypassInDockingMode` | `false` | Use vanilla thrust while precision/docking mode is active |
| `SmoothFlightGain` | `3.0` | Velocity gain (1/s); higher is snappier |
| `SmoothFlightBrakeDecel` | `5.0` | Final-waypoint comfort deceleration (m/s²) |
| `SmoothFlightApproachDecel` | `4.0` | Intermediate-waypoint approach deceleration (m/s²) |
| `SmoothFlightMaxAccel` | `12.0` | Cap on commanded acceleration (m/s²) |
| `SmoothFlightBasicMiddleMaxPassMps` | `35.0` | AI Basic middle-waypoint pass-speed ceiling (m/s) |
| `SmoothFlightBasicMiddleMinPassMps` | `6.0` | AI Basic tight-hairpin pass-speed floor (m/s) |
| `SmoothFlightBasicStartPassMps` | `10.0` | AI Basic start-waypoint pass-speed cap (m/s) |
| `SmoothFlightBasicTurnTimeBudgetS` | `6.0` | Turn-time budget used to limit cornering speed (s) |
| `SmoothFlightBasicEndStopMarginM` | `2.0` | AI Basic final-waypoint stop margin (m) |
| `SmoothFlightBasicEndCreepMps` | `1.0` | AI Basic final arrival creep speed (m/s) |
| `SmoothFlightPlayerOnly` | `false` | Restrict smoothing to grids owned by known human players |
| `SmoothFlightTerrainLookahead` | `true` | Enable proactive terrain lookahead |
| `SmoothFlightTerrainLookaheadSec` | `15.0` | Lookahead horizon in seconds; corridor is clamped to 60–2500 m and remaining path length |
| `SmoothFlightTerrainClearanceM` | `20.0` | Terrain graze buffer (m); demand ramps over the configured depth |
| `RecorderOrientationTracking` | `false` | Track recorded orientation on PRE recorder paths; requires a coherent recording |
| `LoopStallWatchdog` | `false` | Enable session-scoped stranded-loop recovery |
| `LoopStallWatchdogDelaySec` | `120.0` | Stranded-condition delay before loop recovery (s) |
| `LoopStallWatchdogImpulseEscalation` | `false` | Allow physical impulse recovery after task-level attempts |
| `StallGuard` | `false` | Enable recorder-waypoint stall watchdog |
| `StallGuardTimeoutMs` | `8000` | No-progress duration before intervention (ms) |
| `StallGuardRadiusM` | `50.0` | Maximum waypoint distance for stall intervention (m) |
| `StallGuardPlayActionsOnVanillaSkip` | `true` | Restore recorded actions on vanilla stuck-skips |
| `DockingAssist` | `true` | Enable terminal docking assist |
| `DockingAssistTriggerRadiusM` | `15.0` | Initial takeover radius around the final waypoint (m) |
| `DockingAssistBailoutRadiusM` | `90.0` | Runaway release radius while engaged (m) |
| `DockingAssistApproachSpeedMps` | `0.75` | Maximum terminal closing speed (m/s) |
| `DockingAssistLockDistanceM` | `2.0` | Distance within which `Connect()` is attempted (m) |
| `DockingAssistAutoLock` | `true` | Fire `Connect()` to complete the weld; off is approach-only |
| `FreezeGuard` | `true` | Clear stale delayed waypoint actions |
| `FreezeGuardMarginMs` | `3000` | Grace period after delayed-action activation (ms) |
| `VerboseLogging` | `false` | Enable additional diagnostic log lines |

### Advanced code-level options

These settings exist in `PluginConfig.cs` but do not have SDK `*OptionAttribute`s, so they
are not guaranteed to appear in Quasar's generated editor.

| Key | Default | Meaning |
|-----|---------|---------|
| `DockAssistGroundPopRetry` | `true` | Allow the terminal ground-pop retry behavior |
| `DockAssistTerminalYawGate` | `false` | Enable the optional terminal yaw-rotation gate |

## Project layout

```text
AiFlightImprovements/
├── AIFlightImprovementsServer.xml  # dev/hub manifest (no Commit in this copy)
├── AiFlightImprovements.slnx
├── Clean.bat / clean.sh
├── Directory.Build.props           # Steam/Magnetar path detection and shared imports
├── Version.Build.props             # plugin version properties
├── ServerPlugin/
│   ├── ServerPlugin.csproj
│   ├── Plugin.cs                   # plugin entry point and lifecycle
│   ├── GameAccess.cs               # cached reflection for game members
│   └── Patches/                    # server-side Harmony patches
├── Shared/
│   ├── Shared.projitems / Shared.shproj
│   ├── Config/                     # PluginSdk configuration and defaults
│   ├── Logging/
│   ├── Patches/                    # Harmony patching and EnsureCode verification
│   ├── Plugin/
│   └── Tools/                      # EnsureCode, hashing, and code-change types
└── tools/HashHarness/              # recomputes EnsureCode hashes
    ├── HashHarness.csproj
    └── Program.cs
```

The public source snapshot intentionally contains no `refs/`, `magnetar/`, committed DLLs,
`docs/`, or tracked `Directory.Build.props.user`. Local build overrides are ignored through
the `*.user` pattern. `tools/HashHarness` uses the NuGet `Lib.Harmony` 2.4.2 package rather
than a missing local Harmony DLL.

`AIFlightImprovementsServer.xml` is the in-repository manifest. For MagnetarHub publication,
use the hub copy at `Plugins/AIFlightImprovements.xml` (dropping the `Server` suffix) and add
the full published `<Commit>` pin. The hub descriptor is authoritative for the published
source commit.

## Build and deploy

Prerequisites are a .NET 10 SDK, a DS 1.211.19 `DedicatedServer64` reference folder, and a
MagnetarInterim installation containing `PluginSdk.dll`.

Create an ignored `Directory.Build.props.user` with local paths, or pass the equivalent
MSBuild properties on the command line:

```xml
<Project>
  <PropertyGroup>
    <Dedicated64>/path/to/DedicatedServer64</Dedicated64>
    <Magnetar>/path/to/Magnetar</Magnetar>
  </PropertyGroup>
</Project>
```

Build the plugin:

```sh
dotnet build ServerPlugin/ServerPlugin.csproj -c Release
```

For a hub-style no-`LOCAL_BUILD` MSBuild check, disable SDK-generated assembly information
because `Plugin.cs` supplies explicit assembly attributes:

```sh
dotnet build ServerPlugin/ServerPlugin.csproj -c Release \
  -p:DefineConstants=TRACE%3BMAGNETAR \
  -p:GenerateAssemblyInfo=false
```

Recompute the patch hashes after a game update:

```sh
dotnet run --project tools/HashHarness/HashHarness.csproj -c Release -- /path/to/DedicatedServer64
```

Deployment is through the Quasar dev folder: commit and push the source, sync it to the
server's plugin checkout, and restart the dedicated server through Quasar. Magnetar compiles
from source at startup; build artifacts are not shipped. Check the newest dedicated-server
log for `AiFlightImprovements: Loading`, successful initialization, `Detected conflicting
code changes`, or `required private members missing`.

When cutting a release, update `Version.Build.props`, the explicit assembly attributes in
`Plugin.cs`, the release tag, and the hub `<Commit>` together.

## Patch targets and drift protection

| Patch | Target | Type | EnsureCode hash (DS 1.211.19) |
|-------|--------|------|------------------------------|
| `FreezeGuardPatch` | `MyAutopilotComponent.UpdateAfterSimulation10` | prefix | `b922003b` |
| `StallGuardPatch` | `MyAutopilotComponent.UpdateAutopilot` | postfix | `fa447c92` |
| `StuckSkipActionPatch` | `MyAutopilotComponent.AdvanceWaypoint` | prefix (`ref bool playAction`) | `561f041b` |
| `SmoothThrustPatch` | `MyAutopilotComponent.UpdateThrust` | prefix (skips original when active) | `dbd850f9` |

`DockingAssist` and `LoopStallWatchdog` run from the existing autopilot hooks rather than
adding separate Harmony targets.

Every patch method carries an `[EnsureCode("<hash>")]` allowlist. At load,
`PatchHelpers.HarmonyPatchAll` calls `EnsureCode.Verify()`; a mismatch refuses all patches
and logs the conflict instead of risking incompatible behavior. `GameAccess.Validate`
additionally resolves required non-public members and disables dependent features when a
member is missing.

The hashes cover opcodes, numeric operands, and labels, not member/type references. After a
game update, recompute the hashes **and** inspect the IL of the four patched methods.

## Known limitations and operational notes

- `StallGuard` can abandon a stalled path and does not replace the final terminal approach;
  use `DockingAssist` for connector docking. It defaults to OFF.
- Smooth flight yields to active combat AI, custom movement functions, automatic behaviour,
  and WorkArea mode. Collision-avoidance-modified paths remain under the controller, with
  reference-velocity ownership handled when flight stands down.
- Terrain lookahead depends on planet heightmaps and natural gravity. It stands down outside
  natural gravity wells and can be disabled with `SmoothFlightTerrainLookahead=false`.
- `SmoothFlightPlayerOnly` relies on the game's player/owner registry; grids without a
  verifiably known human owner keep vanilla flight when the option is enabled.
- Docking still requires suitable connector geometry and alignment. Misaligned approaches
  release the assist; enable `LoopStallWatchdog` if automatic recovery is wanted.
- Recorded waypoint coordinates are the original recorded coordinates. Re-record paths after
  a target grid moves.
- `FreezeGuardMarginMs` must exceed the largest legitimate waypoint-action delay, otherwise
  a pending action can be cleared before it plays.
- `StallGuardPlayActionsOnVanillaSkip` can replay any recorded action, including non-grab
  actions. Disable it for paths where skipped actions must remain side-effect free.
- `RecorderOrientationTracking` is OFF by default and should only be enabled with a coherent
  recording; contradictory recorded attitudes can make the gyro chase targets.
- `DockAssistGroundPopRetry` and `DockAssistTerminalYawGate` are advanced code-level options,
  not SDK-exposed options.
- PluginSdk is used for configuration only. Chat commands, stats, mission screens, and the
  other SDK surfaces are not used.
