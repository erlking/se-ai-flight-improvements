using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using Sandbox.Game.Entities;
using Sandbox.Game.Entities.Cube;
using Sandbox.Game.GameSystems;
using Shared.Logging;
using VRageMath;

namespace AiFlightImprovements;

// Cached reflection access to game members that are not public.
// Everything here is resolved once at plugin init; failures disable the
// dependent feature instead of crashing the server.
internal static class GameAccess
{
    private const BindingFlags Flags = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance;

    // MyAutopilotComponent private state
    public static FieldInfo DelayedAction;
    public static FieldInfo DelayedActionActivationTime;
    public static FieldInfo DelayedActionItems;
    public static FieldInfo DockingModeEnabled;
    public static PropertyInfo PreciseRotationProperty;
    public static FieldInfo TerminalBlockField;
    public static FieldInfo ShipControllerField;
    public static FieldInfo CustomMovementFunction;
    public static FieldInfo MinHeightClimbRatio;
    public static FieldInfo MinHeightClimbUp;
    public static FieldInfo CurrentInfo;
    public static PropertyInfo BlockForPositionReference;
    public static PropertyInfo MinHeightAlignmentEnabled;

    // Sync<bool, ...>.Value (used for m_dockingModeEnabled)
    private static readonly Dictionary<Type, PropertyInfo> SyncValueCache = new Dictionary<Type, PropertyInfo>();

    // Cached members by declaring type (grid physics, planet info)
    private static PropertyInfo m_gridPhysicsProperty;
    private static readonly Dictionary<string, MemberInfo> PhysicsMembers = new Dictionary<string, MemberInfo>();

    public static bool PhysicsAvailable;
    public static bool ValidateRan;

    public static void Validate(IPluginLogger log, bool verbose)
    {
        Type t = typeof(Sandbox.Game.EntityComponents.MyAutopilotComponent);
        DelayedAction = ResolveField(t, "m_delayedAction");
        DelayedActionActivationTime = ResolveField(t, "m_activationTimeForDelayedAction");
        DelayedActionItems = ResolveField(t, "m_delayedActionItems");
        DockingModeEnabled = ResolveField(t, "m_dockingModeEnabled");
        CustomMovementFunction = ResolveField(t, "m_customMovementFunction");
        MinHeightClimbRatio = ResolveField(t, "m_minHeightClimbRatio");
        MinHeightClimbUp = ResolveField(t, "m_minHeightClimbUp");
        CurrentInfo = ResolveField(t, "m_currentInfo");
        // m_blockForPositionReference and m_isMinHeightAlignmentEnabled are properties, not fields.
        BlockForPositionReference = ResolveProperty(t, "m_blockForPositionReference");
        MinHeightAlignmentEnabled = ResolveProperty(t, "m_isMinHeightAlignmentEnabled");
        PreciseRotationProperty = ResolveProperty(t, "PreciseRotation");
        TerminalBlockField = ResolveField(t, "m_terminalBlock");
        ShipControllerField = ResolveField(t, "m_shipController");

        // MyCubeGrid has two visible "Physics" properties (MyGridPhysics here, MyPhysicsComponentBase
        // inherited from MyEntity); GetProperty throws AmbiguousMatchException, so pick the declared one.
        m_gridPhysicsProperty = typeof(MyCubeGrid)
            .GetProperties(Flags)
            .FirstOrDefault(p => p.Name == "Physics" && p.DeclaringType == typeof(MyCubeGrid));

        ValidateRan = true;
        PhysicsAvailable = m_gridPhysicsProperty != null;

        if (verbose)
            log.Info(
                "Member resolution: m_delayedAction={0}, m_activationTimeForDelayedAction={1}, m_delayedActionItems={2}, m_dockingModeEnabled={3}, m_customMovementFunction={4}, m_minHeightClimbRatio={5}, m_minHeightClimbUp={6}, m_currentInfo={7}, m_blockForPositionReference={8}, m_isMinHeightAlignmentEnabled={9}, CubeGrid.Physics={10}",
                Ok(DelayedAction), Ok(DelayedActionActivationTime), Ok(DelayedActionItems),
                Ok(DockingModeEnabled), Ok(CustomMovementFunction), Ok(MinHeightClimbRatio),
                Ok(MinHeightClimbUp), Ok(CurrentInfo), Ok(BlockForPositionReference),
                Ok(MinHeightAlignmentEnabled), Ok(m_gridPhysicsProperty)
            );
    }

    private static string Ok(object member) => member != null ? "ok" : "MISSING";

    public static bool FreezeGuardReady => DelayedAction != null && DelayedActionActivationTime != null && DelayedActionItems != null;
    public static bool StallGuardReady => BlockForPositionReference != null;
    public static bool SmoothThrustReady =>
        DockingModeEnabled != null && CustomMovementFunction != null &&
        MinHeightClimbRatio != null && MinHeightClimbUp != null &&
        MinHeightAlignmentEnabled != null && CurrentInfo != null &&
        BlockForPositionReference != null && PhysicsAvailable;

    private static FieldInfo ResolveField(Type type, string name)
    {
        try
        {
            return type.GetField(name, Flags);
        }
        catch
        {
            return null;
        }
    }

    private static PropertyInfo ResolveProperty(Type type, string name)
    {
        try
        {
            return type.GetProperty(name, Flags);
        }
        catch
        {
            return null;
        }
    }

    // --- MyAutopilotComponent accessors ---

    public static bool GetDockingModeEnabled(object component)
    {
        object sync = DockingModeEnabled?.GetValue(component);
        if (sync == null)
            return false;
        object value = GetSyncValue(sync);
        return value is bool b && b;
    }

    // The "Precision Mode On" toolbar action on the flight block toggles the plain
    // PreciseRotation auto-property, NOT the docking-mode sync field. A recorder path
    // that turns PRE on mid-path (waypoint toolbar action) therefore left the hook gate
    // closed all the way to the connector when the gate only read docking mode -
    // observed 09:47: recOff pinned 60-95 deg through the landing while "PRE ON at wp1".
    // Gates must accept either member.
    public static bool GetPreciseRotationEnabled(object component)
    {
        object value = PreciseRotationProperty?.GetValue(component);
        return value is bool b && b;
    }

    // --- Main-thread dispatch for state mutations the game's parallel update reads ---
    // ParallelTasks runs UpdateAutopilot/UpdateThrust on worker threads; mutating AI
    // component state from those workers raced a vanilla read into a server-killing NRE
    // (14:56:02). MySandboxGame.Invoke queues onto the main thread instead.
    public static void InvokeOnMainThread(Action action, string invoker)
    {
        try
        {
            Sandbox.MySandboxGame.Static.Invoke(action, invoker);
        }
        catch { }
    }

    // --- Path-recorder playback handoff (DockingAssist terminal takeover) ---
    // Stopping the recorder's playback is the same operation the connector toolbar
    // actions perform, so the flight block's behavior idles through its normal
    // no-waypoints path instead of being torn down mid-flight (deactivating the
    // behavior from a worker thread NRE'd the server; even deferred it spun the
    // parallel stack into a frozen world). Pure reflection: no schema risk.

    private static System.Collections.IList GetBlockComponents(Sandbox.Game.Entities.MyCubeBlock block)
    {
        var list = new System.Collections.Generic.List<object>();
        try
        {
            foreach (var c in block.Components)
                list.Add(c);
        }
        catch { }
        return list;
    }

    private static object FindPathRecorderComponent(Sandbox.Game.Entities.MyCubeBlock block, bool playingOnly)
    {
        foreach (var c in GetBlockComponents(block))
        {
            if (c == null || c.GetType().Name != "MyPathRecorderComponent") continue;
            var prop = c.GetType().GetProperty("IsPlaying");
            object cur = prop?.GetValue(c);
            if (cur is bool b && b == playingOnly)
                return c;
        }
        return null;
    }

    private static bool SetPathRecorderPlaying(object component, bool on)
    {
        var field = component.GetType().GetField("m_isPlaying",
            System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
        if (field == null) return false;
        var sync = field.GetValue(component);
        if (sync == null) return false;
        var valueProp = sync.GetType().GetProperty("Value");
        if (valueProp == null || valueProp.GetSetMethod() == null) return false;
        valueProp.SetValue(sync, on);
        return true;
    }

    private static string PathRecorderBlockName(object component)
    {
        try
        {
            var entProp = component.GetType().GetProperty("Entity");
            if (entProp?.GetValue(component) is Sandbox.Game.Entities.MyCubeBlock cb)
                return (cb as Sandbox.Game.Entities.Cube.MyTerminalBlock)?.CustomName.ToString() ?? cb.GetType().Name;
        }
        catch { }
        return "recorder";
    }

    public static bool StopPathRecorderPlayback(MyCubeGrid grid, out string recorderName, out string note)
    {
        recorderName = "";
        note = "";
        if (grid == null) return false;
        foreach (var slim in grid.CubeBlocks)
        {
            if (slim?.FatBlock == null) continue;
            object comp = FindPathRecorderComponent(slim.FatBlock, true);
            if (comp == null) continue;
            if (!SetPathRecorderPlaying(comp, false)) return false;
            recorderName = PathRecorderBlockName(comp);
            note = recorderName;
            return true;
        }
        return false;
    }

    public static bool RestorePathRecorderPlayback(MyCubeGrid grid, string recorderName, out string note)
    {
        note = "";
        if (grid == null) return false;
        foreach (var slim in grid.CubeBlocks)
        {
            if (slim?.FatBlock == null) continue;
            string nm = (slim.FatBlock as Sandbox.Game.Entities.Cube.MyTerminalBlock)?.CustomName.ToString();
            if (nm != recorderName) continue;
            object comp = FindPathRecorderComponent(slim.FatBlock, false);
            if (comp == null) continue;
            if (!SetPathRecorderPlaying(comp, true)) return false;
            note = recorderName;
            return true;
        }
        return false;
    }

    // Handoff contract enforcement: while DockingAssist owns the terminal, playback must
    // stay stopped. Something re-triggered it mid-handoff (observed 17:22-17:24: wp back
    // to 3 while DA held, two vref writers cancelling into a frozen 5.96 m gap and the
    // +/-400 kN chatter). This stops it again and lets the caller log who re-triggered.
    public static bool EnsurePlaybackStopped(MyCubeGrid grid, string recorderName, out string note)
    {
        note = "";
        if (grid == null) return false;
        foreach (var slim in grid.CubeBlocks)
        {
            if (slim?.FatBlock == null) continue;
            string nm = (slim.FatBlock as Sandbox.Game.Entities.Cube.MyTerminalBlock)?.CustomName.ToString();
            if (nm != recorderName) continue;
            object comp = FindPathRecorderComponent(slim.FatBlock, true);
            if (comp == null) return false; // not playing: contract intact
            if (!SetPathRecorderPlaying(comp, false)) return false;
            note = recorderName;
            return true;
        }
        return false;
    }

    // The drone's AP component was hand-added via reflection; its private engine
    // references (position reference, terminal block, ship controller) are not part of
    // the save schema, so every world load leaves them NULL and vanilla AP then flies
    // on garbage deltas - observed: drone flying around and reversing into the ground
    // on an otherwise-vanilla recorder path. Repair them from the seat/remote-control
    // block on sight, before vanilla touches them this tick.
    public static bool RepairAutoPilotRefs(object component, out string note)
    {
        note = null;
        bool needBlock = BlockForPositionReference != null && BlockForPositionReference.GetValue(component) == null;
        bool needTerm = TerminalBlockField != null && TerminalBlockField.GetValue(component) == null;
        bool needShip = ShipControllerField != null && ShipControllerField.GetValue(component) == null;
        if (!needBlock && !needTerm && !needShip)
            return false;
        var entProp = component.GetType().GetProperty("Entity",
            System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.FlattenHierarchy);
        var grid = entProp?.GetValue(component) as MyCubeGrid;
        if (grid == null) { note = "no grid"; return false; }
        Sandbox.Game.Entities.Cube.MyTerminalBlock seat = null;
        foreach (var slim in grid.CubeBlocks)
        {
            if (slim.FatBlock is Sandbox.Game.Entities.Cube.MyTerminalBlock tb &&
                (tb is Sandbox.Game.Entities.MyCockpit || tb.GetType().Name.Contains("RemoteControl") || tb is Sandbox.ModAPI.IMyShipController))
            { seat = tb; break; }
        }
        if (seat == null) { note = "no seat block"; return false; }
        if (needBlock) BlockForPositionReference.SetValue(component, seat);
        if (needTerm) TerminalBlockField.SetValue(component, seat);
        if (needShip) ShipControllerField.SetValue(component, seat);
        note = seat.GetType().Name + " '" + seat.CustomName + "'";
        return true;
    }

    public static object GetSyncValue(object sync)
    {
        Type type = sync.GetType();
        lock (SyncValueCache)
        {
            if (!SyncValueCache.TryGetValue(type, out PropertyInfo prop))
            {
                prop = type.GetProperty("Value", Flags);
                SyncValueCache[type] = prop;
            }
            return prop?.GetValue(sync);
        }
    }

    public static MyTerminalBlock GetBlockRef(object component)
    {
        return BlockForPositionReference?.GetValue(component) as MyTerminalBlock;
    }

    public static bool GetMinHeightAlignmentEnabled(object component)
    {
        object value = MinHeightAlignmentEnabled?.GetValue(component);
        return value is bool b && b;
    }

    public static float GetMinHeightClimbRatio(object component)
    {
        object value = MinHeightClimbRatio?.GetValue(component);
        return value is float f ? f : 0f;
    }

    public static Vector3D GetMinHeightClimbUp(object component)
    {
        object value = MinHeightClimbUp?.GetValue(component);
        return value is Vector3D v ? v : Vector3D.Zero;
    }

    // World up (normalized anti-natural-gravity) at the autopilot's position — used by
    // the terrain lookahead (climb channel + dive protection), the watchdog's impulse
    // fallback and DockingAssist's ground-pop/yaw-gate axes. Queries
    // MyGravityProviderSystem.CalculateNaturalGravityInPoint (static, reflection-free,
    // thread-safe): natural gravity at a point, Zero outside natural gravity wells — so
    // deep space, planetless worlds and artificial-gravity-only stations all report Zero
    // and every caller's LengthSquared() > 0.5 gate stands down.
    // The previous implementation read PlanetCoordInformation.GravityWorld — a struct
    // field on the autopilot (boxed, never null) that defaults to Down when no planet is
    // cached, so off-planet it yielded a fake +Y "up" and defeated the planetless-world
    // guards (Gemini audit 2026-12-22). The lazy MemberInfo cache it needed is gone with
    // it (its unsynchronized writes raced across parallel UpdateThrust workers — same
    // audit).
    public static Vector3D GetGravityUp(object component)
    {
        try
        {
            MyTerminalBlock block = GetBlockRef(component);
            Vector3D pos = block?.PositionComp != null
                ? block.PositionComp.GetPosition()
                : component is Sandbox.Game.EntityComponents.MyAutopilotComponent ap
                    ? ap.ReferencePosition
                    : Vector3D.Zero;
            Vector3 natGrav = MyGravityProviderSystem.CalculateNaturalGravityInPoint(pos);
            if (natGrav.LengthSquared() <= 1.0E-04f)
                return Vector3D.Zero;
            return -Vector3D.Normalize(new Vector3D(natGrav.X, natGrav.Y, natGrav.Z));
        }
        catch
        {
            return Vector3D.Zero;
        }
    }

    // Local gravity vector (m/s^2) from the grid physics — Gravity is a public member on
    // MyPhysicsComponentBase (inherited), resolved through the per-type member cache.
    public static Vector3D GetGravity(object physics)
    {
        return ToVector3D(SafeGetValue(ResolvePhysicsMember(physics, "Gravity"), physics));
    }

    // --- Grid physics accessors (reflection, cached per physics type) ---

    public static object GetPhysics(MyCubeGrid grid)
    {
        if (grid == null || m_gridPhysicsProperty == null)
            return null;
        try
        {
            return m_gridPhysicsProperty.GetValue(grid);
        }
        catch
        {
            return null;
        }
    }

    public static Vector3D GetLinearVelocity(object physics)
    {
        MemberInfo member = ResolvePhysicsMember(physics, "LinearVelocity");
        object value = SafeGetValue(member, physics);
        return ToVector3D(value);
    }

    public static double GetMass(object physics)
    {
        MemberInfo member = ResolvePhysicsMember(physics, "Mass");
        object value = SafeGetValue(member, physics);
        if (value is double d)
            return d;
        if (value is float f)
            return f;
        if (value is int i)
            return i;
        return 0.0;
    }

    private static MemberInfo ResolvePhysicsMember(object physics, string name)
    {
        if (physics == null)
            return null;
        return ResolveMember(physics.GetType(), name);
    }

    // Resolves a field or property by name once per declaring type and caches the result.
    private static MemberInfo ResolveMember(Type type, string name)
    {
        string key = type.FullName + "." + name;
        lock (PhysicsMembers)
        {
            if (PhysicsMembers.TryGetValue(key, out MemberInfo cached))
                return cached;
            MemberInfo member = type.GetProperty(name, Flags) ?? (MemberInfo)type.GetField(name, Flags);
            PhysicsMembers[key] = member;
            return member;
        }
    }

    private static object SafeGetValue(MemberInfo member, object target)
    {
        if (member == null || target == null)
            return null;
        try
        {
            return member is PropertyInfo p ? p.GetValue(target, null) : ((FieldInfo)member).GetValue(target);
        }
        catch
        {
            return null;
        }
    }

    private static Vector3D ToVector3D(object value)
    {
        if (value is Vector3D d)
            return d;
        if (value is Vector3 v)
            return new Vector3D(v.X, v.Y, v.Z);
        return Vector3D.Zero;
    }
}
