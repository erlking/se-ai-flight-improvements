using System;
using System.IO;
using System.Reflection;
using Shared.Tools;

// Computes EnsureCode IL body hashes for the patched MyAutopilotComponent methods,
// using the exact algorithm the plugin runtime uses (Shared/Tools/Hashing.cs).
// Usage: HashHarness <dir-containing-Sandbox.Game.dll-and-dependencies>
internal static class Program
{
    private static int Main(string[] args)
    {
        if (args.Length < 1)
        {
            Console.Error.WriteLine("Usage: HashHarness <refs-dir>");
            return 1;
        }

        string refsDir = Path.GetFullPath(args[0]);
        AppDomain.CurrentDomain.AssemblyResolve += (s, e) =>
        {
            string name = new AssemblyName(e.Name).Name;
            string path = Path.Combine(refsDir, name + ".dll");
            return File.Exists(path) ? Assembly.LoadFrom(path) : null;
        };

        Assembly asm = Assembly.LoadFrom(Path.Combine(refsDir, "Sandbox.Game.dll"));
        Type type = asm.GetType("Sandbox.Game.EntityComponents.MyAutopilotComponent");
        if (type == null)
        {
            Console.Error.WriteLine("MyAutopilotComponent not found");
            return 2;
        }

        string[] methods = { "UpdateAfterSimulation10", "UpdateAutopilot", "AdvanceWaypoint", "UpdateThrust" };
        foreach (string name in methods)
        {
            MethodInfo mi = type.GetMethod(name, BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance);
            if (mi == null)
            {
                Console.Error.WriteLine($"{name}: NOT FOUND");
                return 3;
            }
            Console.WriteLine($"{name}={mi.HashBody():x8}");
        }
        return 0;
    }
}
