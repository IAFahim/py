using System;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;

namespace Py.Tour;

public static class Tour
{
    public static Report Run(TextWriter output, bool quick, string? only = null)
    {
        var report = new Report(output, quick);
        report.Header($"py tour: {RuntimeInformation.FrameworkDescription}, {RuntimeInformation.OSDescription.Trim()} {RuntimeInformation.ProcessArchitecture}, {Environment.ProcessorCount} cores{(quick ? ", quick" : "")}");
        if (Want(only, "determinism")) report.Run("determinism", "Same bits on any number of threads", "A heap of 1,000 tumbling crates is shoved on a script and stepped on 1, 2, 4 and 8 worker threads.", s => Determinism.Workers(s, quick));
        if (Want(only, "rollback")) report.Run("rollback", "Save, rewind and replay", "The world is saved mid-run, run on, rewound and replayed; a client is synced from a delta.", s => Determinism.Rollback(s, quick));
        if (Want(only, "speed")) report.Run("speed", "Speed at scale", "1,000 crates tumble into a heap on one thread, then settle and sleep; then 100,000 rays hit the heap.", s => Scale.Boxes(s, quick));
        if (Want(only, "shapes")) report.Run("shapes", "Every shape on real level geometry", "Seven kinds of body drop into a heightfield valley, and a ball rolls down a triangle-mesh ramp.", s => Shapes.Run(s, quick));
        if (Want(only, "queries")) report.Run("queries", "Asking the world questions", "Rays, all-hits rays, sphere casts, box overlaps and nearest-surface queries against a row of posts.", s => Queries.Run(s));
        if (Want(only, "events")) report.Run("events", "Triggers, contact events and collision lanes", "A player crosses a trigger zone, a ball lands with contact reporting, and debris ignores the player.", s => Events.Run(s));
        if (Want(only, "joints")) report.Run("joints", "Joints and ragdolls", "A door, a motor, an elevator, a weld that snaps, a rope and a ragdoll falling down stairs.", s => Joints.Run(s));
        if (Want(only, "gameplay")) report.Run("gameplay", "Gameplay physics", "Explosions, water, planet gravity, projectiles, bullets through thin walls, breakable walls and cloth ropes.", s => Gameplay.Run(s));
        if (Want(only, "characters")) report.Run("characters", "Crowds of characters", "A crowd walks forward, half of it jumps, the front row steps onto a ledge, and one pushes a crate.", s => Characters.Run(s, quick));
        if (Want(only, "platformer")) report.Run("platformer", "Platformer moves", "Tap, held and double jumps, a dash, a wall run and wall jump, a ledge grab, a jump pad and a rope swing.", s => Platformer.Run(s));
        if (Want(only, "netcode")) report.Run("netcode", "Multiplayer", "A client predicts its car over a lossy link, 64 bodies sync as quantised state, and the server rewinds a target to check a shot.", s => Netcode.Run(s, quick));
        if (Want(only, "vehicles")) report.Run("vehicles", "Fleets of cars", "Cars launch from rest, one brakes to a stop, and a fleet drives on one thread.", s => Vehicles.Run(s, quick));
        output.WriteLine();
        output.WriteLine(report.Failed == 0 ? $"All {report.Passed} checks passed." : $"{report.Failed} of {report.Passed + report.Failed} checks failed.");
        output.Flush();
        return report;
    }

    static bool Want(string? only, string key) => only == null || only == key;

    public static string Ms(double ms) => ms < 0.1 ? $"{ms * 1000.0:0} µs" : $"{ms:0.00} ms";

    public static double Median(double[] values, int count)
    {
        var copy = new double[count];
        Array.Copy(values, copy, count);
        Array.Sort(copy);
        return count == 0 ? 0 : copy[count / 2];
    }

    public static double ElapsedMs(long start) => (Stopwatch.GetTimestamp() - start) * 1000.0 / Stopwatch.Frequency;

    public static string Hex(ulong v) => $"0x{v:x16}";
}
