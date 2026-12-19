using System;
using System.Diagnostics;
using Py;
using Py.Character;
using Py.Golden;

namespace Py.Bench
{
    public static unsafe class SoakBench
    {
        public static int Run(string[] args)
        {
            int ticks = args.Length > 1 ? int.Parse(args[1]) : 1200;
            bool verbose = args.Length > 2 && args[2] == "-v";
            int fails = 0;
            ulong reference = 0;
            for (int run = 0; run < 3; run++)
            {
                int workers = run == 0 ? 1 : 4;
                bool threads = run == 2;
                using var s = new Soak(workers, threads);
                ulong h = 0;
                double frame = 0;
                double worst = 0;
                var cost = new long[(int)SoakPart.Count];
                for (int t = 0; t < ticks; t++)
                {
                    long c0 = Stopwatch.GetTimestamp();
                    s.Frame();
                    s.Digests(out ulong a, out ulong b);
                    long c1 = Stopwatch.GetTimestamp();
                    h = PyHash.Mix(h ^ a ^ PyHash.Mix(b));
                    if (t >= 60)
                    {
                        double ms = (c1 - c0) * 1000.0 / Stopwatch.Frequency;
                        frame += ms;
                        if (ms > worst) worst = ms;
                    }
                    if (t == 59) Array.Copy(s.Cost, cost, cost.Length);
                    int bad = s.CheckInvariants(out int which, out float value);
                    if (bad != 0)
                    {
                        fails++;
                        Console.WriteLine($"tick {t} invariant {bad} at {which} value {value}");
                    }
                    if (verbose && t % 100 == 0)
                    {
                        ref var w = ref s.World;
                        Console.WriteLine($"t {t} bodies {w.BodyCount} awake {w.AwakeCount} shots {s.Shots.Count} hits {s.ProjectileHitCount} wallHits {s.DestructibleHits} breaks {s.Breaks} boat y {w.Bodies[s.Boat].Pose.pos.y:F3} chars {Pos(s, 0)} {Pos(s, 1)} modes {Modes(s)} maxJoint {s.MaxJointError:F3} maxSpeed {s.MaxSpeed:F1} sleeping {s.MaxSleeping}");
                    }
                }
                int n = ticks - 60;
                if (verbose)
                {
                    ref var w = ref s.World;
                    for (int r = 0; r < s.Rocks.Length; r++) Console.WriteLine($"  rock {r} at {P(w.Bodies[s.Rocks.Ptr[r]].Pose.pos)} terrain {s.TerrainBelow(w.Bodies[s.Rocks.Ptr[r]].Pose.pos.x, w.Bodies[s.Rocks.Ptr[r]].Pose.pos.z):F2} asleep {w.IsSleeping(s.Rocks.Ptr[r])}");
                    for (int c = 0; c < Soak.Cars; c++) Console.WriteLine($"  car {c} at {P(w.Bodies[s.CarIds.Ptr[c]].Pose.pos)} up {(w.Bodies[s.CarIds.Ptr[c]].Pose.rot * V3.Up).y:F2}");
                    for (int r = 0; r < Soak.Ragdolls; r++) Console.WriteLine($"  ragdoll {r} pelvis {P(w.Bodies[s.RagdollBodies.Ptr[r * Ragdoll.HumanoidBones]].Pose.pos)}");
                    Console.WriteLine($"  boat {P(w.Bodies[s.Boat].Pose.pos)} up {(w.Bodies[s.Boat].Pose.rot * V3.Up).y:F2} crate {P(w.Bodies[s.HangingCrate].Pose.pos)} door {P(w.Bodies[s.Door].Pose.pos)}");
                    for (int b = 0; b < s.PlanetProps.Length; b++) Console.WriteLine($"  planet prop {b} at {P(w.Bodies[s.PlanetProps.Ptr[b]].Pose.pos)} r {M.Distance(w.Bodies[s.PlanetProps.Ptr[b]].Pose.pos, Soak.PlanetCenter):F2}");
                    for (int i = 0; i < Soak.BulletCount; i++) Console.Write($"{w.Bodies[s.BulletIds.Ptr[i]].Pose.pos.z:F1} ");
                    Console.WriteLine();
                    Console.WriteLine($"  flag {P(s.Cloth.Position(s.Cloth.Length - 1))}");
                }
                Console.WriteLine($"soak workers {workers}{(threads ? " (subsystem ranges on threads)" : workers > 1 ? " (World.Step on 4 workers, subsystem ranges in turn)" : "")}: {ticks} ticks, {s.World.BodyCount} bodies, frame mean {frame / n:F3} ms, worst {worst:F3} ms, digest {h:X16}");
                for (int p = 0; p < (int)SoakPart.Count; p++)
                    Console.WriteLine($"  {(SoakPart)p,-12} {(s.Cost[p] - cost[p]) * 1000.0 / Stopwatch.Frequency / n,8:F3} ms/tick");
                Console.WriteLine($"  projectiles peak {s.MaxProjectiles}, hits {s.ProjectileHitCount}, wall hits {s.DestructibleHits}, breaks {s.Breaks} (wall A at {s.BreakTickA}, wall B at {s.BreakTickB}), pyramid asleep before blast {s.SleepingBeforeBlast}/{s.PyramidIds.Length}, awake after {s.AwakeAfterBlast}, max joint error {s.MaxJointError:F3} m, max speed {s.MaxSpeed:F1} m/s, max spin {s.MaxSpin:F1} m/s, max bullet energy {s.MaxBulletEnergy:F0} J of {s.LaunchEnergy:F0}, max sleeping {s.MaxSleeping}");
                Console.WriteLine($"  modes {Modes(s)}; lag hits {s.LagHitCount}; packets {s.NetPackets} avg {(s.NetPackets > 0 ? s.NetBytes / s.NetPackets : 0)} B; deltas {s.DeltaChecks} {s.DeltaBytes} of {s.DeltaRaw} B; net mismatches {s.NetMismatch}");
                if (run == 0) reference = h;
                else if (h != reference)
                {
                    fails++;
                    Console.WriteLine("DIGEST MISMATCH between 1 and 4 workers");
                }
            }
            return fails == 0 ? 0 : 1;
        }

        static string P(V3 p) => $"({p.x:F2},{p.y:F2},{p.z:F2})";

        static string Pos(Soak s, int i)
        {
            var p = s.Sys->States.Ptr[i].Pose.pos;
            return $"({p.x:F1},{p.y:F1},{p.z:F1})";
        }

        static string Modes(Soak s)
        {
            var sb = new System.Text.StringBuilder();
            for (int m = 0; m <= (int)PlatformerMode.Roll; m++)
                if (s.ModesSeen[m] > 0) sb.Append((PlatformerMode)m).Append('=').Append(s.ModesSeen[m]).Append(' ');
            return sb.ToString();
        }
    }
}
