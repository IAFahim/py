using System.Threading;
using System.Diagnostics;
using System.Runtime.InteropServices;
using Py;
using Py.Character;

namespace Py.Character.Bench;

public static unsafe class Program
{
    const float Dt = 1f / 60f;

    internal sealed class Bench : IDisposable
    {
        public World* W;
        public CharacterSystem* Sys;
        public CharacterContext* Contexts;
        public int Workers;
        public Buf<BasicInput> Inputs;
        public BasicRules Rules;
        public int Count;
        public long Tick;
        public bool Idle;
        public int PiecesPerWorker = 4;
        int pieceClaim;
        Thread[] threads = Array.Empty<Thread>();
        Barrier? start, done;
        volatile bool stop;

        public Bench(int count, int workers, bool rest = false, bool idle = false, int lodEvery = 1, int lodNear = 0)
        {
            Workers = workers;
            Count = count;
            W = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            Sys = (CharacterSystem*)NativeMemory.AllocZeroed((nuint)sizeof(CharacterSystem));
            Contexts = (CharacterContext*)NativeMemory.AlignedAlloc((nuint)(sizeof(CharacterContext) * workers), 64);
            NativeMemory.Clear(Contexts, (nuint)(sizeof(CharacterContext) * workers));
            *W = World.Create(count + 4096);
            *Sys = CharacterSystem.Create(count);
            Sys->Rest.Enabled = rest;
            Idle = idle;
            for (int i = 0; i < workers; i++) Contexts[i] = CharacterContext.Create(32, i);
            Inputs = new Buf<BasicInput>(count);
            Rules = BasicRules.Create(Inputs);
            var p = StepParams.Default;
            p.StepHandling = true;
            p.MaxStepHeight = 0.5f;
            Rules.Base.StepAndSlope = p;

            int side = (int)MathF.Ceiling(MathF.Sqrt(count));
            float spacing = 3f;
            float span = side * spacing;
            int floor = W->Shapes.AddBox(default, new V3(span * 0.5f + 20f, 0.5f, span * 0.5f + 20f), Q.Identity);
            W->AddStatic(floor, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
            float edge = span * 0.5f + 20f;
            int wallX = W->Shapes.AddBox(default, new V3(0.5f, 3f, edge), Q.Identity);
            int wallZ = W->Shapes.AddBox(default, new V3(edge, 3f, 0.5f), Q.Identity);
            W->AddStatic(wallX, new Pose(Q.Identity, new V3(edge, 3f, 0f)), Filter.Default);
            W->AddStatic(wallX, new Pose(Q.Identity, new V3(-edge, 3f, 0f)), Filter.Default);
            W->AddStatic(wallZ, new Pose(Q.Identity, new V3(0f, 3f, edge)), Filter.Default);
            W->AddStatic(wallZ, new Pose(Q.Identity, new V3(0f, 3f, -edge)), Filter.Default);
            int step = W->Shapes.AddBox(default, new V3(0.6f, 0.15f, 0.6f), Q.Identity);
            int ramp = W->Shapes.AddBox(default, new V3(1f, 0.3f, 1f), Q.Identity);
            int pillar = W->Shapes.AddBox(default, new V3(0.25f, 1f, 0.25f), Q.Identity);
            int crate = W->Shapes.AddBox(default, new V3(0.4f, 0.4f, 0.4f), Q.Identity);
            int cells = side / 2;
            for (int gx = 0; gx < cells; gx++)
                for (int gz = 0; gz < cells; gz++)
                {
                    var c = new V3(-span * 0.5f + (gx + 0.5f) * spacing * 2f + 1.5f, 0f, -span * 0.5f + (gz + 0.5f) * spacing * 2f + 1.5f);
                    switch ((gx * 7 + gz * 3) % 5)
                    {
                        case 0: W->AddStatic(step, new Pose(Q.Identity, c + new V3(0f, 0.15f, 0f)), Filter.Default); break;
                        case 1: W->AddStatic(ramp, new Pose(M.Normalize(M.EulerXyz(new V3(0.35f, 0.5f, 0f))), c), Filter.Default); break;
                        case 2: W->AddDynamic(crate, new Pose(Q.Identity, c + new V3(0f, 0.4f, 0f)), 2f, Filter.Default); break;
                        case 3: W->AddStatic(pillar, new Pose(Q.Identity, c + new V3(0f, 1f, 0f)), Filter.Default); break;
                    }
                }
            int capsule = W->Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            for (int i = 0; i < count; i++)
            {
                int x = i % side, z = i / side;
                var pos = new V3(-span * 0.5f + x * spacing + 0.2f, 0.01f, -span * 0.5f + z * spacing + 0.2f);
                Sys->Add(ref *W, capsule, new Pose(M.AxisAngle(V3.Up, i * 0.37f), pos), Filter.Default, CharacterProperties.Default);
                Inputs.Add(default);
            }
            Rules.Inputs = Inputs;
            if (lodEvery > 1)
                for (int i = 0; i < count; i++)
                {
                    bool near = lodNear == 1 ? i < count / 10 : lodNear == 0 && i % 10 == 0;
                    Sys->SetUpdateEvery(i, near ? 1 : lodEvery);
                }
            W->UpdateBroadphase();
            Sys->EnsureMaps(*W);

            if (workers > 1)
            {
                start = new Barrier(workers);
                done = new Barrier(workers);
                threads = new Thread[workers - 1];
                for (int t = 1; t < workers; t++)
                {
                    int id = t;
                    threads[t - 1] = new Thread(() => WorkerLoop(id)) { IsBackground = true };
                    threads[t - 1].Start();
                }
            }
        }

        static uint Mix(uint h)
        {
            h ^= h >> 16;
            h *= 0x7feb352du;
            h ^= h >> 15;
            h *= 0x846ca68bu;
            h ^= h >> 16;
            return h;
        }

        void SetInputs(int s0, int s1)
        {
            uint phase = (uint)(Tick / 40);
            for (int i = s0; i < s1; i++)
            {
                uint h = Mix((uint)i * 0x9e3779b9u ^ phase * 0x85ebca6bu);
                float a = (h & 0xffff) * (M.Pi * 2f / 65536f);
                M.SinCos(a, out float sn, out float cs);
                float mag = Idle || ((h >> 16) & 3) == 0 ? 0f : 1f;
                Inputs.Ptr[i].Move = new V3(sn * mag, 0f, cs * mag);
                Inputs.Ptr[i].Jump = !Idle && Tick % 40 == 0 && ((h >> 20) & 15) == 0;
            }
        }

        public bool Instrument;
        public readonly long[] PhaseTicks = new long[Phases.Count];
        public long PhaseCalls;

        int job;

        void Job(int worker)
        {
            int per = (Count + Workers - 1) / Workers;
            int s0 = worker * per, s1 = Math.Min(Count, s0 + per);
            int n = W->Bodies.Length;
            int b0 = (int)((long)n * worker / Workers), b1 = (int)((long)n * (worker + 1) / Workers);
            if (job == 0) Sys->BeginRange(s0, s1);
            else if (job == 1) Range(worker);
            else if (job == 3) W->UpdateBounds(b0, b1);
            else if (job == 4) for (int k = worker; k < Pieces; k += Workers) W->RefitPiece(k);
            else if (job == 13) for (int k = Interlocked.Increment(ref claim) - 1; k < Builds; k = Interlocked.Increment(ref claim) - 1) W->RebuildPiece(k);
            else if (job == 5) SetInputs(s0, s1);
            else if (job == 6) MoveBoxes(b0, b1);
            else if (job == 7)
            {
                for (int k = Chunks * worker / Workers, e = Chunks * (worker + 1) / Workers; k < e; k++) Sys->Neighbors.MeasureChunk(*W, k);
                Sys->BeginRange(s0, s1);
            }
            else if (job == 11) for (int k = Chunks * worker / Workers, e = Chunks * (worker + 1) / Workers; k < e; k++) Sys->Neighbors.BoundChunk(*W, k);
            else if (job == 12) for (int k = Chunks * worker / Workers, e = Chunks * (worker + 1) / Workers; k < e; k++) Sys->Neighbors.BuildChunk(*W, k);
            else if (job == 10)
            {
                Sys->ApplyDeferredRange(ref *W, Contexts, Workers, s0, s1, worker == 0);
                Sys->WriteBack(ref *W, s0, s1);
            }
            else if (job == 8) Sys->Neighbors.CountCells(*W, (int)((long)Cells * worker / Workers), (int)((long)Cells * (worker + 1) / Workers));
            else Sys->Neighbors.ScatterCells(*W, (int)((long)Cells * worker / Workers), (int)((long)Cells * (worker + 1) / Workers));
        }

        void MoveBoxes(int b0, int b1)
        {
            for (int b = b0; b < b1; b++)
            {
                ref var body = ref W->Bodies.Ptr[b];
                if (!body.IsAlive || !body.IsDynamic || (body.Flags & (BodyFlags.Kinematic | BodyFlags.Character)) != 0) continue;
                ref var m = ref W->Motions.Ptr[b];
                m.Linear = new V3(m.Linear.x, 0f, m.Linear.z) * 0.98f;
                body.Pose.pos += m.Linear * Dt;
            }
        }

        void RunJob(int j)
        {
            job = j;
            if (Workers > 1)
            {
                start!.SignalAndWait();
                Job(0);
                done!.SignalAndWait();
            }
            else Job(0);
        }

        void Range(int worker)
        {
            if (Instrument)
            {
                InstrumentedRange();
                return;
            }
            var rules = Rules;
            var env = new PyCharacterWorld(W, Sys);
            if (PiecesPerWorker > 1)
            {
                int pieces = Workers * PiecesPerWorker;
                for (int k = Interlocked.Increment(ref pieceClaim) - 1; k < pieces; k = Interlocked.Increment(ref pieceClaim) - 1)
                {
                    int p0 = (int)((long)Count * k / pieces), p1 = (int)((long)Count * (k + 1) / pieces);
                    for (int i = p0; i < p1; i++)
                    {
                        var s = Sys->StepFor(W, Sys, Contexts + worker, i, Dt);
                        CharacterUpdate.UpdateCharacter(ref rules, ref env, ref s);
                    }
                }
                return;
            }
            int per = (Count + Workers - 1) / Workers;
            int s0 = worker * per, s1 = Math.Min(Count, s0 + per);
            for (int i = s0; i < s1; i++)
            {
                var s = Sys->StepFor(W, Sys, Contexts + worker, i, Dt);
                CharacterUpdate.UpdateCharacter(ref rules, ref env, ref s);
            }
        }

        void InstrumentedRange()
        {
            var rules = Rules;
            long* t = stackalloc long[Phases.Count + 1];
            for (int i = 0; i < Count; i++)
            {
                var s = Sys->StepFor(W, Sys, Contexts, i, Dt);
                Phases.Run(ref rules, ref s, t);
                for (int k = 0; k < Phases.Count; k++) PhaseTicks[k] += t[k + 1] - t[k];
            }
            PhaseCalls += Count;
        }

        void WorkerLoop(int id)
        {
            while (true)
            {
                start!.SignalAndWait();
                if (stop) return;
                Job(id);
                done!.SignalAndWait();
            }
        }

        public double CharacterMs, BroadphaseMs, BroadphaseWorst, OtherMs, HarnessMs;
        int Pieces, Cells, Chunks, Builds, claim;

        public void Step()
        {
            long h0 = Stopwatch.GetTimestamp();
            RunJob(5);
            long t0 = Stopwatch.GetTimestamp();
            if (Workers == 1)
            {
                Sys->EnsureMaps(*W);
                Sys->BeginRange(0, Count);
            }
            else if (Sys->BeginMaps(*W))
            {
                Chunks = Sys->Neighbors.Chunks.Length;
                RunJob(7);
                Sys->Neighbors.FinishMeasure();
                RunJob(11);
                Cells = Sys->Neighbors.FinishBounds(*W);
                RunJob(12);
                RunJob(8);
                Sys->Neighbors.FinishCount(*W);
                RunJob(9);
            }
            else RunJob(0);
            long t1 = Stopwatch.GetTimestamp();
            pieceClaim = 0;
            RunJob(1);
            long t2 = Stopwatch.GetTimestamp();
            if (Workers == 1)
            {
                Sys->ApplyDeferredOrdered(ref *W, Contexts, 1);
                Sys->WriteBack(ref *W);
            }
            else
            {
                RunJob(10);
                Sys->FinishDeferred(Contexts, Workers);
            }
            long h1 = Stopwatch.GetTimestamp();
            RunJob(6);
            long t3 = Stopwatch.GetTimestamp();
            W->UpdateStaticBroadphase();
            Pieces = Workers > 1 ? W->PlanRefit(4 * Workers) : 0;
            RunJob(3);
            if (Pieces > 0) RunJob(4);
            if (W->RefitBroadphase(Pieces))
            {
                for (Builds = Workers > 1 ? W->PlanRebuild(4 * Workers) : 0; Builds > 0; Builds = W->ContinueRebuild())
                {
                    claim = 0;
                    RunJob(13);
                }
                W->FinishRebuild();
            }
            long t4 = Stopwatch.GetTimestamp();
            Tick++;
            double f = 1000.0 / Stopwatch.Frequency;
            OtherMs += ((t1 - t0) + (h1 - t2)) * f;
            CharacterMs += (t2 - t1) * f;
            BroadphaseMs += (t4 - t3) * f;
            if ((t4 - t3) * f > BroadphaseWorst) BroadphaseWorst = (t4 - t3) * f;
            HarnessMs += ((t0 - h0) + (t3 - h1)) * f;
        }

        public double SkipCost()
        {
            var saved = new Buf<CharacterLod>(Count);
            saved.CopyFrom(Sys->Lods);
            Sys->Lods.Resize(Count);
            long skips = Skips();
            var rules = Rules;
            var env = new PyCharacterWorld(W, Sys);
            long best = long.MaxValue;
            for (int r = 0; r < 20; r++)
            {
                for (int i = 0; i < Count; i++) Sys->Lods.Ptr[i] = new CharacterLod { Every = 64, Target = 64 };
                long t0 = Stopwatch.GetTimestamp();
                for (int i = 0; i < Count; i++)
                {
                    var s = Sys->StepFor(W, Sys, Contexts, i, Dt);
                    CharacterUpdate.UpdateCharacter(ref rules, ref env, ref s);
                }
                long t = Stopwatch.GetTimestamp() - t0;
                if (t < best) best = t;
            }
            Sys->Lods.CopyFrom(saved);
            saved.Dispose();
            Contexts[0].Skips = skips - (Skips() - Contexts[0].Skips);
            return best * 1e9 / Stopwatch.Frequency / Count;
        }

        public long Skips()
        {
            long r = 0;
            for (int i = 0; i < Workers; i++) r += Contexts[i].Skips;
            return r;
        }

        public long Rests()
        {
            long r = 0;
            for (int i = 0; i < Workers; i++) r += Contexts[i].Rests;
            return r;
        }

        public void ResetTimers() => CharacterMs = BroadphaseMs = BroadphaseWorst = OtherMs = HarnessMs = 0;

        public (int grounded, float meanSpeed, int bad) Check()
        {
            int g = 0, bad = 0;
            float speed = 0f;
            for (int i = 0; i < Count; i++)
            {
                ref var b = ref Sys->States.Ptr[i];
                if (b.IsGrounded) g++;
                speed += M.Length(new V3(b.RelativeVelocity.x, 0f, b.RelativeVelocity.z));
                var p = b.Pose.pos;
                if (float.IsNaN(p.x + p.y + p.z) || p.y < -0.05f || p.y > 6f) bad++;
            }
            return (g, speed / Count, bad);
        }

        public ulong Digest()
        {
            ulong h = 1469598103934665603ul;
            for (int i = 0; i < Count; i++)
            {
                ref var b = ref Sys->States.Ptr[i];
                h = (h ^ BitConverter.SingleToUInt32Bits(b.Pose.pos.x)) * 1099511628211ul;
                h = (h ^ BitConverter.SingleToUInt32Bits(b.Pose.pos.y)) * 1099511628211ul;
                h = (h ^ BitConverter.SingleToUInt32Bits(b.Pose.pos.z)) * 1099511628211ul;
                h = (h ^ BitConverter.SingleToUInt32Bits(b.RelativeVelocity.y)) * 1099511628211ul;
            }
            return h;
        }

        public void Dispose()
        {
            if (Workers > 1)
            {
                stop = true;
                start!.SignalAndWait();
                foreach (var t in threads) t.Join();
            }
            for (int i = 0; i < Workers; i++) Contexts[i].Dispose();
            Inputs.Dispose();
            Sys->Dispose();
            W->Dispose();
            NativeMemory.AlignedFree(Contexts);
            NativeMemory.Free(Sys);
            NativeMemory.Free(W);
        }
    }

    public static int Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "methods") return Methods.Run();
        if (args.Length > 0 && args[0] == "rollback") return RollbackBench.Run(args.Length > 1 ? int.Parse(args[1]) : 10_000, args.Length > 2 ? int.Parse(args[2]) : 120);
        if (args.Length > 0 && args[0] == "platformer") return PlatformerBench.Run(args.Length > 1 ? int.Parse(args[1]) : 10_000, args.Length > 2 ? int.Parse(args[2]) : 120);
        if (args.Length > 0 && args[0] == "cast-corpus") return CastCorpus.Run(args.Length > 1 ? int.Parse(args[1]) : 10_000, args.Length > 2 ? int.Parse(args[2]) : 60, args.Length > 3 ? args[3] : "cast-corpus.bin");
        if (args.Length > 0 && args[0] == "ab") return RunAb(int.Parse(args[1]), int.Parse(args[2]), args[3], args.Length > 4 ? int.Parse(args[4]) : 1, args.Length > 5 ? int.Parse(args[5]) : 5);
        if (args.Length > 0 && args[0] == "lod") return RunLod(args.Length > 1 ? int.Parse(args[1]) : 10_000, args.Length > 2 ? int.Parse(args[2]) : 200, args.Length > 3 ? ParseWorkers(args[3]) : new[] { 1 }, args.Length > 4 ? int.Parse(args[4]) : 4, args.Length > 5 ? args[5] : "spread");
        if (args.Length > 0 && args[0] == "phases") return RunPhases(args.Length > 1 ? int.Parse(args[1]) : 10_000, args.Length > 2 ? int.Parse(args[2]) : 120);
        int count = args.Length > 0 ? int.Parse(args[0]) : 100_000;
        int frames = args.Length > 1 ? int.Parse(args[1]) : 120;
        int maxWorkers = Environment.ProcessorCount;
        Console.WriteLine($"py character bench: {count} characters, {frames} frames, {maxWorkers} cores, {RuntimeInformation.FrameworkDescription}, {RuntimeInformation.ProcessArchitecture}");
        int exit = 0;
        int[] counts = args.Length > 2 ? ParseWorkers(args[2]) : new[] { 1, maxWorkers };
        string mode = args.Length > 3 ? args[3] : "";
        bool rest = mode == "rest" || mode == "idle-rest";
        bool idle = mode == "idle" || mode == "idle-rest";
        if (args.Length > 4) return RunPieces(count, frames, counts, rest, idle, ParseWorkers(args[4]));
        foreach (int workers in counts)
        {
            using var b = new Bench(count, workers, rest, idle);
            for (int i = 0; i < 60; i++) b.Step();
            var (g, sp, bad) = b.Check();
            if (bad > 0 || g < count / 2 || (!idle && sp < 1f))
            {
                Console.WriteLine($"  verification failed: grounded {g}, mean speed {sp:F2}, bad {bad}");
                exit = 1;
            }
            b.ResetTimers();
            long alloc0 = GC.GetAllocatedBytesForCurrentThread();
            int gen0 = GC.CollectionCount(0);
            long rests0 = b.Rests();
            for (int i = 0; i < frames; i++) b.Step();
            long rested = b.Rests() - rests0;
            long alloc = GC.GetAllocatedBytesForCurrentThread() - alloc0;
            int gcs = GC.CollectionCount(0) - gen0;
            (g, sp, bad) = b.Check();
            double ch = b.CharacterMs / frames, bp = b.BroadphaseMs / frames, ot = b.OtherMs / frames, hn = b.HarnessMs / frames;
            Console.WriteLine($"  {workers} worker(s): characters {ch:F2} ms, broadphase {bp:F2} ms (worst frame {b.BroadphaseWorst:F2} ms), other {ot:F2} ms, total {ch + bp + ot:F2} ms per frame (bench harness {hn:F2} ms untimed); {count / ch * 1000.0 / 1e6:F2} M character updates/s; grounded {g}/{count}, mean speed {sp:F2} m/s, bad {bad}; main-thread alloc {alloc} B, gen0 GCs {gcs}{(rest ? $"; resting {100.0 * rested / ((double)count * frames):F1}%" : "")}");
        }
        return exit;
    }

    static int RunPieces(int count, int frames, int[] counts, bool rest, bool idle, int[] pieces)
    {
        foreach (int workers in counts)
        {
            using var b = new Bench(count, workers, rest, idle);
            for (int i = 0; i < 60; i++) b.Step();
            var sums = new double[pieces.Length];
            var samples = new List<double>[pieces.Length];
            for (int p = 0; p < pieces.Length; p++) samples[p] = new List<double>();
            for (int round = 0; round < 6; round++)
                for (int k = 0; k < pieces.Length; k++)
                {
                    int p = (round & 1) == 0 ? k : pieces.Length - 1 - k;
                    b.PiecesPerWorker = pieces[p];
                    b.ResetTimers();
                    for (int i = 0; i < frames; i++) b.Step();
                    samples[p].Add(b.CharacterMs / frames);
                    sums[p] += b.CharacterMs / frames;
                }
            for (int p = 0; p < pieces.Length; p++)
            {
                var rounds = new System.Text.StringBuilder();
                foreach (double x in samples[p]) rounds.Append(' ').Append(x.ToString("F2"));
                samples[p].Sort();
                Console.WriteLine($"  {workers} worker(s), {pieces[p]} piece(s) per worker: characters median {samples[p][samples[p].Count / 2]:F2} ms, mean {sums[p] / samples[p].Count:F2} ms, rounds in run order [{rounds.ToString().Trim()}]");
            }
            Console.WriteLine($"  digest {b.Digest():x16}");
        }
        return 0;
    }

    static int[] ParseWorkers(string list)
    {
        var parts = list.Split(',');
        var result = new int[parts.Length];
        for (int i = 0; i < parts.Length; i++) result[i] = int.Parse(parts[i]);
        return result;
    }

    static void Toggle(Bench b, string toggle)
    {
        if (toggle == "planar") b.Sys->PlanarGround = true;
        else if (toggle != "none") throw new ArgumentException(toggle);
    }

    static int RunAb(int count, int frames, string toggle, int workers, int rounds)
    {
        Console.WriteLine($"py character A/B: {count} characters, {frames} frames per round, {rounds} rounds, {workers} worker(s), B = {toggle}, frames alternate A and B in one process");
        using var a = new Bench(count, workers);
        using var b = new Bench(count, workers);
        Toggle(b, toggle);
        for (int i = 0; i < 60; i++)
        {
            a.Step();
            b.Step();
        }
        long alloc = 0;
        for (int r = 0; r < rounds; r++)
        {
            a.ResetTimers();
            b.ResetTimers();
            long alloc0 = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < frames; i++)
            {
                if ((i & 1) == 0) { a.Step(); b.Step(); }
                else { b.Step(); a.Step(); }
            }
            alloc += GC.GetAllocatedBytesForCurrentThread() - alloc0;
            double ta = a.CharacterMs * 1e6 / ((double)frames * count), tb = b.CharacterMs * 1e6 / ((double)frames * count);
            Console.WriteLine($"  round {r + 1}: A {ta:F1} ns, B {tb:F1} ns per character, B/A {tb / ta:F3}");
        }
        var (ga, sa, ba) = a.Check();
        var (gb, sb, bb) = b.Check();
        Console.WriteLine($"  A grounded {ga}, speed {sa:F3}, bad {ba}, digest {a.Digest():X16}; B grounded {gb}, speed {sb:F3}, bad {bb}, digest {b.Digest():X16}; alloc {alloc} B");
        return ba + bb > 0 ? 1 : 0;
    }

    static int RunLod(int count, int frames, int[] counts, int every, string near)
    {
        int lodNear = near == "block" ? 1 : near == "none" ? 2 : 0;
        string layout = lodNear == 1 ? "10% near every tick in one block of the grid, 90% far" : lodNear == 2 ? "all far" : "every 10th character near every tick, 90% far";
        Console.WriteLine($"py character lod: {count} characters, {frames} frames, {layout} every {every}, in-process A/B frame by frame, {RuntimeInformation.FrameworkDescription}, {RuntimeInformation.ProcessArchitecture}");
        int exit = 0;
        foreach (int workers in counts)
        {
            using var a = new Bench(count, workers);
            using var b = new Bench(count, workers, lodEvery: every, lodNear: lodNear);
            for (int i = 0; i < 60; i++)
            {
                a.Step();
                b.Step();
            }
            a.ResetTimers();
            b.ResetTimers();
            long alloc0 = GC.GetAllocatedBytesForCurrentThread();
            long skips0 = b.Skips();
            for (int i = 0; i < frames; i++)
            {
                if ((i & 1) == 0)
                {
                    a.Step();
                    b.Step();
                }
                else
                {
                    b.Step();
                    a.Step();
                }
            }
            long alloc = GC.GetAllocatedBytesForCurrentThread() - alloc0;
            double skipped = (b.Skips() - skips0) / ((double)count * frames);
            var (ga, sa, ba) = a.Check();
            var (gb, sb, bb) = b.Check();
            if (ba > 0 || bb > 0 || gb < count / 2 || sb < 1f)
            {
                Console.WriteLine($"  verification failed: all-every-tick grounded {ga}, speed {sa:F2}, bad {ba}; lod grounded {gb}, speed {sb:F2}, bad {bb}");
                exit = 1;
            }
            double ca = a.CharacterMs / frames, cb = b.CharacterMs / frames, oa = a.OtherMs / frames, ob = b.OtherMs / frames;
            double skipNs = b.SkipCost();
            Console.WriteLine($"  {workers} worker(s): every tick {ca:F2} ms ({ca * 1e6 / count:F1} ns per character per tick), lod {cb:F2} ms ({cb * 1e6 / count:F1} ns), ratio {cb / ca:F3}, {ca / cb:F2}x; other {oa:F2} / {ob:F2} ms; skipped {100.0 * skipped:F1}%; grounded {ga}/{gb}, mean speed {sa:F2}/{sb:F2}; main-thread alloc {alloc} B; a skipped character costs {skipNs:F1} ns");
        }
        return exit;
    }

    static int RunPhases(int count, int frames)
    {
        Console.WriteLine($"py character phases: {count} characters, {frames} frames, 1 worker, {RuntimeInformation.FrameworkDescription}, {RuntimeInformation.ProcessArchitecture}");
        using var plain = new Bench(count, 1);
        using var inst = new Bench(count, 1);
        inst.Instrument = true;
        for (int i = 0; i < 60; i++) plain.Step();
        plain.ResetTimers();
        for (int i = 0; i < frames; i++) plain.Step();
        for (int i = 0; i < 60; i++) inst.Step();
        Array.Clear(inst.PhaseTicks);
        inst.PhaseCalls = 0;
        inst.ResetTimers();
        for (int i = 0; i < frames; i++) inst.Step();
        long gathers = inst.Contexts[0].RegionGathers;
        if (plain.Digest() != inst.Digest())
        {
            Console.WriteLine("  verification failed: instrumented pipeline diverged from UpdateCharacter");
            return 1;
        }
        double overhead = Phases.TimerOverheadNs();
        double f = 1e9 / Stopwatch.Frequency;
        double sum = 0;
        Console.WriteLine($"  timer overhead {overhead:F1} ns per phase, subtracted; digest matches UpdateCharacter");
        Console.WriteLine($"  {"phase",-40} {"ns/char",10} {"share",8}");
        var ns = new double[Phases.Count];
        for (int k = 0; k < Phases.Count; k++)
        {
            ns[k] = Math.Max(0, inst.PhaseTicks[k] * f / inst.PhaseCalls - overhead);
            sum += ns[k];
        }
        for (int k = 0; k < Phases.Count; k++) Console.WriteLine($"  {Phases.Names[k],-40} {ns[k],10:F1} {ns[k] / sum,8:P1}");
        Console.WriteLine($"  {"sum",-40} {sum,10:F1}");
        Console.WriteLine($"  {"uninstrumented UpdateCharacter",-40} {plain.CharacterMs * 1e6 / ((double)frames * count),10:F1}");
        Console.WriteLine($"  digest {plain.Digest():X16}");
        Console.WriteLine($"  region gathers per character update {(double)gathers / ((double)(frames + 60) * count):F2}");
        return 0;
    }
}
