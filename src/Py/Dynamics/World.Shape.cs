#nullable disable
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;

namespace Py
{
    public unsafe partial struct World
    {
        sealed class Team
        {
            readonly int n; int go, left; Action<int> work; readonly Thread[] t; volatile bool quit;
            public Team(int n)
            {
                this.n = n; t = new Thread[n];
                for (int i = 1; i < n; i++)
                {
                    int id = i;
                    t[i] = new Thread(() => { int seen = 0; while (true) { while (Volatile.Read(ref go) == seen) Thread.SpinWait(1); seen++; if (quit) return; work(id); Interlocked.Decrement(ref left); } }) { IsBackground = true };
                    t[i].Start();
                }
            }
            public void Run(Action<int> a) { work = a; Volatile.Write(ref left, n - 1); Interlocked.Increment(ref go); a(0); while (Volatile.Read(ref left) > 0) Thread.SpinWait(1); }
            public void Stop() { quit = true; Interlocked.Increment(ref go); }
        }

        static void CopyLane(ContactBlock* d, int dl, ContactBlock* s, int sl)
        {
            float* a = (float*)d, b = (float*)s;
            int groups = sizeof(ContactBlock) / 32;
            for (int g = 0; g < groups; g++) a[g * 8 + dl] = b[g * 8 + sl];
        }

        internal void SolveShape(int threads)
        {
            var sh = dyn.Shared;
            int nb = dyn.ColorStart.Ptr[dyn.ColorCount], over = dyn.ColorLanes.Ptr[MaxColors], bodies = dyn.SolverBodies.Length, colors = dyn.ColorCount;
            var blocks = dyn.Blocks.Ptr; var start = dyn.ColorStart.Ptr; var lanes = dyn.ColorLanes.Ptr;
            int man = 0, pts = 0;
            for (int c = 0; c < colors; c++) man += lanes[c];
            for (int b = 0; b < nb; b++) pts += ContactSolver.BlockPoints(blocks + b);
            Console.WriteLine($"bodies {bodies - 1} awake {AwakeCount} manifolds {man} blocks {nb} overflow {over} colours {colors} rows/block {(double)pts / nb:F2} blocks MB {nb * (double)sizeof(ContactBlock) / 1e6:F1} states MB {bodies * 64 / 1e6:F1} cold MB {bodies * (double)sizeof(SolverBody) / 1e6:F1}");
            Console.Write("lanes per colour:"); for (int c = 0; c < colors; c++) Console.Write(" " + lanes[c]); Console.WriteLine();
            var st0 = new BodyState[bodies]; for (int i = 0; i < bodies; i++) st0[i] = dyn.States.Ptr[i];
            var sb0 = new SolverBody[bodies]; for (int i = 0; i < bodies; i++) sb0[i] = dyn.SolverBodies.Ptr[i];

            var parent = new int[bodies]; for (int i = 0; i < bodies; i++) parent[i] = i;
            int Find(int x) { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; }
            for (int c = 0; c < colors; c++)
                for (int l = 0; l < lanes[c]; l++)
                {
                    var k = blocks + start[c] + (l >> 3); int a = k->A[l & 7], b = k->B[l & 7];
                    if (st0[a].InvMass <= 0 || st0[b].InvMass <= 0) continue;
                    int x = Find(a), y = Find(b); if (x < y) parent[y] = x; else parent[x] = y;
                }
            var size = new int[bodies]; var lanesOf = new int[bodies];
            for (int i = 1; i < bodies; i++) size[Find(i)]++;
            for (int c = 0; c < colors; c++)
                for (int l = 0; l < lanes[c]; l++)
                {
                    var k = blocks + start[c] + (l >> 3); int a = k->A[l & 7], b = k->B[l & 7];
                    lanesOf[Find(st0[a].InvMass > 0 ? a : b)]++;
                }
            var sizes = new List<int>(); for (int i = 1; i < bodies; i++) if (size[i] > 0) sizes.Add(size[i]);
            sizes.Sort(); sizes.Reverse();
            Console.WriteLine($"islands {sizes.Count}, largest {string.Join(" ", sizes.GetRange(0, Math.Min(8, sizes.Count)))}, median {sizes[sizes.Count / 2]}");

            var soft = sh->Soft; int track = sh->Track;
            float h = sh->H;
            var team = new Team(threads);
            var sb = new AlignedBuf<SolverBody>(); var st = new AlignedBuf<BodyState>();
            sb.Resize(bodies); st.Resize(bodies);
            var work = new AlignedBuf<ContactBlock>(); work.Resize(nb);
            SolverBody* psb = sb.Ptr; BodyState* pst = st.Ptr; ContactBlock* pw = work.Ptr;
            var g3 = Gravity;

            void Reset() { for (int i = 0; i < bodies; i++) { psb[i] = sb0[i]; pst[i] = st0[i]; } Buffer.MemoryCopy(blocks, pw, (long)nb * sizeof(ContactBlock), (long)nb * sizeof(ContactBlock)); }
            double Median(Action a, Action reset, int reps)
            {
                var v = new double[reps];
                for (int r = 0; r < reps; r++) { reset(); long t0 = Stopwatch.GetTimestamp(); a(); v[r] = (Stopwatch.GetTimestamp() - t0) * 1e3 / Stopwatch.Frequency; }
                Array.Sort(v); return v[reps / 2];
            }
            ulong Hash(BodyState* p, int[] map) { ulong x = 1469598103934665603ul; for (int i = 1; i < bodies; i++) { uint* u = (uint*)(p + (map == null ? i : map[i])); for (int j = 0; j < 16; j++) if ((j & 3) != 3) x = (x ^ u[j]) * 1099511628211ul; } return x; }

            var cs = new int[colors + 1]; for (int c = 0; c <= colors; c++) cs[c] = c == colors ? nb : start[c];
            void Sweep(int phase) { for (int c = 0; c < colors; c++) { int cc = c; team.Run(id => { int b0 = cs[cc], n = cs[cc + 1] - b0; int lo = b0 + (int)((long)n * id / threads), hi = b0 + (int)((long)n * (id + 1) / threads); if (phase == 0) ContactSolver.WarmStartWide(pw, lo, hi, pst, track); else ContactSolver.SolveWide(pw, lo, hi, pst, soft, phase == 1, track); }); } }
            void Split(Action<int, int> a) => team.Run(id => a(1 + (int)((long)(bodies - 1) * id / threads), 1 + (int)((long)(bodies - 1) * (id + 1) / threads)));
            void Today()
            {
                for (int s = 0; s < 4; s++)
                {
                    Split((lo, hi) => StepKernels.Gravity(psb, pst, g3, h, lo, hi));
                    Sweep(0); Sweep(1);
                    Split((lo, hi) => StepKernels.Integrate(psb, pst, h, lo, hi, false));
                    Sweep(2);
                }
            }
            Median(Today, Reset, 15);
            double today = Median(Today, Reset, 31);
            Reset(); Today(); ulong want = Hash(pst, null);
            Console.WriteLine($"today            {today,8:F2} ms   {today * 1e6 * threads / (12.0 * nb),7:F1} ns per block pass per thread   digest {want:X16}");

            void Hot()
            {
                for (int r = 0; r < 12 * nb / 48 / 3; r++)
                { ContactSolver.WarmStartWide(pw + 4000, 0, 48, pst, track); ContactSolver.SolveWide(pw + 4000, 0, 48, pst, soft, true, track); ContactSolver.SolveWide(pw + 4000, 0, 48, pst, soft, false, track); }
            }
            if (threads == 1 && nb > 4100) Console.WriteLine($"the same number of block passes over 48 blocks (all in cache) {Median(Hot, Reset, 15),8:F2} ms");
            if (track != 0) Console.WriteLine("TRACK " + track);

            var inv = new AlignedBuf<float>(); inv.Resize(bodies * 8); float* pinv = inv.Ptr;
            new Span<float>(pinv, bodies * 8).Clear();
            for (int b = 0; b < nb; b++) for (int l = 0; l < 8; l++) for (int k = 0; k < 6; k++)
            {
                if (blocks[b].Count[l] == 0) continue;
                pinv[blocks[b].A[l] * 8 + k] = blocks[b].IA[k * 8 + l]; pinv[blocks[b].B[l] * 8 + k] = blocks[b].IB[k * 8 + l];
            }
            for (int b = 0; b < nb; b++) for (int l = 0; l < 8; l++) for (int k = 0; k < 6; k++)
                if (blocks[b].Count[l] != 0 && (pinv[blocks[b].A[l] * 8 + k] != blocks[b].IA[k * 8 + l] || pinv[blocks[b].B[l] * 8 + k] != blocks[b].IB[k * 8 + l])) throw new Exception("inertia differs between blocks");

            foreach (int kind in new[] { 0, 1, 2, 3, 0, 1, 2, 3 })
            {
                var off = new long[nb + 1];
                for (int b = 0; b < nb; b++) off[b + 1] = off[b] + (kind == 0 ? sizeof(ContactBlock) : kind == 1 ? 2368 : (kind == 2 ? 704 : 320) + 416 * ContactSolver.BlockPoints(blocks + b));
                var first = new AlignedBuf<byte>(); first.Resize((int)off[nb] + 64); byte* po = first.Ptr;
                var keep = new AlignedBuf<byte>(); keep.Resize((int)off[nb] + 64); byte* pk = keep.Ptr;
                for (int b = 0; b < nb; b++)
                {
                    var s = (byte*)(blocks + b); var d = pk + off[b]; int rows = 416 * ContactSolver.BlockPoints(blocks + b);
                    if (kind < 2) Buffer.MemoryCopy(s, d, off[b + 1] - off[b], off[b + 1] - off[b]);
                    else if (kind == 2) { Buffer.MemoryCopy(s, d, 704, 704); Buffer.MemoryCopy(s + 704, d + 704, rows, rows); }
                    else { Buffer.MemoryCopy(s, d, 256, 256); Buffer.MemoryCopy(s + 640, d + 256, 64, 64); Buffer.MemoryCopy(s + 704, d + 320, rows, rows); }
                }
                void ResetK() { for (int i = 0; i < bodies; i++) { psb[i] = sb0[i]; pst[i] = st0[i]; } Buffer.MemoryCopy(pk, po, off[nb], off[nb]); }
                var cut = new int[colors * (threads + 1)];
                for (int c = 0; c < colors; c++)
                {
                    long total = 0; for (int b = cs[c]; b < cs[c + 1]; b++) total += 4 + ContactSolver.BlockPoints(blocks + b);
                    int at = cs[c]; long sum = 0; cut[c * (threads + 1)] = at;
                    for (int i = 1; i <= threads; i++) { while (at < cs[c + 1] && sum + 4 + ContactSolver.BlockPoints(blocks + at) <= total * i / threads) sum += 4 + ContactSolver.BlockPoints(blocks + at++); cut[c * (threads + 1) + i] = i == threads ? cs[c + 1] : at; }
                }
                void SweepK(int phase)
                {
                    for (int c = 0; c < colors; c++)
                    {
                        int cc = c;
                        team.Run(id =>
                        {
                            int lo = cut[cc * (threads + 1) + id], hi = cut[cc * (threads + 1) + id + 1]; byte* p = po + off[lo];
                            if (kind == 0) { if (phase == 0) ContactSolver.WarmStartWide((ContactBlock*)po, lo, hi, pst, track); else ContactSolver.SolveWide((ContactBlock*)po, lo, hi, pst, soft, phase == 1, track); }
                            else if (kind == 1) { if (phase == 0) ContactSolver.WarmStartStride(p, lo, hi, pst, pinv, track); else ContactSolver.SolveStride(p, lo, hi, pst, pinv, soft, phase == 1, track); }
                            else if (kind == 2) { if (phase == 0) ContactSolver.WarmStartRows(p, lo, hi, pst, pinv, track); else ContactSolver.SolveRows(p, lo, hi, pst, pinv, soft, phase == 1, track); }
                            else { if (phase == 0) ContactSolver.WarmStartInertia(p, lo, hi, pst, pinv, track); else ContactSolver.SolveInertia(p, lo, hi, pst, pinv, soft, phase == 1, track); }
                        });
                    }
                }
                void StepK()
                {
                    for (int s = 0; s < 4; s++)
                    {
                        Split((lo, hi) => StepKernels.Gravity(psb, pst, g3, h, lo, hi));
                        SweepK(0); SweepK(1);
                        Split((lo, hi) => StepKernels.Integrate(psb, pst, h, lo, hi, false));
                        SweepK(2);
                    }
                }
                Median(StepK, ResetK, 15);
                double ms = Median(StepK, ResetK, 41);
                if (kind == 0) today = ms;
                ResetK(); StepK(); ulong got = Hash(pst, null);
                Console.Write($"{ms * 1e6 * threads / 12 / man,6:F1} ns per contact per pass  ");
                Console.WriteLine($"{new[] { "blocks as they are", "impulse totals moved out", "+ only the rows in use", "+ inertia on the body" }[kind],-26} {off[nb] / 1e6,6:F1} MB {ms,8:F2} ms  {today / ms,5:F2}x  {(got == want ? "SAME BITS" : got.ToString("X16"))}");
                first.Dispose(); keep.Dispose();
            }
            inv.Dispose();
            team.Stop();
            sb.Dispose(); st.Dispose(); work.Dispose();
        }
    }
}
