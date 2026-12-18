using System;
using System.Diagnostics;
using Py;

namespace Py.Bench
{
    static unsafe class TileExp
    {
        static ulong Spread(uint v)
        {
            ulong x = v & 0x1fffff;
            x = (x | x << 32) & 0x1f00000000ffffUL;
            x = (x | x << 16) & 0x1f0000ff0000ffUL;
            x = (x | x << 8) & 0x100f00f00f00f00fUL;
            x = (x | x << 4) & 0x10c30c30c30c30c3UL;
            x = (x | x << 2) & 0x1249249249249249UL;
            return x;
        }

        static void CopyLane(ContactBlock* s, int ls, ContactBlock* d, int ld, int* perm)
        {
            d->A[ld] = s->A[ls] == 0 ? 0 : perm[s->A[ls]];
            d->B[ld] = s->B[ls] == 0 ? 0 : perm[s->B[ls]];
            d->Nx[ld] = s->Nx[ls]; d->Ny[ld] = s->Ny[ls]; d->Nz[ld] = s->Nz[ls];
            d->T1x[ld] = s->T1x[ls]; d->T1y[ld] = s->T1y[ls]; d->T1z[ld] = s->T1z[ls];
            for (int k = 0; k < 6; k++) { d->IA[k * 8 + ld] = s->IA[k * 8 + ls]; d->IB[k * 8 + ld] = s->IB[k * 8 + ls]; }
            d->Friction[ld] = s->Friction[ls];
            d->Count[ld] = s->Count[ls];
            for (int q = 0; q < 4; q++) for (int c = 0; c < 13; c++) d->P[q * 104 + c * 8 + ld] = s->P[q * 104 + c * 8 + ls];
        }

        public static int Run(World w, int tile, int mode)
        {
            var s = w.Jobs(out _, out _, out int nsb, out _);
            var st = s->States;
            var sb = s->SolverBodies;
            int colors = s->ColorCount;
            int nblocks = s->ColorStart[colors];
            var keys = new ulong[nsb - 1];
            var order = new int[nsb - 1];
            V3 lo = new V3(1e30f, 1e30f, 1e30f), hi = new V3(-1e30f, -1e30f, -1e30f);
            for (int i = 1; i < nsb; i++) { lo = M.Min(lo, sb[i].Com); hi = M.Max(hi, sb[i].Com); }
            var ext = hi - lo;
            for (int i = 1; i < nsb; i++)
            {
                var p = sb[i].Com - lo;
                uint x = (uint)(p.x / (ext.x + 1e-3f) * 2000000), y = (uint)(p.y / (ext.y + 1e-3f) * 2000000), z = (uint)(p.z / (ext.z + 1e-3f) * 2000000);
                float edge = Environment.GetEnvironmentVariable("EDGE") is string es ? float.Parse(es) : 4f;
                keys[i - 1] = mode == 3 ? ((ulong)(uint)(p.z / edge) << 42) | ((ulong)(uint)(p.x * 1000f) << 21) | (ulong)(uint)(p.y * 1000f) : mode != 1 ? (ulong)i : (Spread(x) | Spread(y) << 1 | Spread(z) << 2);
                order[i - 1] = i;
            }
            Array.Sort(keys, order);
            var perm = (int*)PyMemory.Alloc((long)nsb * 4, 64);
            perm[0] = 0;
            for (int k = 0; k < nsb - 1; k++) perm[order[k]] = k + 1;
            var st2 = (BodyState*)PyMemory.Alloc((long)nsb * 64, 64);
            st2[0] = st[0];
            for (int i = 1; i < nsb; i++) st2[perm[i]] = st[i];
            int ntiles = (nsb + tile - 1) / tile;
            var lanes = new System.Collections.Generic.List<(int t, int c, int blk, int l)>();
            for (int c = 0; c < colors; c++)
                for (int b = s->ColorStart[c]; b < s->ColorStart[c + 1]; b++)
                    for (int l = 0; l < 8; l++)
                    {
                        var blk = s->Blocks + b;
                        if (blk->A[l] == 0 && blk->B[l] == 0) continue;
                        int a = blk->A[l] == 0 ? int.MaxValue : perm[blk->A[l]], bb = blk->B[l] == 0 ? int.MaxValue : perm[blk->B[l]];
                        int t = (a < bb ? a : bb) / tile;
                        lanes.Add((mode == 0 ? 0 : t, c, b, l));
                    }
            lanes.Sort((x, y) => x.t != y.t ? x.t.CompareTo(y.t) : x.c != y.c ? x.c.CompareTo(y.c) : x.blk != y.blk ? x.blk.CompareTo(y.blk) : x.l.CompareTo(y.l));
            int cap = lanes.Count / 8 + ntiles * colors + 8;
            var nb = (ContactBlock*)PyMemory.Alloc((long)cap * sizeof(ContactBlock), 64);
            new Span<byte>(nb, cap * sizeof(ContactBlock)).Clear();
            int used = 0, lane = 8, pt = -1, pc = -1;
            foreach (var x in lanes)
            {
                if (lane == 8 || x.t != pt || x.c != pc) { used++; lane = 0; pt = x.t; pc = x.c; }
                CopyLane(s->Blocks + x.blk, x.l, nb + used - 1, lane++, perm);
            }
            var imp = (ContactImpulses*)PyMemory.Alloc((long)cap * sizeof(ContactImpulses), 64);
            var sp = s->Soft;
            var gStart = new System.Collections.Generic.List<int>();
            var gTile = new System.Collections.Generic.List<int>();
            var gColor = new System.Collections.Generic.List<int>();
            int ng = 0;
            var groupOfBlock = new int[used];
            {
                used = 0; lane = 8; pt = -1; pc = -1;
                foreach (var x in lanes)
                {
                    if (lane == 8 || x.t != pt || x.c != pc)
                    {
                        if (x.t != pt || x.c != pc) { gStart.Add(used); gTile.Add(x.t); gColor.Add(x.c); ng++; }
                        groupOfBlock[used] = ng - 1;
                        used++; lane = 0; pt = x.t; pc = x.c;
                    }
                    lane++;
                }
                gStart.Add(used);
            }
            var gorder = new int[ng];
            for (int g = 0; g < ng; g++) gorder[g] = g;
            Array.Sort(gorder, (x, y) => gColor[x] != gColor[y] ? gColor[x].CompareTo(gColor[y]) : gTile[x].CompareTo(gTile[y]));
            var last = new int[nsb];
            Array.Fill(last, -1);
            var succ = new System.Collections.Generic.List<int>[ng];
            var pending = new int[ng];
            var stamp = new int[ng];
            Array.Fill(stamp, -1);
            int edges = 0;
            foreach (int g in gorder)
            {
                for (int b = gStart[g]; b < gStart[g + 1]; b++)
                    for (int l = 0; l < 8; l++)
                        for (int side2 = 0; side2 < 2; side2++)
                        {
                            int x = side2 == 0 ? nb[b].A[l] : nb[b].B[l];
                            if (x == 0 || st2[x].InvMass <= 0f) continue;
                            int p = last[x];
                            if (p >= 0 && p != g && stamp[p] != g)
                            {
                                stamp[p] = g;
                                (succ[p] ??= new System.Collections.Generic.List<int>()).Add(g);
                                pending[g]++;
                                edges++;
                            }
                            last[x] = g;
                        }
            }
            var pq = new System.Collections.Generic.PriorityQueue<int, long>();
            var pend = (int[])pending.Clone();
            for (int g = 0; g < ng; g++) if (pend[g] == 0) pq.Enqueue(g, (long)gTile[g] * 1000 + gColor[g]);
            var exec = new int[ng];
            int ne = 0;
            while (pq.Count > 0)
            {
                int g = pq.Dequeue();
                exec[ne++] = g;
                if (succ[g] != null) foreach (int h in succ[g]) if (--pend[h] == 0) pq.Enqueue(h, (long)gTile[h] * 1000 + gColor[h]);
            }
            Console.WriteLine($"mode {mode} tile {tile}: bodies {nsb - 1}, blocks {nblocks} -> {used}, groups {ng}, edges {edges}, scheduled {ne}, colors {colors}");
            var stA = (BodyState*)PyMemory.Alloc((long)nsb * 64, 64);
            var stB = (BodyState*)PyMemory.Alloc((long)nsb * 64, 64);
            var nb2 = (ContactBlock*)PyMemory.Alloc((long)cap * sizeof(ContactBlock), 64);
            Buffer.MemoryCopy(st2, stA, (long)nsb * 64, (long)nsb * 64);
            Buffer.MemoryCopy(st2, stB, (long)nsb * 64, (long)nsb * 64);
            Buffer.MemoryCopy(nb, nb2, (long)cap * sizeof(ContactBlock), (long)used * sizeof(ContactBlock));
            for (int rep = 0; rep < 2; rep++)
            {
                foreach (int g in gorder) { ContactSolver.WarmStartWide(nb, imp, gStart[g], gStart[g + 1], stA, 0); }
                foreach (int g in gorder) { ContactSolver.SolveWide(nb, imp, gStart[g], gStart[g + 1], stA, sp, true, 0); }
                foreach (int g in gorder) { ContactSolver.SolveWide(nb, imp, gStart[g], gStart[g + 1], stA, sp, false, 0); }
                for (int k = 0; k < ne; k++) { int g = exec[k]; ContactSolver.WarmStartWide(nb2, imp, gStart[g], gStart[g + 1], stB, 0); }
                for (int k = 0; k < ne; k++) { int g = exec[k]; ContactSolver.SolveWide(nb2, imp, gStart[g], gStart[g + 1], stB, sp, true, 0); }
                for (int k = 0; k < ne; k++) { int g = exec[k]; ContactSolver.SolveWide(nb2, imp, gStart[g], gStart[g + 1], stB, sp, false, 0); }
            }
            bool same = new Span<byte>(stA, nsb * 64).SequenceEqual(new Span<byte>(stB, nsb * 64)) && new Span<byte>(nb, used * sizeof(ContactBlock)).SequenceEqual(new Span<byte>(nb2, used * sizeof(ContactBlock)));
            Console.WriteLine($"  dag order same bits as color order: {same}");
            var times = new double[15];
            for (int round = 0; round < 3; round++)
            {
                for (int which = 0; which < 2; which++)
                {
                    for (int r = 0; r < 15; r++)
                    {
                        long t0 = Stopwatch.GetTimestamp();
                        if (which == 0)
                        {
                            foreach (int g in gorder) ContactSolver.WarmStartWide(nb, imp, gStart[g], gStart[g + 1], stA, 0);
                            foreach (int g in gorder) ContactSolver.SolveWide(nb, imp, gStart[g], gStart[g + 1], stA, sp, true, 0);
                            foreach (int g in gorder) ContactSolver.SolveWide(nb, imp, gStart[g], gStart[g + 1], stA, sp, false, 0);
                        }
                        else
                        {
                            for (int k = 0; k < ne; k++) { int g = exec[k]; ContactSolver.WarmStartWide(nb2, imp, gStart[g], gStart[g + 1], stB, 0); }
                            for (int k = 0; k < ne; k++) { int g = exec[k]; ContactSolver.SolveWide(nb2, imp, gStart[g], gStart[g + 1], stB, sp, true, 0); }
                            for (int k = 0; k < ne; k++) { int g = exec[k]; ContactSolver.SolveWide(nb2, imp, gStart[g], gStart[g + 1], stB, sp, false, 0); }
                        }
                        times[r] = (Stopwatch.GetTimestamp() - t0) * 1e3 / Stopwatch.Frequency;
                    }
                    Array.Sort(times);
                    Console.Write($"  {(which == 0 ? "color-major" : "dag")} {times[7]:F2} ms");
                }
                Console.WriteLine();
            }
            return 0;
        }
    }
}
