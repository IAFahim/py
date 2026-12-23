using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        public const int MaxColors = 64;

        const int TailBlocksPerWorker = 8;
        const int BlockCost = 4;

        public readonly int ColorCount => dyn.ColorCount;

        public readonly int ColorLaneCount(int color) => dyn.ColorLanes.Ptr[color];

        internal bool ScalarSolver
        {
            readonly get => dyn.Scalar;
            set => dyn.Scalar = value;
        }

        internal bool NarrowSolver
        {
            readonly get => dyn.Narrow;
            set => dyn.Narrow = value;
        }

        internal readonly int ColoringConflicts()
        {
            int conflicts = 0;
            var start = dyn.ColorStart.Ptr;
            var lanes = dyn.ColorLanes.Ptr;
            var blocks = dyn.Blocks.Ptr;
            var st = dyn.States.Ptr;
            for (int c = 0; c < dyn.ColorCount; c++)
            {
                for (int i = 0; i < lanes[c]; i++)
                {
                    var bi = blocks + start[c] + (i >> ContactBlock.Shift);
                    for (int j = i + 1; j < lanes[c]; j++)
                    {
                        var bj = blocks + start[c] + (j >> ContactBlock.Shift);
                        int li = i & ContactBlock.Mask, lj = j & ContactBlock.Mask;
                        int ai = bi->A[li], bbi = bi->B[li], aj = bj->A[lj], bbj = bj->B[lj];
                        bool mai = st[ai].InvMass > 0f, mbi = st[bbi].InvMass > 0f, maj = st[aj].InvMass > 0f, mbj = st[bbj].InvMass > 0f;
                        if ((mai && ((maj && ai == aj) || (mbj && ai == bbj))) || (mbi && ((maj && bbi == aj) || (mbj && bbi == bbj)))) conflicts++;
                    }
                }
            }
            return conflicts;
        }

        [SkipLocalsInit]
        void ColorContacts()
        {
            var s = dyn.Shared;
            s->Tail = 0;
            s->ColorSplit = null;
            s->SplitWidth = 0;
            int mc = dyn.Manifolds.Length;
            dyn.ColorLanes.Resize(MaxColors + 1);
            dyn.ColorStart.Resize(MaxColors + 2);
            dyn.ColorLanes.AsSpan().Clear();
            var start = dyn.ColorStart.Ptr;
            dyn.Slots.Resize(mc);
            if (mc == 0)
            {
                dyn.ColorCount = 0;
                start[0] = start[MaxColors] = start[MaxColors + 1] = 0;
                dyn.Blocks.Clear();
                dyn.Impulses.Clear();
                dyn.RelVel.Clear();
                return;
            }
            dyn.BodyColors.Resize(dyn.SolverBodies.Length);
            dyn.BodyColors.AsSpan().Clear();
            var colors = dyn.BodyColors.Ptr;
            var slots = dyn.Slots.Ptr;
            var lanes = dyn.ColorLanes.Ptr;
            var st = dyn.States.Ptr;
            var map = dyn.SolverMap.Ptr;
            var ms = dyn.Manifolds.Ptr;
            int used = 0;
            int* hist = stackalloc int[(MaxColors + 1) * 5];
            new Span<int>(hist, (MaxColors + 1) * 5).Clear();
            for (int m = 0; m < mc; m++)
            {
                int a = map[ms[m].BodyA], b = map[ms[m].BodyB];
                bool ma = st[a].InvMass > 0f, mb = st[b].InvMass > 0f;
                ulong taken = (ma ? colors[a] : 0ul) | (mb ? colors[b] : 0ul);
                int c = taken == ulong.MaxValue ? MaxColors : M.TrailingZeros(~taken);
                if (c < MaxColors)
                {
                    ulong bit = 1ul << c;
                    if (ma) colors[a] |= bit;
                    if (mb) colors[b] |= bit;
                    if (c >= used) used = c + 1;
                }
                int points = ms[m].Count;
                points = points < 0 ? 0 : points > ContactBlock.Points ? ContactBlock.Points : points;
                hist[c * 5 + ContactBlock.Points - points]++;
                slots[m] = (c << 24) | points;
                lanes[c]++;
            }
            int blocks = 0;
            for (int c = 0; c <= MaxColors; c++)
            {
                if (c == used) c = MaxColors;
                start[c] = blocks;
                blocks += (lanes[c] + ContactBlock.Mask) >> ContactBlock.Shift;
            }
            if (used < MaxColors) start[used] = blocks;
            start[MaxColors + 1] = blocks;
            dyn.ColorCount = used;
            if (s->Workers > 1)
            {
                int tail = 0, least = TailBlocksPerWorker * s->Workers;
                while (tail < used && start[tail + 1] - start[tail] >= least) tail++;
                s->Tail = tail;
                if (tail != 0) SplitColors(s, tail, hist);
            }
            for (int c = 0; c < used; c++)
            {
                int at = start[c] * ContactBlock.Lanes;
                for (int k = 0; k < 5; k++)
                {
                    int h = hist[c * 5 + k];
                    hist[c * 5 + k] = at;
                    at += h;
                }
            }
            ResizeScratch(ref dyn.Blocks, blocks);
            ResizeScratch(ref dyn.Impulses, blocks);
            dyn.RelVel.Resize(blocks * ContactBlock.Cold);
            int overflow = start[MaxColors] * ContactBlock.Lanes;
            for (int m = 0; m < mc; m++)
            {
                int slot = slots[m];
                int c = slot >> 24;
                slots[m] = c == MaxColors ? overflow++ : hist[c * 5 + ContactBlock.Points - (slot & 0xffffff)]++;
            }
            var bp = dyn.Blocks.Ptr;
            var ip = dyn.Impulses.Ptr;
            for (int c = 0; c <= MaxColors; c++)
            {
                if (c == used) c = MaxColors;
                int n = lanes[c];
                if ((n & ContactBlock.Mask) == 0) continue;
                var last = bp + start[c] + (n >> ContactBlock.Shift);
                var lastImpulses = ip + start[c] + (n >> ContactBlock.Shift);
                for (int l = n & ContactBlock.Mask; l < ContactBlock.Lanes; l++)
                {
                    ContactSolver.ZeroLane(last, l);
                    for (int q = 0; q < ContactBlock.Points; q++) lastImpulses->MaxN[q * ContactBlock.Lanes + l] = lastImpulses->TotalN[q * ContactBlock.Lanes + l] = 0f;
                }
            }
        }

        void PrepareContacts()
        {
            ColorContacts();
            Lap(8);
            var s = dyn.Shared;
            s->Prepare = new PrepareJob
            {
                Infos = dyn.PairInfos.Ptr,
                Manifolds = dyn.Manifolds.Ptr,
                Slots = dyn.Slots.Ptr,
                Blocks = dyn.Blocks.Ptr,
                Impulses = dyn.Impulses.Ptr,
                RelVel = dyn.RelVel.Ptr,
                SolverBodies = dyn.SolverBodies.Ptr,
                States = dyn.States.Ptr,
                Map = dyn.SolverMap.Ptr,
                Bodies = Bodies.Ptr,
                Materials = Materials.Ptr,
                Warm = WarmContacts.Ptr,
                SurfaceShapes = Shapes.Triangles.Length == 0 && Shapes.CellMaterials.Length == 0 && Shapes.ChildMaterials.Length == 0
                    ? null : Shapes.Shapes.Ptr,
                Triangles = Shapes.Triangles.Ptr,
                CellMaterials = Shapes.CellMaterials.Ptr,
                ChildMaterials = Shapes.ChildMaterials,
                MaterialPairs = materialPairs.Ptr,
                MaterialPairCount = materialPairs.Length,
                WarmCount = WarmContacts.Length
            };
            s->Count = dyn.PairInfos.Length;
            StepTeam.Phase(s, StepPhase.Prepare);
            int points = 0, track = 0;
            for (int k = 0; k < s->Workers; k++)
            {
                points += s->Scratch[k].Points;
                if (s->Scratch[k].Bouncy) track |= ContactSolver.TrackMax;
                if (s->Scratch[k].Reports) track |= ContactSolver.TrackTotal;
            }
            s->Track = track;
            dyn.PointCount = points;
            s->SolverBodies = dyn.SolverBodies.Ptr;
            s->States = dyn.States.Ptr;
            s->Gravity = Gravity;
            s->Blocks = dyn.Blocks.Ptr;
            s->Impulses = dyn.Impulses.Ptr;
            s->ColorStart = dyn.ColorStart.Ptr;
            s->ColorLanes = dyn.ColorLanes.Ptr;
            s->ColorCount = dyn.ColorCount;
#if NET
            s->Simd = !dyn.Scalar && ContactSolver.SimdSupported;
            s->Wide = s->Simd && !dyn.Narrow && ContactSolver.WideSupported;
#else
            s->Simd = false;
            s->Wide = false;
#endif
        }

        void SplitColors(StepShared* s, int colors, int* counts)
        {
            int w = s->Workers;
            dyn.ColorSplit.Resize(colors * (w + 1) + 1);
            var split = dyn.ColorSplit.Ptr;
            var start = dyn.ColorStart.Ptr;
            int* weight = stackalloc int[5];
            for (int c = 0; c < colors; c++)
            {
                int b0 = start[c], nb = start[c + 1] - b0;
                long total = 0;
                int lane = 0;
                for (int k = 0; k < 5; k++)
                {
                    int first = (lane + ContactBlock.Mask) >> ContactBlock.Shift;
                    lane += counts[c * 5 + k];
                    int end = (lane + ContactBlock.Mask) >> ContactBlock.Shift;
                    weight[k] = end - first;
                    total += (long)(end - first) * (BlockCost + ContactBlock.Points - k);
                }
                var row = split + c * (w + 1);
                row[0] = b0;
                int at = 0, cls = 0, left = weight[0];
                long done = 0;
                for (int i = 1; i < w; i++)
                {
                    long goal = total * i / w;
                    while (at < nb)
                    {
                        while (left == 0 && cls < 4) left = weight[++cls];
                        long cost = BlockCost + ContactBlock.Points - cls;
                        if (done + cost > goal) break;
                        done += cost;
                        left--;
                        at++;
                    }
                    row[i] = b0 + at;
                }
                row[w] = b0 + nb;
            }
            s->ColorSplit = split;
            s->SplitWidth = w;
        }

        static SoftParams SoftFor(Soft contact, Soft stiff, float h, float pushout) => new SoftParams
        {
            BiasRate = contact.BiasRate,
            MassScale = contact.MassScale,
            ImpulseScale = contact.ImpulseScale,
            StiffBiasRate = stiff.BiasRate,
            StiffMassScale = stiff.MassScale,
            StiffImpulseScale = stiff.ImpulseScale,
            InvH = 1f / h,
            Pushout = pushout
        };

        void WarmStartContacts() => StepShared.Colors(dyn.Shared, StepPhase.WarmStart);

        void SolveContacts(in SoftParams sp, bool useBias)
        {
            dyn.Shared->Soft = sp;
            StepShared.Colors(dyn.Shared, useBias ? StepPhase.Solve : StepPhase.Relax);
        }

        void ApplyRestitution(float threshold)
        {
            bool any = false;
            for (int k = 0; k < dyn.Shared->Workers; k++) any |= dyn.Shared->Scratch[k].Bouncy;
            if (!any) return;
            var blocks = dyn.Blocks.Ptr;
            var impulses = dyn.Impulses.Ptr;
            var st = dyn.States.Ptr;
            var start = dyn.ColorStart.Ptr;
            var lanes = dyn.ColorLanes.Ptr;
            var rv = dyn.RelVel.Ptr;
            for (int c = 0; c <= MaxColors; c++)
            {
                if (c == dyn.ColorCount) c = MaxColors;
                for (int li = 0; li < lanes[c]; li++)
                {
                    int blk = start[c] + (li >> ContactBlock.Shift);
                    ContactSolver.RestitutionLane(blocks + blk, impulses + blk, li & ContactBlock.Mask, rv + blk * ContactBlock.Cold, st, threshold);
                }
            }
        }

        void StoreWarm()
        {
            var s = dyn.Shared;
            dyn.WarmNext.Resize(dyn.PointCount);
            s->Warm = new WarmJob
            {
                Infos = dyn.PairInfos.Ptr,
                Manifolds = dyn.Manifolds.Ptr,
                Slots = dyn.Slots.Ptr,
                Blocks = dyn.Blocks.Ptr,
                Next = dyn.WarmNext.Ptr,
                Old = WarmContacts.Ptr,
                Bodies = Bodies.Ptr,
                BodyCount = Bodies.Length,
                NextCount = dyn.PointCount
            };
            s->Count = dyn.PairInfos.Length;
            StepTeam.Phase(s, StepPhase.StoreWarm);
            if (dyn.Sleeping > 0) KeepSleepingWarm();
            (WarmContacts, dyn.WarmNext) = (dyn.WarmNext, WarmContacts);
        }

        void KeepSleepingWarm()
        {
            var s = dyn.Shared;
            s->Count = WarmContacts.Length;
            StepTeam.Phase(s, StepPhase.KeepWarm);
            dyn.WarmKept.Clear();
            for (int k = 0; k < s->Workers; k++) dyn.WarmKept.AddRange(s->Scratch[k].Kept.Ptr, s->Scratch[k].Kept.Length);
            if (dyn.WarmKept.Length == 0) return;
            dyn.WarmMerge.Resize(dyn.WarmNext.Length + dyn.WarmKept.Length);
            s->Warm.Kept = dyn.WarmKept.Ptr;
            s->Warm.KeptCount = dyn.WarmKept.Length;
            s->Warm.Merged = dyn.WarmMerge.Ptr;
            s->Count = dyn.WarmNext.Length;
            StepTeam.Phase(s, StepPhase.MergeWarm);
            (dyn.WarmNext, dyn.WarmMerge) = (dyn.WarmMerge, dyn.WarmNext);
        }

        readonly float ManifoldImpulse(int manifold)
        {
            int slot = dyn.Slots.Ptr[manifold];
            var t = dyn.Impulses.Ptr + (slot >> ContactBlock.Shift);
            int l = slot & ContactBlock.Mask;
            int count = dyn.Manifolds.Ptr[manifold].Count;
            float impulse = 0f;
            for (int q = 0; q < count; q++) impulse += t->TotalN[q * ContactBlock.Lanes + l];
            return impulse;
        }
    }
}
