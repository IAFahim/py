using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        public const int MaxColors = 64;

        const int TailBlocksPerWorker = 16;

        public readonly int ColorCount => dyn.ColorCount;

        public readonly int ColorLaneCount(int color) => dyn.ColorLanes.Ptr[color];

        internal bool ScalarSolver
        {
            readonly get => dyn.Scalar;
            set => dyn.Scalar = value;
        }

        internal readonly int ColoringConflicts()
        {
            int conflicts = 0;
            var start = dyn.ColorStart.Ptr;
            var lanes = dyn.ColorLanes.Ptr;
            var blocks = dyn.Blocks.Ptr;
            for (int c = 0; c < dyn.ColorCount; c++)
            {
                for (int i = 0; i < lanes[c]; i++)
                {
                    var bi = blocks + start[c] + (i >> 2);
                    for (int j = i + 1; j < lanes[c]; j++)
                    {
                        var bj = blocks + start[c] + (j >> 2);
                        int ai = bi->A[i & 3], bbi = bi->B[i & 3], aj = bj->A[j & 3], bbj = bj->B[j & 3];
                        bool mai = bi->MA[i & 3] > 0f, mbi = bi->MB[i & 3] > 0f, maj = bj->MA[j & 3] > 0f, mbj = bj->MB[j & 3] > 0f;
                        if ((mai && ((maj && ai == aj) || (mbj && ai == bbj))) || (mbi && ((maj && bbi == aj) || (mbj && bbi == bbj)))) conflicts++;
                    }
                }
            }
            return conflicts;
        }

        void ColorContacts()
        {
            int mc = dyn.Manifolds.Length;
            int nb = dyn.SolverBodies.Length;
            dyn.BodyColors.Resize(nb);
            var colors = dyn.BodyColors.Ptr;
            for (int i = 0; i < nb; i++) colors[i] = 0;
            dyn.Slots.Resize(mc);
            dyn.ColorLanes.Resize(MaxColors + 1);
            dyn.ColorStart.Resize(MaxColors + 2);
            var slots = dyn.Slots.Ptr;
            var lanes = dyn.ColorLanes.Ptr;
            for (int c = 0; c <= MaxColors; c++) lanes[c] = 0;
            var sb = dyn.SolverBodies.Ptr;
            var map = dyn.SolverMap.Ptr;
            var ms = dyn.Manifolds.Ptr;
            int used = 0;
            for (int m = 0; m < mc; m++)
            {
                int a = map[ms[m].BodyA], b = map[ms[m].BodyB];
                bool ma = sb[a].InvMass > 0f, mb = sb[b].InvMass > 0f;
                ulong taken = (ma ? colors[a] : 0ul) | (mb ? colors[b] : 0ul);
                int c = taken == ulong.MaxValue ? MaxColors : M.TrailingZeros(~taken);
                if (c < MaxColors)
                {
                    ulong bit = 1ul << c;
                    if (ma) colors[a] |= bit;
                    if (mb) colors[b] |= bit;
                    if (c >= used) used = c + 1;
                }
                slots[m] = (c << 24) | lanes[c]++;
            }
            int blocks = 0;
            var start = dyn.ColorStart.Ptr;
            for (int c = 0; c <= MaxColors; c++)
            {
                start[c] = blocks;
                blocks += (lanes[c] + 3) >> 2;
            }
            start[MaxColors + 1] = blocks;
            dyn.ColorCount = used;
            dyn.Blocks.Resize(blocks);
            dyn.RelVel.Resize(blocks * 16);
            for (int m = 0; m < mc; m++)
            {
                int s = slots[m];
                int c = s >> 24;
                slots[m] = start[c] * 4 + (s & 0xffffff);
            }
            var bp = dyn.Blocks.Ptr;
            for (int c = 0; c <= MaxColors; c++)
            {
                int n = lanes[c];
                if ((n & 3) == 0) continue;
                var last = bp + start[c] + (n >> 2);
                for (int l = n & 3; l < 4; l++) ContactSolver.ZeroLane(last, l);
            }
        }

        void PrepareContacts()
        {
            ColorContacts();
            var s = dyn.Shared;
            s->Prepare = new PrepareJob
            {
                Infos = dyn.PairInfos.Ptr,
                Manifolds = dyn.Manifolds.Ptr,
                Slots = dyn.Slots.Ptr,
                Blocks = dyn.Blocks.Ptr,
                RelVel = dyn.RelVel.Ptr,
                SolverBodies = dyn.SolverBodies.Ptr,
                States = dyn.States.Ptr,
                Map = dyn.SolverMap.Ptr,
                Bodies = Bodies.Ptr,
                Materials = Materials.Ptr,
                Warm = WarmContacts.Ptr,
                WarmCount = WarmContacts.Length
            };
            s->Count = dyn.PairInfos.Length;
            StepPool.Phase(s, StepPhase.Prepare);
            int points = 0;
            for (int k = 0; k < s->Workers; k++) points += s->Scratch[k].Points;
            dyn.PointCount = points;
            s->SolverBodies = dyn.SolverBodies.Ptr;
            s->States = dyn.States.Ptr;
            s->Gravity = Gravity;
            s->Blocks = dyn.Blocks.Ptr;
            s->ColorStart = dyn.ColorStart.Ptr;
            s->ColorLanes = dyn.ColorLanes.Ptr;
            s->ColorCount = dyn.ColorCount;
            int tail = 0;
            int least = TailBlocksPerWorker * s->Workers;
            while (tail < dyn.ColorCount && dyn.ColorStart.Ptr[tail + 1] - dyn.ColorStart.Ptr[tail] >= least) tail++;
            s->Tail = tail;
#if NET
            s->Simd = !dyn.Scalar && ContactSolver.SimdSupported;
#else
            s->Simd = false;
#endif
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

        void WarmStartContacts() => StepPool.Phase(dyn.Shared, StepPhase.WarmStart);

        void SolveContacts(in SoftParams sp, bool useBias)
        {
            dyn.Shared->Soft = sp;
            StepPool.Phase(dyn.Shared, useBias ? StepPhase.Solve : StepPhase.Relax);
        }

        void ApplyRestitution(float threshold)
        {
            var blocks = dyn.Blocks.Ptr;
            var st = dyn.States.Ptr;
            var start = dyn.ColorStart.Ptr;
            var lanes = dyn.ColorLanes.Ptr;
            var rv = dyn.RelVel.Ptr;
            for (int c = 0; c <= MaxColors; c++)
            {
                if (c == dyn.ColorCount) c = MaxColors;
                for (int li = 0; li < lanes[c]; li++)
                {
                    int blk = start[c] + (li >> 2);
                    ContactSolver.RestitutionLane(blocks + blk, li & 3, rv + blk * 16, st, threshold);
                }
            }
        }

        void StoreWarm()
        {
            dyn.WarmNext.Clear();
            var blocks = dyn.Blocks.Ptr;
            var slots = dyn.Slots.Ptr;
            int mc = dyn.Manifolds.Length;
            dyn.WarmNext.Reserve(dyn.PointCount);
            for (int i = 0; i < mc; i++)
            {
                ref var m = ref dyn.Manifolds.Ptr[i];
                int slot = slots[i];
                var c = blocks + (slot >> 2);
                int l = slot & 3;
                var n = new V3(c->Nx[l], c->Ny[l], c->Nz[l]);
                var t1 = new V3(c->T1x[l], c->T1y[l], c->T1z[l]);
                var t2 = M.Cross(n, t1);
                for (int q = 0; q < m.Count; q++)
                {
                    int s = q * 4 + l;
                    dyn.WarmNext.Add(new WarmContact
                    {
                        BodyA = m.BodyA,
                        BodyB = m.BodyB,
                        KeyA = m.KeyA,
                        KeyB = m.KeyB,
                        Feature = Contacts.Get(m, q).Feature,
                        Normal = c->Nimp[s],
                        Friction = t1 * c->T1imp[s] + t2 * c->T2imp[s]
                    });
                }
            }
            if (dyn.Sleeping > 0) KeepSleepingWarm();
            (WarmContacts, dyn.WarmNext) = (dyn.WarmNext, WarmContacts);
        }

        void KeepSleepingWarm()
        {
            var bodies = Bodies.Ptr;
            var old = WarmContacts.Ptr;
            int oc = WarmContacts.Length;
            var cur = dyn.WarmNext.Ptr;
            int cc = dyn.WarmNext.Length;
            dyn.WarmMerge.Clear();
            dyn.WarmMerge.Reserve(oc + cc);
            int o = 0, c = 0;
            while (o < oc || c < cc)
            {
                if (c < cc && (o >= oc || PairLess(cur[c].BodyA, cur[c].BodyB, old[o].BodyA, old[o].BodyB) || (cur[c].BodyA == old[o].BodyA && cur[c].BodyB == old[o].BodyB)))
                {
                    int a = cur[c].BodyA, b = cur[c].BodyB;
                    while (c < cc && cur[c].BodyA == a && cur[c].BodyB == b) dyn.WarmMerge.Add(cur[c++]);
                    while (o < oc && old[o].BodyA == a && old[o].BodyB == b) o++;
                    continue;
                }
                bool keep = (uint)old[o].BodyA < (uint)Bodies.Length && (uint)old[o].BodyB < (uint)Bodies.Length && ((bodies[old[o].BodyA].Flags | bodies[old[o].BodyB].Flags) & BodyFlags.Sleeping) != 0;
                if (keep) dyn.WarmMerge.Add(old[o]);
                o++;
            }
            (dyn.WarmNext, dyn.WarmMerge) = (dyn.WarmMerge, dyn.WarmNext);
        }

        static bool PairLess(int a0, int b0, int a1, int b1) => a0 < a1 || (a0 == a1 && b0 < b1);

        readonly float ManifoldImpulse(int manifold)
        {
            int slot = dyn.Slots.Ptr[manifold];
            var c = dyn.Blocks.Ptr + (slot >> 2);
            int l = slot & 3;
            int count = dyn.Manifolds.Ptr[manifold].Count;
            float impulse = 0f;
            for (int q = 0; q < count; q++) impulse += c->TotalN[q * 4 + l];
            return impulse;
        }
    }
}
