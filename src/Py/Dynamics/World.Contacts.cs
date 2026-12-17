using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        public const int MaxColors = 64;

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
            var sb = dyn.SolverBodies.Ptr;
            var st = dyn.States.Ptr;
            var map = dyn.SolverMap.Ptr;
            var bodies = Bodies.Ptr;
            var warm = WarmContacts.Ptr;
            var blocks = dyn.Blocks.Ptr;
            var relVel = dyn.RelVel.Ptr;
            var slots = dyn.Slots.Ptr;
            int warmCount = WarmContacts.Length;
            int cursor = 0;
            int points = 0;
            for (int p = 0; p < dyn.PairInfos.Length; p++)
            {
                ref var info = ref dyn.PairInfos.Ptr[p];
                if (info.ConstraintCount == 0) continue;
                int a = info.A, b = info.B;
                while (cursor < warmCount && (warm[cursor].BodyA < a || (warm[cursor].BodyA == a && warm[cursor].BodyB < b))) cursor++;
                int warmEnd = cursor;
                while (warmEnd < warmCount && warm[warmEnd].BodyA == a && warm[warmEnd].BodyB == b) warmEnd++;
                ref var ma = ref Materials.Ptr[bodies[a].Material];
                ref var mb = ref Materials.Ptr[bodies[b].Material];
                float friction = Material.Combine(ma.Friction, mb.Friction, ma.FrictionCombine, mb.FrictionCombine);
                float restitution = Material.Combine(ma.Restitution, mb.Restitution, ma.RestitutionCombine, mb.RestitutionCombine);
                int ia = map[a], ib = map[b];
                ref var A = ref sb[ia];
                ref var B = ref sb[ib];
                ref var SA = ref st[ia];
                ref var SB = ref st[ib];
                for (int k = 0; k < info.ConstraintCount; k++)
                {
                    int mi = info.FirstConstraint + k;
                    ref var m = ref dyn.Manifolds.Ptr[mi];
                    int slot = slots[mi];
                    var c = blocks + (slot >> 2);
                    int l = slot & 3;
                    var rv = relVel + (slot >> 2) * 16;
                    var n = m.Normal;
                    M.OrthonormalBasis(n, out var t1, out var t2);
                    c->A[l] = ia;
                    c->B[l] = ib;
                    c->Nx[l] = n.x;
                    c->Ny[l] = n.y;
                    c->Nz[l] = n.z;
                    c->T1x[l] = t1.x;
                    c->T1y[l] = t1.y;
                    c->T1z[l] = t1.z;
                    c->MA[l] = A.InvMass;
                    c->MB[l] = B.InvMass;
                    StoreSym(c->IA, l, A.InvI);
                    StoreSym(c->IB, l, B.InvI);
                    c->Friction[l] = friction;
                    c->Restitution[l] = restitution;
                    points += m.Count;
                    for (int q = 0; q < 4; q++)
                    {
                        int s = q * 4 + l;
                        if (q >= m.Count)
                        {
                            ContactSolver.ZeroPoint(c, s);
                            rv[s] = 0f;
                            continue;
                        }
                        var cp = Contacts.Get(m, q);
                        var pb = cp.Position;
                        var pa = pb + n * cp.Distance;
                        var rA = ia == 0 ? default : pa - A.Com;
                        var rB = ib == 0 ? default : pb - B.Com;
                        c->RAx[s] = rA.x;
                        c->RAy[s] = rA.y;
                        c->RAz[s] = rA.z;
                        c->RBx[s] = rB.x;
                        c->RBy[s] = rB.y;
                        c->RBz[s] = rB.z;
                        c->Sep[s] = cp.Distance;
                        var angA = M.Cross(rA, n);
                        var angB = M.Cross(rB, n);
                        c->NMass[s] = InvK(A, B, angA, angB);
                        c->T1Mass[s] = InvK(A, B, M.Cross(rA, t1), M.Cross(rB, t1));
                        c->T2Mass[s] = InvK(A, B, M.Cross(rA, t2), M.Cross(rB, t2));
                        rv[s] = M.Dot(n, SA.V - SB.V) + M.Dot(SA.W, angA) - M.Dot(SB.W, angB);
                        float ni = 0f, f1 = 0f, f2 = 0f;
                        for (int w = cursor; w < warmEnd; w++)
                        {
                            ref var e = ref warm[w];
                            if (e.Feature != cp.Feature || e.KeyA != m.KeyA || e.KeyB != m.KeyB) continue;
                            ni = e.Normal;
                            f1 = M.Dot(e.Friction, t1);
                            f2 = M.Dot(e.Friction, t2);
                            break;
                        }
                        c->Nimp[s] = ni;
                        c->T1imp[s] = f1;
                        c->T2imp[s] = f2;
                        c->MaxN[s] = 0f;
                        c->TotalN[s] = 0f;
                    }
                }
                cursor = warmEnd;
            }
            dyn.PointCount = points;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void StoreSym(float* i, int l, in M3 m)
        {
            i[l] = m.c0.x;
            i[4 + l] = m.c1.x;
            i[8 + l] = m.c2.x;
            i[12 + l] = m.c1.y;
            i[16 + l] = m.c2.y;
            i[20 + l] = m.c2.z;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float InvK(in SolverBody A, in SolverBody B, V3 angA, V3 angB)
        {
            float k = A.InvMass + B.InvMass + M.Dot(angA, A.InvI * angA) + M.Dot(angB, B.InvI * angB);
            return k > 0f ? 1f / k : 0f;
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

        void WarmStartContacts()
        {
            var blocks = dyn.Blocks.Ptr;
            var st = dyn.States.Ptr;
            var start = dyn.ColorStart.Ptr;
            var lanes = dyn.ColorLanes.Ptr;
#if NET
            if (!dyn.Scalar && ContactSolver.SimdSupported)
            {
                for (int c = 0; c < dyn.ColorCount; c++) ContactSolver.WarmStartBlocks(blocks, start[c], start[c + 1], st);
                ContactSolver.WarmStartLanes(blocks + start[MaxColors], 0, lanes[MaxColors], st);
                return;
            }
#endif
            for (int c = 0; c < dyn.ColorCount; c++) ContactSolver.WarmStartLanes(blocks + start[c], 0, lanes[c], st);
            ContactSolver.WarmStartLanes(blocks + start[MaxColors], 0, lanes[MaxColors], st);
        }

        void SolveContacts(in SoftParams sp, bool useBias)
        {
            var blocks = dyn.Blocks.Ptr;
            var st = dyn.States.Ptr;
            var start = dyn.ColorStart.Ptr;
            var lanes = dyn.ColorLanes.Ptr;
#if NET
            if (!dyn.Scalar && ContactSolver.SimdSupported)
            {
                for (int c = 0; c < dyn.ColorCount; c++) ContactSolver.SolveBlocks(blocks, start[c], start[c + 1], st, sp, useBias);
                ContactSolver.SolveLanes(blocks + start[MaxColors], 0, lanes[MaxColors], st, sp, useBias);
                return;
            }
#endif
            for (int c = 0; c < dyn.ColorCount; c++) ContactSolver.SolveLanes(blocks + start[c], 0, lanes[c], st, sp, useBias);
            ContactSolver.SolveLanes(blocks + start[MaxColors], 0, lanes[MaxColors], st, sp, useBias);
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
