using System;

namespace Py
{
    public unsafe partial struct World
    {
        struct CandidateCollector : IBodyCollector
        {
            public Buf<int> Ids;

            public bool Add(int body)
            {
                Ids.Add(body);
                return true;
            }
        }

        void FindPairs(float dt)
        {
            int n = Bodies.Length;
            var bodies = Bodies.Ptr;
            var motions = Motions.Ptr;
            dyn.Swept.Resize(n);
            var sw = dyn.Swept.Ptr;
            var grow = default(V3);
            float half = CollisionTolerance * 0.5f;
            bool sleep = Solver.SleepEnabled;
            if (sleep) grow = new V3(half) + M.Abs(Gravity) * (dt * dt);
            int sleeping = 0;
            for (int i = 0; i < n; i++)
            {
                ref var b = ref bodies[i];
                if (!b.IsAlive) continue;
                if (!b.IsDynamic || (b.Flags & BodyFlags.Sleeping) != 0)
                {
                    if (b.IsDynamic) sleeping++;
                    sw[i] = Bounds.Ptr[i];
                    continue;
                }
                Sweep(i, dt, half, sw, ref grow);
            }
            dyn.Sleeping = sleeping;
            dyn.Woken.Clear();
            dyn.WakeMarks.Resize(n);
            dyn.AnyWake = false;
            var s = dyn.Shared;
            s->Pairs = new PairJob
            {
                Bodies = bodies,
                Motions = motions,
                Materials = Materials.Ptr,
                Swept = sw,
                WakeMarks = dyn.WakeMarks.Ptr,
                StaticTree = StaticTree,
                DynamicTree = DynamicTree,
                Grow = grow,
                WakeSpeed = Solver.SleepVelocityOr,
                Count = n,
                Sleep = sleep
            };
            s->Count = n;
            var ws = s->Scratch;
            (dyn.PairKeys, ws[0].Keys) = (ws[0].Keys, dyn.PairKeys);
            for (int k = 0; k < s->Workers; k++) ws[k].Keys.Clear();
            StepPool.Phase(s, StepPhase.Pairs);
            (dyn.PairKeys, ws[0].Keys) = (ws[0].Keys, dyn.PairKeys);
            for (int k = 0; k < s->Workers; k++)
            {
                if (ws[k].Wake) dyn.AnyWake = true;
                if (k > 0) dyn.PairKeys.AddRange(ws[k].Keys.Ptr, ws[k].Keys.Length);
            }
            if (sleep) WakeJointPartners();
            if (dyn.AnyWake)
            {
                WakeMarked();
                for (int k = 0; k < dyn.Woken.Length; k++) Sweep(dyn.Woken.Ptr[k], dt, half, sw, ref grow);
                s->Pairs.Grow = grow;
                for (int k = 0; k < dyn.Woken.Length; k++)
                {
                    int i = dyn.Woken.Ptr[k];
                    if ((bodies[i].Mode & Modes.NoCollide) != 0) continue;
                    StepKernels.PairsFor(s->Pairs, i, false, false, ref dyn.PairKeys, ref dyn.Candidates);
                }
            }
            SortKeys(ref dyn.PairKeys, ref dyn.PairScratch);
            if (dyn.Woken.Length > 0) Unique(ref dyn.PairKeys);
        }

        void Sweep(int i, float dt, float half, Aabb* sw, ref V3 grow)
        {
            ref var b = ref Bodies.Ptr[i];
            ref var m = ref Motions.Ptr[i];
            var bb = Bounds.Ptr[i];
            var lin = (b.Mode & Modes.Frozen) != 0 || (b.Flags & BodyFlags.Kinematic) != 0 ? m.Linear * dt : (m.Linear + ((b.Mode & Modes.NoGravity) == 0 ? Gravity * (m.GravityFactor * dt) : default)) * dt;
            float ang = (b.Mode & Modes.Frozen) != 0 ? 0f : M.Length(m.Angular) * dt * m.AngularExpansion;
            var e = new Aabb(M.Min(bb.min, bb.min + lin), M.Max(bb.max, bb.max + lin)).Expanded(ang + half);
            sw[i] = e;
            grow = M.Max(grow, M.Max(bb.min - e.min, e.max - bb.max));
        }

        void WakeJointPartners()
        {
            var bodies = Bodies.Ptr;
            int n = Bodies.Length;
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var j = ref Joints.Ptr[i];
                if (j.Enabled == 0 || j.Broken != 0) continue;
                if ((uint)j.BodyA >= (uint)n || (uint)j.BodyB >= (uint)n) continue;
                bool sa = (bodies[j.BodyA].Flags & BodyFlags.Sleeping) != 0, sb = (bodies[j.BodyB].Flags & BodyFlags.Sleeping) != 0;
                if (sa == sb) continue;
                int awake = sa ? j.BodyB : j.BodyA;
                if (!bodies[awake].IsAlive || !bodies[awake].IsDynamic) continue;
                MarkWake(sa ? j.BodyA : j.BodyB);
            }
        }

        static void Unique(ref Buf<ulong> keys)
        {
            int w = 0;
            var k = keys.Ptr;
            for (int i = 0; i < keys.Length; i++)
                if (w == 0 || k[w - 1] != k[i]) k[w++] = k[i];
            keys.Length = w;
        }

        static void SortKeys(ref Buf<ulong> keys, ref Buf<ulong> scratch)
        {
            int n = keys.Length;
            if (n < 2) return;
            if (n <= 32)
            {
                var k = keys.Ptr;
                for (int i = 1; i < n; i++)
                {
                    ulong v = k[i];
                    int j = i - 1;
                    while (j >= 0 && k[j] > v)
                    {
                        k[j + 1] = k[j];
                        j--;
                    }
                    k[j + 1] = v;
                }
                return;
            }
            scratch.Resize(n);
            var src = keys.Ptr;
            var dst = scratch.Ptr;
            int* count = stackalloc int[2048];
            ulong all = 0, any = ~0ul;
            for (int i = 0; i < n; i++)
            {
                all |= src[i];
                any &= src[i];
            }
            ulong varying = all ^ any;
            bool swapped = false;
            for (int shift = 0; shift < 64; shift += 11)
            {
                if (((varying >> shift) & 2047ul) == 0) continue;
                for (int d = 0; d < 2048; d++) count[d] = 0;
                for (int i = 0; i < n; i++) count[(int)((src[i] >> shift) & 2047ul)]++;
                int sum = 0;
                for (int d = 0; d < 2048; d++)
                {
                    int c = count[d];
                    count[d] = sum;
                    sum += c;
                }
                for (int i = 0; i < n; i++)
                {
                    ulong v = src[i];
                    dst[count[(int)((v >> shift) & 2047ul)]++] = v;
                }
                var t = src;
                src = dst;
                dst = t;
                swapped = !swapped;
            }
            if (swapped)
            {
                for (int i = 0; i < n; i++) keys.Ptr[i] = scratch.Ptr[i];
            }
        }

        void BuildManifolds(float dt)
        {
            var s = dyn.Shared;
            s->Narrow = new NarrowJob
            {
                Keys = dyn.PairKeys.Ptr,
                Bodies = Bodies.Ptr,
                Motions = Motions.Ptr,
                Materials = Materials.Ptr,
                States = dyn.States.Ptr,
                Map = dyn.SolverMap.Ptr,
                Shapes = Shapes,
                Dt = dt,
                Tolerance = CollisionTolerance,
                Touch = Solver.TouchDistanceOr
            };
            s->Count = dyn.PairKeys.Length;
            var ws = s->Scratch;
            (dyn.Manifolds, ws[0].Manifolds) = (ws[0].Manifolds, dyn.Manifolds);
            (dyn.PairInfos, ws[0].Infos) = (ws[0].Infos, dyn.PairInfos);
            StepPool.Phase(s, StepPhase.Narrow);
            (dyn.Manifolds, ws[0].Manifolds) = (ws[0].Manifolds, dyn.Manifolds);
            (dyn.PairInfos, ws[0].Infos) = (ws[0].Infos, dyn.PairInfos);
            for (int k = 1; k < s->Workers; k++)
            {
                int bas = dyn.Manifolds.Length;
                int first = dyn.PairInfos.Length;
                dyn.Manifolds.AddRange(ws[k].Manifolds.Ptr, ws[k].Manifolds.Length);
                dyn.PairInfos.AddRange(ws[k].Infos.Ptr, ws[k].Infos.Length);
                if (bas == 0) continue;
                for (int i = first; i < dyn.PairInfos.Length; i++) dyn.PairInfos.Ptr[i].FirstConstraint += bas;
            }
        }
    }
}
