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
            dyn.PairKeys.Clear();
            dyn.Woken.Clear();
            float wakeSpeed = Solver.SleepVelocityOr;
            dyn.WakeMarks.Resize(n);
            dyn.AnyWake = false;
            for (int i = 0; i < n; i++)
            {
                ref var b = ref bodies[i];
                if (!b.IsAlive || !b.IsDynamic || (b.Flags & BodyFlags.Sleeping) != 0) continue;
                bool kin = (b.Flags & BodyFlags.Kinematic) != 0 || (b.Mode & Modes.Frozen) != 0;
                bool wakes = sleep && SleepSpeed(motions[i]) >= wakeSpeed;
                if (kin && (b.Flags & BodyFlags.ReportTriggers) == 0)
                {
                    if (wakes && (b.Mode & (Modes.Frozen | Modes.NoCollide)) == 0) WakeTouched(i, sw, grow);
                    continue;
                }
                if ((b.Mode & Modes.NoCollide) != 0) continue;
                PairsFor(i, kin, wakes, sw, grow);
            }
            if (sleep) WakeJointPartners();
            if (dyn.AnyWake)
            {
                WakeMarked();
                for (int k = 0; k < dyn.Woken.Length; k++) Sweep(dyn.Woken.Ptr[k], dt, half, sw, ref grow);
                for (int k = 0; k < dyn.Woken.Length; k++)
                {
                    int i = dyn.Woken.Ptr[k];
                    if ((bodies[i].Mode & Modes.NoCollide) != 0) continue;
                    PairsFor(i, false, false, sw, grow);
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

        void PairsFor(int i, bool kin, bool wakes, Aabb* sw, V3 grow)
        {
            var bodies = Bodies.Ptr;
            var box = sw[i];
            var c = new CandidateCollector { Ids = dyn.Candidates };
            c.Ids.Clear();
            StaticTree.Overlap(box, ref c);
            int staticCount = c.Ids.Length;
            DynamicTree.Overlap(new Aabb(box.min - grow, box.max + grow), ref c);
            dyn.Candidates = c.Ids;
            for (int k = 0; k < dyn.Candidates.Length; k++)
            {
                int j = dyn.Candidates.Ptr[k];
                if (j == i) continue;
                if (k >= staticCount)
                {
                    if (!sw[j].Overlaps(box)) continue;
                    ref var bj = ref bodies[j];
                    bool asleep = (bj.Flags & BodyFlags.Sleeping) != 0;
                    bool jMoves = (bj.Flags & BodyFlags.Kinematic) == 0 && (bj.Mode & Modes.Frozen) == 0 && !asleep;
                    if (jMoves && (kin || j < i)) continue;
                    if (!jMoves && kin && j < i && (bj.Flags & BodyFlags.ReportTriggers) != 0) continue;
                    if (asleep && wakes && Collides(i, j, !kin)) MarkWake(j);
                }
                if (!Collides(i, j, !kin)) continue;
                int lo = i < j ? i : j, hi = i < j ? j : i;
                dyn.PairKeys.Add(((ulong)(uint)lo << 32) | (uint)hi);
            }
        }

        void WakeTouched(int i, Aabb* sw, V3 grow)
        {
            var bodies = Bodies.Ptr;
            var box = sw[i];
            var c = new CandidateCollector { Ids = dyn.Candidates };
            c.Ids.Clear();
            DynamicTree.Overlap(box, ref c);
            dyn.Candidates = c.Ids;
            for (int k = 0; k < dyn.Candidates.Length; k++)
            {
                int j = dyn.Candidates.Ptr[k];
                if (j == i || (bodies[j].Flags & BodyFlags.Sleeping) == 0 || !sw[j].Overlaps(box)) continue;
                if (Collides(i, j, false)) MarkWake(j);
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

        bool Collides(int i, int j, bool iMoves)
        {
            ref var a = ref Bodies.Ptr[i];
            ref var b = ref Bodies.Ptr[j];
            if (!b.IsAlive) return false;
            if (((a.Mode | b.Mode) & Modes.NoCollide) != 0) return false;
            if (!Filter.IsEnabled(a.Filter, b.Filter)) return false;
            var ra = Materials.Ptr[a.Material].Response;
            var rb = Materials.Ptr[b.Material].Response;
            if (ra == CollisionResponse.None || rb == CollisionResponse.None) return false;
            bool trigger = ra == CollisionResponse.RaiseTriggerEvents || rb == CollisionResponse.RaiseTriggerEvents;
            bool jMoves = b.IsDynamic && (b.Flags & BodyFlags.Kinematic) == 0 && (b.Mode & Modes.Frozen) == 0;
            if (!iMoves && !jMoves) return trigger && ((a.Flags | b.Flags) & BodyFlags.ReportTriggers) != 0;
            if (trigger) return ((a.Flags | b.Flags) & BodyFlags.ReportTriggers) != 0;
            return true;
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
            dyn.Manifolds.Clear();
            dyn.PairInfos.Clear();
            var bodies = Bodies.Ptr;
            var sb = dyn.States.Ptr;
            var map = dyn.SolverMap.Ptr;
            var motions = Motions.Ptr;
            float touch = Solver.TouchDistanceOr;
            for (int p = 0; p < dyn.PairKeys.Length; p++)
            {
                ulong key = dyn.PairKeys.Ptr[p];
                int a = (int)(key >> 32), b = (int)(uint)key;
                ref var ba = ref bodies[a];
                ref var bb = ref bodies[b];
                var ra = Materials.Ptr[ba.Material].Response;
                var rb = Materials.Ptr[bb.Material].Response;
                bool trigger = ra == CollisionResponse.RaiseTriggerEvents || rb == CollisionResponse.RaiseTriggerEvents;
                ref var sa = ref sb[map[a]];
                ref var sbb = ref sb[map[b]];
                float ea = ba.IsDynamic ? M.Length(sa.W) * motions[a].AngularExpansion : 0f;
                float eb = bb.IsDynamic ? M.Length(sbb.W) * motions[b].AngularExpansion : 0f;
                float margin = trigger ? 0f : CollisionTolerance + dt * (M.Length(sa.V - sbb.V) + ea + eb);
                int first = dyn.Manifolds.Length;
                Contacts.Collide(Shapes, ba.Shape, ba.Pose, bb.Shape, bb.Pose, margin, ref dyn.Manifolds, ref dyn.ManifoldScratch);
                var info = new PairInfo
                {
                    A = a,
                    B = b,
                    FirstConstraint = first,
                    ConstraintCount = dyn.Manifolds.Length - first,
                    Trigger = (byte)(trigger ? 1 : 0),
                    Report = (byte)(((ba.Flags | bb.Flags) & (trigger ? BodyFlags.ReportTriggers : BodyFlags.ReportContacts)) != 0 ? 1 : 0)
                };
                float deepest = float.MaxValue;
                for (int k = first; k < dyn.Manifolds.Length; k++)
                {
                    ref var m = ref dyn.Manifolds.Ptr[k];
                    m.BodyA = a;
                    m.BodyB = b;
                    for (int q = 0; q < m.Count; q++)
                    {
                        var cp = Contacts.Get(m, q);
                        if (cp.Distance < deepest)
                        {
                            deepest = cp.Distance;
                            info.Point = cp.Position;
                            info.Normal = m.Normal;
                            info.KeyA = (ushort)m.KeyA;
                        }
                    }
                }
                if (trigger)
                {
                    info.Touching = (byte)(deepest <= 0f ? 1 : 0);
                    dyn.Manifolds.Length = first;
                    info.ConstraintCount = 0;
                }
                else if (deepest <= touch) info.Touching = 1;
                if (info.ConstraintCount > 0 || info.Report != 0) dyn.PairInfos.Add(info);
            }
        }
    }
}
