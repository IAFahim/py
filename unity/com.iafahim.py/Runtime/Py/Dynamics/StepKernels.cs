using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe struct PairJob
    {
        public Body* Bodies;
        public Motion* Motions;
        public Material* Materials;
        public Aabb* Swept;
        public byte* WakeMarks;
        public Bvh StaticTree;
        public Bvh DynamicTree;
        public V3 Grow;
        public float WakeSpeed;
        public int Count;
        public bool Sleep;
    }

    public unsafe struct NarrowJob
    {
        public ulong* Keys;
        public Body* Bodies;
        public Motion* Motions;
        public Material* Materials;
        public BodyState* States;
        public int* Map;
        public ShapeStore Shapes;
        public float Dt;
        public float Tolerance;
        public float Touch;
    }

    public unsafe struct PrepareJob
    {
        public PairInfo* Infos;
        public Manifold* Manifolds;
        public int* Slots;
        public ContactBlock* Blocks;
        public float* RelVel;
        public SolverBody* SolverBodies;
        public BodyState* States;
        public int* Map;
        public Body* Bodies;
        public Material* Materials;
        public WarmContact* Warm;
        public int WarmCount;
    }

    public static unsafe class StepKernels
    {
        struct Candidates : IBodyCollector
        {
            public Buf<int> Ids;

            public bool Add(int body)
            {
                Ids.Add(body);
                return true;
            }
        }

        public static float SleepSpeed(in Motion m) => M.Length(m.Linear) + m.AngularExpansion * M.Length(m.Angular);

        [SkipLocalsInit]
        public static bool Pairs(in PairJob job, int start, int end, ref Buf<ulong> keys, ref Buf<int> candidates)
        {
            var bodies = job.Bodies;
            bool wake = false;
            for (int i = start; i < end; i++)
            {
                ref var b = ref bodies[i];
                if (!b.IsAlive || !b.IsDynamic || (b.Flags & BodyFlags.Sleeping) != 0) continue;
                bool kin = (b.Flags & BodyFlags.Kinematic) != 0 || (b.Mode & Modes.Frozen) != 0;
                bool wakes = job.Sleep && SleepSpeed(job.Motions[i]) >= job.WakeSpeed;
                if (kin && (b.Flags & BodyFlags.ReportTriggers) == 0)
                {
                    if (wakes && (b.Mode & (Modes.Frozen | Modes.NoCollide)) == 0) wake |= WakeTouched(job, i, ref candidates);
                    continue;
                }
                if ((b.Mode & Modes.NoCollide) != 0) continue;
                wake |= PairsFor(job, i, kin, wakes, ref keys, ref candidates);
            }
            return wake;
        }

        [SkipLocalsInit]
        public static bool PairsFor(in PairJob job, int i, bool kin, bool wakes, ref Buf<ulong> keys, ref Buf<int> candidates)
        {
            var bodies = job.Bodies;
            var sw = job.Swept;
            var box = sw[i];
            var c = new Candidates { Ids = candidates };
            c.Ids.Clear();
            job.StaticTree.Overlap(box, ref c);
            int staticCount = c.Ids.Length;
            job.DynamicTree.Overlap(new Aabb(box.min - job.Grow, box.max + job.Grow), ref c);
            candidates = c.Ids;
            bool wake = false;
            for (int k = 0; k < candidates.Length; k++)
            {
                int j = candidates.Ptr[k];
                if (j == i) continue;
                if (k >= staticCount)
                {
                    if (!sw[j].Overlaps(box)) continue;
                    ref var bj = ref bodies[j];
                    bool asleep = (bj.Flags & BodyFlags.Sleeping) != 0;
                    bool jMoves = (bj.Flags & BodyFlags.Kinematic) == 0 && (bj.Mode & Modes.Frozen) == 0 && !asleep;
                    if (jMoves && (kin || j < i)) continue;
                    if (!jMoves && kin && j < i && (bj.Flags & BodyFlags.ReportTriggers) != 0) continue;
                    if (asleep && wakes && Collides(bodies, job.Materials, i, j, !kin))
                    {
                        MarkWake(job, j);
                        wake = true;
                    }
                }
                if (!Collides(bodies, job.Materials, i, j, !kin)) continue;
                int lo = i < j ? i : j, hi = i < j ? j : i;
                keys.Add(((ulong)(uint)lo << 32) | (uint)hi);
            }
            return wake;
        }

        static bool WakeTouched(in PairJob job, int i, ref Buf<int> candidates)
        {
            var bodies = job.Bodies;
            var sw = job.Swept;
            var box = sw[i];
            var c = new Candidates { Ids = candidates };
            c.Ids.Clear();
            job.DynamicTree.Overlap(box, ref c);
            candidates = c.Ids;
            bool wake = false;
            for (int k = 0; k < candidates.Length; k++)
            {
                int j = candidates.Ptr[k];
                if (j == i || (bodies[j].Flags & BodyFlags.Sleeping) == 0 || !sw[j].Overlaps(box)) continue;
                if (!Collides(bodies, job.Materials, i, j, false)) continue;
                MarkWake(job, j);
                wake = true;
            }
            return wake;
        }

        static void MarkWake(in PairJob job, int body)
        {
            int island = job.Motions[body].SleepIsland;
            if ((uint)island >= (uint)job.Count) island = body;
            job.WakeMarks[island] = 1;
        }

        public static bool Collides(Body* bodies, Material* materials, int i, int j, bool iMoves)
        {
            ref var a = ref bodies[i];
            ref var b = ref bodies[j];
            if (!b.IsAlive) return false;
            if (((a.Mode | b.Mode) & Modes.NoCollide) != 0) return false;
            if (!Filter.IsEnabled(a.Filter, b.Filter)) return false;
            var ra = materials[a.Material].Response;
            var rb = materials[b.Material].Response;
            if (ra == CollisionResponse.None || rb == CollisionResponse.None) return false;
            bool trigger = ra == CollisionResponse.RaiseTriggerEvents || rb == CollisionResponse.RaiseTriggerEvents;
            bool jMoves = b.IsDynamic && (b.Flags & BodyFlags.Kinematic) == 0 && (b.Mode & Modes.Frozen) == 0;
            if (!iMoves && !jMoves) return trigger && ((a.Flags | b.Flags) & BodyFlags.ReportTriggers) != 0;
            if (trigger) return ((a.Flags | b.Flags) & BodyFlags.ReportTriggers) != 0;
            return true;
        }

        [SkipLocalsInit]
        public static void Narrow(in NarrowJob job, int start, int end, ref Buf<Manifold> manifolds, ref Buf<PairInfo> infos, ref Buf<V3> scratch)
        {
            var bodies = job.Bodies;
            var sb = job.States;
            var map = job.Map;
            var motions = job.Motions;
            var materials = job.Materials;
            for (int p = start; p < end; p++)
            {
                ulong key = job.Keys[p];
                int a = (int)(key >> 32), b = (int)(uint)key;
                ref var ba = ref bodies[a];
                ref var bb = ref bodies[b];
                var ra = materials[ba.Material].Response;
                var rb = materials[bb.Material].Response;
                bool trigger = ra == CollisionResponse.RaiseTriggerEvents || rb == CollisionResponse.RaiseTriggerEvents;
                ref var sa = ref sb[map[a]];
                ref var sbb = ref sb[map[b]];
                float ea = ba.IsDynamic ? M.Length(sa.W) * motions[a].AngularExpansion : 0f;
                float eb = bb.IsDynamic ? M.Length(sbb.W) * motions[b].AngularExpansion : 0f;
                float margin = trigger ? 0f : job.Tolerance + job.Dt * (M.Length(sa.V - sbb.V) + ea + eb);
                int first = manifolds.Length;
                Contacts.Collide(job.Shapes, ba.Shape, ba.Pose, bb.Shape, bb.Pose, margin, ref manifolds, ref scratch);
                var info = new PairInfo
                {
                    A = a,
                    B = b,
                    FirstConstraint = first,
                    ConstraintCount = manifolds.Length - first,
                    Trigger = (byte)(trigger ? 1 : 0),
                    Report = (byte)(((ba.Flags | bb.Flags) & (trigger ? BodyFlags.ReportTriggers : BodyFlags.ReportContacts)) != 0 ? 1 : 0)
                };
                float deepest = float.MaxValue;
                for (int k = first; k < manifolds.Length; k++)
                {
                    ref var m = ref manifolds.Ptr[k];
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
                    manifolds.Length = first;
                    info.ConstraintCount = 0;
                }
                else if (deepest <= job.Touch) info.Touching = 1;
                if (info.ConstraintCount > 0 || info.Report != 0) infos.Add(info);
            }
        }

        static int WarmStart(in PrepareJob job, int a, int b)
        {
            int lo = 0, hi = job.WarmCount;
            var warm = job.Warm;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (warm[mid].BodyA < a || (warm[mid].BodyA == a && warm[mid].BodyB < b)) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }

        [SkipLocalsInit]
        public static int Prepare(in PrepareJob job, int start, int end)
        {
            var sb = job.SolverBodies;
            var st = job.States;
            var map = job.Map;
            var bodies = job.Bodies;
            var warm = job.Warm;
            int warmCount = job.WarmCount;
            int cursor = -1;
            int points = 0;
            for (int p = start; p < end; p++)
            {
                ref var info = ref job.Infos[p];
                if (info.ConstraintCount == 0) continue;
                int a = info.A, b = info.B;
                if (cursor < 0) cursor = WarmStart(job, a, b);
                while (cursor < warmCount && (warm[cursor].BodyA < a || (warm[cursor].BodyA == a && warm[cursor].BodyB < b))) cursor++;
                int warmEnd = cursor;
                while (warmEnd < warmCount && warm[warmEnd].BodyA == a && warm[warmEnd].BodyB == b) warmEnd++;
                ref var ma = ref job.Materials[bodies[a].Material];
                ref var mb = ref job.Materials[bodies[b].Material];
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
                    ref var m = ref job.Manifolds[mi];
                    int slot = job.Slots[mi];
                    var c = job.Blocks + (slot >> 2);
                    int l = slot & 3;
                    var rv = job.RelVel + (slot >> 2) * 16;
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
            return points;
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

        public static void Gravity(SolverBody* sb, BodyState* st, V3 gravity, float h, int start, int end)
        {
            for (int i = start; i < end; i++)
            {
                float g = sb[i].Gravity;
                if (g != 0f) st[i].V += gravity * (g * h);
            }
        }

        public static void Integrate(SolverBody* sb, BodyState* st, float h, int start, int end)
        {
            for (int i = start; i < end; i++)
            {
                ref var b = ref sb[i];
                if (b.Moves == 0) continue;
                ref var s = ref st[i];
                var dp = s.V * h;
                var dth = s.W * h;
                b.Com += dp;
                s.Dp += dp;
                s.Th += dth;
                if (M.LengthSq(s.W) > 0f)
                {
                    b.Rot = M.Integrate(b.Rot, s.W, h);
                    if (b.InvMass > 0f) b.InvI = Mat.WorldInverseInertia(b.Rot * b.InertiaRot, b.InvLocal);
                }
            }
        }

        public static void WriteBack(Body* bodies, Motion* motions, SolverBody* sb, BodyState* st, int start, int end)
        {
            for (int i = start; i < end; i++)
            {
                ref var s = ref sb[i];
                if (s.Moves == 0) continue;
                ref var b = ref bodies[s.Body];
                ref var m = ref motions[s.Body];
                b.Pose.rot = s.Rot;
                b.Pose.pos = s.Com - s.Rot * m.CenterOfMass.pos;
                if ((b.Flags & BodyFlags.Kinematic) != 0) continue;
                m.Linear = st[i].V;
                var inertia = s.Rot * m.CenterOfMass.rot;
                m.Angular = M.Conjugate(inertia) * st[i].W;
            }
        }
    }
}
