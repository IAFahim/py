using System;
using System.Runtime.CompilerServices;
using System.Threading;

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
        public CachedManifold* Cache;
        public CachedGap* Gaps;
        public int CacheCount;
        public int GapCount;
        public float PersistDistanceSq;
        public float PersistSinSq;
        public int PersistFrames;
        public bool Persist;
    }

    public unsafe struct PrepareJob
    {
        public PairInfo* Infos;
        public Manifold* Manifolds;
        public int* Slots;
        public ContactBlock* Blocks;
        public ContactImpulses* Impulses;
        public float* RelVel;
        public SolverBody* SolverBodies;
        public BodyState* States;
        public int* Map;
        public Body* Bodies;
        public Material* Materials;
        public WarmContact* Warm;
        public int WarmCount;
        internal int MaterialPairCount;
        internal Shape* SurfaceShapes;
        internal Tri* Triangles;
        internal MaterialPair* MaterialPairs;
    }

    public unsafe struct SweepJob
    {
        public Body* Bodies;
        public Motion* Motions;
        public Aabb* Bounds;
        public Aabb* Swept;
        public V3 Gravity;
        public V3 Grow;
        public float Dt;
        public float Half;
        public byte* Roles;
        public Material* Materials;
        public float WakeSpeed;
        public bool Sleep;
    }

    public unsafe struct GatherJob
    {
        public Body* Bodies;
        public Motion* Motions;
        public SolverBody* SolverBodies;
        public BodyState* States;
        public int* Map;
    }

    public unsafe struct WarmJob
    {
        public PairInfo* Infos;
        public Manifold* Manifolds;
        public int* Slots;
        public ContactBlock* Blocks;
        public WarmContact* Next;
        public WarmContact* Old;
        public WarmContact* Kept;
        public WarmContact* Merged;
        public Body* Bodies;
        public int BodyCount;
        public int NextCount;
        public int KeptCount;
    }

    public unsafe struct SleepJob
    {
        public SolverBody* SolverBodies;
        public Motion* Motions;
        public Body* Bodies;
        public PairInfo* Infos;
        public int* Map;
        public int* Parent;
        public int* IslandTicks;
        public float Speed;
        public int Ticks;
    }

    public static unsafe class StepKernels
    {
        struct Candidates : IBodyCollector
        {
            public Buf<int>* Ids;

            public bool Add(int body)
            {
                Ids->Add(body);
                return true;
            }
        }

        public static void SleepTicks(in SleepJob job, int start, int end)
        {
            var sb = job.SolverBodies;
            for (int i = start; i < end; i++)
            {
                job.Parent[i] = i;
                job.IslandTicks[i] = int.MaxValue;
                if (i == 0) continue;
                ref var m = ref job.Motions[sb[i].Body];
                if (sb[i].InvMass > 0f)
                {
                    if (SleepSpeed(m) < job.Speed) m.SleepTicks = m.SleepTicks < job.Ticks ? m.SleepTicks + 1 : job.Ticks;
                    else m.SleepTicks = 0;
                }
                else m.SleepTicks = 0;
            }
        }

        public static int Root(int* parent, int i)
        {
            while (true)
            {
                int p = Volatile.Read(ref parent[i]);
                if (p == i) return i;
                int g = Volatile.Read(ref parent[p]);
                if (g != p) Volatile.Write(ref parent[i], g);
                i = g;
            }
        }

        public static void Link(int* parent, int a, int b)
        {
            while (true)
            {
                a = Root(parent, a);
                b = Root(parent, b);
                if (a == b) return;
                if (a < b) (a, b) = (b, a);
                if (Interlocked.CompareExchange(ref parent[a], b, a) == a) return;
            }
        }

        public static void SleepUnion(in SleepJob job, int start, int end)
        {
            var sb = job.SolverBodies;
            var map = job.Map;
            for (int p = start; p < end; p++)
            {
                ref var info = ref job.Infos[p];
                if (info.ConstraintCount == 0 || info.Touching == 0) continue;
                int a = map[info.A], b = map[info.B];
                if (sb[a].InvMass > 0f && sb[b].InvMass > 0f) Link(job.Parent, a, b);
            }
        }

        public static void SleepMin(in SleepJob job, int start, int end)
        {
            var sb = job.SolverBodies;
            for (int i = start < 1 ? 1 : start; i < end; i++)
            {
                int r = Root(job.Parent, i);
                int t = sb[i].InvMass > 0f ? job.Motions[sb[i].Body].SleepTicks : 0;
                int cur = Volatile.Read(ref job.IslandTicks[r]);
                while (t < cur)
                {
                    int seen = Interlocked.CompareExchange(ref job.IslandTicks[r], t, cur);
                    if (seen == cur) break;
                    cur = seen;
                }
            }
        }

        public static void SleepBlock(in SleepJob job, int start, int end)
        {
            var sb = job.SolverBodies;
            var map = job.Map;
            for (int p = start; p < end; p++)
            {
                ref var info = ref job.Infos[p];
                if (info.ConstraintCount == 0) continue;
                int a = map[info.A], b = map[info.B];
                bool ma = sb[a].InvMass > 0f, mb = sb[b].InvMass > 0f;
                if (ma && !mb && a > 0 && b > 0) Volatile.Write(ref job.IslandTicks[Root(job.Parent, a)], 0);
                if (mb && !ma && a > 0 && b > 0) Volatile.Write(ref job.IslandTicks[Root(job.Parent, b)], 0);
            }
        }

        public static void SleepApply(in SleepJob job, int start, int end)
        {
            var sb = job.SolverBodies;
            for (int i = start < 1 ? 1 : start; i < end; i++)
            {
                if (sb[i].InvMass <= 0f) continue;
                int r = Root(job.Parent, i);
                if (job.IslandTicks[r] < job.Ticks) continue;
                int body = sb[i].Body;
                ref var m = ref job.Motions[body];
                job.Bodies[body].Flags |= BodyFlags.Sleeping;
                m.SleepIsland = sb[r].Body;
                m.Linear = default;
                m.Angular = default;
            }
        }

        public static bool DampMovedBounds(Body* bodies, Motion* motions, Shape* shapes, Aabb* bounds, float dt, int start, int end)
        {
            bool moved = false;
            for (int i = start; i < end; i++)
            {
                ref var b = ref bodies[i];
                if ((b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Sleeping)) != (BodyFlags.Alive | BodyFlags.Dynamic)) continue;
                if ((b.Flags & BodyFlags.Kinematic) == 0 && (b.Mode & Modes.Frozen) == 0)
                {
                    ref var m = ref motions[i];
                    m.Linear *= M.Clamp(1f - m.LinearDamping * dt, 0f, 1f);
                    m.Angular *= M.Clamp(1f - m.AngularDamping * dt, 0f, 1f);
                    if (m.MaxLinearSpeed > 0f) m.Linear = M.ClampLength(m.Linear, m.MaxLinearSpeed);
                }
                var bb = Aabb.Transform(b.Pose, shapes[b.Shape].LocalBounds);
                if (!moved)
                {
                    var o = (uint*)(bounds + i);
                    var n = (uint*)&bb;
                    moved = (o[0] ^ n[0] | o[1] ^ n[1] | o[2] ^ n[2] | o[3] ^ n[3] | o[4] ^ n[4] | o[5] ^ n[5]) != 0;
                }
                bounds[i] = bb;
            }
            return moved;
        }

        public static int Sweep(in SweepJob job, int start, int end, ref V3 grow)
        {
            var bodies = job.Bodies;
            int sleeping = 0;
            var roles = job.Roles;
            for (int i = start; i < end; i++)
            {
                ref var b = ref bodies[i];
                if (roles != null) roles[i] = TreePairs.Role(b, job.Motions[i], job.Materials, job.Sleep, job.WakeSpeed);
                if (!b.IsAlive) continue;
                if (!b.IsDynamic || (b.Flags & BodyFlags.Sleeping) != 0)
                {
                    if (b.IsDynamic) sleeping++;
                    job.Swept[i] = job.Bounds[i];
                    continue;
                }
                SweepBody(job, i, ref grow);
            }
            return sleeping;
        }

        public static void SweepBody(in SweepJob job, int i, ref V3 grow)
        {
            ref var b = ref job.Bodies[i];
            ref var m = ref job.Motions[i];
            float dt = job.Dt;
            var bb = job.Bounds[i];
            var lin = (b.Mode & Modes.Frozen) != 0 || (b.Flags & BodyFlags.Kinematic) != 0 ? m.Linear * dt : (m.Linear + ((b.Mode & Modes.NoGravity) == 0 ? job.Gravity * (m.GravityFactor * dt) : default)) * dt;
            float ang = (b.Mode & Modes.Frozen) != 0 ? 0f : M.Length(m.Angular) * dt * m.AngularExpansion;
            var e = new Aabb(M.Min(bb.min, bb.min + lin), M.Max(bb.max, bb.max + lin)).Expanded(ang + job.Half);
            job.Swept[i] = e;
            grow = M.Max(grow, M.Max(bb.min - e.min, e.max - bb.max));
        }

        internal static int LowerBound(ulong* keys, int count, ulong key)
        {
            int lo = 0, hi = count;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (keys[mid] < key) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }

        [SkipLocalsInit]
        internal static void MergeKeys(WorkerScratch* lists, int count, ulong lo, ulong hi, bool last, ulong* dst)
        {
            int* at = stackalloc int[count];
            int* end = stackalloc int[count];
            for (int k = 0; k < count; k++)
            {
                at[k] = LowerBound(lists[k].Keys.Ptr, lists[k].Keys.Length, lo);
                end[k] = last ? lists[k].Keys.Length : LowerBound(lists[k].Keys.Ptr, lists[k].Keys.Length, hi);
            }
            while (true)
            {
                int best = -1;
                ulong v = 0;
                for (int k = 0; k < count; k++)
                {
                    if (at[k] >= end[k]) continue;
                    ulong x = lists[k].Keys.Ptr[at[k]];
                    if (best < 0 || x < v)
                    {
                        best = k;
                        v = x;
                    }
                }
                if (best < 0) return;
                *dst++ = v;
                at[best]++;
            }
        }

        internal static int MergeUnique(ulong* a, int na, ulong* b, int nb, ulong* dst)
        {
            int i = 0, j = 0, n = 0;
            while (i < na || j < nb)
            {
                ulong v = j >= nb || (i < na && a[i] <= b[j]) ? a[i++] : b[j++];
                if (n == 0 || dst[n - 1] != v) dst[n++] = v;
            }
            return n;
        }

        [SkipLocalsInit]
        internal static void SortKeys(ref Buf<ulong> keys, ref Buf<ulong> scratch)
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
            scratch.Reserve(n);
            scratch.Length = n;
            var src = keys.Ptr;
            var dst = scratch.Ptr;
            ulong all = 0;
            for (int i = 0; i < n; i++) all |= src[i];
            ulong top = (all >> 32) | (all & 0xffffffffu);
            int b = 0;
            while (b < 32 && (top >> b) != 0) b++;
            ulong low = (1ul << b) - 1ul;
            ulong cAll = 0, cAny = ~0ul;
            for (int i = 0; i < n; i++)
            {
                ulong v = src[i];
                ulong c = ((v >> 32) << b) | (v & low);
                src[i] = c;
                cAll |= c;
                cAny &= c;
            }
            ulong varying = cAll ^ cAny;
            int* shifts = stackalloc int[6];
            int passes = 0;
            for (int shift = 0; shift < 64 && (varying >> shift) != 0; shift += 11)
            {
                while (((varying >> shift) & 1ul) == 0) shift++;
                shifts[passes++] = shift;
            }
            int* count = stackalloc int[2048 * passes];
            new Span<int>(count, 2048 * passes).Clear();
            for (int i = 0; i < n; i++)
            {
                ulong v = src[i];
                for (int p = 0; p < passes; p++) count[(p << 11) + (int)((v >> shifts[p]) & 2047ul)]++;
            }
            bool swapped = false;
            for (int p = 0; p < passes; p++)
            {
                int shift = shifts[p];
                int* c0 = count + (p << 11);
                int sum = 0;
                for (int d = 0; d < 2048; d++)
                {
                    int c = c0[d];
                    c0[d] = sum;
                    sum += c;
                }
                for (int i = 0; i < n; i++)
                {
                    ulong v = src[i];
                    dst[c0[(int)((v >> shift) & 2047ul)]++] = v;
                }
                var t = src;
                src = dst;
                dst = t;
                swapped = !swapped;
            }
            for (int i = 0; i < n; i++)
            {
                ulong c = src[i];
                src[i] = ((c >> b) << 32) | (c & low);
            }
            if (swapped) (keys, scratch) = (scratch, keys);
        }

        public static int GatherCount(in GatherJob job, int start, int end)
        {
            var bodies = job.Bodies;
            int c = 0;
            for (int i = start; i < end; i++)
                if ((bodies[i].Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Sleeping)) == (BodyFlags.Alive | BodyFlags.Dynamic)) c++;
            return c;
        }

        public static void GatherFill(in GatherJob job, int start, int end, int at)
        {
            var bodies = job.Bodies;
            var motions = job.Motions;
            var map = job.Map;
            for (int i = start; i < end; i++)
            {
                ref var b = ref bodies[i];
                map[i] = 0;
                if ((b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Sleeping)) != (BodyFlags.Alive | BodyFlags.Dynamic)) continue;
                ref var m = ref motions[i];
                bool kin = (b.Flags & BodyFlags.Kinematic) != 0;
                bool frozen = (b.Mode & Modes.Frozen) != 0;
                var inertia = b.Pose.rot * m.CenterOfMass.rot;
                ref var sb = ref job.SolverBodies[at];
                sb = default;
                sb.Com = b.Pose.Apply(m.CenterOfMass.pos);
                sb.Rot = b.Pose.rot;
                sb.Rot0 = b.Pose.rot;
                sb.InertiaRot = m.CenterOfMass.rot;
                sb.Body = i;
                sb.Moves = (byte)(frozen || (kin && (b.Flags & BodyFlags.Character) != 0) ? 0 : 1);
                ref var state = ref job.States[at];
                state = default;
                if (!frozen)
                {
                    state.V = m.Linear;
                    state.W = inertia * m.Angular;
                }
                if (!kin && !frozen)
                {
                    if ((b.Mode & Modes.NoGravity) == 0) sb.Gravity = m.GravityFactor;
                    sb.InvMass = m.InvMass;
                    sb.InvLocal = m.InvInertia;
                    sb.InvI = Mat.WorldInverseInertia(inertia, m.InvInertia);
                }
                state.InvMass = sb.InvMass;
                map[i] = at;
                at++;
            }
        }

        public static void CopyNarrow(Manifold* manifolds, int manifoldCount, PairInfo* infos, int infoCount, Manifold* manifoldsOut, PairInfo* infosOut, int offset)
        {
            Buffer.MemoryCopy(manifolds, manifoldsOut, (long)manifoldCount * sizeof(Manifold), (long)manifoldCount * sizeof(Manifold));
            for (int i = 0; i < infoCount; i++)
            {
                var info = infos[i];
                info.FirstConstraint += offset;
                infosOut[i] = info;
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
            candidates.Clear();
            int staticCount;
            fixed (Buf<int>* ids = &candidates)
            {
                var c = new Candidates { Ids = ids };
                job.StaticTree.Overlap(box, ref c);
                staticCount = ids->Length;
                job.DynamicTree.Overlap(new Aabb(box.min - job.Grow, box.max + job.Grow), ref c);
            }
            bool wake = false;
            for (int k = 0; k < candidates.Length; k++)
            {
                int j = candidates.Ptr[k];
                if (j == i) continue;
                if (k >= staticCount)
                {
                    ref var bj = ref bodies[j];
                    bool asleep = (bj.Flags & BodyFlags.Sleeping) != 0;
                    bool jMoves = (bj.Flags & BodyFlags.Kinematic) == 0 && (bj.Mode & Modes.Frozen) == 0 && !asleep;
                    if (jMoves && (kin || j < i)) continue;
                    if (!jMoves && kin && j < i && (bj.Flags & BodyFlags.ReportTriggers) != 0) continue;
                    if (!sw[j].Overlaps(box)) continue;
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

        public static bool WakeKinematic(in PairJob job, byte* roles, int start, int end, ref Buf<int> candidates)
        {
            bool wake = false;
            for (int i = start; i < end; i++)
                if ((roles[i] & TreePairs.KinWake) != 0) wake |= WakeTouched(job, i, ref candidates);
            return wake;
        }

        static bool WakeTouched(in PairJob job, int i, ref Buf<int> candidates)
        {
            var bodies = job.Bodies;
            var sw = job.Swept;
            var box = sw[i];
            candidates.Clear();
            fixed (Buf<int>* ids = &candidates)
            {
                var c = new Candidates { Ids = ids };
                job.DynamicTree.Overlap(box, ref c);
            }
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

        [SkipLocalsInit]
        public static void NarrowCached(in NarrowJob job, int start, int end, ref Buf<Manifold> manifolds, ref Buf<PairInfo> infos, ref Buf<V3> scratch, ref Buf<CachedManifold> cache, ref Buf<CachedGap> gaps)
        {
            var bodies = job.Bodies;
            var materials = job.Materials;
            var shapes = job.Shapes.Shapes.Ptr;
            var old = job.Cache;
            var oldGaps = job.Gaps;
            int oldCount = job.CacheCount, gapCount = job.GapCount;
            int c = 0, g = 0;
            if (start < end)
            {
                c = CacheLowerBound(old, oldCount, job.Keys[start]);
                g = GapLowerBound(oldGaps, gapCount, job.Keys[start]);
            }
            for (int p = start; p < end; p++)
            {
                ulong key = job.Keys[p];
                int a = (int)(key >> 32), b = (int)(uint)key;
                ref var ba = ref bodies[a];
                ref var bb = ref bodies[b];
                var ra = materials[ba.Material].Response;
                var rb = materials[bb.Material].Response;
                bool trigger = ra == CollisionResponse.RaiseTriggerEvents || rb == CollisionResponse.RaiseTriggerEvents;
                int first = manifolds.Length;
                ref var shA = ref shapes[ba.Shape];
                ref var shB = ref shapes[bb.Shape];
                if (trigger || !shA.IsConvex || !shB.IsConvex)
                {
                    float margin = trigger ? 0f : Margin(job, a, b, ba.IsDynamic, bb.IsDynamic);
                    Contacts.Collide(job.Shapes, ba.Shape, ba.Pose, bb.Shape, bb.Pose, margin, ref manifolds, ref scratch);
                }
                else
                {
                    while (c < oldCount && CacheKey(old[c]) < key) c++;
                    if (!(c < oldCount && CacheKey(old[c]) == key && Contacts.Refresh(old + c, ba.Shape, ba.Pose, bb.Shape, bb.Pose, job.PersistDistanceSq, job.PersistSinSq, job.PersistFrames, ref manifolds, ref cache)))
                    {
                        float margin = Margin(job, a, b, ba.IsDynamic, bb.IsDynamic);
                        while (g < gapCount && GapKey(oldGaps[g]) < key) g++;
                        if (!(g < gapCount && GapKey(oldGaps[g]) == key && Contacts.KeepGap(oldGaps + g, ba.Shape, ba.Pose, bb.Shape, bb.Pose, margin, job.PersistFrames, ref gaps)))
                            Contacts.Persist(job.Shapes, a, b, ba.Shape, ba.Pose, bb.Shape, bb.Pose, margin, ref manifolds, ref cache, ref gaps);
                    }
                }
                Record(job, a, b, trigger, ((ba.Flags | bb.Flags) & (trigger ? BodyFlags.ReportTriggers : BodyFlags.ReportContacts)) != 0, first, ref manifolds, ref infos);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Margin(in NarrowJob job, int a, int b, bool da, bool db)
        {
            ref var sa = ref job.States[job.Map[a]];
            ref var sb = ref job.States[job.Map[b]];
            float ea = da ? M.Length(sa.W) * job.Motions[a].AngularExpansion : 0f;
            float eb = db ? M.Length(sb.W) * job.Motions[b].AngularExpansion : 0f;
            return job.Tolerance + job.Dt * (M.Length(sa.V - sb.V) + ea + eb);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong GapKey(in CachedGap e) => ((ulong)(uint)e.BodyA << 32) | (uint)e.BodyB;

        static int GapLowerBound(CachedGap* gaps, int count, ulong key)
        {
            int lo = 0, hi = count;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (GapKey(gaps[mid]) < key) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong CacheKey(in CachedManifold e) => ((ulong)(uint)e.BodyA << 32) | (uint)e.BodyB;

        static int CacheLowerBound(CachedManifold* cache, int count, ulong key)
        {
            int lo = 0, hi = count;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (CacheKey(cache[mid]) < key) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Record(in NarrowJob job, int a, int b, bool trigger, bool report, int first, ref Buf<Manifold> manifolds, ref Buf<PairInfo> infos)
        {
            if (infos.Length == infos.Capacity) infos.Reserve(infos.Length + 1);
            var info = infos.Ptr + infos.Length;
            info->A = a;
            info->B = b;
            info->FirstConstraint = first;
            info->ConstraintCount = manifolds.Length - first;
            info->Trigger = (byte)(trigger ? 1 : 0);
            info->Report = (byte)(report ? 1 : 0);
            info->Touching = 0;
            info->KeyA = 0;
            info->Point = default;
            info->Normal = default;
            info->Impulse = 0f;
            float deepest = float.MaxValue;
            for (int k = first; k < manifolds.Length; k++)
            {
                var m = manifolds.Ptr + k;
                m->BodyA = a;
                m->BodyB = b;
                var pts = &m->P0;
                for (int q = 0; q < m->Count; q++)
                {
                    if (pts[q].Distance < deepest)
                    {
                        deepest = pts[q].Distance;
                        info->Point = pts[q].Position;
                        info->Normal = m->Normal;
                        info->KeyA = (ushort)m->KeyA;
                    }
                }
            }
            if (trigger)
            {
                info->Touching = (byte)(deepest <= 0f ? 1 : 0);
                manifolds.Length = first;
                info->ConstraintCount = 0;
            }
            else if (deepest <= job.Touch) info->Touching = 1;
            if (info->ConstraintCount > 0 || report) infos.Length++;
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

        public static int Prepare(in PrepareJob job, int start, int end, out bool bouncy, out bool reports) =>
            job.SurfaceShapes == null && job.MaterialPairCount == 0
                ? Prepare<BodyMaterials>(job, start, end, out bouncy, out reports)
                : Prepare<SurfaceMaterials>(job, start, end, out bouncy, out reports);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void CombineMaterials(Material* materials, ushort a, ushort b, out float friction, out float restitution)
        {
            ref var ma = ref materials[a];
            ref var mb = ref materials[b];
            friction = Material.Combine(ma.Friction, mb.Friction, ma.FrictionCombine, mb.FrictionCombine);
            restitution = Material.Combine(ma.Restitution, mb.Restitution, ma.RestitutionCombine, mb.RestitutionCombine);
        }

        interface IContactMaterials
        {
            bool UsesSurfaces { get; }
        }

        struct BodyMaterials : IContactMaterials
        {
            public readonly bool UsesSurfaces => false;
        }

        struct SurfaceMaterials : IContactMaterials
        {
            public readonly bool UsesSurfaces => true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Tri* MeshTriangles(in PrepareJob job, int shape)
        {
            ref var s = ref job.SurfaceShapes[shape];
            return s.Type == ShapeType.Mesh ? job.Triangles + s.Data2 : null;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ushort ContactMaterial(Tri* triangles, int key, ushort fallback)
        {
            ushort material = triangles == null ? (ushort)0 : triangles[key].Material;
            return material == 0 ? fallback : material;
        }

        [SkipLocalsInit]
        static int Prepare<T>(in PrepareJob job, int start, int end, out bool bouncy, out bool reports) where T : struct, IContactMaterials
        {
            bouncy = false;
            reports = false;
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
                if (info.Report != 0 && info.Trigger == 0) reports = true;
                int a = info.A, b = info.B;
                if (cursor < 0) cursor = WarmStart(job, a, b);
                while (cursor < warmCount && (warm[cursor].BodyA < a || (warm[cursor].BodyA == a && warm[cursor].BodyB < b))) cursor++;
                int warmEnd = cursor;
                while (warmEnd < warmCount && warm[warmEnd].BodyA == a && warm[warmEnd].BodyB == b) warmEnd++;
                ushort materialA = bodies[a].Material, materialB = bodies[b].Material;
                CombineMaterials(job.Materials, materialA, materialB, out float bodyFriction, out float bodyRestitution);
                Tri* trianglesA = null, trianglesB = null;
                if (default(T).UsesSurfaces)
                {
                    if (job.SurfaceShapes != null)
                    {
                        trianglesA = MeshTriangles(job, bodies[a].Shape);
                        trianglesB = MeshTriangles(job, bodies[b].Shape);
                    }
                    if (job.MaterialPairCount != 0)
                        MaterialPair.Apply(job.MaterialPairs, job.MaterialPairCount, materialA, materialB, ref bodyFriction, ref bodyRestitution);
                }
                int ia = map[a], ib = map[b];
                ref var A = ref sb[ia];
                ref var B = ref sb[ib];
                ref var SA = ref st[ia];
                ref var SB = ref st[ib];
                for (int k = 0; k < info.ConstraintCount; k++)
                {
                    int mi = info.FirstConstraint + k;
                    ref var m = ref job.Manifolds[mi];
                    float friction = bodyFriction, restitution = bodyRestitution;
                    if (default(T).UsesSurfaces && (trianglesA != null || trianglesB != null))
                    {
                        ushort surfaceA = ContactMaterial(trianglesA, m.KeyA, materialA);
                        ushort surfaceB = ContactMaterial(trianglesB, m.KeyB, materialB);
                        if (surfaceA != materialA || surfaceB != materialB)
                        {
                            CombineMaterials(job.Materials, surfaceA, surfaceB, out friction, out restitution);
                            if (job.MaterialPairCount != 0)
                                MaterialPair.Apply(job.MaterialPairs, job.MaterialPairCount, surfaceA, surfaceB, ref friction, ref restitution);
                        }
                    }
                    int slot = job.Slots[mi];
                    var c = job.Blocks + (slot >> ContactBlock.Shift);
                    int l = slot & ContactBlock.Mask;
                    var rv = job.RelVel + (slot >> ContactBlock.Shift) * ContactBlock.Cold;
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
                    StoreSym(c->IA, l, A.InvI);
                    StoreSym(c->IB, l, B.InvI);
                    c->Friction[l] = friction;
                    c->Count[l] = m.Count;
                    rv[ContactBlock.Slots + l] = restitution;
                    if (restitution > 0f) bouncy = true;
                    if (restitution > 0f || (info.Report != 0 && info.Trigger == 0))
                    {
                        var t = job.Impulses + (slot >> ContactBlock.Shift);
                        for (int q = 0; q < ContactBlock.Points; q++) t->MaxN[q * ContactBlock.Lanes + l] = t->TotalN[q * ContactBlock.Lanes + l] = 0f;
                    }
                    points += m.Count;
                    for (int q = 0; q < ContactBlock.Points; q++)
                    {
                        int s = q * ContactBlock.Lanes + l;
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
                        c->P[ContactBlock.At(s) + ContactBlock.RAx] = rA.x;
                        c->P[ContactBlock.At(s) + ContactBlock.RAy] = rA.y;
                        c->P[ContactBlock.At(s) + ContactBlock.RAz] = rA.z;
                        c->P[ContactBlock.At(s) + ContactBlock.RBx] = rB.x;
                        c->P[ContactBlock.At(s) + ContactBlock.RBy] = rB.y;
                        c->P[ContactBlock.At(s) + ContactBlock.RBz] = rB.z;
                        c->P[ContactBlock.At(s) + ContactBlock.Sep] = cp.Distance;
                        var angA = M.Cross(rA, n);
                        var angB = M.Cross(rB, n);
                        c->P[ContactBlock.At(s) + ContactBlock.NMass] = InvK(A, B, angA, angB);
                        c->P[ContactBlock.At(s) + ContactBlock.T1Mass] = InvK(A, B, M.Cross(rA, t1), M.Cross(rB, t1));
                        c->P[ContactBlock.At(s) + ContactBlock.T2Mass] = InvK(A, B, M.Cross(rA, t2), M.Cross(rB, t2));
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
                        c->P[ContactBlock.At(s) + ContactBlock.Nimp] = ni;
                        c->P[ContactBlock.At(s) + ContactBlock.T1imp] = f1;
                        c->P[ContactBlock.At(s) + ContactBlock.T2imp] = f2;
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
            i[8 + l] = m.c1.x;
            i[16 + l] = m.c2.x;
            i[24 + l] = m.c1.y;
            i[32 + l] = m.c2.y;
            i[40 + l] = m.c2.z;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float InvK(in SolverBody A, in SolverBody B, V3 angA, V3 angB)
        {
            float k = A.InvMass + B.InvMass + M.Dot(angA, A.InvI * angA) + M.Dot(angB, B.InvI * angB);
            return k > 0f ? 1f / k : 0f;
        }

        [SkipLocalsInit]
        public static void StoreWarm(in WarmJob job, int start, int end, WarmContact* dst)
        {
            var blocks = job.Blocks;
            var slots = job.Slots;
            for (int p = start; p < end; p++)
            {
                ref var info = ref job.Infos[p];
                for (int k = 0; k < info.ConstraintCount; k++)
                {
                    int i = info.FirstConstraint + k;
                    ref var m = ref job.Manifolds[i];
                    int slot = slots[i];
                    var c = blocks + (slot >> ContactBlock.Shift);
                    int l = slot & ContactBlock.Mask;
                    var n = new V3(c->Nx[l], c->Ny[l], c->Nz[l]);
                    var t1 = new V3(c->T1x[l], c->T1y[l], c->T1z[l]);
                    var t2 = M.Cross(n, t1);
                    for (int q = 0; q < m.Count; q++)
                    {
                        int s = q * ContactBlock.Lanes + l;
                        *dst++ = new WarmContact
                        {
                            BodyA = m.BodyA,
                            BodyB = m.BodyB,
                            KeyA = m.KeyA,
                            KeyB = m.KeyB,
                            Feature = Contacts.Get(m, q).Feature,
                            Normal = c->P[ContactBlock.At(s) + ContactBlock.Nimp],
                            Friction = t1 * c->P[ContactBlock.At(s) + ContactBlock.T1imp] + t2 * c->P[ContactBlock.At(s) + ContactBlock.T2imp]
                        };
                    }
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool PairBefore(in WarmContact x, int a, int b) => x.BodyA < a || (x.BodyA == a && x.BodyB < b);

        static int LowerBound(WarmContact* w, int count, int a, int b)
        {
            int lo = 0, hi = count;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (PairBefore(w[mid], a, b)) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }

        public static void KeepSleepingWarm(in WarmJob job, int start, int end, ref Buf<WarmContact> kept)
        {
            var old = job.Old;
            var bodies = job.Bodies;
            int n = job.BodyCount;
            int lastA = -1, lastB = -1;
            bool lastIn = false;
            for (int o = start; o < end; o++)
            {
                ref var e = ref old[o];
                if ((uint)e.BodyA >= (uint)n || (uint)e.BodyB >= (uint)n) continue;
                if (((bodies[e.BodyA].Flags | bodies[e.BodyB].Flags) & BodyFlags.Sleeping) == 0) continue;
                if (e.BodyA != lastA || e.BodyB != lastB)
                {
                    lastA = e.BodyA;
                    lastB = e.BodyB;
                    int at = LowerBound(job.Next, job.NextCount, lastA, lastB);
                    lastIn = at < job.NextCount && job.Next[at].BodyA == lastA && job.Next[at].BodyB == lastB;
                }
                if (!lastIn) kept.Add(e);
            }
        }

        public static void MergeWarm(in WarmJob job, int start, int end, bool first, bool last)
        {
            var cur = job.Next;
            var kept = job.Kept;
            int k0 = first ? 0 : start < job.NextCount ? LowerBound(kept, job.KeptCount, cur[start].BodyA, cur[start].BodyB) : job.KeptCount;
            int k1 = last ? job.KeptCount : end < job.NextCount ? LowerBound(kept, job.KeptCount, cur[end].BodyA, cur[end].BodyB) : job.KeptCount;
            var dst = job.Merged + start + k0;
            int c = start, k = k0;
            while (c < end || k < k1)
            {
                if (k >= k1 || (c < end && PairBefore(cur[c], kept[k].BodyA, kept[k].BodyB))) *dst++ = cur[c++];
                else *dst++ = kept[k++];
            }
        }

        public static void Gravity(SolverBody* sb, BodyState* st, V3 gravity, float h, int start, int end)
        {
            for (int i = start; i < end; i++)
            {
                float g = sb[i].Gravity;
                if (g != 0f) st[i].V += gravity * (g * h);
            }
        }

        public static void Integrate(SolverBody* sb, BodyState* st, float h, int start, int end, bool inertia)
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
                    if (inertia && b.InvMass > 0f) b.InvI = Mat.WorldInverseInertia(b.Rot * b.InertiaRot, b.InvLocal);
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
