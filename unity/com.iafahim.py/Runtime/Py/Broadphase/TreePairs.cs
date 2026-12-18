using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    public struct PairTask
    {
        public int A;
        public int B;
    }

    [StructLayout(LayoutKind.Sequential)]
    public unsafe struct LeafBlock
    {
        public fixed float MinX[4];
        public fixed float MinY[4];
        public fixed float MinZ[4];
        public fixed float MaxX[4];
        public fixed float MaxY[4];
        public fixed float MaxZ[4];
        public Aabb Leaf;
        public fixed int Id[4];
        public fixed byte Role[4];
        public int Count;
        public int Live;
    }

    public unsafe struct TreePairJob
    {
        public Body* Bodies;
        public Motion* Motions;
        public Material* Materials;
        public byte* WakeMarks;
        public WideNode* Nodes;
        public WideNode* Swept;
        public int* Items;
        public Aabb* SweptBounds;
        public byte* Roles;
        public int* LeafBase;
        public LeafBlock* Leaves;
        public WideNode* StaticNodes;
        public int* StaticItems;
        public PairTask* Tasks;
        public int* Next;
        public V3 Grow;
        public int NodeCount;
        public int StaticCount;
        public int TaskCount;
        public int Count;
    }

    public static unsafe class TreePairs
    {
        public const byte Active = 1;
        public const byte Kin = 2;
        public const byte Wakes = 4;
        public const byte Moves = 8;
        public const byte Asleep = 16;
        public const byte Triggers = 32;
        public const byte KinWake = 64;
        public const byte Plain = 128;
        const int Live = 16;

        public static byte Role(in Body b, in Motion m, Material* materials, bool sleep, float wakeSpeed)
        {
            if ((b.Flags & BodyFlags.Alive) == 0) return 0;
            bool plain = materials != null && b.Filter.BelongsTo == 0xffffffffu && b.Filter.CollidesWith == 0xffffffffu && b.Filter.GroupIndex == 0 && (b.Mode & Modes.NoCollide) == 0 && materials[b.Material].Response == CollisionResponse.Collide;
            if ((b.Flags & BodyFlags.Dynamic) == 0) return plain ? Plain : (byte)0;
            bool asleep = (b.Flags & BodyFlags.Sleeping) != 0;
            bool kin = (b.Flags & BodyFlags.Kinematic) != 0 || (b.Mode & Modes.Frozen) != 0;
            bool triggers = (b.Flags & BodyFlags.ReportTriggers) != 0;
            int r = plain ? Plain : 0;
            if (kin) r |= Kin;
            if (asleep) r |= Asleep;
            else if (!kin) r |= Moves;
            if (triggers) r |= Triggers;
            if (!asleep)
            {
                bool wakes = sleep && StepKernels.SleepSpeed(m) >= wakeSpeed;
                if (wakes) r |= Wakes;
                if (kin && !triggers)
                {
                    if (wakes && (b.Mode & (Modes.Frozen | Modes.NoCollide)) == 0) r |= KinWake;
                }
                else if ((b.Mode & Modes.NoCollide) == 0) r |= Active;
            }
            return (byte)r;
        }

        public static int Leaves(WideNode* nodes, int count, int* leafBase)
        {
            int at = 0;
            for (int i = 0; i < count; i++)
            {
                leafBase[i] = at;
                var n = nodes + i;
                for (int k = 0; k < 4; k++)
                    if (n->Count[k] > 0) at++;
            }
            return at;
        }

        [SkipLocalsInit]
        public static void Gather(in TreePairJob job, int start, int end)
        {
            var nodes = job.Nodes;
            var swept = job.Swept;
            var items = job.Items;
            var sw = job.SweptBounds;
            var roles = job.Roles;
            for (int i = start; i < end; i++)
            {
                var n = nodes + i;
                var s = swept + i;
                int leaf = job.LeafBase[i];
                for (int k = 0; k < 4; k++)
                {
                    int c = n->Count[k];
                    if (c <= 0)
                    {
                        s->Count[k] = c;
                        s->Child[k] = n->Child[k];
                        continue;
                    }
                    var lb = job.Leaves + leaf;
                    int f = n->Child[k];
                    int live = 0;
                    var lo = new V3(float.MaxValue);
                    var hi = new V3(-float.MaxValue);
                    for (int q = 0; q < 4; q++)
                    {
                        if (q < c)
                        {
                            int id = items[f + q];
                            ref var b = ref sw[id];
                            byte r = roles[id];
                            lb->MinX[q] = b.min.x;
                            lb->MinY[q] = b.min.y;
                            lb->MinZ[q] = b.min.z;
                            lb->MaxX[q] = b.max.x;
                            lb->MaxY[q] = b.max.y;
                            lb->MaxZ[q] = b.max.z;
                            lb->Id[q] = id;
                            lb->Role[q] = r;
                            if ((r & Active) != 0) live |= 1 << q;
                            lo = M.Min(lo, b.min);
                            hi = M.Max(hi, b.max);
                        }
                        else
                        {
                            lb->MinX[q] = lb->MinY[q] = lb->MinZ[q] = 0f;
                            lb->MaxX[q] = lb->MaxY[q] = lb->MaxZ[q] = 0f;
                            lb->Id[q] = -1;
                            lb->Role[q] = 0;
                        }
                    }
                    lb->Count = c;
                    lb->Live = live;
                    lb->Leaf = new Aabb(new V3(n->MinX[k], n->MinY[k], n->MinZ[k]), new V3(n->MaxX[k], n->MaxY[k], n->MaxZ[k]));
                    s->MinX[k] = lo.x;
                    s->MinY[k] = lo.y;
                    s->MinZ[k] = lo.z;
                    s->MaxX[k] = hi.x;
                    s->MaxY[k] = hi.y;
                    s->MaxZ[k] = hi.z;
                    s->Child[k] = leaf;
                    s->Count[k] = c | (live != 0 ? Live : 0);
                    leaf++;
                }
            }
        }

        public static void Refit(WideNode* swept, int count)
        {
            for (int i = count - 1; i >= 0; i--)
            {
                var s = swept + i;
                for (int k = 0; k < 4; k++)
                {
                    if (s->Count[k] != 0) continue;
                    var ch = swept + s->Child[k];
                    float x0 = ch->MinX[0], y0 = ch->MinY[0], z0 = ch->MinZ[0];
                    float x1 = ch->MaxX[0], y1 = ch->MaxY[0], z1 = ch->MaxZ[0];
                    int live = ch->Count[0] & Live;
                    for (int q = 1; q < 4; q++)
                    {
                        int cc = ch->Count[q];
                        if (cc < 0) continue;
                        x0 = M.Min(x0, ch->MinX[q]);
                        y0 = M.Min(y0, ch->MinY[q]);
                        z0 = M.Min(z0, ch->MinZ[q]);
                        x1 = M.Max(x1, ch->MaxX[q]);
                        y1 = M.Max(y1, ch->MaxY[q]);
                        z1 = M.Max(z1, ch->MaxZ[q]);
                        live |= cc & Live;
                    }
                    s->MinX[k] = x0;
                    s->MinY[k] = y0;
                    s->MinZ[k] = z0;
                    s->MaxX[k] = x1;
                    s->MaxY[k] = y1;
                    s->MaxZ[k] = z1;
                    s->Count[k] = live;
                }
            }
        }

        public static int Plan(in TreePairJob job, PairTask* tasks, PairTask* scratch, int capacity, int target)
        {
            int n = 0;
            if (job.NodeCount == 0) return 0;
            var s = job.Swept;
            for (int k = 0; k < 4; k++)
            {
                int c = s->Count[k];
                if (c < 0 || (c & Live) == 0) continue;
                tasks[n++] = new PairTask { A = k, B = -1 };
            }
            for (int k = 0; k < 4; k++)
            {
                int ck = s->Count[k];
                if (ck < 0) continue;
                for (int l = k + 1; l < 4; l++)
                {
                    int cl = s->Count[l];
                    if (cl < 0 || ((ck | cl) & Live) == 0 || !SlotsOverlap(s, k, s, l)) continue;
                    tasks[n++] = new PairTask { A = k, B = l };
                }
            }
            if (job.StaticCount > 0)
            {
                var t = job.StaticNodes;
                for (int k = 0; k < 4; k++)
                {
                    if (s->Count[k] < 0 || (s->Count[k] & Live) == 0) continue;
                    for (int l = 0; l < 4; l++)
                    {
                        if (t->Count[l] < 0 || !SlotsOverlap(s, k, t, l)) continue;
                        tasks[n++] = new PairTask { A = ~k, B = l };
                    }
                }
            }
            while (n < target)
            {
                int m = 0;
                bool grew = false;
                for (int i = 0; i < n; i++)
                {
                    if (m + 10 > capacity) return n;
                    if (!Expand(job, tasks[i], scratch, ref m)) scratch[m++] = tasks[i];
                    else grew = true;
                }
                for (int i = 0; i < m; i++) tasks[i] = scratch[i];
                n = m;
                if (!grew) break;
            }
            return n;
        }

        [SkipLocalsInit]
        public static bool Run(in TreePairJob job, ref Buf<ulong> keys, ref Buf<PairTask> stack)
        {
            bool wake = false;
            stack.Reserve(64);
            while (true)
            {
                int t = Interlocked.Increment(ref *job.Next) - 1;
                if (t >= job.TaskCount) break;
                int sp = 0;
                stack.Ptr[sp++] = job.Tasks[t];
                while (sp > 0)
                {
                    var task = stack.Ptr[--sp];
                    if (sp + 10 > stack.Capacity) stack.Reserve(sp + 10);
                    int top = sp;
                    if (Expand(job, task, stack.Ptr, ref top))
                    {
                        sp = top;
                        continue;
                    }
                    if (task.B < 0) wake |= LeafSelf(job, task.A, ref keys);
                    else if (task.A < 0) LeafStatic(job, ~task.A, task.B, ref keys);
                    else wake |= LeafPair(job, task.A, task.B, ref keys);
                }
            }
            return wake;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool SlotsOverlap(WideNode* a, int k, WideNode* b, int l) =>
            a->MinX[k] <= b->MaxX[l] && a->MaxX[k] >= b->MinX[l] &&
            a->MinY[k] <= b->MaxY[l] && a->MaxY[k] >= b->MinY[l] &&
            a->MinZ[k] <= b->MaxZ[l] && a->MaxZ[k] >= b->MinZ[l];

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Aabb Box(WideNode* n, int k) => new Aabb(new V3(n->MinX[k], n->MinY[k], n->MinZ[k]), new V3(n->MaxX[k], n->MaxY[k], n->MaxZ[k]));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Aabb Box(LeafBlock* n, int k) => new Aabb(new V3(n->MinX[k], n->MinY[k], n->MinZ[k]), new V3(n->MaxX[k], n->MaxY[k], n->MaxZ[k]));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Area(WideNode* n, int k)
        {
            float x = n->MaxX[k] - n->MinX[k], y = n->MaxY[k] - n->MinY[k], z = n->MaxZ[k] - n->MinZ[k];
            return x * y + y * z + z * x;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int LiveMask(WideNode* n)
        {
            int m = 0;
            for (int k = 0; k < 4; k++)
                if (n->Count[k] >= 0 && (n->Count[k] & Live) != 0) m |= 1 << k;
            return m;
        }

        static bool Expand(in TreePairJob job, PairTask task, PairTask* dst, ref int top)
        {
            var sw = job.Swept;
            if (task.B < 0)
            {
                int a = task.A;
                var na = sw + (a >> 2);
                int ka = a & 3;
                if ((na->Count[ka] & 7) != 0) return false;
                int c = na->Child[ka];
                var ch = sw + c;
                for (int k = 0; k < 4; k++)
                {
                    int ck = ch->Count[k];
                    if (ck < 0) continue;
                    if ((ck & Live) != 0) dst[top++] = new PairTask { A = c * 4 + k, B = -1 };
                    for (int l = k + 1; l < 4; l++)
                    {
                        int cl = ch->Count[l];
                        if (cl < 0 || ((ck | cl) & Live) == 0 || !SlotsOverlap(ch, k, ch, l)) continue;
                        dst[top++] = new PairTask { A = c * 4 + k, B = c * 4 + l };
                    }
                }
                return true;
            }
            if (task.A < 0)
            {
                int d = ~task.A, t = task.B;
                var nd = sw + (d >> 2);
                int kd = d & 3;
                var nt = job.StaticNodes + (t >> 2);
                int kt = t & 3;
                bool leafD = (nd->Count[kd] & 7) != 0, leafT = nt->Count[kt] > 0;
                if (leafD && leafT) return false;
                if (leafD || (!leafT && Area(nt, kt) > Area(nd, kd)))
                {
                    int c = nt->Child[kt];
                    int mask = Wide.OverlapMask(job.StaticNodes + c, Box(nd, kd));
                    for (int k = 0; k < 4; k++)
                        if ((mask & (1 << k)) != 0) dst[top++] = new PairTask { A = ~d, B = c * 4 + k };
                }
                else
                {
                    int c = nd->Child[kd];
                    int mask = Wide.OverlapMask(sw + c, Box(nt, kt)) & LiveMask(sw + c);
                    for (int k = 0; k < 4; k++)
                        if ((mask & (1 << k)) != 0) dst[top++] = new PairTask { A = ~(c * 4 + k), B = t };
                }
                return true;
            }
            {
                int a = task.A, b = task.B;
                var na = sw + (a >> 2);
                int ka = a & 3;
                var nb = sw + (b >> 2);
                int kb = b & 3;
                bool leafA = (na->Count[ka] & 7) != 0, leafB = (nb->Count[kb] & 7) != 0;
                if (leafA && leafB) return false;
                if (leafA || (!leafB && Area(nb, kb) > Area(na, ka)))
                {
                    int ta = a;
                    a = b;
                    b = ta;
                    var tn = na;
                    na = nb;
                    nb = tn;
                    int tk = ka;
                    ka = kb;
                    kb = tk;
                }
                int c = na->Child[ka];
                int mask = Wide.OverlapMask(sw + c, Box(nb, kb));
                if ((nb->Count[kb] & Live) == 0) mask &= LiveMask(sw + c);
                for (int k = 0; k < 4; k++)
                    if ((mask & (1 << k)) != 0) dst[top++] = new PairTask { A = c * 4 + k, B = b };
                return true;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Overlap(in Aabb a, in Aabb b) =>
            a.min.x <= b.max.x && a.max.x >= b.min.x &&
            a.min.y <= b.max.y && a.max.y >= b.min.y &&
            a.min.z <= b.max.z && a.max.z >= b.min.z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int OverlapMask(LeafBlock* n, float x0, float y0, float z0, float x1, float y1, float z1)
        {
#if NET
            if (Sse.IsSupported)
            {
                var ok = Sse.And(Sse.CompareLessThanOrEqual(Sse.LoadVector128(n->MinX), Vector128.Create(x1)), Sse.CompareGreaterThanOrEqual(Sse.LoadVector128(n->MaxX), Vector128.Create(x0)));
                ok = Sse.And(ok, Sse.And(Sse.CompareLessThanOrEqual(Sse.LoadVector128(n->MinY), Vector128.Create(y1)), Sse.CompareGreaterThanOrEqual(Sse.LoadVector128(n->MaxY), Vector128.Create(y0))));
                ok = Sse.And(ok, Sse.And(Sse.CompareLessThanOrEqual(Sse.LoadVector128(n->MinZ), Vector128.Create(z1)), Sse.CompareGreaterThanOrEqual(Sse.LoadVector128(n->MaxZ), Vector128.Create(z0))));
                return Sse.MoveMask(ok) & ((1 << n->Count) - 1);
            }
#endif
            int mask = 0;
            for (int k = 0; k < 4; k++)
                if (n->MinX[k] <= x1 && n->MaxX[k] >= x0 && n->MinY[k] <= y1 && n->MaxY[k] >= y0 && n->MinZ[k] <= z1 && n->MaxZ[k] >= z0) mask |= 1 << k;
            return mask & ((1 << n->Count) - 1);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Owns(int i, int ri, int j, int rj)
        {
            if ((ri & Active) == 0) return false;
            bool kin = (ri & Kin) != 0;
            if ((rj & Moves) != 0) return !kin && i < j;
            return !kin || j > i || (rj & Triggers) == 0;
        }

        static bool LeafSelf(in TreePairJob job, int slot, ref Buf<ulong> keys)
        {
            var lb = job.Leaves + job.Swept[slot >> 2].Child[slot & 3];
            bool wake = false;
            int c = lb->Count;
            for (int p = 0; p < c - 1; p++)
            {
                int rp = lb->Role[p];
                int mask = OverlapMask(lb, lb->MinX[p], lb->MinY[p], lb->MinZ[p], lb->MaxX[p], lb->MaxY[p], lb->MaxZ[p]) & (-2 << p);
                if ((rp & Active) == 0) mask &= lb->Live;
                while (mask != 0)
                {
                    int q = Bit(mask);
                    mask &= mask - 1;
                    int rq = lb->Role[q], ip = lb->Id[p], iq = lb->Id[q];
                    if (Owns(ip, rp, iq, rq)) wake |= Emit(job, ip, rp, lb, p, iq, rq, lb, ref keys);
                    if (Owns(iq, rq, ip, rp)) wake |= Emit(job, iq, rq, lb, q, ip, rp, lb, ref keys);
                }
            }
            return wake;
        }

        static bool LeafPair(in TreePairJob job, int a, int b, ref Buf<ulong> keys)
        {
            var la = job.Leaves + job.Swept[a >> 2].Child[a & 3];
            var lb = job.Leaves + job.Swept[b >> 2].Child[b & 3];
            bool wake = false;
            int ca = la->Count;
            int liveB = lb->Live;
            for (int p = 0; p < ca; p++)
            {
                int rp = la->Role[p];
                if ((rp & Active) == 0 && liveB == 0) continue;
                int mask = OverlapMask(lb, la->MinX[p], la->MinY[p], la->MinZ[p], la->MaxX[p], la->MaxY[p], la->MaxZ[p]);
                if ((rp & Active) == 0) mask &= liveB;
                while (mask != 0)
                {
                    int q = Bit(mask);
                    mask &= mask - 1;
                    int rq = lb->Role[q], ip = la->Id[p], iq = lb->Id[q];
                    if (Owns(ip, rp, iq, rq)) wake |= Emit(job, ip, rp, la, p, iq, rq, lb, ref keys);
                    if (Owns(iq, rq, ip, rp)) wake |= Emit(job, iq, rq, lb, q, ip, rp, la, ref keys);
                }
            }
            return wake;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Bit(int mask)
        {
#if NET
            return System.Numerics.BitOperations.TrailingZeroCount(mask);
#else
            int q = 0;
            while ((mask & (1 << q)) == 0) q++;
            return q;
#endif
        }

        static bool Emit(in TreePairJob job, int i, int ri, LeafBlock* li, int p, int j, int rj, LeafBlock* lj, ref Buf<ulong> keys)
        {
            var g = job.Grow;
            ref var l = ref lj->Leaf;
            if (!(l.min.x <= li->MaxX[p] + g.x && l.max.x >= li->MinX[p] - g.x &&
                  l.min.y <= li->MaxY[p] + g.y && l.max.y >= li->MinY[p] - g.y &&
                  l.min.z <= li->MaxZ[p] + g.z && l.max.z >= li->MinZ[p] - g.z)) return false;
            bool kin = (ri & Kin) != 0;
            if ((ri & rj & Plain) != 0 ? kin && (rj & Kin) != 0 : !StepKernels.Collides(job.Bodies, job.Materials, i, j, !kin)) return false;
            bool wake = false;
            if ((rj & Asleep) != 0 && (ri & Wakes) != 0)
            {
                int island = job.Motions[j].SleepIsland;
                if ((uint)island >= (uint)job.Count) island = j;
                job.WakeMarks[island] = 1;
                wake = true;
            }
            int lo = i < j ? i : j, hi = i < j ? j : i;
            keys.Add(((ulong)(uint)lo << 32) | (uint)hi);
            return wake;
        }

        static void LeafStatic(in TreePairJob job, int d, int t, ref Buf<ulong> keys)
        {
            var ld = job.Leaves + job.Swept[d >> 2].Child[d & 3];
            var nt = job.StaticNodes + (t >> 2);
            int kt = t & 3;
            int mask = OverlapMask(ld, nt->MinX[kt], nt->MinY[kt], nt->MinZ[kt], nt->MaxX[kt], nt->MaxY[kt], nt->MaxZ[kt]) & ld->Live;
            int sf = nt->Child[kt], se = sf + nt->Count[kt];
            while (mask != 0)
            {
                int p = Bit(mask);
                mask &= mask - 1;
                int i = ld->Id[p];
                int ri = ld->Role[p];
                bool iMoves = (ri & Kin) == 0;
                for (int q = sf; q < se; q++)
                {
                    int j = job.StaticItems[q];
                    if ((ri & job.Roles[j] & Plain) != 0 ? !iMoves : !StepKernels.Collides(job.Bodies, job.Materials, i, j, iMoves)) continue;
                    keys.Add(((ulong)(uint)(i < j ? i : j) << 32) | (uint)(i < j ? j : i));
                }
            }
        }
    }
}
