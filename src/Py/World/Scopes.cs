using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Py
{
    public enum ScopeOp : byte
    {
        Set,
        Or,
        AndNot,
        Add,
        Min,
        Max,
        AddFloat,
        MulFloat,
        MinFloat,
        MaxFloat
    }

    public static class ScopeSlots
    {
        public const ushort BelongsTo = 0;
        public const ushort CollidesWith = 1;
        public const ushort GroupIndex = 2;
        public const ushort Mode = 3;
        public const ushort Material = 4;
        public const ushort GravityFactor = 5;
        public const ushort LinearDamping = 6;
        public const ushort AngularDamping = 7;
        public const ushort MaxLinearSpeed = 8;
        public const ushort InvMass = 9;
        public const ushort MaxAngularSpeed = 10;
        public const ushort BodyEnd = 32;
        public const ushort CharacterMass = 32;
        public const ushort CharacterSnapDistance = 33;
        public const ushort CharacterMaxSlopeDot = 34;
        public const ushort CharacterEnd = 64;
        public const ushort User = 64;
    }

    [Serializable]
    [StructLayout(LayoutKind.Sequential)]
    public struct Scope
    {
        public ulong Key;
        public long Until;
        public int Target;
        public uint Value;
        public ushort Slot;
        public short Order;
        public ScopeOp Op;
        public byte Reserved0;
        public ushort Reserved1;
    }

    [Serializable]
    [StructLayout(LayoutKind.Sequential)]
    public struct ScopeBase
    {
        public int Target;
        public ushort Slot;
        public ushort Reserved;
        public uint Base;
        public uint Written;
    }

    public interface IScopeSink
    {
        uint Read(int target, ushort slot);
        void Write(int target, ushort slot, uint value);
    }

    public unsafe struct Scopes : IDisposable
    {
        public const long Forever = long.MaxValue;
        const long Ended = long.MinValue;

        public Buf<Scope> Active;
        public Buf<Scope> Pending;
        public Buf<ScopeBase> Bases;
        public Buf<ulong> Touched;
        public long Next;
        Buf<Scope> merge;
        Buf<Scope> sorted;
        Buf<int> order;
        Buf<ScopeBase> basesNext;
        int hint;

        public static Scopes Create(int capacity = 16)
        {
            var s = default(Scopes);
            s.Active = Buf<Scope>.Exact(capacity);
            s.Pending = Buf<Scope>.Exact(capacity);
            s.Bases = Buf<ScopeBase>.Exact(capacity);
            s.Touched = Buf<ulong>.Exact(capacity);
            s.merge = Buf<Scope>.Exact(capacity);
            s.sorted = Buf<Scope>.Exact(capacity);
            s.order = Buf<int>.Exact(capacity);
            s.basesNext = Buf<ScopeBase>.Exact(capacity);
            s.Next = Forever;
            return s;
        }

        public readonly int Count => Active.Length + Pending.Length;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static uint FloatBits(float value) => *(uint*)&value;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float BitsFloat(uint bits) => *(float*)&bits;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong Pair(int target, ushort slot) => (ulong)(uint)target << 16 | slot;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Compare(in Scope a, in Scope b)
        {
            if (a.Target != b.Target) return a.Target < b.Target ? -1 : 1;
            if (a.Slot != b.Slot) return a.Slot < b.Slot ? -1 : 1;
            if (a.Order != b.Order) return a.Order < b.Order ? -1 : 1;
            if (a.Key != b.Key) return a.Key < b.Key ? -1 : 1;
            return 0;
        }

        public static int GroupStart(Scope* s, int n, int target, ushort slot)
        {
            int lo = 0, hi = n;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                ref var m = ref s[mid];
                bool less = m.Target < target || (m.Target == target && m.Slot < slot);
                if (less) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }

        public static int GroupEnd(Scope* s, int n, int start, int target, ushort slot)
        {
            int i = start;
            while (i < n && s[i].Target == target && s[i].Slot == slot) i++;
            return i;
        }

        int StartOf(int target, ushort slot)
        {
            int n = Active.Length;
            var a = Active.Ptr;
            int h = hint;
            if (h < n && a[h].Target == target && a[h].Slot == slot && (h == 0 || a[h - 1].Target != target || a[h - 1].Slot != slot)) return h;
            if (h <= n && (h == n || a[h].Target > target || (a[h].Target == target && a[h].Slot > slot)) && h > 0 && (a[h - 1].Target < target || (a[h - 1].Target == target && a[h - 1].Slot < slot))) return h;
            return GroupStart(a, n, target, slot);
        }

        public static uint Fold(Scope* s, int count, uint value)
        {
            for (int i = 0; i < count; i++)
            {
                ref var e = ref s[i];
                uint v = e.Value;
                switch (e.Op)
                {
                    case ScopeOp.Set: value = v; break;
                    case ScopeOp.Or: value |= v; break;
                    case ScopeOp.AndNot: value &= ~v; break;
                    case ScopeOp.Add: value = (uint)((int)value + (int)v); break;
                    case ScopeOp.Min: value = (int)v < (int)value ? v : value; break;
                    case ScopeOp.Max: value = (int)v > (int)value ? v : value; break;
                    case ScopeOp.AddFloat: value = FloatBits(BitsFloat(value) + BitsFloat(v)); break;
                    case ScopeOp.MulFloat: value = FloatBits(BitsFloat(value) * BitsFloat(v)); break;
                    case ScopeOp.MinFloat: value = BitsFloat(v) < BitsFloat(value) ? v : value; break;
                    case ScopeOp.MaxFloat: value = BitsFloat(v) > BitsFloat(value) ? v : value; break;
                }
            }
            return value;
        }

        public void Begin(ulong key, int target, ushort slot, ScopeOp op, uint value, short order = 0, long until = Forever)
        {
            var e = new Scope { Key = key, Until = until, Target = target, Value = value, Slot = slot, Order = order, Op = op };
            int start = StartOf(target, slot);
            int end = GroupEnd(Active.Ptr, Active.Length, start, target, slot);
            hint = end;
            for (int i = start; i < end; i++)
            {
                ref var a = ref Active.Ptr[i];
                if (a.Key != key || a.Until == Ended) continue;
                if (a.Order == order)
                {
                    if (a.Op != op || a.Value != value) Touch(target, slot);
                    a.Op = op;
                    a.Value = value;
                    a.Until = until;
                    if (until < Next) Next = until;
                    return;
                }
                a.Until = Ended;
                Next = Ended;
                break;
            }
            Pending.Add(e);
            Touch(target, slot);
            if (until < Next) Next = until;
        }

        public void BeginFloat(ulong key, int target, ushort slot, ScopeOp op, float value, short order = 0, long until = Forever)
            => Begin(key, target, slot, op, FloatBits(value), order, until);

        public bool End(ulong key, int target, ushort slot)
        {
            bool found = false;
            int start = GroupStart(Active.Ptr, Active.Length, target, slot);
            int end = GroupEnd(Active.Ptr, Active.Length, start, target, slot);
            for (int i = start; i < end; i++)
            {
                ref var a = ref Active.Ptr[i];
                if (a.Key != key || a.Until == Ended) continue;
                a.Until = Ended;
                found = true;
            }
            found |= DropPending(key, target, slot);
            if (found)
            {
                Touch(target, slot);
                Next = Ended;
            }
            return found;
        }

        public int End(ulong key)
        {
            int n = 0;
            for (int i = 0; i < Active.Length; i++)
            {
                ref var a = ref Active.Ptr[i];
                if (a.Key != key || a.Until == Ended) continue;
                a.Until = Ended;
                Touch(a.Target, a.Slot);
                n++;
            }
            for (int i = 0; i < Pending.Length; i++)
            {
                ref var p = ref Pending.Ptr[i];
                if (p.Key != key || p.Until == Ended) continue;
                Touch(p.Target, p.Slot);
                p.Until = Ended;
                n++;
            }
            if (n != 0) Next = Ended;
            return n;
        }

        public int EndTarget(int target)
        {
            int n = 0;
            int start = GroupStart(Active.Ptr, Active.Length, target, 0);
            for (int i = start; i < Active.Length && Active.Ptr[i].Target == target; i++)
            {
                ref var a = ref Active.Ptr[i];
                if (a.Until == Ended) continue;
                a.Until = Ended;
                Touch(target, a.Slot);
                n++;
            }
            for (int i = 0; i < Pending.Length; i++)
            {
                ref var p = ref Pending.Ptr[i];
                if (p.Target != target || p.Until == Ended) continue;
                Touch(target, p.Slot);
                p.Until = Ended;
                n++;
            }
            if (n != 0) Next = Ended;
            return n;
        }

        public void Forget(int target)
        {
            int w = 0;
            for (int i = 0; i < Active.Length; i++)
                if (Active.Ptr[i].Target != target) Active.Ptr[w++] = Active.Ptr[i];
            Active.Length = w;
            w = 0;
            for (int i = 0; i < Pending.Length; i++)
                if (Pending.Ptr[i].Target != target) Pending.Ptr[w++] = Pending.Ptr[i];
            Pending.Length = w;
            w = 0;
            for (int i = 0; i < Bases.Length; i++)
                if (Bases.Ptr[i].Target != target) Bases.Ptr[w++] = Bases.Ptr[i];
            Bases.Length = w;
            w = 0;
            for (int i = 0; i < Touched.Length; i++)
                if ((int)(uint)(Touched.Ptr[i] >> 16) != target) Touched.Ptr[w++] = Touched.Ptr[i];
            Touched.Length = w;
        }

        public void Clear()
        {
            for (int i = 0; i < Active.Length; i++) Touch(Active.Ptr[i].Target, Active.Ptr[i].Slot);
            for (int i = 0; i < Pending.Length; i++) Touch(Pending.Ptr[i].Target, Pending.Ptr[i].Slot);
            Active.Clear();
            Pending.Clear();
            Next = Forever;
        }

        bool DropPending(ulong key, int target, ushort slot)
        {
            bool found = false;
            for (int i = 0; i < Pending.Length; i++)
            {
                ref var p = ref Pending.Ptr[i];
                if (p.Key != key || p.Target != target || p.Slot != slot || p.Until == Ended) continue;
                p.Until = Ended;
                found = true;
            }
            return found;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        void Touch(int target, ushort slot)
        {
            if (slot < ScopeSlots.User) Touched.Add(Pair(target, slot));
        }

        public void Settle(long tick)
        {
            if (tick >= Next)
            {
                int w = 0;
                long next = Forever;
                for (int i = 0; i < Active.Length; i++)
                {
                    ref var a = ref Active.Ptr[i];
                    if (a.Until <= tick)
                    {
                        if (a.Until != Ended) Touch(a.Target, a.Slot);
                        continue;
                    }
                    if (a.Until < next) next = a.Until;
                    if (w != i) Active.Ptr[w] = a;
                    w++;
                }
                Active.Length = w;
                for (int i = 0; i < Pending.Length; i++)
                {
                    long u = Pending.Ptr[i].Until;
                    if (u > tick && u < next) next = u;
                }
                Next = next;
            }
            if (Pending.Length > 0) Merge(tick);
        }

        void Merge(long tick)
        {
            var p = Pending.Ptr;
            int pn = Pending.Length;
            order.Reserve(pn);
            order.Length = pn;
            var ix = order.Ptr;
            for (int i = 0; i < pn; i++) ix[i] = i;
            for (int r = (pn >> 1) - 1; r >= 0; r--) SiftIndex(p, ix, r, pn);
            for (int end = pn - 1; end > 0; end--)
            {
                int x = ix[0];
                ix[0] = ix[end];
                ix[end] = x;
                SiftIndex(p, ix, 0, end);
            }
            sorted.Reserve(pn);
            var q = sorted.Ptr;
            int qn = 0;
            for (int k = 0; k < pn; k++)
            {
                ref var e = ref p[ix[k]];
                if (k + 1 < pn && SameKey(e, p[ix[k + 1]])) continue;
                if (e.Until <= tick) continue;
                q[qn++] = e;
            }
            for (int g = 0; g < qn;)
            {
                int h = g + 1;
                while (h < qn && q[h].Target == q[g].Target && q[h].Slot == q[g].Slot) h++;
                for (int a1 = g + 1; a1 < h; a1++)
                {
                    var x = q[a1];
                    int b1 = a1 - 1;
                    while (b1 >= g && Compare(q[b1], x) > 0)
                    {
                        q[b1 + 1] = q[b1];
                        b1--;
                    }
                    q[b1 + 1] = x;
                }
                g = h;
            }
            int an = Active.Length;
            merge.Reserve(an + qn);
            var a = Active.Ptr;
            var m = merge.Ptr;
            int ia = 0, iq = 0, km = 0;
            while (ia < an && iq < qn) m[km++] = Compare(a[ia], q[iq]) <= 0 ? a[ia++] : q[iq++];
            while (ia < an) m[km++] = a[ia++];
            while (iq < qn) m[km++] = q[iq++];
            merge.Length = km;
            var t = Active;
            Active = merge;
            merge = t;
            merge.Length = 0;
            Pending.Length = 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool SameKey(in Scope a, in Scope b) => a.Target == b.Target && a.Slot == b.Slot && a.Key == b.Key;

        static bool Before(Scope* p, int i, int j)
        {
            ref var a = ref p[i];
            ref var b = ref p[j];
            if (a.Target != b.Target) return a.Target < b.Target;
            if (a.Slot != b.Slot) return a.Slot < b.Slot;
            if (a.Key != b.Key) return a.Key < b.Key;
            return i < j;
        }

        static void SiftIndex(Scope* p, int* ix, int root, int n)
        {
            while (true)
            {
                int child = 2 * root + 1;
                if (child >= n) return;
                if (child + 1 < n && Before(p, ix[child], ix[child + 1])) child++;
                if (!Before(p, ix[root], ix[child])) return;
                int x = ix[root];
                ix[root] = ix[child];
                ix[child] = x;
                root = child;
            }
        }

        public void Resolve<TSink>(ref TSink sink, ushort slotLo, ushort slotHi) where TSink : struct, IScopeSink
        {
            int tn = Touched.Length;
            if (tn == 0) return;
            var t = Touched.Ptr;
            SortUnique(t, ref tn);
            basesNext.Reserve(Bases.Length + tn);
            basesNext.Length = 0;
            var old = Bases.Ptr;
            int on = Bases.Length, ib = 0, w = 0;
            for (int i = 0; i < tn; i++)
            {
                ulong pair = t[i];
                ushort slot = (ushort)pair;
                if (slot < slotLo || slot >= slotHi)
                {
                    t[w++] = pair;
                    continue;
                }
                while (ib < on && Pair(old[ib].Target, old[ib].Slot) < pair) basesNext.Add(old[ib++]);
                bool has = ib < on && Pair(old[ib].Target, old[ib].Slot) == pair;
                var rec = has ? old[ib++] : default;
                if (ResolveOne(ref sink, (int)(uint)(pair >> 16), slot, has, ref rec)) basesNext.Add(rec);
            }
            while (ib < on) basesNext.Add(old[ib++]);
            Touched.Length = w;
            var swap = Bases;
            Bases = basesNext;
            basesNext = swap;
            basesNext.Length = 0;
        }

        bool ResolveOne<TSink>(ref TSink sink, int target, ushort slot, bool has, ref ScopeBase rec) where TSink : struct, IScopeSink
        {
            int start = GroupStart(Active.Ptr, Active.Length, target, slot);
            int end = GroupEnd(Active.Ptr, Active.Length, start, target, slot);
            uint live = sink.Read(target, slot);
            if (end == start)
            {
                if (!has) return false;
                uint restored = rec.Written != live ? live : rec.Base;
                if (restored != live) sink.Write(target, slot, restored);
                return false;
            }
            if (!has) rec = new ScopeBase { Target = target, Slot = slot, Base = live, Written = live };
            if (rec.Written != live) rec.Base = live;
            uint value = Fold(Active.Ptr + start, end - start, rec.Base);
            if (value != live)
            {
                sink.Write(target, slot, value);
                value = sink.Read(target, slot);
            }
            rec.Written = value;
            return true;
        }

        static void SortUnique(ulong* v, ref int n)
        {
            for (int start = (n >> 1) - 1; start >= 0; start--) Sift(v, start, n);
            for (int end = n - 1; end > 0; end--)
            {
                ulong x = v[0];
                v[0] = v[end];
                v[end] = x;
                Sift(v, 0, end);
            }
            int w = 0;
            for (int i = 0; i < n; i++)
                if (w == 0 || v[w - 1] != v[i]) v[w++] = v[i];
            n = w;
        }

        static void Sift(ulong* v, int root, int n)
        {
            while (true)
            {
                int child = 2 * root + 1;
                if (child >= n) return;
                if (child + 1 < n && v[child + 1] > v[child]) child++;
                if (v[root] >= v[child]) return;
                ulong x = v[root];
                v[root] = v[child];
                v[child] = x;
                root = child;
            }
        }

        public readonly uint Value(int target, ushort slot, uint baseValue)
        {
            int start = GroupStart(Active.Ptr, Active.Length, target, slot);
            int end = GroupEnd(Active.Ptr, Active.Length, start, target, slot);
            uint value = baseValue;
            for (int i = start; i < end; i++)
                if (Active.Ptr[i].Until != Ended) value = Fold(Active.Ptr + i, 1, value);
            return value;
        }

        public readonly float Value(int target, ushort slot, float baseValue) => BitsFloat(Value(target, slot, FloatBits(baseValue)));

        public readonly bool Holds(int target, ushort slot)
        {
            int start = GroupStart(Active.Ptr, Active.Length, target, slot);
            int end = GroupEnd(Active.Ptr, Active.Length, start, target, slot);
            for (int i = start; i < end; i++)
                if (Active.Ptr[i].Until != Ended) return true;
            for (int i = 0; i < Pending.Length; i++)
                if (Pending.Ptr[i].Target == target && Pending.Ptr[i].Slot == slot && Pending.Ptr[i].Until != Ended) return true;
            return false;
        }

        public readonly void CopyTo(ref Scopes dst)
        {
            dst.Active.CopyFrom(Active);
            dst.Pending.CopyFrom(Pending);
            dst.Bases.CopyFrom(Bases);
            dst.Touched.CopyFrom(Touched);
            dst.Next = Next;
            dst.hint = 0;
            if (!dst.merge.IsCreated) dst.merge = Buf<Scope>.Exact(Active.Capacity > 0 ? Active.Capacity : 16);
        }

        public readonly ulong Digest()
        {
            ulong h = PyHash.Mix((ulong)Next ^ PyHash.Step);
            h = Words(h, (ulong*)Active.Ptr, (long)Active.Length * sizeof(Scope) / 8, (ulong)Active.Length);
            h = Words(h, (ulong*)Pending.Ptr, (long)Pending.Length * sizeof(Scope) / 8, (ulong)Pending.Length);
            h = Words(h, (ulong*)Bases.Ptr, (long)Bases.Length * sizeof(ScopeBase) / 8, (ulong)Bases.Length);
            return Words(h, Touched.Ptr, Touched.Length, (ulong)Touched.Length);
        }

        static ulong Words(ulong h, ulong* p, long n, ulong count)
        {
            h = PyHash.Mix(h ^ count * PyHash.Step);
            for (long i = 0; i < n; i++) h = PyHash.Mix(h ^ p[i]) * PyHash.Step;
            return h;
        }

        public void Dispose()
        {
            Active.Dispose();
            Pending.Dispose();
            Bases.Dispose();
            Touched.Dispose();
            merge.Dispose();
            sorted.Dispose();
            order.Dispose();
            basesNext.Dispose();
        }
    }
}
