using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public struct NetEntity
    {
        public int Prefab;
        public uint User;
        public int Generation;
    }

    public struct NetSync
    {
        public int Has;
        public int Echo;
        public int Hold;
        public int Depth;
    }

    public static unsafe partial class StatePacket
    {
        public const byte EntityTag = 0xB8;
        public const int MaxSyncDepth = 1 << 16;
        const int MaxHold = 1 << 20;
        const int EntityNeed = 1408;

        public static int MaxEntityBits(in BodyQuant q, int extraCount) => 1 + 2 * 65 + 32 + MaxBodyBits(in q) + 1 + (extraCount > 0 ? extraCount : 0) * 65;

        public static int MaxEntityPacketBytes(int count, in BodyQuant q, int extraCount)
        {
            int idBits = BitMath.BitsFor(count);
            long gap = 2L * (BitMath.Log2((ulong)count + 1ul) + 1) + 1;
            long header = 8 + 32 + 65 + 2 + 16 + 65 + 65 + gap;
            long records = (long)count * (1 + idBits + MaxEntityBits(in q, extraCount) + gap);
            return (int)((header + records + 1 + 7) / 8);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 Focus(ReadOnlySpan<QBody> current, in QuantScales s, in StateView view)
        {
            if ((uint)view.Self < (uint)current.Length && current[view.Self].Valid != 0)
            {
                ref readonly QBody me = ref current[view.Self];
                return new V3(me.Px * s.PositionInv, me.Py * s.PositionInv, me.Pz * s.PositionInv);
            }

            return view.Focus;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Reach(in StateView view, bool known) => known && view.Exit > view.Radius ? view.Exit : view.Radius;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool InRange(in QBody b, int i, bool known, V3 focus, in QuantScales s, in StateView view, out float d2)
        {
            d2 = 0f;
            if (i == view.Self || !(view.Radius > 0f)) return true;
            V3 p = new V3(b.Px * s.PositionInv, b.Py * s.PositionInv, b.Pz * s.PositionInv);
            d2 = M.DistanceSq(p, focus);
            float r = Reach(in view, known);
            return d2 <= r * r;
        }

        [SkipLocalsInit]
        public static int PrioritiseEntities(ReadOnlySpan<QBody> current, ReadOnlySpan<QBody> known, in BodyQuant q, in StateView view, Span<float> accum, Span<ulong> keys)
        {
            int n = current.Length;
            if (accum.Length < n || keys.Length < n) return -1;
            bool hasKnown = known.Length >= n;
            var s = QuantScales.From(in q);
            V3 focus = Focus(current, in s, in view);
            bool bounded = view.Radius > 0f;
            float r2 = view.Radius * view.Radius;
            int count = 0;
            for (int i = 0; i < n; i++)
            {
                ref readonly QBody b = ref current[i];
                if (b.Valid == 0)
                {
                    accum[i] = 0f;
                    continue;
                }

                if (i == view.Self)
                {
                    keys[count++] = (uint)i;
                    continue;
                }

                if (!InRange(in b, i, hasKnown && known[i].Valid != 0, focus, in s, in view, out float d2))
                {
                    accum[i] = 0f;
                    continue;
                }

                float near = bounded ? 1f - (d2 < r2 ? d2 / r2 : 1f) : 1f;
                V3 v = new V3(b.Lx * s.LinearInv, b.Ly * s.LinearInv, b.Lz * s.LinearInv);
                float a = accum[i] + (1f + view.Near * near + view.Speed * M.Length(v));
                if (!(a < MaxPriority)) a = MaxPriority;
                accum[i] = a;
                keys[count++] = ((ulong)~*(uint*)&a << 32) | (uint)i;
            }

            Sort(keys, count);
            return count;
        }

        static void WriteSync(ref PackWriter w, in NetSync sync)
        {
            bool echo = (sync.Has & 1) != 0;
            bool depth = (sync.Has & 2) != 0;
            int hold = sync.Hold < 0 ? 0 : sync.Hold > MaxHold ? MaxHold : sync.Hold;
            int d = sync.Depth < -MaxSyncDepth ? -MaxSyncDepth : sync.Depth > MaxSyncDepth ? MaxSyncDepth : sync.Depth;
            if (echo)
            {
                w.Put(1ul | (((ulong)(uint)sync.Echo & 0xFFFFul) << 1), 17);
                w.Gamma((uint)hold);
            }
            else w.Put(0ul, 1);

            w.Put(depth ? 1ul : 0ul, 1);
            if (depth) w.Signed(d);
        }

        static bool ReadSync(ref PackReader r, out NetSync sync)
        {
            sync = default;
            if (r.Bit())
            {
                uint e = r.Read(16);
                uint hold = r.Gamma();
                if (r.Failed || hold > MaxHold) return false;
                sync.Has |= 1;
                sync.Echo = (int)e;
                sync.Hold = (int)hold;
            }

            if (r.Failed) return false;
            if (r.Bit())
            {
                int d = r.Signed();
                if (r.Failed || d < -MaxSyncDepth || d > MaxSyncDepth) return false;
                sync.Has |= 2;
                sync.Depth = d;
            }

            return !r.Failed;
        }

        static void WriteEntity<T>(ref PackWriter w, int i, int idBits, bool spawn, in NetEntity e, in QBody c, in QBody prior, ReadOnlySpan<int> cx, ReadOnlySpan<int> bx, long tick, in QuantScales s, in Fields f)
            where T : struct, IPackMode
        {
            ulong head = 1ul | ((ulong)(uint)i << 1) | ((spawn ? 1ul : 0ul) << (1 + idBits));
            if (spawn)
            {
                w.Put<T>(head, 2 + idBits);
                w.Signed<T>(e.Prefab);
                w.Signed<T>(e.Generation);
                WriteBody<T>(ref w, e.User, 32, in c, in prior, tick, in s, in f);
            }
            else WriteBody<T>(ref w, head, 2 + idBits, in c, in prior, tick, in s, in f);
            WriteExtras<T>(ref w, cx, bx, spawn);
        }

        static void WriteExtras<T>(ref PackWriter w, ReadOnlySpan<int> c, ReadOnlySpan<int> b, bool absolute)
            where T : struct, IPackMode
        {
            int k = c.Length;
            if (k == 0) return;
            if (absolute)
            {
                for (int j = 0; j < k; j++) w.Signed<T>(c[j]);
                return;
            }

            bool changed = false;
            for (int j = 0; j < k; j++) changed |= c[j] != b[j];
            w.Put<T>(changed ? 1ul : 0ul, 1);
            if (!changed) return;
            for (int j = 0; j < k; j++) w.Signed<T>(unchecked(c[j] - b[j]));
        }

        static bool ReadExtras(ref PackReader r, Span<int> c, bool absolute, byte* pad, int padBytes, long need)
        {
            int k = c.Length;
            if (k == 0) return true;
            if (absolute)
            {
                for (int j = 0; j < k; j++)
                {
                    r.Ensure(pad, padBytes, need);
                    int v = r.Signed();
                    if (r.Failed) return false;
                    c[j] = v;
                }

                return true;
            }

            r.Ensure(pad, padBytes, need);
            if (!r.Bit()) return !r.Failed;
            for (int j = 0; j < k; j++)
            {
                r.Ensure(pad, padBytes, need);
                int d = r.Signed();
                if (r.Failed) return false;
                c[j] = unchecked(c[j] + d);
            }

            return true;
        }

        [SkipLocalsInit]
        public static int EncodeEntities(
            ReadOnlySpan<QBody> current,
            ReadOnlySpan<NetEntity> entities,
            ReadOnlySpan<int> extras,
            ReadOnlySpan<QBody> baseline,
            ReadOnlySpan<NetEntity> baseEntities,
            ReadOnlySpan<int> baseExtras,
            long tick,
            long baselineTick,
            int extraCount,
            in BodyQuant q,
            in StateView view,
            in NetSync sync,
            Span<float> accum,
            Span<ulong> keys,
            Span<QBody> sent,
            Span<NetEntity> sentEntities,
            Span<int> sentExtras,
            byte* dst,
            int capacity)
        {
            int n = current.Length;
            int k = extraCount;
            if (dst == null || !q.IsValid || k < 0 || entities.Length < n || extras.Length < n * k || sent.Length < n || sentEntities.Length < n || sentExtras.Length < n * k || accum.Length < n || keys.Length < n) return -1;
            bool hasBase = baseline.Length == n && baseEntities.Length >= n && baseExtras.Length >= n * k && baselineTick != long.MinValue && baselineTick < tick && tick - baselineTick < int.MaxValue;
            int budget = view.Budget > 0 && view.Budget < capacity ? view.Budget : capacity;
            var s = QuantScales.From(in q);
            V3 focus = Focus(current, in s, in view);
            int despawns = 0;
            for (int i = 0; i < n; i++)
            {
                bool keep = hasBase && baseline[i].Valid != 0;
                if (keep && (current[i].Valid == 0 || entities[i].Generation != baseEntities[i].Generation || !InRange(in current[i], i, true, focus, in s, in view, out _)))
                {
                    keep = false;
                    despawns++;
                }

                Span<int> row = sentExtras.Slice(i * k, k);
                if (keep)
                {
                    sent[i] = baseline[i];
                    sentEntities[i] = baseEntities[i];
                    baseExtras.Slice(i * k, k).CopyTo(row);
                }
                else
                {
                    sent[i] = default;
                    sentEntities[i] = default;
                    row.Clear();
                }
            }

            var w = PackWriter.Create(dst, budget < 0 ? 0 : budget);
            w.Put(EntityTag | ((ulong)(uint)tick << 8), 40);
            w.Gamma(hasBase ? (uint)(tick - baselineTick) : 0u);
            WriteSync(ref w, in sync);
            w.Gamma((uint)despawns);
            if (w.Overflow) return -1;
            int previous = -1;
            for (int i = 0; i < n && despawns > 0; i++)
            {
                if (baseline[i].Valid == 0 || sent[i].Valid != 0) continue;
                w.Gamma((uint)(i - previous - 1));
                if (w.Overflow) return -1;
                previous = i;
            }

            int count = PrioritiseEntities(current, sent, in q, in view, accum, keys);
            if (count < 0) return -1;
            var f = Fields.From(in q, in s);
            int idBits = BitMath.BitsFor(n);
            long limit = (long)budget * 8 - 1;
            long record = 3 + idBits + 162 + MaxBodyBits(in q) + 65L * k;
            QBody none = default;
            for (int j = 0; j < count; j++)
            {
                if (w.BitCount + 3 + idBits > limit) break;
                int i = (int)(uint)keys[j];
                bool spawn = sent[i].Valid == 0;
                ref readonly NetEntity e = ref entities[i];
                ReadOnlySpan<int> cx = extras.Slice(i * k, k);
                BitMark mark = w.Mark();
                ref readonly QBody prior = ref spawn ? ref none : ref sent[i];
                ReadOnlySpan<int> bx = sentExtras.Slice(i * k, k);
                if (w.Roomy(record)) WriteEntity<FastPack>(ref w, i, idBits, spawn, in e, in current[i], in prior, cx, bx, tick, in s, in f);
                else WriteEntity<SafePack>(ref w, i, idBits, spawn, in e, in current[i], in prior, cx, bx, tick, in s, in f);
                if (w.Overflow || w.BitCount > limit)
                {
                    w.Rewind(in mark);
                    continue;
                }

                QBody b = current[i];
                b.Tick = tick;
                sent[i] = b;
                sentEntities[i] = e;
                cx.CopyTo(sentExtras.Slice(i * k, k));
                accum[i] = 0f;
            }

            w.Put(0ul, 1);
            if (w.Overflow) return -1;
            return w.Flush();
        }

        public static bool ReadEntityHeader(byte* src, int length, long reference, out long tick, out long baselineTick, out NetSync sync)
        {
            tick = long.MinValue;
            baselineTick = long.MinValue;
            sync = default;
            PackPad buffer;
            byte* pad = buffer.Data;
            var r = PackReader.Create(src, length, pad, PackPad.Bytes, PackReader.Need);
            uint tag = r.Read(8);
            uint low = r.Read(32);
            uint back = r.Gamma();
            if (r.Failed || tag != EntityTag || !ReadSync(ref r, out sync)) return false;
            tick = Unwrap(low, reference);
            if (back != 0) baselineTick = tick - back;
            return true;
        }

        [SkipLocalsInit]
        public static int DecodeEntities(
            byte* src,
            int length,
            long reference,
            ReadOnlySpan<QBody> baseline,
            ReadOnlySpan<NetEntity> baseEntities,
            ReadOnlySpan<int> baseExtras,
            int extraCount,
            in BodyQuant q,
            Span<QBody> table,
            Span<NetEntity> tableEntities,
            Span<int> tableExtras,
            out NetSync sync)
        {
            sync = default;
            int n = table.Length;
            int k = extraCount;
            if (src == null || !q.IsValid || k < 0 || tableEntities.Length < n || tableExtras.Length < n * k) return -1;
            int idBits = BitMath.BitsFor(n);
            long need = EntityNeed + idBits;
            int padBytes = PackPad.Bytes;
            PackPad buffer;
            byte* pad = buffer.Data;
            var r = PackReader.Create(src, length, pad, padBytes, need);
            uint tag = r.Read(8);
            uint low = r.Read(32);
            uint back = r.Gamma();
            if (r.Failed || tag != EntityTag || !ReadSync(ref r, out sync)) return -1;
            long tick = Unwrap(low, reference);
            bool hasBase = back != 0;
            if (hasBase && (baseline.Length != n || baseEntities.Length < n || baseExtras.Length < n * k)) return -1;
            for (int i = 0; i < n; i++)
            {
                Span<int> row = tableExtras.Slice(i * k, k);
                if (hasBase)
                {
                    table[i] = baseline[i];
                    tableEntities[i] = baseEntities[i];
                    baseExtras.Slice(i * k, k).CopyTo(row);
                }
                else
                {
                    table[i] = default;
                    tableEntities[i] = default;
                    row.Clear();
                }
            }

            uint despawns = r.Gamma();
            if (r.Failed || despawns > (uint)n) return -1;
            long slot = -1;
            for (uint d = 0; d < despawns; d++)
            {
                r.Ensure(pad, padBytes, need);
                uint gap = r.Gamma();
                if (r.Failed) return -1;
                slot += (long)gap + 1;
                if (slot >= n || table[(int)slot].Valid == 0) return -1;
                table[(int)slot] = default;
                tableEntities[(int)slot] = default;
                tableExtras.Slice((int)slot * k, k).Clear();
            }

            var s = QuantScales.From(in q);
            var f = Fields.From(in q, in s);
            QBody none = default;
            int records = 0;
            while (true)
            {
                r.Ensure(pad, padBytes, need);
                bool more = r.TakeBit();
                if (r.Failed) return -1;
                if (!more) break;
                uint id = (uint)r.Take(idBits);
                bool spawn = r.TakeBit();
                if (r.Failed || id >= (uint)n) return -1;
                int i = (int)id;
                Span<int> row = tableExtras.Slice(i * k, k);
                if (spawn)
                {
                    if (table[i].Valid != 0) return -1;
                    int prefab = r.Signed();
                    int generation = r.Signed();
                    uint user = r.Read(32);
                    if (r.Failed) return -1;
                    if (!ReadBody(ref r, in none, tick, in s, in f, out QBody b)) return -1;
                    row.Clear();
                    if (!ReadExtras(ref r, row, true, pad, padBytes, need)) return -1;
                    table[i] = b;
                    tableEntities[i] = new NetEntity { Prefab = prefab, User = user, Generation = generation };
                }
                else
                {
                    if (table[i].Valid == 0 || table[i].Tick == tick) return -1;
                    if (!ReadBody(ref r, in table[i], tick, in s, in f, out QBody b) || !ReadExtras(ref r, row, false, pad, padBytes, need)) return -1;
                    table[i] = b;
                }

                records++;
            }

            return records;
        }
    }
}
