using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
#endif

namespace Py
{
    public struct StateView
    {
        public V3 Focus;
        public float Radius;
        public float Near;
        public float Speed;
        public int Budget;
        public int Self;
        public float Exit;

        public static StateView All(int budget) => new StateView { Budget = budget, Self = -1 };

        public static StateView Around(V3 focus, float radius, int budget) => new StateView
        {
            Focus = focus,
            Radius = radius,
            Near = 4f,
            Speed = 0.25f,
            Budget = budget,
            Self = -1,
            Exit = radius * 1.25f,
        };
    }

    public static unsafe partial class StatePacket
    {
        public const byte Tag = 0xB7;
        public const int MaxHeaderBytes = 14;
        const float MaxPriority = 1e30f;
        const int MaxLead = 1024;

        public static int MaxBodyBits(in BodyQuant q) => 3 * q.PositionBits + 2 + 3 * q.RotationBits + 3 * q.LinearBits + 3 * q.AngularBits + 9;

        public static int MaxPacketBytes(int count, in BodyQuant q) => MaxHeaderBytes + (count * (1 + BitMath.BitsFor(count) + MaxBodyBits(in q)) + 1 + 7) / 8;

        public static long Unwrap(uint low, long reference)
        {
            if (reference < 0) reference = 0;
            long t = (reference & ~0xFFFFFFFFL) | low;
            if (t - reference > 0x80000000L) t -= 0x100000000L;
            else if (reference - t > 0x80000000L) t += 0x100000000L;
            return t < 0 ? low : t;
        }

        [SkipLocalsInit]
        public static int Prioritise(ReadOnlySpan<QBody> current, in BodyQuant q, in StateView view, Span<float> accum, Span<ulong> keys)
        {
            int n = current.Length;
            if (accum.Length < n || keys.Length < n) return -1;
            var s = QuantScales.From(in q);
            V3 focus = view.Focus;
            if ((uint)view.Self < (uint)n && current[view.Self].Valid != 0)
            {
                ref readonly QBody me = ref current[view.Self];
                focus = new V3(me.Px * s.PositionInv, me.Py * s.PositionInv, me.Pz * s.PositionInv);
            }

            float r2 = view.Radius * view.Radius;
            bool bounded = view.Radius > 0f;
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

                V3 p = new V3(b.Px * s.PositionInv, b.Py * s.PositionInv, b.Pz * s.PositionInv);
                float d2 = M.DistanceSq(p, focus);
                if (bounded && !(d2 <= r2))
                {
                    accum[i] = 0f;
                    continue;
                }

                float near = bounded ? 1f - d2 / r2 : 1f;
                V3 v = new V3(b.Lx * s.LinearInv, b.Ly * s.LinearInv, b.Lz * s.LinearInv);
                float a = accum[i] + (1f + view.Near * near + view.Speed * M.Length(v));
                if (!(a < MaxPriority)) a = MaxPriority;
                accum[i] = a;
                keys[count++] = ((ulong)~*(uint*)&a << 32) | (uint)i;
            }

            Sort(keys, count);
            return count;
        }

        const int RadixMin = 128;
        const int RadixMax = 2048;

        [SkipLocalsInit]
        static void Sort(Span<ulong> keys, int n)
        {
            if (n >= RadixMin && n <= RadixMax)
            {
                ulong* tmp = stackalloc ulong[n];
                uint* hist = stackalloc uint[4 * 256];
                fixed (ulong* k = keys) Radix(k, tmp, hist, n);
                return;
            }

            HeapSort(keys, n);
        }

        static void Radix(ulong* keys, ulong* tmp, uint* hist, int n)
        {
            for (int i = 0; i < 4 * 256; i++) hist[i] = 0;
            for (int i = 0; i < n; i++)
            {
                uint k = (uint)(keys[i] >> 32);
                hist[(int)(k & 0xFF)]++;
                hist[256 + (int)((k >> 8) & 0xFF)]++;
                hist[512 + (int)((k >> 16) & 0xFF)]++;
                hist[768 + (int)(k >> 24)]++;
            }

            ulong* src = keys;
            ulong* dst = tmp;
            for (int d = 0; d < 4; d++)
            {
                uint* h = hist + d * 256;
                int shift = 32 + d * 8;
                if (h[(int)((src[0] >> shift) & 0xFF)] == (uint)n) continue;
                uint sum = 0;
                for (int b = 0; b < 256; b++)
                {
                    uint c = h[b];
                    h[b] = sum;
                    sum += c;
                }

                for (int i = 0; i < n; i++)
                {
                    ulong k = src[i];
                    dst[h[(int)((k >> shift) & 0xFF)]++] = k;
                }

                ulong* t = src;
                src = dst;
                dst = t;
            }

            if (src != keys)
            {
                for (int i = 0; i < n; i++) keys[i] = src[i];
            }
        }

        static void HeapSort(Span<ulong> keys, int n)
        {
            for (int start = n / 2 - 1; start >= 0; start--) Sift(keys, start, n);
            for (int end = n - 1; end > 0; end--)
            {
                ulong t = keys[0];
                keys[0] = keys[end];
                keys[end] = t;
                Sift(keys, 0, end);
            }
        }

        static void Sift(Span<ulong> keys, int root, int n)
        {
            ulong v = keys[root];
            while (true)
            {
                int child = 2 * root + 1;
                if (child >= n) break;
                if (child + 1 < n && keys[child + 1] > keys[child]) child++;
                if (keys[child] <= v) break;
                keys[root] = keys[child];
                root = child;
            }

            keys[root] = v;
        }


        [SkipLocalsInit]
        public static int Encode(
            ReadOnlySpan<QBody> current,
            ReadOnlySpan<QBody> baseline,
            long tick,
            long baselineTick,
            in BodyQuant q,
            in StateView view,
            Span<float> accum,
            Span<ulong> keys,
            Span<QBody> sent,
            byte* dst,
            int capacity)
        {
            int n = current.Length;
            if (dst == null || !q.IsValid || sent.Length < n || accum.Length < n || keys.Length < n) return -1;
            bool hasBase = baseline.Length == n && baselineTick != long.MinValue && baselineTick < tick && tick - baselineTick < int.MaxValue;
            int budget = view.Budget > 0 && view.Budget < capacity ? view.Budget : capacity;
            if (budget < 0) budget = 0;
            if (hasBase) baseline.CopyTo(sent);
            else sent.Slice(0, n).Clear();
            var w = PackWriter.Create(dst, budget);
            w.Put(Tag | ((ulong)(uint)tick << 8), 40);
            w.Gamma(hasBase ? (uint)(tick - baselineTick) : 0u);
            if (w.Overflow) return -1;
            int count = Prioritise(current, in q, in view, accum, keys);
            if (count < 0) return -1;
            var s = QuantScales.From(in q);
            var f = Fields.From(in q, in s);
            int idBits = BitMath.BitsFor(n);
            long limit = (long)budget * 8 - 1;
            long record = 1 + idBits + MaxBodyBits(in q);
            QBody none = default;
            for (int k = 0; k < count; k++)
            {
                if (w.BitCount + 2 + idBits > limit) break;
                int i = (int)(uint)keys[k];
                BitMark mark = w.Mark();
                ref readonly QBody c = ref current[i];
                ref readonly QBody prior = ref hasBase ? ref baseline[i] : ref none;
                if (w.Roomy(record)) WriteBody<FastPack>(ref w, 1ul | ((ulong)(uint)i << 1), 1 + idBits, in c, in prior, tick, in s, in f);
                else WriteBody<SafePack>(ref w, 1ul | ((ulong)(uint)i << 1), 1 + idBits, in c, in prior, tick, in s, in f);
                if (w.Overflow || w.BitCount > limit)
                {
                    w.Rewind(in mark);
                    continue;
                }

                ref QBody o = ref sent[i];
                o = c;
                o.Tick = tick;
                accum[i] = 0f;
            }

            w.Put(0ul, 1);
            if (w.Overflow) return -1;
            return w.Flush();
        }

        public static bool ReadHeader(byte* src, int length, long reference, out long tick, out long baselineTick)
        {
            tick = long.MinValue;
            baselineTick = long.MinValue;
            PackPad buffer;
            byte* pad = buffer.Data;
            var r = PackReader.Create(src, length, pad, PackPad.Bytes, PackReader.Need);
            uint tag = r.Read(8);
            uint low = r.Read(32);
            uint back = r.Gamma();
            if (r.Failed || tag != Tag) return false;
            tick = Unwrap(low, reference);
            if (back != 0) baselineTick = tick - back;
            return true;
        }

        [SkipLocalsInit]
        public static int Decode(byte* src, int length, long reference, ReadOnlySpan<QBody> baseline, in BodyQuant q, Span<QBody> table)
        {
            int n = table.Length;
            if (src == null || !q.IsValid) return -1;
            int idBits = BitMath.BitsFor(n);
            long need = PackReader.Need + idBits;
            int padBytes = PackPad.Bytes;
            PackPad buffer;
            byte* pad = buffer.Data;
            var r = PackReader.Create(src, length, pad, padBytes, need);
            uint tag = r.Read(8);
            uint low = r.Read(32);
            uint back = r.Gamma();
            if (r.Failed || tag != Tag) return -1;
            long tick = Unwrap(low, reference);
            bool hasBase = back != 0;
            if (hasBase && baseline.Length != n) return -1;
            if (hasBase) baseline.CopyTo(table);
            else table.Clear();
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
                if (r.Failed || id >= (uint)n) return -1;
                ref readonly QBody prior = ref hasBase ? ref baseline[(int)id] : ref none;
                if (!ReadBody(ref r, in prior, tick, in s, in f, out QBody b)) return -1;
                table[(int)id] = b;
                records++;
            }

            return records;
        }

        internal struct Fields
        {
            public int PositionLimit;
            public int PositionBits;
            public int RotationLimit;
            public int RotationBits;
            public int LinearLimit;
            public int LinearBits;
            public int AngularLimit;
            public int AngularBits;
            public int RotationDelta;
            public bool Lead;

            public static Fields From(in BodyQuant q, in QuantScales s) => new Fields
            {
                PositionLimit = s.PositionLimit,
                PositionBits = q.PositionBits,
                RotationLimit = s.RotationLimit,
                RotationBits = q.RotationBits,
                LinearLimit = s.LinearLimit,
                LinearBits = q.LinearBits,
                AngularLimit = s.AngularLimit,
                AngularBits = q.AngularBits,
                RotationDelta = 3 * q.RotationBits + 2,
                Lead = q.Extrapolation > 0f,
            };
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong Abs(int v, int limit, int bits) => (uint)(v + limit) & ((1ul << bits) - 1ul);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void PutAbs3<T>(ref PackWriter w, ulong head, int headBits, int x, int y, int z, int limit, int bits)
            where T : struct, IPackMode
        {
            w.Put<T>(head | (Abs(x, limit, bits) << headBits) | (Abs(y, limit, bits) << (headBits + bits)), headBits + 2 * bits);
            w.Put<T>(Abs(z, limit, bits), bits);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void PutRotationAbs<T>(ref PackWriter w, ulong head, int headBits, in QBody b, in Fields f)
            where T : struct, IPackMode
        {
            int l = f.RotationLimit, rb = f.RotationBits;
            w.Put<T>(head | ((ulong)((uint)b.Largest & 3u) << headBits) | (Abs(b.Ra, l, rb) << (headBits + 2)) | (Abs(b.Rb, l, rb) << (headBits + 2 + rb)), headBits + 2 + 2 * rb);
            w.Put<T>(Abs(b.Rc, l, rb), rb);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Lead(in QBody b, long tick, in QuantScales s, out int x, out int y, out int z)
        {
            x = b.Px;
            y = b.Py;
            z = b.Pz;
            if (tick <= b.Tick) return;
            long d = tick - b.Tick;
            float steps = d > MaxLead ? MaxLead : d;
            int l = s.PositionLimit;
#if NET
            if (Vector128.IsHardwareAccelerated)
            {
                int lim = 2 * l;
                Vector128<float> v = Vector128.ConvertToSingle(Vector128.Create(b.Lx, b.Ly, b.Lz, 0)) * s.Lead * steps;
                Vector128<float> fl = Vector128.Floor(v);
                Vector128<int> r = Vector128.ConvertToInt32(fl) + (Vector128.GreaterThanOrEqual(v - fl, Vector128.Create(0.5f)).AsInt32() & Vector128<int>.One);
                Vector128<int> hi = Vector128.GreaterThanOrEqual(v, Vector128.Create((float)lim)).AsInt32();
                Vector128<int> gt = Vector128.GreaterThan(v, Vector128.Create((float)-lim)).AsInt32();
                Vector128<int> eq = Vector128.Equals(v, v).AsInt32();
                r = Vector128.ConditionalSelect(hi, Vector128.Create(lim), r);
                r = Vector128.ConditionalSelect(gt, r, Vector128.Create(-lim) & eq);
                Vector128<int> p = Vector128.Min(Vector128.Max(Vector128.Create(b.Px, b.Py, b.Pz, 0) + r, Vector128.Create(-l)), Vector128.Create(l));
                x = p.GetElement(0);
                y = p.GetElement(1);
                z = p.GetElement(2);
                return;
            }
#endif
            LeadScalar(in b, steps, l, in s, out x, out y, out z);
        }

        internal static void LeadScalar(in QBody b, float steps, int l, in QuantScales s, out int x, out int y, out int z)
        {
            x = Clamp(b.Px + BodyStates.Round(b.Lx * s.Lead * steps, 2 * l), l);
            y = Clamp(b.Py + BodyStates.Round(b.Ly * s.Lead * steps, 2 * l), l);
            z = Clamp(b.Pz + BodyStates.Round(b.Lz * s.Lead * steps, 2 * l), l);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Clamp(int v, int l) => v > l ? l : v < -l ? -l : v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void PutTriple<T>(ref PackWriter w, ulong head, int headBits, int x, int y, int z, int px, int py, int pz, int limit, int bits)
            where T : struct, IPackMode
        {
            int dx = x - px;
            int dy = y - py;
            int dz = z - pz;
            int lx = PackWriter.SignedBits(dx), ly = PackWriter.SignedBits(dy), lz = PackWriter.SignedBits(dz);
            if (lx + ly + lz < 3 * bits)
            {
                w.Signed3<T>(head | (1ul << headBits), headBits + 1, dx, dy, dz, lx, ly, lz);
                return;
            }

            PutAbs3<T>(ref w, head, headBits + 1, x, y, z, limit, bits);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        [SkipLocalsInit]
        static void WriteBody<T>(ref PackWriter into, ulong head, int headBits, in QBody c, in QBody b, long tick, in QuantScales s, in Fields f)
            where T : struct, IPackMode
        {
            PackWriter w;
            w.Data = into.Data;
            w.Limit = into.Limit;
            w.Position = into.Position;
            w.Bits = into.Bits;
            w.Scratch = into.Scratch;
            w.Overflow = into.Overflow;
            w.Put<T>(head, headBits);
            Body<T>(ref w, in c, in b, tick, in s, in f);
            into.Position = w.Position;
            into.Bits = w.Bits;
            into.Scratch = w.Scratch;
            into.Overflow = w.Overflow;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Body<T>(ref PackWriter w, in QBody c, in QBody b, long tick, in QuantScales s, in Fields f)
            where T : struct, IPackMode
        {
            if (b.Valid == 0)
            {
                PutAbs3<T>(ref w, 1ul, 1, c.Px, c.Py, c.Pz, f.PositionLimit, f.PositionBits);
                PutRotationAbs<T>(ref w, 0ul, 0, in c, in f);
                PutAbs3<T>(ref w, 0ul, 0, c.Lx, c.Ly, c.Lz, f.LinearLimit, f.LinearBits);
                PutAbs3<T>(ref w, 0ul, 0, c.Ax, c.Ay, c.Az, f.AngularLimit, f.AngularBits);
                return;
            }

            uint m = QDiff.Mask(in c, in b);
            if (m == 0)
            {
                w.Put<T>(0ul, 1);
                return;
            }

            if ((m & QDiff.Pos) != 0)
            {
                int px = b.Px, py = b.Py, pz = b.Pz;
                if (f.Lead) Lead(in b, tick, in s, out px, out py, out pz);
                PutTriple<T>(ref w, 3ul, 2, c.Px, c.Py, c.Pz, px, py, pz, f.PositionLimit, f.PositionBits);
            }
            else w.Put<T>(1ul, 2);

            if (default(T).Checked && w.Overflow) return;
            if ((m & QDiff.Rot) != 0)
            {
                int da = c.Ra - b.Ra;
                int db = c.Rb - b.Rb;
                int dc = c.Rc - b.Rc;
                int la = PackWriter.SignedBits(da), lb = PackWriter.SignedBits(db), lc = PackWriter.SignedBits(dc);
                if (c.Largest == b.Largest && la + lb + lc < f.RotationDelta) w.Signed3<T>(3ul, 2, da, db, dc, la, lb, lc);
                else PutRotationAbs<T>(ref w, 1ul, 2, in c, in f);
            }
            else w.Put<T>(0ul, 1);

            if (default(T).Checked && w.Overflow) return;
            if ((m & QDiff.Lin) != 0) PutTriple<T>(ref w, 1ul, 1, c.Lx, c.Ly, c.Lz, b.Lx, b.Ly, b.Lz, f.LinearLimit, f.LinearBits);
            else w.Put<T>(0ul, 1);

            if (default(T).Checked && w.Overflow) return;
            if ((m & QDiff.Ang) != 0) PutTriple<T>(ref w, 1ul, 1, c.Ax, c.Ay, c.Az, b.Ax, b.Ay, b.Az, f.AngularLimit, f.AngularBits);
            else w.Put<T>(0ul, 1);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Bit(byte* d, ref long pos)
        {
            long p = pos;
            pos = p + 1;
            return ((d[p >> 3] >> (int)(p & 7)) & 1) != 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong Peek(byte* d, long pos) => PackReader.Load(d + (pos >> 3)) >> (int)(pos & 7);

        [MethodImpl(MethodImplOptions.NoInlining)]
        static long ReadAbs3(byte* d, long pos, int limit, int bits, out int x, out int y, out int z, out bool bad)
        {
            ulong mask = (1ul << bits) - 1ul;
            uint top = (uint)(2 * limit);
            ulong u = Peek(d, pos) & ((1ul << (2 * bits)) - 1ul);
            pos += 2 * bits;
            uint ux = (uint)(u & mask), uy = (uint)(u >> bits);
            uint uz = (uint)(Peek(d, pos) & mask);
            x = (int)ux - limit;
            y = (int)uy - limit;
            z = (int)uz - limit;
            bad = ux > top | uy > top | uz > top;
            return pos + bits;
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static long ReadRotationAbs(byte* d, long pos, ref QBody c, in Fields f, out bool bad)
        {
            int rb = f.RotationBits, l = f.RotationLimit;
            ulong mask = (1ul << rb) - 1ul;
            uint top = (uint)(2 * l);
            ulong u = Peek(d, pos) & ((1ul << (2 + 2 * rb)) - 1ul);
            pos += 2 + 2 * rb;
            uint ua = (uint)((u >> 2) & mask), ub = (uint)(u >> (2 + rb));
            uint uc = (uint)(Peek(d, pos) & mask);
            c.Largest = (int)(u & 3ul);
            c.Ra = (int)ua - l;
            c.Rb = (int)ub - l;
            c.Rc = (int)uc - l;
            bad = ua > top | ub > top | uc > top;
            return pos + rb;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static long ReadDelta3(byte* d, long pos, int px, int py, int pz, int limit, out int x, out int y, out int z, ref bool bad)
        {
            pos = PackReader.Signed3(d, pos, out int dx, out int dy, out int dz, ref bad);
            long lx = (long)px + dx, ly = (long)py + dy, lz = (long)pz + dz;
            x = (int)lx;
            y = (int)ly;
            z = (int)lz;
            ulong span = (ulong)(2L * limit);
            bad |= ((ulong)(lx + limit) > span) | ((ulong)(ly + limit) > span) | ((ulong)(lz + limit) > span);
            return pos;
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        [SkipLocalsInit]
        static long ReadFresh(byte* d, long pos, ref QBody c, in Fields f, out bool bad)
        {
            pos = ReadAbs3(d, pos, f.PositionLimit, f.PositionBits, out c.Px, out c.Py, out c.Pz, out bool b0);
            pos = ReadRotationAbs(d, pos, ref c, in f, out bool b1);
            pos = ReadAbs3(d, pos, f.LinearLimit, f.LinearBits, out c.Lx, out c.Ly, out c.Lz, out bool b2);
            pos = ReadAbs3(d, pos, f.AngularLimit, f.AngularBits, out c.Ax, out c.Ay, out c.Az, out bool b3);
            bad = b0 | b1 | b2 | b3;
            return pos;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ReadBody(ref PackReader r, in QBody b, long tick, in QuantScales s, in Fields f, out QBody c)
        {
            r.Pos = BodyAt(r.Data, r.Pos, in b, tick, in s, in f, out c, out bool bad);
            if (bad) r.Bad();
            return !r.Failed;
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        [SkipLocalsInit]
        static long BodyAt(byte* d, long pos, in QBody b, long tick, in QuantScales s, in Fields f, out QBody c, out bool fail)
        {
            bool bad = false;
            c = b;
            c.Valid = 1;
            c.Tick = tick;
            bool changed = Bit(d, ref pos);
            if (b.Valid == 0)
            {
                if (!changed)
                {
                    fail = true;
                    return pos;
                }

                pos = ReadFresh(d, pos, ref c, in f, out bad);
            }
            else if (changed)
            {
                if (Bit(d, ref pos))
                {
                    if (Bit(d, ref pos))
                    {
                        int px = b.Px, py = b.Py, pz = b.Pz;
                        if (f.Lead) Lead(in b, tick, in s, out px, out py, out pz);
                        pos = ReadDelta3(d, pos, px, py, pz, f.PositionLimit, out c.Px, out c.Py, out c.Pz, ref bad);
                    }
                    else
                    {
                        pos = ReadAbs3(d, pos, f.PositionLimit, f.PositionBits, out c.Px, out c.Py, out c.Pz, out bool e);
                        bad |= e;
                    }
                }

                if (Bit(d, ref pos))
                {
                    if (Bit(d, ref pos)) pos = ReadDelta3(d, pos, b.Ra, b.Rb, b.Rc, f.RotationLimit, out c.Ra, out c.Rb, out c.Rc, ref bad);
                    else
                    {
                        pos = ReadRotationAbs(d, pos, ref c, in f, out bool e);
                        bad |= e;
                    }
                }

                if (Bit(d, ref pos))
                {
                    if (Bit(d, ref pos)) pos = ReadDelta3(d, pos, b.Lx, b.Ly, b.Lz, f.LinearLimit, out c.Lx, out c.Ly, out c.Lz, ref bad);
                    else
                    {
                        pos = ReadAbs3(d, pos, f.LinearLimit, f.LinearBits, out c.Lx, out c.Ly, out c.Lz, out bool e);
                        bad |= e;
                    }
                }

                if (Bit(d, ref pos))
                {
                    if (Bit(d, ref pos)) pos = ReadDelta3(d, pos, b.Ax, b.Ay, b.Az, f.AngularLimit, out c.Ax, out c.Ay, out c.Az, ref bad);
                    else
                    {
                        pos = ReadAbs3(d, pos, f.AngularLimit, f.AngularBits, out c.Ax, out c.Ay, out c.Az, out bool e);
                        bad |= e;
                    }
                }
            }

            fail = bad;
            return pos;
        }
    }
}
