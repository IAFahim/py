using System;
using System.Runtime.CompilerServices;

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

        static void Sort(Span<ulong> keys, int n)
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
            for (int i = 0; i < n; i++) sent[i] = hasBase ? baseline[i] : default;
            var w = BitWriter.Create(dst, budget);
            if (!w.Write(Tag, 8) || !w.Write((uint)tick, 32) || !w.WriteGamma(hasBase ? (uint)(tick - baselineTick) : 0u)) return -1;
            int count = Prioritise(current, in q, in view, accum, keys);
            if (count < 0) return -1;
            var s = QuantScales.From(in q);
            int idBits = BitMath.BitsFor(n);
            long limit = (long)budget * 8 - 1;
            QBody none = default;
            for (int k = 0; k < count; k++)
            {
                int i = (int)(uint)keys[k];
                BitMark mark = w.Mark();
                bool ok = w.WriteBit(true) && w.Write((uint)i, idBits) && WriteBody(ref w, in current[i], hasBase ? baseline[i] : none, tick, in s, in q);
                if (!ok || w.BitCount > limit)
                {
                    w.Rewind(in mark);
                    continue;
                }

                QBody b = current[i];
                b.Tick = tick;
                sent[i] = b;
                accum[i] = 0f;
            }

            if (!w.WriteBit(false)) return -1;
            return w.Flush();
        }

        public static bool ReadHeader(byte* src, int length, long reference, out long tick, out long baselineTick)
        {
            tick = long.MinValue;
            baselineTick = long.MinValue;
            var r = BitReader.Create(src, length);
            if (!r.Read(8, out uint tag) || tag != Tag || !r.Read(32, out uint low) || !r.ReadGamma(out uint back)) return false;
            tick = Unwrap(low, reference);
            if (back != 0) baselineTick = tick - back;
            return true;
        }

        [SkipLocalsInit]
        public static int Decode(byte* src, int length, long reference, ReadOnlySpan<QBody> baseline, in BodyQuant q, Span<QBody> table)
        {
            int n = table.Length;
            if (src == null || !q.IsValid) return -1;
            var r = BitReader.Create(src, length);
            if (!r.Read(8, out uint tag) || tag != Tag || !r.Read(32, out uint low) || !r.ReadGamma(out uint back)) return -1;
            long tick = Unwrap(low, reference);
            bool hasBase = back != 0;
            if (hasBase && baseline.Length != n) return -1;
            for (int i = 0; i < n; i++) table[i] = hasBase ? baseline[i] : default;
            var s = QuantScales.From(in q);
            int idBits = BitMath.BitsFor(n);
            QBody none = default;
            int records = 0;
            while (true)
            {
                if (!r.ReadBit(out bool more)) return -1;
                if (!more) break;
                if (!r.Read(idBits, out uint id) || id >= (uint)n) return -1;
                if (!ReadBody(ref r, hasBase ? baseline[(int)id] : none, tick, in s, in q, out QBody b)) return -1;
                table[(int)id] = b;
                records++;
            }

            return records;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool WriteAbs(ref BitWriter w, int v, int limit, int bits) => w.Write((uint)(v + limit), bits);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ReadAbs(ref BitReader r, int limit, int bits, out int v)
        {
            bool ok = r.Read(bits, out uint u);
            v = (int)u - limit;
            return ok && u <= (uint)(2 * limit);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ReadDelta(ref BitReader r, int pred, int limit, out int v)
        {
            bool ok = r.ReadSigned(out int d);
            long x = (long)pred + d;
            v = (int)x;
            return ok && x >= -limit && x <= limit;
        }

        static void Lead(in QBody b, long tick, in QuantScales s, in BodyQuant q, out int x, out int y, out int z)
        {
            x = b.Px;
            y = b.Py;
            z = b.Pz;
            if (q.Extrapolation <= 0f || tick <= b.Tick) return;
            long d = tick - b.Tick;
            float steps = d > MaxLead ? MaxLead : d;
            int l = s.PositionLimit;
            x = Clamp(b.Px + BodyStates.Round(b.Lx * s.Lead * steps, 2 * l), l);
            y = Clamp(b.Py + BodyStates.Round(b.Ly * s.Lead * steps, 2 * l), l);
            z = Clamp(b.Pz + BodyStates.Round(b.Lz * s.Lead * steps, 2 * l), l);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Clamp(int v, int l) => v > l ? l : v < -l ? -l : v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Cost(int a, int b, int c) => BitMath.GammaBits(BitMath.ZigZag(a)) + BitMath.GammaBits(BitMath.ZigZag(b)) + BitMath.GammaBits(BitMath.ZigZag(c));

        static bool WriteTriple(ref BitWriter w, int x, int y, int z, int px, int py, int pz, int limit, int bits)
        {
            int dx = x - px;
            int dy = y - py;
            int dz = z - pz;
            if (Cost(dx, dy, dz) < 3 * bits) return w.WriteBit(true) && w.WriteSigned(dx) && w.WriteSigned(dy) && w.WriteSigned(dz);
            return w.WriteBit(false) && WriteAbs(ref w, x, limit, bits) && WriteAbs(ref w, y, limit, bits) && WriteAbs(ref w, z, limit, bits);
        }

        static bool ReadTriple(ref BitReader r, int px, int py, int pz, int limit, int bits, out int x, out int y, out int z)
        {
            x = y = z = 0;
            if (!r.ReadBit(out bool delta)) return false;
            if (delta) return ReadDelta(ref r, px, limit, out x) && ReadDelta(ref r, py, limit, out y) && ReadDelta(ref r, pz, limit, out z);
            return ReadAbs(ref r, limit, bits, out x) && ReadAbs(ref r, limit, bits, out y) && ReadAbs(ref r, limit, bits, out z);
        }

        static bool WriteRotationAbs(ref BitWriter w, in QBody b, in QuantScales s, in BodyQuant q) =>
            w.Write((uint)b.Largest, 2) && WriteAbs(ref w, b.Ra, s.RotationLimit, q.RotationBits) && WriteAbs(ref w, b.Rb, s.RotationLimit, q.RotationBits) && WriteAbs(ref w, b.Rc, s.RotationLimit, q.RotationBits);

        static bool ReadRotationAbs(ref BitReader r, ref QBody b, in QuantScales s, in BodyQuant q)
        {
            bool ok = r.Read(2, out uint l);
            b.Largest = (int)l;
            return ok && ReadAbs(ref r, s.RotationLimit, q.RotationBits, out b.Ra) && ReadAbs(ref r, s.RotationLimit, q.RotationBits, out b.Rb) && ReadAbs(ref r, s.RotationLimit, q.RotationBits, out b.Rc);
        }

        static bool WriteBody(ref BitWriter w, in QBody c, in QBody b, long tick, in QuantScales s, in BodyQuant q)
        {
            if (b.Valid == 0)
            {
                return w.WriteBit(true)
                    && WriteAbs(ref w, c.Px, s.PositionLimit, q.PositionBits) && WriteAbs(ref w, c.Py, s.PositionLimit, q.PositionBits) && WriteAbs(ref w, c.Pz, s.PositionLimit, q.PositionBits)
                    && WriteRotationAbs(ref w, in c, in s, in q)
                    && WriteAbs(ref w, c.Lx, s.LinearLimit, q.LinearBits) && WriteAbs(ref w, c.Ly, s.LinearLimit, q.LinearBits) && WriteAbs(ref w, c.Lz, s.LinearLimit, q.LinearBits)
                    && WriteAbs(ref w, c.Ax, s.AngularLimit, q.AngularBits) && WriteAbs(ref w, c.Ay, s.AngularLimit, q.AngularBits) && WriteAbs(ref w, c.Az, s.AngularLimit, q.AngularBits);
            }

            if (BodyStates.Same(in c, in b)) return w.WriteBit(false);
            if (!w.WriteBit(true)) return false;
            bool pos = c.Px != b.Px || c.Py != b.Py || c.Pz != b.Pz;
            if (!w.WriteBit(pos)) return false;
            if (pos)
            {
                Lead(in b, tick, in s, in q, out int px, out int py, out int pz);
                if (!WriteTriple(ref w, c.Px, c.Py, c.Pz, px, py, pz, s.PositionLimit, q.PositionBits)) return false;
            }

            bool rot = c.Ra != b.Ra || c.Rb != b.Rb || c.Rc != b.Rc || c.Largest != b.Largest;
            if (!w.WriteBit(rot)) return false;
            if (rot)
            {
                int da = c.Ra - b.Ra;
                int db = c.Rb - b.Rb;
                int dc = c.Rc - b.Rc;
                if (c.Largest == b.Largest && Cost(da, db, dc) < 3 * q.RotationBits + 2)
                {
                    if (!w.WriteBit(true) || !w.WriteSigned(da) || !w.WriteSigned(db) || !w.WriteSigned(dc)) return false;
                }
                else if (!w.WriteBit(false) || !WriteRotationAbs(ref w, in c, in s, in q)) return false;
            }

            bool lin = c.Lx != b.Lx || c.Ly != b.Ly || c.Lz != b.Lz;
            if (!w.WriteBit(lin)) return false;
            if (lin && !WriteTriple(ref w, c.Lx, c.Ly, c.Lz, b.Lx, b.Ly, b.Lz, s.LinearLimit, q.LinearBits)) return false;
            bool ang = c.Ax != b.Ax || c.Ay != b.Ay || c.Az != b.Az;
            if (!w.WriteBit(ang)) return false;
            return !ang || WriteTriple(ref w, c.Ax, c.Ay, c.Az, b.Ax, b.Ay, b.Az, s.AngularLimit, q.AngularBits);
        }

        static bool ReadBody(ref BitReader r, in QBody b, long tick, in QuantScales s, in BodyQuant q, out QBody c)
        {
            c = b;
            c.Valid = 1;
            c.Tick = tick;
            if (!r.ReadBit(out bool changed)) return false;
            if (b.Valid == 0)
            {
                return changed
                    && ReadAbs(ref r, s.PositionLimit, q.PositionBits, out c.Px) && ReadAbs(ref r, s.PositionLimit, q.PositionBits, out c.Py) && ReadAbs(ref r, s.PositionLimit, q.PositionBits, out c.Pz)
                    && ReadRotationAbs(ref r, ref c, in s, in q)
                    && ReadAbs(ref r, s.LinearLimit, q.LinearBits, out c.Lx) && ReadAbs(ref r, s.LinearLimit, q.LinearBits, out c.Ly) && ReadAbs(ref r, s.LinearLimit, q.LinearBits, out c.Lz)
                    && ReadAbs(ref r, s.AngularLimit, q.AngularBits, out c.Ax) && ReadAbs(ref r, s.AngularLimit, q.AngularBits, out c.Ay) && ReadAbs(ref r, s.AngularLimit, q.AngularBits, out c.Az);
            }

            if (!changed) return true;
            if (!r.ReadBit(out bool pos)) return false;
            if (pos)
            {
                Lead(in b, tick, in s, in q, out int px, out int py, out int pz);
                if (!ReadTriple(ref r, px, py, pz, s.PositionLimit, q.PositionBits, out c.Px, out c.Py, out c.Pz)) return false;
            }

            if (!r.ReadBit(out bool rot)) return false;
            if (rot)
            {
                if (!r.ReadBit(out bool delta)) return false;
                if (delta)
                {
                    if (!ReadDelta(ref r, b.Ra, s.RotationLimit, out c.Ra) || !ReadDelta(ref r, b.Rb, s.RotationLimit, out c.Rb) || !ReadDelta(ref r, b.Rc, s.RotationLimit, out c.Rc)) return false;
                }
                else if (!ReadRotationAbs(ref r, ref c, in s, in q)) return false;
            }

            if (!r.ReadBit(out bool lin)) return false;
            if (lin && !ReadTriple(ref r, b.Lx, b.Ly, b.Lz, s.LinearLimit, q.LinearBits, out c.Lx, out c.Ly, out c.Lz)) return false;
            if (!r.ReadBit(out bool ang)) return false;
            return !ang || ReadTriple(ref r, b.Ax, b.Ay, b.Az, s.AngularLimit, q.AngularBits, out c.Ax, out c.Ay, out c.Az);
        }
    }
}
