using System;
using System.Runtime.CompilerServices;
#if NET
using System.Numerics;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    public static unsafe class SnapshotDelta
    {
        public const uint Magic = 0x31445950u;
        public const int HeaderBytes = 24;
        public const int MaxLength = 0x48000000;
        const ulong Ones = 0x0101010101010101UL;

        const int Reach = 256;
        const int Margin = 16;
        const int Trigger = 4;
        const int Cap = 64;
        const int Backoff = 16;
        const int MaxBackoff = 32;

        struct Source
        {
            public byte* Cur;
            public byte* Base;
            public ulong* C;
            public ulong* B;
            public long CurLen;
            public long BaseLen;
            public long W;
            public long CFull;
            public long Shift;
            public long Lo;
            public long Hi;
            public long PreEnd;
            public long PostStart;
        }

        public static int MaxEncodedSize(int length)
        {
            if (length < 0 || length > MaxLength) return -1;
            long w = ((long)length + 7) >> 3;
            return (int)(HeaderBytes + 16 + 14 * w);
        }

        public static int DecodedLength(byte* delta, int deltaLength)
        {
            if (delta == null || deltaLength < HeaderBytes || *(uint*)delta != Magic || *(uint*)(delta + 12) != 0u) return -1;
            int n = *(int*)(delta + 4);
            return n < 0 || n > MaxLength ? -1 : n;
        }

        public static int Encode(byte* baseline, int baselineLength, byte* current, int currentLength, byte* dst) => Run(baseline, baselineLength, current, currentLength, dst, true);

        public static int EncodeScalar(byte* baseline, int baselineLength, byte* current, int currentLength, byte* dst) => Run(baseline, baselineLength, current, currentLength, dst, false);

        public static int Decode(byte* baseline, int baselineLength, byte* delta, int deltaLength, byte* dst, int dstLength) => Rebuild(baseline, baselineLength, delta, deltaLength, dst, dstLength, true);

        public static int DecodeScalar(byte* baseline, int baselineLength, byte* delta, int deltaLength, byte* dst, int dstLength) => Rebuild(baseline, baselineLength, delta, deltaLength, dst, dstLength, false);

        [SkipLocalsInit]
        static int Run(byte* baseline, int baselineLength, byte* current, int currentLength, byte* dst, bool vector)
        {
            if (dst == null || currentLength < 0 || currentLength > MaxLength || baselineLength < 0) return -1;
            if ((current == null && currentLength > 0) || (baseline == null && baselineLength > 0)) return -1;
            Source s;
            s.Cur = current;
            s.Base = baseline;
            s.C = (ulong*)current;
            s.B = null;
            s.CurLen = currentLength;
            s.BaseLen = baselineLength;
            s.W = (s.CurLen + 7) >> 3;
            s.CFull = s.CurLen >> 3;
            s.Shift = 0;
            s.Lo = s.Hi = s.PreEnd = s.PostStart = 0;
            Align(ref s, 0);
            *(uint*)dst = Magic;
            *(int*)(dst + 4) = currentLength;
            *(int*)(dst + 8) = baselineLength;
            *(uint*)(dst + 12) = 0u;
            *(ulong*)(dst + 16) = PyHash.Of(current, currentLength);
            byte* o = dst + HeaderBytes;
            long k = 0, next = 0, backoff = Backoff;
            while (k < s.W)
            {
                long nz = NextNonZero(ref s, k, vector);
                if (nz == s.W)
                {
                    o = Varint(o, (uint)((nz - k) << 1));
                    *o++ = 0;
                    break;
                }
                long end = RunEnd(ref s, nz);
                long moved = 0;
                if (end - nz >= Trigger && nz >= next && s.BaseLen >= 64)
                {
                    moved = Resync(ref s, nz, vector);
                    if (moved == 0)
                    {
                        next = nz + backoff;
                        if (backoff < MaxBackoff) backoff <<= 1;
                    }
                    else
                    {
                        backoff = Backoff;
                        Align(ref s, s.Shift + moved);
                        end = Get(ref s, nz) == 0UL ? nz : RunEnd(ref s, nz);
                    }
                }
                o = Varint(o, (uint)((nz - k) << 1) + (moved != 0 ? 1u : 0u));
                if (moved != 0) o = Varint(o, (uint)((moved << 1) ^ (moved >> 63)));
                o = Varint(o, (uint)(end - nz));
                o = Literals(ref s, nz, end, o, vector);
                k = end;
            }
            return (int)(o - dst);
        }

        static long FloorDiv8(long v) => v >= 0 ? v >> 3 : -((-v + 7) >> 3);

        static void Align(ref Source s, long shift)
        {
            s.Shift = shift;
            s.B = (ulong*)(s.Base + shift);
            long lo = shift >= 0 ? 0 : (-shift + 7) >> 3;
            long hi = FloorDiv8(s.BaseLen - shift);
            if (hi > s.CFull) hi = s.CFull;
            if (hi < lo || s.BaseLen == 0) hi = lo;
            s.Lo = lo;
            s.Hi = hi;
            long pre = shift < 0 ? (-shift) >> 3 : 0;
            s.PreEnd = pre < s.CFull ? pre : s.CFull;
            long post = -FloorDiv8(shift - s.BaseLen);
            s.PostStart = post > 0 ? post : 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static byte* Varint(byte* o, uint v)
        {
            while (v >= 0x80u)
            {
                *o++ = (byte)(v | 0x80u);
                v >>= 7;
            }
            *o++ = (byte)v;
            return o;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool ReadVarint(ref byte* p, byte* end, out long v)
        {
            v = 0;
            for (int shift = 0; shift < 35; shift += 7)
            {
                if (p >= end) return false;
                uint b = *p++;
                v |= (long)(b & 0x7Fu) << shift;
                if (b < 0x80u) return shift < 28 || b < 0x10u;
            }
            return false;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong Partial(byte* p, long n)
        {
            if (n > 8) n = 8;
            ulong v = 0;
            for (int j = 0; j < n; j++) v |= (ulong)p[j] << (j << 3);
            return v;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong BaseBytes(byte* b, long len, long at, long n)
        {
            if (at >= len || at + n <= 0) return 0UL;
            ulong v = 0;
            for (int j = 0; j < n; j++)
            {
                long i = at + j;
                if (i >= 0 && i < len) v |= (ulong)b[i] << (j << 3);
            }
            return v;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong Get(ref Source s, long k)
        {
            if (k >= s.Lo && k < s.Hi) return s.C[k] ^ s.B[k];
            long off = k << 3, n = s.CurLen - off;
            if (n > 8) n = 8;
            ulong c = n == 8 ? s.C[k] : Partial(s.Cur + off, n);
            return c ^ BaseBytes(s.Base, s.BaseLen, off + s.Shift, n);
        }

        static long NextNonZero(ref Source s, long k, bool vector)
        {
            while (k < s.W)
            {
                if (k >= s.Lo && k < s.Hi)
                {
                    k = ScanXor(s.C, s.B, k, s.Hi, vector);
                    if (k < s.Hi) return k;
                    continue;
                }
                if (k < s.PreEnd)
                {
                    k = ScanOne(s.C, k, s.PreEnd, vector);
                    if (k < s.PreEnd) return k;
                    continue;
                }
                if (k >= s.PostStart && k < s.CFull)
                {
                    k = ScanOne(s.C, k, s.CFull, vector);
                    if (k < s.CFull) return k;
                    continue;
                }
                if (Get(ref s, k) != 0UL) return k;
                k++;
            }
            return s.W;
        }

        static long Resync(ref Source s, long k, bool vector)
        {
            if (k + 8 > s.CFull) return 0;
            int nz = 0;
            for (long i = k; i < k + 8; i++) nz += Pop8(Mask(Get(ref s, i)));
            int best = 64 - nz + Margin - 1;
            if (best >= 64) return 0;
            long at = (k << 3) + s.Shift, lo = at - Reach, hi = at + Reach;
            if (lo < 0) lo = 0;
            if (hi > s.BaseLen - 64) hi = s.BaseLen - 64;
            byte* cur = s.Cur + (k << 3), bas = s.Base;
            long found = 0;
#if NET
            if (vector && Vector256.IsHardwareAccelerated)
            {
                var c0 = Vector256.Load(cur);
                var c1 = Vector256.Load(cur + 32);
                for (long d = 4; d <= Reach; d += 4)
                {
                    long a = at - d;
                    if (a >= lo && a <= hi)
                    {
                        int z = BitOperations.PopCount(Vector256.Equals(Vector256.Load(bas + a) ^ c0, Vector256<byte>.Zero).ExtractMostSignificantBits())
                            + BitOperations.PopCount(Vector256.Equals(Vector256.Load(bas + a + 32) ^ c1, Vector256<byte>.Zero).ExtractMostSignificantBits());
                        if (z > best)
                        {
                            best = z;
                            found = -d;
                        }
                    }
                    a = at + d;
                    if (a >= lo && a <= hi)
                    {
                        int z = BitOperations.PopCount(Vector256.Equals(Vector256.Load(bas + a) ^ c0, Vector256<byte>.Zero).ExtractMostSignificantBits())
                            + BitOperations.PopCount(Vector256.Equals(Vector256.Load(bas + a + 32) ^ c1, Vector256<byte>.Zero).ExtractMostSignificantBits());
                        if (z > best)
                        {
                            best = z;
                            found = d;
                        }
                    }
                    if (best == 64) break;
                }
                return found;
            }
#endif
            for (long d = 4; d <= Reach; d += 4)
            {
                long a = at - d;
                if (a >= lo && a <= hi)
                {
                    int z = Zeros(cur, bas + a);
                    if (z > best)
                    {
                        best = z;
                        found = -d;
                    }
                }
                a = at + d;
                if (a >= lo && a <= hi)
                {
                    int z = Zeros(cur, bas + a);
                    if (z > best)
                    {
                        best = z;
                        found = d;
                    }
                }
                if (best == 64) break;
            }
            return found;
        }

        static long RunEnd(ref Source s, long k)
        {
            long j = k + 1, cap = k + Cap < s.W ? k + Cap : s.W;
            while (j < cap)
            {
                if (Get(ref s, j) != 0UL)
                {
                    j++;
                    continue;
                }
                if (j + 1 == s.W) return s.W;
                if (Get(ref s, j + 1) == 0UL) return j;
                j += 2;
            }
            return j < cap ? j : cap;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Zeros(byte* cur, byte* bas)
        {
            int nz = 0;
            for (int i = 0; i < 64; i += 8) nz += Pop8(Mask(*(ulong*)(cur + i) ^ *(ulong*)(bas + i)));
            return 64 - nz;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static uint Mask(ulong x)
        {
            ulong t = x | (x >> 4);
            t |= t >> 2;
            t |= t >> 1;
            t &= Ones;
            return (uint)((t * 0x0102040810204080UL) >> 56);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Pop8(uint m)
        {
            m -= (m >> 1) & 0x55u;
            m = (m & 0x33u) + ((m >> 2) & 0x33u);
            return (int)((m + (m >> 4)) & 0x0Fu);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static byte* Pack(byte* o, ulong x, bool vector)
        {
            uint m = Mask(x);
            *o++ = (byte)m;
#if NET
            if (vector && Bmi2.X64.IsSupported)
            {
                *(ulong*)o = Bmi2.X64.ParallelBitExtract(x, Bmi2.X64.ParallelBitDeposit(m, Ones) * 0xFFUL);
                return o + BitOperations.PopCount(m);
            }
#endif
            for (int j = 0; j < 64; j += 8)
            {
                byte v = (byte)(x >> j);
                *o = v;
                o += v != 0 ? 1 : 0;
            }
            return o;
        }

        static byte* Literals(ref Source s, long k, long end, byte* o, bool vector)
        {
            ulong* c = s.C, b = s.B;
            while (k < end)
            {
                if (k >= s.Lo && k < s.Hi)
                {
                    long fast = end < s.Hi ? end : s.Hi;
                    for (; k < fast; k++) o = Pack(o, c[k] ^ b[k], vector);
                    continue;
                }
                o = Pack(o, Get(ref s, k), vector);
                k++;
            }
            return o;
        }

        static long ScanXor(ulong* c, ulong* b, long k, long end, bool vector)
        {
#if NET
            if (vector && Vector256.IsHardwareAccelerated)
            {
                for (; k + 8 <= end; k += 8)
                {
                    var x0 = Vector256.Load(c + k) ^ Vector256.Load(b + k);
                    var x1 = Vector256.Load(c + k + 4) ^ Vector256.Load(b + k + 4);
                    if (!Vector256.EqualsAll(x0 | x1, Vector256<ulong>.Zero))
                    {
                        uint m = ~Vector256.Equals(x0, Vector256<ulong>.Zero).ExtractMostSignificantBits() & 0xFu;
                        if (m != 0u) return k + BitOperations.TrailingZeroCount(m);
                        m = ~Vector256.Equals(x1, Vector256<ulong>.Zero).ExtractMostSignificantBits() & 0xFu;
                        return k + 4 + BitOperations.TrailingZeroCount(m);
                    }
                }
            }
            else if (vector && Vector128.IsHardwareAccelerated)
            {
                for (; k + 2 <= end; k += 2)
                {
                    var x = Vector128.Load(c + k) ^ Vector128.Load(b + k);
                    if (!Vector128.EqualsAll(x, Vector128<ulong>.Zero)) return (c[k] ^ b[k]) != 0UL ? k : k + 1;
                }
            }
#endif
            for (; k < end; k++)
                if ((c[k] ^ b[k]) != 0UL) return k;
            return end;
        }

        static long ScanOne(ulong* c, long k, long end, bool vector)
        {
#if NET
            if (vector && Vector256.IsHardwareAccelerated)
            {
                for (; k + 8 <= end; k += 8)
                {
                    var x0 = Vector256.Load(c + k);
                    var x1 = Vector256.Load(c + k + 4);
                    if (!Vector256.EqualsAll(x0 | x1, Vector256<ulong>.Zero))
                    {
                        uint m = ~Vector256.Equals(x0, Vector256<ulong>.Zero).ExtractMostSignificantBits() & 0xFu;
                        if (m != 0u) return k + BitOperations.TrailingZeroCount(m);
                        m = ~Vector256.Equals(x1, Vector256<ulong>.Zero).ExtractMostSignificantBits() & 0xFu;
                        return k + 4 + BitOperations.TrailingZeroCount(m);
                    }
                }
            }
            else if (vector && Vector128.IsHardwareAccelerated)
            {
                for (; k + 2 <= end; k += 2)
                {
                    var x = Vector128.Load(c + k);
                    if (!Vector128.EqualsAll(x, Vector128<ulong>.Zero)) return c[k] != 0UL ? k : k + 1;
                }
            }
#endif
            for (; k < end; k++)
                if (c[k] != 0UL) return k;
            return end;
        }

        static void CopyBase(byte* baseline, long baseLen, byte* dst, long from, long to, long shift)
        {
            long a = from + shift > 0 ? from : -shift;
            long b = to + shift < baseLen ? to : baseLen - shift;
            if (a > to) a = to;
            if (b < from) b = from;
            if (a < b)
            {
                if (from < a) new Span<byte>(dst + from, (int)(a - from)).Clear();
                Buffer.MemoryCopy(baseline + a + shift, dst + a, b - a, b - a);
                if (b < to) new Span<byte>(dst + b, (int)(to - b)).Clear();
            }
            else if (from < to) new Span<byte>(dst + from, (int)(to - from)).Clear();
        }

        [SkipLocalsInit]
        static int Rebuild(byte* baseline, int baselineLength, byte* delta, int deltaLength, byte* dst, int dstLength, bool vector)
        {
            if (baselineLength < 0 || dstLength < 0 || (baseline == null && baselineLength > 0)) return -1;
            int curLen = DecodedLength(delta, deltaLength);
            if (curLen < 0 || curLen > dstLength || *(int*)(delta + 8) != baselineLength) return -1;
            if (dst == null && curLen > 0) return -1;
            if (curLen > 0 && baselineLength > 0 && dst < baseline + baselineLength && baseline < dst + curLen) return -1;
            ulong hash = *(ulong*)(delta + 16);
            byte* p = delta + HeaderBytes, end = delta + deltaLength;
            long len = curLen, baseLen = baselineLength, w = (len + 7) >> 3, k = 0, shift = 0;
            int tail = (int)(len & 7);
            uint tailBad = tail == 0 ? 0u : 0xFFu & ~((1u << tail) - 1u);
            while (k < w)
            {
                if (!ReadVarint(ref p, end, out long h)) return -1;
                long z = h >> 1, moved = 0;
                if ((h & 1) != 0)
                {
                    if (!ReadVarint(ref p, end, out long m)) return -1;
                    moved = (m >> 1) ^ -(m & 1);
                    if (moved == 0) return -1;
                }
                if (!ReadVarint(ref p, end, out long l)) return -1;
                if ((z + l == 0 && moved == 0) || z > w - k || l > w - k - z) return -1;
                if (z > 0)
                {
                    long to = (k + z) << 3;
                    CopyBase(baseline, baseLen, dst, k << 3, to < len ? to : len, shift);
                    k += z;
                }
                shift += moved;
                if (shift > int.MaxValue || shift < int.MinValue) return -1;
                for (long e = k + l; k < e; k++)
                {
                    if (p >= end) return -1;
                    uint m = *p++;
                    int n = Pop8(m);
                    if (end - p < n) return -1;
                    ulong x;
#if NET
                    if (vector && Bmi2.X64.IsSupported && end - p >= 8) x = Bmi2.X64.ParallelBitDeposit(*(ulong*)p, Bmi2.X64.ParallelBitDeposit(m, Ones) * 0xFFUL);
                    else
#endif
                    {
                        x = 0UL;
                        byte* q = p;
                        for (int j = 0; j < 8; j++)
                            if (((m >> j) & 1u) != 0u) x |= (ulong)(*q++) << (j << 3);
                    }
                    p += n;
                    long off = k << 3, at = off + shift;
                    if (off + 8 <= len)
                    {
                        if (at >= 0 && at + 8 <= baseLen) *(ulong*)(dst + off) = *(ulong*)(baseline + at) ^ x;
                        else *(ulong*)(dst + off) = BaseBytes(baseline, baseLen, at, 8) ^ x;
                    }
                    else
                    {
                        if ((m & tailBad) != 0u) return -1;
                        ulong v = BaseBytes(baseline, baseLen, at, tail) ^ x;
                        for (int j = 0; j < tail; j++) dst[off + j] = (byte)(v >> (j << 3));
                    }
                }
            }
            if (p != end) return -1;
            return PyHash.Of(dst, len) == hash ? curLen : -1;
        }
    }
}
