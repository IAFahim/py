using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    public static unsafe class PyHash
    {
        public const int Lanes = 8;
        public const int BlockBytes = 64;
        public const ulong Step = 0x9E3779B97F4A7C15UL;
        const ulong P1 = 0x9E3779B185EBCA87UL;

        public static ulong Init(int lane) => lane switch
        {
            0 => 0x00000000C2B2AE3DUL,
            1 => 0x9E3779B185EBCA87UL,
            2 => 0xC2B2AE3D27D4EB4FUL,
            3 => 0x165667B19E3779F9UL,
            4 => 0x85EBCA77C2B2AE63UL,
            5 => 0x0000000085EBCA77UL,
            6 => 0x27D4EB2F165667C5UL,
            _ => 0x000000009E3779B1UL
        };

        public static ulong Secret(int lane) => lane switch
        {
            0 => 0xE220A8397B1DCDAFUL,
            1 => 0x6E789E6AA1B965F4UL,
            2 => 0x06C45D188009454FUL,
            3 => 0xF88BB8A8724C81ECUL,
            4 => 0x1B39896A51A8749BUL,
            5 => 0x53CB9F0C747EA2EAUL,
            6 => 0x2C829ABE1F4532E1UL,
            _ => 0xC584133AC916AB3CUL
        };

        public static void Start(ulong* acc)
        {
            for (int j = 0; j < Lanes; j++) acc[j] = Init(j);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ulong Mix(ulong h)
        {
            h ^= h >> 33;
            h *= 0xFF51AFD7ED558CCDUL;
            h ^= h >> 33;
            h *= 0xC4CEB9FE1A85EC53UL;
            h ^= h >> 33;
            return h;
        }

        public static ulong Finish(ulong* acc, long bytes)
        {
            ulong h = (ulong)bytes * P1;
            for (int j = 0; j < Lanes; j++) h = Mix(h ^ acc[j]);
            return h;
        }

        [SkipLocalsInit]
        public static ulong Of(byte* p, long bytes)
        {
            ulong* acc = stackalloc ulong[Lanes];
            Start(acc);
            long full = bytes / BlockBytes;
            Blocks(acc, p, full, 0);
            Tail(acc, p + full * BlockBytes, bytes - full * BlockBytes, (ulong)full);
            return Finish(acc, bytes);
        }

        [SkipLocalsInit]
        public static void Tail(ulong* acc, byte* p, long bytes, ulong block)
        {
            if (bytes <= 0) return;
            ulong* t = stackalloc ulong[Lanes];
            for (int j = 0; j < Lanes; j++) t[j] = 0;
            Buffer.MemoryCopy(p, t, BlockBytes, bytes);
            Blocks(acc, (byte*)t, 1, block);
        }

        public static void Blocks(ulong* acc, byte* p, long blocks, ulong first)
        {
#if NET
#if !UNITY_5_3_OR_NEWER
            if (Avx512F.IsSupported && Vector512.IsHardwareAccelerated)
            {
                Blocks512(acc, p, blocks, first);
                return;
            }
#endif
            if (Avx2.IsSupported) Blocks256(acc, p, blocks, first);
            else if (Sse2.IsSupported) Blocks128(acc, p, blocks, first);
#if !UNITY_5_3_OR_NEWER
            else if (AdvSimd.IsSupported) BlocksNeon(acc, p, blocks, first);
#endif
            else BlocksScalar(acc, p, blocks, first);
#else
            BlocksScalar(acc, p, blocks, first);
#endif
        }

        [SkipLocalsInit]
        public static void BlocksScalar(ulong* acc, byte* p, long blocks, ulong first)
        {
            ulong a0 = acc[0], a1 = acc[1], a2 = acc[2], a3 = acc[3], a4 = acc[4], a5 = acc[5], a6 = acc[6], a7 = acc[7];
            ulong o = first * Step;
            ulong s0 = Secret(0) + o, s1 = Secret(1) + o, s2 = Secret(2) + o, s3 = Secret(3) + o;
            ulong s4 = Secret(4) + o, s5 = Secret(5) + o, s6 = Secret(6) + o, s7 = Secret(7) + o;
            ulong* d = (ulong*)p;
            for (long b = 0; b < blocks; b++, d += Lanes)
            {
                ulong d0 = d[0], d1 = d[1], d2 = d[2], d3 = d[3], d4 = d[4], d5 = d[5], d6 = d[6], d7 = d[7];
                ulong k0 = d0 ^ s0, k1 = d1 ^ s1, k2 = d2 ^ s2, k3 = d3 ^ s3, k4 = d4 ^ s4, k5 = d5 ^ s5, k6 = d6 ^ s6, k7 = d7 ^ s7;
                a0 += (k0 & 0xFFFFFFFFUL) * (k0 >> 32) + d1;
                a1 += (k1 & 0xFFFFFFFFUL) * (k1 >> 32) + d0;
                a2 += (k2 & 0xFFFFFFFFUL) * (k2 >> 32) + d3;
                a3 += (k3 & 0xFFFFFFFFUL) * (k3 >> 32) + d2;
                a4 += (k4 & 0xFFFFFFFFUL) * (k4 >> 32) + d5;
                a5 += (k5 & 0xFFFFFFFFUL) * (k5 >> 32) + d4;
                a6 += (k6 & 0xFFFFFFFFUL) * (k6 >> 32) + d7;
                a7 += (k7 & 0xFFFFFFFFUL) * (k7 >> 32) + d6;
                s0 += Step;
                s1 += Step;
                s2 += Step;
                s3 += Step;
                s4 += Step;
                s5 += Step;
                s6 += Step;
                s7 += Step;
            }
            acc[0] = a0;
            acc[1] = a1;
            acc[2] = a2;
            acc[3] = a3;
            acc[4] = a4;
            acc[5] = a5;
            acc[6] = a6;
            acc[7] = a7;
        }

#if NET
#if !UNITY_5_3_OR_NEWER
        [SkipLocalsInit]
        public static void Blocks512(ulong* acc, byte* p, long blocks, ulong first)
        {
            ulong o = first * Step;
            var a = Avx512F.LoadVector512(acc);
            var s = Vector512.Create(Secret(0), Secret(1), Secret(2), Secret(3), Secret(4), Secret(5), Secret(6), Secret(7)) + Vector512.Create(o);
            var g = Vector512.Create(Step);
            ulong* d = (ulong*)p;
            for (long b = 0; b < blocks; b++, d += Lanes)
            {
                var v = Avx512F.LoadVector512(d);
                var k = Avx512F.Xor(v, s);
                var m = Avx512F.Multiply(k.AsUInt32(), Avx512F.ShiftRightLogical(k, 32).AsUInt32());
                var w = Avx512F.Shuffle(v.AsUInt32(), 0x4E).AsUInt64();
                a = Avx512F.Add(a, Avx512F.Add(m, w));
                s = Avx512F.Add(s, g);
            }
            Avx512F.Store(acc, a);
        }
#endif

        [SkipLocalsInit]
        public static void Blocks256(ulong* acc, byte* p, long blocks, ulong first)
        {
            ulong o = first * Step;
            var a0 = Avx.LoadVector256(acc);
            var a1 = Avx.LoadVector256(acc + 4);
            var g = Vector256.Create(Step);
            var s0 = Vector256.Create(Secret(0) + o, Secret(1) + o, Secret(2) + o, Secret(3) + o);
            var s1 = Vector256.Create(Secret(4) + o, Secret(5) + o, Secret(6) + o, Secret(7) + o);
            ulong* d = (ulong*)p;
            for (long b = 0; b < blocks; b++, d += Lanes)
            {
                var v0 = Avx.LoadVector256(d);
                var v1 = Avx.LoadVector256(d + 4);
                var k0 = Avx2.Xor(v0, s0);
                var k1 = Avx2.Xor(v1, s1);
                var m0 = Avx2.Multiply(k0.AsUInt32(), Avx2.ShiftRightLogical(k0, 32).AsUInt32());
                var m1 = Avx2.Multiply(k1.AsUInt32(), Avx2.ShiftRightLogical(k1, 32).AsUInt32());
                var w0 = Avx2.Shuffle(v0.AsUInt32(), 0x4E).AsUInt64();
                var w1 = Avx2.Shuffle(v1.AsUInt32(), 0x4E).AsUInt64();
                a0 = Avx2.Add(a0, Avx2.Add(m0, w0));
                a1 = Avx2.Add(a1, Avx2.Add(m1, w1));
                s0 = Avx2.Add(s0, g);
                s1 = Avx2.Add(s1, g);
            }
            Avx.Store(acc, a0);
            Avx.Store(acc + 4, a1);
        }

        [SkipLocalsInit]
        public static void Blocks128(ulong* acc, byte* p, long blocks, ulong first)
        {
            ulong o = first * Step;
            var a0 = Sse2.LoadVector128(acc);
            var a1 = Sse2.LoadVector128(acc + 2);
            var a2 = Sse2.LoadVector128(acc + 4);
            var a3 = Sse2.LoadVector128(acc + 6);
            var g = Vector128.Create(Step);
            var s0 = Vector128.Create(Secret(0) + o, Secret(1) + o);
            var s1 = Vector128.Create(Secret(2) + o, Secret(3) + o);
            var s2 = Vector128.Create(Secret(4) + o, Secret(5) + o);
            var s3 = Vector128.Create(Secret(6) + o, Secret(7) + o);
            ulong* d = (ulong*)p;
            for (long b = 0; b < blocks; b++, d += Lanes)
            {
                a0 = Lane128(a0, Sse2.LoadVector128(d), s0);
                a1 = Lane128(a1, Sse2.LoadVector128(d + 2), s1);
                a2 = Lane128(a2, Sse2.LoadVector128(d + 4), s2);
                a3 = Lane128(a3, Sse2.LoadVector128(d + 6), s3);
                s0 = Sse2.Add(s0, g);
                s1 = Sse2.Add(s1, g);
                s2 = Sse2.Add(s2, g);
                s3 = Sse2.Add(s3, g);
            }
            Sse2.Store(acc, a0);
            Sse2.Store(acc + 2, a1);
            Sse2.Store(acc + 4, a2);
            Sse2.Store(acc + 6, a3);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<ulong> Lane128(Vector128<ulong> a, Vector128<ulong> v, Vector128<ulong> s)
        {
            var k = Sse2.Xor(v, s);
            var m = Sse2.Multiply(k.AsUInt32(), Sse2.ShiftRightLogical(k, 32).AsUInt32());
            var w = Sse2.Shuffle(v.AsUInt32(), 0x4E).AsUInt64();
            return Sse2.Add(a, Sse2.Add(m, w));
        }

#if !UNITY_5_3_OR_NEWER
        [SkipLocalsInit]
        public static void BlocksNeon(ulong* acc, byte* p, long blocks, ulong first)
        {
            ulong o = first * Step;
            var a0 = AdvSimd.LoadVector128(acc);
            var a1 = AdvSimd.LoadVector128(acc + 2);
            var a2 = AdvSimd.LoadVector128(acc + 4);
            var a3 = AdvSimd.LoadVector128(acc + 6);
            var g = Vector128.Create(Step);
            var s0 = Vector128.Create(Secret(0) + o, Secret(1) + o);
            var s1 = Vector128.Create(Secret(2) + o, Secret(3) + o);
            var s2 = Vector128.Create(Secret(4) + o, Secret(5) + o);
            var s3 = Vector128.Create(Secret(6) + o, Secret(7) + o);
            ulong* d = (ulong*)p;
            for (long b = 0; b < blocks; b++, d += Lanes)
            {
                a0 = LaneNeon(a0, AdvSimd.LoadVector128(d), s0);
                a1 = LaneNeon(a1, AdvSimd.LoadVector128(d + 2), s1);
                a2 = LaneNeon(a2, AdvSimd.LoadVector128(d + 4), s2);
                a3 = LaneNeon(a3, AdvSimd.LoadVector128(d + 6), s3);
                s0 = AdvSimd.Add(s0, g);
                s1 = AdvSimd.Add(s1, g);
                s2 = AdvSimd.Add(s2, g);
                s3 = AdvSimd.Add(s3, g);
            }
            AdvSimd.Store(acc, a0);
            AdvSimd.Store(acc + 2, a1);
            AdvSimd.Store(acc + 4, a2);
            AdvSimd.Store(acc + 6, a3);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<ulong> LaneNeon(Vector128<ulong> a, Vector128<ulong> v, Vector128<ulong> s)
        {
            var k = AdvSimd.Xor(v, s);
            var m = AdvSimd.MultiplyWideningLower(AdvSimd.ExtractNarrowingLower(k), AdvSimd.ShiftRightLogicalNarrowingLower(k, 32));
            var w = AdvSimd.ExtractVector128(v, v, 1);
            return AdvSimd.Add(a, AdvSimd.Add(m, w));
        }
#endif
#endif
    }
}
