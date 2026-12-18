using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    [StructLayout(LayoutKind.Sequential, Size = 64)]
    public struct BodyState
    {
        public V3 V;
        public float InvMass;
        public V3 W;
        public float Pad0;
        public V3 Dp;
        public float Pad1;
        public V3 Th;
        public float Pad2;
    }

    [StructLayout(LayoutKind.Sequential, Size = 2688)]
    public unsafe struct ContactBlock
    {
        public const int Lanes = 8;
        public const int Shift = 3;
        public const int Mask = 7;
        public const int Points = 4;
        public const int Slots = Lanes * Points;
        public const int Cold = Slots + Lanes;
        public fixed int A[8];
        public fixed int B[8];
        public fixed float Nx[8];
        public fixed float Ny[8];
        public fixed float Nz[8];
        public fixed float T1x[8];
        public fixed float T1y[8];
        public fixed float T1z[8];
        public fixed float MA[8];
        public fixed float MB[8];
        public fixed float IA[48];
        public fixed float IB[48];
        public fixed float Friction[8];
        public fixed int Count[8];
        public fixed float RAx[32];
        public fixed float RAy[32];
        public fixed float RAz[32];
        public fixed float RBx[32];
        public fixed float RBy[32];
        public fixed float RBz[32];
        public fixed float Sep[32];
        public fixed float NMass[32];
        public fixed float T1Mass[32];
        public fixed float T2Mass[32];
        public fixed float Nimp[32];
        public fixed float T1imp[32];
        public fixed float T2imp[32];
        public fixed float MaxN[32];
        public fixed float TotalN[32];
    }

    public struct SoftParams
    {
        public float BiasRate;
        public float MassScale;
        public float ImpulseScale;
        public float StiffBiasRate;
        public float StiffMassScale;
        public float StiffImpulseScale;
        public float InvH;
        public float Pushout;
    }

    public static unsafe class ContactSolver
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 Sym(float* i, int l, V3 v) => new V3(
            i[l] * v.x + i[8 + l] * v.y + i[16 + l] * v.z,
            i[8 + l] * v.x + i[24 + l] * v.y + i[32 + l] * v.z,
            i[16 + l] * v.x + i[32 + l] * v.y + i[40 + l] * v.z);

        public static void ZeroLane(ContactBlock* c, int l)
        {
            c->A[l] = 0;
            c->B[l] = 0;
            c->Nx[l] = c->Ny[l] = c->Nz[l] = 0f;
            c->T1x[l] = c->T1y[l] = c->T1z[l] = 0f;
            c->MA[l] = c->MB[l] = 0f;
            for (int k = 0; k < 6; k++)
            {
                c->IA[k * ContactBlock.Lanes + l] = 0f;
                c->IB[k * ContactBlock.Lanes + l] = 0f;
            }
            c->Friction[l] = 0f;
            c->Count[l] = 0;
            for (int q = 0; q < ContactBlock.Points; q++) ZeroPoint(c, q * ContactBlock.Lanes + l);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void ZeroPoint(ContactBlock* c, int s)
        {
            c->RAx[s] = c->RAy[s] = c->RAz[s] = 0f;
            c->RBx[s] = c->RBy[s] = c->RBz[s] = 0f;
            c->Sep[s] = c->NMass[s] = c->T1Mass[s] = c->T2Mass[s] = 0f;
            c->Nimp[s] = c->T1imp[s] = c->T2imp[s] = 0f;
            c->MaxN[s] = c->TotalN[s] = 0f;
        }

        [SkipLocalsInit]
        public static void WarmStartLanes(ContactBlock* blocks, int firstLane, int endLane, BodyState* st)
        {
            for (int li = firstLane; li < endLane; li++) WarmStartLane(blocks + (li >> ContactBlock.Shift), li & ContactBlock.Mask, st);
        }

        [SkipLocalsInit]
        public static void SolveLanes(ContactBlock* blocks, int firstLane, int endLane, BodyState* st, in SoftParams sp, bool useBias)
        {
            for (int li = firstLane; li < endLane; li++) SolveLane(blocks + (li >> ContactBlock.Shift), li & ContactBlock.Mask, st, sp, useBias);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int BlockPoints(ContactBlock* c)
        {
            int* k = c->Count;
            int a = k[0] > k[1] ? k[0] : k[1];
            int b = k[2] > k[3] ? k[2] : k[3];
            int d = k[4] > k[5] ? k[4] : k[5];
            int e = k[6] > k[7] ? k[6] : k[7];
            a = a > b ? a : b;
            d = d > e ? d : e;
            return a > d ? a : d;
        }

        public static void WarmStartLane(ContactBlock* c, int l, BodyState* st)
        {
            int np = BlockPoints(c);
            ref var SA = ref st[c->A[l]];
            ref var SB = ref st[c->B[l]];
            var vA = SA.V;
            var wA = SA.W;
            var vB = SB.V;
            var wB = SB.W;
            float mA = c->MA[l], mB = c->MB[l];
            var n = new V3(c->Nx[l], c->Ny[l], c->Nz[l]);
            var t1 = new V3(c->T1x[l], c->T1y[l], c->T1z[l]);
            var t2 = M.Cross(n, t1);
            for (int q = 0; q < np; q++)
            {
                int s = q * ContactBlock.Lanes + l;
                c->MaxN[s] = 0f;
                var rA = new V3(c->RAx[s], c->RAy[s], c->RAz[s]);
                var rB = new V3(c->RBx[s], c->RBy[s], c->RBz[s]);
                var P = n * c->Nimp[s] + t1 * c->T1imp[s] + t2 * c->T2imp[s];
                vA += P * mA;
                wA += Sym(c->IA, l, M.Cross(rA, P));
                vB -= P * mB;
                wB -= Sym(c->IB, l, M.Cross(rB, P));
            }
            if (mA > 0f)
            {
                SA.V = vA;
                SA.W = wA;
            }
            if (mB > 0f)
            {
                SB.V = vB;
                SB.W = wB;
            }
        }

        public static void SolveLane(ContactBlock* c, int l, BodyState* st, in SoftParams sp, bool useBias)
        {
            int np = BlockPoints(c);
            ref var SA = ref st[c->A[l]];
            ref var SB = ref st[c->B[l]];
            var vA = SA.V;
            var wA = SA.W;
            var vB = SB.V;
            var wB = SB.W;
            float mA = c->MA[l], mB = c->MB[l];
            var n = new V3(c->Nx[l], c->Ny[l], c->Nz[l]);
            var t1 = new V3(c->T1x[l], c->T1y[l], c->T1z[l]);
            var t2 = M.Cross(n, t1);
            float fr = c->Friction[l];
            bool stiff = mA == 0f || mB == 0f;
            float biasRate = stiff ? sp.StiffBiasRate : sp.BiasRate;
            float massScale = stiff ? sp.StiffMassScale : sp.MassScale;
            float impulseScale = stiff ? sp.StiffImpulseScale : sp.ImpulseScale;
            float dpn = M.Dot(n, SA.Dp - SB.Dp);
            var thA = SA.Th;
            var thB = SB.Th;
            for (int q = 0; q < np; q++)
            {
                int s = q * ContactBlock.Lanes + l;
                var rA = new V3(c->RAx[s], c->RAy[s], c->RAz[s]);
                var rB = new V3(c->RBx[s], c->RBy[s], c->RBz[s]);
                float maxF = fr * c->Nimp[s];
                var dv = (vA + M.Cross(wA, rA)) - (vB + M.Cross(wB, rB));
                float v1 = M.Dot(t1, dv);
                float v2 = M.Dot(t2, dv);
                float o1 = c->T1imp[s], o2 = c->T2imp[s];
                float n1 = o1 - c->T1Mass[s] * v1;
                float n2 = o2 - c->T2Mass[s] * v2;
                float l2 = n1 * n1 + n2 * n2;
                if (l2 > maxF * maxF)
                {
                    float k = maxF / MathF.Sqrt(l2);
                    n1 *= k;
                    n2 *= k;
                }
                float d1 = n1 - o1, d2 = n2 - o2;
                c->T1imp[s] = n1;
                c->T2imp[s] = n2;
                var P = t1 * d1 + t2 * d2;
                vA += P * mA;
                wA += Sym(c->IA, l, M.Cross(rA, P));
                vB -= P * mB;
                wB -= Sym(c->IB, l, M.Cross(rB, P));
            }
            for (int q = 0; q < np; q++)
            {
                int s = q * ContactBlock.Lanes + l;
                var rA = new V3(c->RAx[s], c->RAy[s], c->RAz[s]);
                var rB = new V3(c->RBx[s], c->RBy[s], c->RBz[s]);
                var angA = M.Cross(rA, n);
                var angB = M.Cross(rB, n);
                float sep = c->Sep[s] + dpn + M.Dot(thA, angA) - M.Dot(thB, angB);
                float bias = 0f, ms = 1f, isc = 0f;
                if (sep > 0f) bias = sep * sp.InvH;
                else if (useBias)
                {
                    bias = M.Max(biasRate * sep, -sp.Pushout);
                    ms = massScale;
                    isc = impulseScale;
                }
                float vn = M.Dot(n, vA - vB) + M.Dot(wA, angA) - M.Dot(wB, angB);
                float old = c->Nimp[s];
                float imp = -c->NMass[s] * ms * (vn + bias) - isc * old;
                float next = M.Max(old + imp, 0f);
                imp = next - old;
                c->Nimp[s] = next;
                c->MaxN[s] = M.Max(c->MaxN[s], imp);
                if (!useBias) c->TotalN[s] += next;
                vA += n * (imp * mA);
                wA += Sym(c->IA, l, angA) * imp;
                vB -= n * (imp * mB);
                wB -= Sym(c->IB, l, angB) * imp;
            }
            if (mA > 0f)
            {
                SA.V = vA;
                SA.W = wA;
            }
            if (mB > 0f)
            {
                SB.V = vB;
                SB.W = wB;
            }
        }

        public static void RestitutionLane(ContactBlock* c, int l, float* relVel, BodyState* st, float threshold)
        {
            float e = relVel[ContactBlock.Slots + l];
            if (e <= 0f) return;
            ref var SA = ref st[c->A[l]];
            ref var SB = ref st[c->B[l]];
            float mA = c->MA[l], mB = c->MB[l];
            var n = new V3(c->Nx[l], c->Ny[l], c->Nz[l]);
            var vA = SA.V;
            var wA = SA.W;
            var vB = SB.V;
            var wB = SB.W;
            for (int q = 0; q < ContactBlock.Points; q++)
            {
                int s = q * ContactBlock.Lanes + l;
                float rv = relVel[s];
                if (rv > -threshold || c->MaxN[s] <= 0f) continue;
                var rA = new V3(c->RAx[s], c->RAy[s], c->RAz[s]);
                var rB = new V3(c->RBx[s], c->RBy[s], c->RBz[s]);
                var angA = M.Cross(rA, n);
                var angB = M.Cross(rB, n);
                float vn = M.Dot(n, vA - vB) + M.Dot(wA, angA) - M.Dot(wB, angB);
                float old = c->Nimp[s];
                float imp = -c->NMass[s] * (vn + e * rv);
                float next = M.Max(old + imp, 0f);
                imp = next - old;
                c->Nimp[s] = next;
                c->TotalN[s] += imp;
                vA += n * (imp * mA);
                wA += Sym(c->IA, l, angA) * imp;
                vB -= n * (imp * mB);
                wB -= Sym(c->IB, l, angB) * imp;
            }
            if (mA > 0f)
            {
                SA.V = vA;
                SA.W = wA;
            }
            if (mB > 0f)
            {
                SB.V = vB;
                SB.W = wB;
            }
        }

#if NET
        public static bool SimdSupported => Vector128.IsHardwareAccelerated && (Sse.IsSupported || AdvSimd.Arm64.IsSupported);

        public static bool WideSupported => Vector256.IsHardwareAccelerated && Avx.IsSupported;

        struct W3
        {
            public Vector128<float> X;
            public Vector128<float> Y;
            public Vector128<float> Z;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public W3(Vector128<float> x, Vector128<float> y, Vector128<float> z)
            {
                X = x;
                Y = y;
                Z = z;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static W3 operator +(W3 a, W3 b) => new W3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static W3 operator -(W3 a, W3 b) => new W3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static W3 operator *(W3 a, Vector128<float> s) => new W3(a.X * s, a.Y * s, a.Z * s);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Dot(in W3 a, in W3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Cross(in W3 a, in W3 b) => new W3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> L(float* p) => Vector128.Load(p);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 LoadW3(float* x, float* y, float* z) => new W3(Vector128.Load(x), Vector128.Load(y), Vector128.Load(z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Sym(float* i, in W3 v) => new W3(
            L(i) * v.X + L(i + 8) * v.Y + L(i + 16) * v.Z,
            L(i + 8) * v.X + L(i + 24) * v.Y + L(i + 32) * v.Z,
            L(i + 16) * v.X + L(i + 32) * v.Y + L(i + 40) * v.Z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Max(Vector128<float> a, Vector128<float> b) => Vector128.ConditionalSelect(Vector128.GreaterThan(a, b), a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Transpose(Vector128<float> r0, Vector128<float> r1, Vector128<float> r2, Vector128<float> r3, out Vector128<float> c0, out Vector128<float> c1, out Vector128<float> c2, out Vector128<float> c3)
        {
            if (Sse.IsSupported)
            {
                var t0 = Sse.UnpackLow(r0, r1);
                var t1 = Sse.UnpackLow(r2, r3);
                var t2 = Sse.UnpackHigh(r0, r1);
                var t3 = Sse.UnpackHigh(r2, r3);
                c0 = Sse.MoveLowToHigh(t0, t1);
                c1 = Sse.MoveHighToLow(t1, t0);
                c2 = Sse.MoveLowToHigh(t2, t3);
                c3 = Sse.MoveHighToLow(t3, t2);
            }
            else
            {
                var t0 = AdvSimd.Arm64.ZipLow(r0, r1).AsDouble();
                var t1 = AdvSimd.Arm64.ZipLow(r2, r3).AsDouble();
                var t2 = AdvSimd.Arm64.ZipHigh(r0, r1).AsDouble();
                var t3 = AdvSimd.Arm64.ZipHigh(r2, r3).AsDouble();
                c0 = AdvSimd.Arm64.ZipLow(t0, t1).AsSingle();
                c1 = AdvSimd.Arm64.ZipHigh(t0, t1).AsSingle();
                c2 = AdvSimd.Arm64.ZipLow(t2, t3).AsSingle();
                c3 = AdvSimd.Arm64.ZipHigh(t2, t3).AsSingle();
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Gather(BodyState* st, int* idx, int offset)
        {
            Transpose(L((float*)(st + idx[0]) + offset), L((float*)(st + idx[1]) + offset), L((float*)(st + idx[2]) + offset), L((float*)(st + idx[3]) + offset), out var x, out var y, out var z, out _);
            return new W3(x, y, z);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Scatter(BodyState* st, int* idx, uint mask, in W3 v, Vector128<float> w, int offset)
        {
            Transpose(v.X, v.Y, v.Z, w, out var r0, out var r1, out var r2, out var r3);
            if ((mask & 1) != 0) r0.Store((float*)(st + idx[0]) + offset);
            if ((mask & 2) != 0) r1.Store((float*)(st + idx[1]) + offset);
            if ((mask & 4) != 0) r2.Store((float*)(st + idx[2]) + offset);
            if ((mask & 8) != 0) r3.Store((float*)(st + idx[3]) + offset);
        }

        [SkipLocalsInit]
        public static void WarmStartBlocks(ContactBlock* blocks, int first, int end, BodyState* st)
        {
            if (WideSupported) WarmStartWide(blocks, first, end, st);
            else WarmStartNarrow(blocks, first, end, st);
        }

        [SkipLocalsInit]
        public static void SolveBlocks(ContactBlock* blocks, int first, int end, BodyState* st, in SoftParams sp, bool useBias)
        {
            if (WideSupported) SolveWide(blocks, first, end, st, sp, useBias);
            else SolveNarrow(blocks, first, end, st, sp, useBias);
        }

        [SkipLocalsInit]
        internal static void WarmStartNarrow(ContactBlock* blocks, int first, int end, BodyState* st)
        {
            for (int b = first; b < end; b++)
            {
                for (int h = 0; h < ContactBlock.Lanes; h += 4) WarmStartHalf(blocks + b, h, st);
            }
        }

        [SkipLocalsInit]
        internal static void SolveNarrow(ContactBlock* blocks, int first, int end, BodyState* st, in SoftParams sp, bool useBias)
        {
            for (int b = first; b < end; b++)
            {
                for (int h = 0; h < ContactBlock.Lanes; h += 4) SolveHalf(blocks + b, h, st, sp, useBias);
            }
        }

        [SkipLocalsInit]
        static void WarmStartHalf(ContactBlock* c, int h, BodyState* st)
        {
            int* ia = c->A + h;
            int* ib = c->B + h;
            var vA = Gather(st, ia, 0);
            var wA = Gather(st, ia, 4);
            var vB = Gather(st, ib, 0);
            var wB = Gather(st, ib, 4);
            var mA = L(c->MA + h);
            var mB = L(c->MB + h);
            var n = LoadW3(c->Nx + h, c->Ny + h, c->Nz + h);
            var t1 = LoadW3(c->T1x + h, c->T1y + h, c->T1z + h);
            var t2 = Cross(n, t1);
            float* ia6 = c->IA + h;
            float* ib6 = c->IB + h;
            int qe = BlockPoints(c) * ContactBlock.Lanes;
            for (int q = h; q < qe; q += ContactBlock.Lanes)
            {
                Vector128<float>.Zero.Store(c->MaxN + q);
                var rA = LoadW3(c->RAx + q, c->RAy + q, c->RAz + q);
                var rB = LoadW3(c->RBx + q, c->RBy + q, c->RBz + q);
                var P = n * L(c->Nimp + q) + t1 * L(c->T1imp + q) + t2 * L(c->T2imp + q);
                vA += P * mA;
                wA += Sym(ia6, Cross(rA, P));
                vB -= P * mB;
                wB -= Sym(ib6, Cross(rB, P));
            }
            var zero = Vector128<float>.Zero;
            uint wa = Vector128.ExtractMostSignificantBits(Vector128.GreaterThan(mA, zero));
            uint wb = Vector128.ExtractMostSignificantBits(Vector128.GreaterThan(mB, zero));
            Scatter(st, ia, wa, vA, mA, 0);
            Scatter(st, ia, wa, wA, zero, 4);
            Scatter(st, ib, wb, vB, mB, 0);
            Scatter(st, ib, wb, wB, zero, 4);
        }

        [SkipLocalsInit]
        static void SolveHalf(ContactBlock* c, int h, BodyState* st, in SoftParams sp, bool useBias)
        {
            var zero = Vector128<float>.Zero;
            var one = Vector128.Create(1f);
            var invH = Vector128.Create(sp.InvH);
            var negPush = Vector128.Create(-sp.Pushout);
            int* ia = c->A + h;
            int* ib = c->B + h;
            var vA = Gather(st, ia, 0);
            var wA = Gather(st, ia, 4);
            var vB = Gather(st, ib, 0);
            var wB = Gather(st, ib, 4);
            var dpA = Gather(st, ia, 8);
            var dpB = Gather(st, ib, 8);
            var thA = Gather(st, ia, 12);
            var thB = Gather(st, ib, 12);
            var mA = L(c->MA + h);
            var mB = L(c->MB + h);
            var n = LoadW3(c->Nx + h, c->Ny + h, c->Nz + h);
            var t1 = LoadW3(c->T1x + h, c->T1y + h, c->T1z + h);
            var t2 = Cross(n, t1);
            var fr = L(c->Friction + h);
            var stiff = Vector128.Equals(mA, zero) | Vector128.Equals(mB, zero);
            var biasRate = Vector128.ConditionalSelect(stiff, Vector128.Create(sp.StiffBiasRate), Vector128.Create(sp.BiasRate));
            var massScale = Vector128.ConditionalSelect(stiff, Vector128.Create(sp.StiffMassScale), Vector128.Create(sp.MassScale));
            var impulseScale = Vector128.ConditionalSelect(stiff, Vector128.Create(sp.StiffImpulseScale), Vector128.Create(sp.ImpulseScale));
            var dpn = Dot(n, dpA - dpB);
            float* ia6 = c->IA + h;
            float* ib6 = c->IB + h;
            int qe = BlockPoints(c) * ContactBlock.Lanes;
            for (int q = h; q < qe; q += ContactBlock.Lanes)
            {
                var rA = LoadW3(c->RAx + q, c->RAy + q, c->RAz + q);
                var rB = LoadW3(c->RBx + q, c->RBy + q, c->RBz + q);
                var maxF = fr * L(c->Nimp + q);
                var dv = (vA + Cross(wA, rA)) - (vB + Cross(wB, rB));
                var v1 = Dot(t1, dv);
                var v2 = Dot(t2, dv);
                var o1 = L(c->T1imp + q);
                var o2 = L(c->T2imp + q);
                var n1 = o1 - L(c->T1Mass + q) * v1;
                var n2 = o2 - L(c->T2Mass + q) * v2;
                var l2 = n1 * n1 + n2 * n2;
                var clamp = Vector128.GreaterThan(l2, maxF * maxF);
                var k = maxF / Vector128.Sqrt(l2);
                n1 = Vector128.ConditionalSelect(clamp, n1 * k, n1);
                n2 = Vector128.ConditionalSelect(clamp, n2 * k, n2);
                var d1 = n1 - o1;
                var d2 = n2 - o2;
                n1.Store(c->T1imp + q);
                n2.Store(c->T2imp + q);
                var P = t1 * d1 + t2 * d2;
                vA += P * mA;
                wA += Sym(ia6, Cross(rA, P));
                vB -= P * mB;
                wB -= Sym(ib6, Cross(rB, P));
            }
            for (int q = h; q < qe; q += ContactBlock.Lanes)
            {
                var rA = LoadW3(c->RAx + q, c->RAy + q, c->RAz + q);
                var rB = LoadW3(c->RBx + q, c->RBy + q, c->RBz + q);
                var angA = Cross(rA, n);
                var angB = Cross(rB, n);
                var sep = L(c->Sep + q) + dpn + Dot(thA, angA) - Dot(thB, angB);
                var pos = Vector128.GreaterThan(sep, zero);
                Vector128<float> bias, ms, isc;
                if (useBias)
                {
                    bias = Vector128.ConditionalSelect(pos, sep * invH, Max(biasRate * sep, negPush));
                    ms = Vector128.ConditionalSelect(pos, one, massScale);
                    isc = Vector128.ConditionalSelect(pos, zero, impulseScale);
                }
                else
                {
                    bias = Vector128.ConditionalSelect(pos, sep * invH, zero);
                    ms = one;
                    isc = zero;
                }
                var vn = Dot(n, vA - vB) + Dot(wA, angA) - Dot(wB, angB);
                var old = L(c->Nimp + q);
                var imp = -L(c->NMass + q) * ms * (vn + bias) - isc * old;
                var next = Max(old + imp, zero);
                imp = next - old;
                next.Store(c->Nimp + q);
                Max(L(c->MaxN + q), imp).Store(c->MaxN + q);
                if (!useBias) (L(c->TotalN + q) + next).Store(c->TotalN + q);
                vA += n * (imp * mA);
                wA += Sym(ia6, angA) * imp;
                vB -= n * (imp * mB);
                wB -= Sym(ib6, angB) * imp;
            }
            uint wa = Vector128.ExtractMostSignificantBits(Vector128.GreaterThan(mA, zero));
            uint wb = Vector128.ExtractMostSignificantBits(Vector128.GreaterThan(mB, zero));
            Scatter(st, ia, wa, vA, mA, 0);
            Scatter(st, ia, wa, wA, zero, 4);
            Scatter(st, ib, wb, vB, mB, 0);
            Scatter(st, ib, wb, wB, zero, 4);
        }

        struct Y3
        {
            public Vector256<float> X;
            public Vector256<float> Y;
            public Vector256<float> Z;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public Y3(Vector256<float> x, Vector256<float> y, Vector256<float> z)
            {
                X = x;
                Y = y;
                Z = z;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static Y3 operator +(Y3 a, Y3 b) => new Y3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static Y3 operator -(Y3 a, Y3 b) => new Y3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static Y3 operator *(Y3 a, Vector256<float> s) => new Y3(a.X * s, a.Y * s, a.Z * s);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Dot(in Y3 a, in Y3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Y3 Cross(in Y3 a, in Y3 b) => new Y3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Y(float* p) => Vector256.Load(p);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Y3 LoadY3(float* x, float* y, float* z) => new Y3(Vector256.Load(x), Vector256.Load(y), Vector256.Load(z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Y3 SymY(float* i, in Y3 v) => new Y3(
            Y(i) * v.X + Y(i + 8) * v.Y + Y(i + 16) * v.Z,
            Y(i + 8) * v.X + Y(i + 24) * v.Y + Y(i + 32) * v.Z,
            Y(i + 16) * v.X + Y(i + 32) * v.Y + Y(i + 40) * v.Z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Max(Vector256<float> a, Vector256<float> b) => Vector256.ConditionalSelect(Vector256.GreaterThan(a, b), a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void TransposeY(Vector256<float> r0, Vector256<float> r1, Vector256<float> r2, Vector256<float> r3, out Vector256<float> c0, out Vector256<float> c1, out Vector256<float> c2, out Vector256<float> c3)
        {
            var t0 = Avx.UnpackLow(r0, r1);
            var t1 = Avx.UnpackLow(r2, r3);
            var t2 = Avx.UnpackHigh(r0, r1);
            var t3 = Avx.UnpackHigh(r2, r3);
            c0 = Avx.Shuffle(t0, t1, 0x44);
            c1 = Avx.Shuffle(t0, t1, 0xEE);
            c2 = Avx.Shuffle(t2, t3, 0x44);
            c3 = Avx.Shuffle(t2, t3, 0xEE);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Pair(BodyState* st, int lo, int hi, int offset) => Vector256.Create(L((float*)(st + lo) + offset), L((float*)(st + hi) + offset));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Y3 GatherY(BodyState* st, int* idx, int offset)
        {
            TransposeY(Pair(st, idx[0], idx[4], offset), Pair(st, idx[1], idx[5], offset), Pair(st, idx[2], idx[6], offset), Pair(st, idx[3], idx[7], offset), out var x, out var y, out var z, out _);
            return new Y3(x, y, z);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ScatterY(BodyState* st, int* idx, uint mask, in Y3 v, Vector256<float> w, int offset)
        {
            TransposeY(v.X, v.Y, v.Z, w, out var r0, out var r1, out var r2, out var r3);
            if ((mask & 1) != 0) r0.GetLower().Store((float*)(st + idx[0]) + offset);
            if ((mask & 2) != 0) r1.GetLower().Store((float*)(st + idx[1]) + offset);
            if ((mask & 4) != 0) r2.GetLower().Store((float*)(st + idx[2]) + offset);
            if ((mask & 8) != 0) r3.GetLower().Store((float*)(st + idx[3]) + offset);
            if ((mask & 16) != 0) r0.GetUpper().Store((float*)(st + idx[4]) + offset);
            if ((mask & 32) != 0) r1.GetUpper().Store((float*)(st + idx[5]) + offset);
            if ((mask & 64) != 0) r2.GetUpper().Store((float*)(st + idx[6]) + offset);
            if ((mask & 128) != 0) r3.GetUpper().Store((float*)(st + idx[7]) + offset);
        }

        [SkipLocalsInit]
        internal static void WarmStartWide(ContactBlock* blocks, int first, int end, BodyState* st)
        {
            var zero = Vector256<float>.Zero;
            for (int b = first; b < end; b++)
            {
                var c = blocks + b;
                int* ia = c->A;
                int* ib = c->B;
                var vA = GatherY(st, ia, 0);
                var wA = GatherY(st, ia, 4);
                var vB = GatherY(st, ib, 0);
                var wB = GatherY(st, ib, 4);
                var mA = Y(c->MA);
                var mB = Y(c->MB);
                var n = LoadY3(c->Nx, c->Ny, c->Nz);
                var t1 = LoadY3(c->T1x, c->T1y, c->T1z);
                var t2 = Cross(n, t1);
                int qe = BlockPoints(c) * ContactBlock.Lanes;
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    zero.Store(c->MaxN + q);
                    var rA = LoadY3(c->RAx + q, c->RAy + q, c->RAz + q);
                    var rB = LoadY3(c->RBx + q, c->RBy + q, c->RBz + q);
                    var P = n * Y(c->Nimp + q) + t1 * Y(c->T1imp + q) + t2 * Y(c->T2imp + q);
                    vA += P * mA;
                    wA += SymY(c->IA, Cross(rA, P));
                    vB -= P * mB;
                    wB -= SymY(c->IB, Cross(rB, P));
                }
                uint wa = Vector256.ExtractMostSignificantBits(Vector256.GreaterThan(mA, zero));
                uint wb = Vector256.ExtractMostSignificantBits(Vector256.GreaterThan(mB, zero));
                ScatterY(st, ia, wa, vA, mA, 0);
                ScatterY(st, ia, wa, wA, zero, 4);
                ScatterY(st, ib, wb, vB, mB, 0);
                ScatterY(st, ib, wb, wB, zero, 4);
            }
        }

        [SkipLocalsInit]
        internal static void SolveWide(ContactBlock* blocks, int first, int end, BodyState* st, in SoftParams sp, bool useBias)
        {
            var zero = Vector256<float>.Zero;
            var one = Vector256.Create(1f);
            var invH = Vector256.Create(sp.InvH);
            var negPush = Vector256.Create(-sp.Pushout);
            var biasSoft = Vector256.Create(sp.BiasRate);
            var biasStiff = Vector256.Create(sp.StiffBiasRate);
            var msSoft = Vector256.Create(sp.MassScale);
            var msStiff = Vector256.Create(sp.StiffMassScale);
            var iscSoft = Vector256.Create(sp.ImpulseScale);
            var iscStiff = Vector256.Create(sp.StiffImpulseScale);
            for (int b = first; b < end; b++)
            {
                var c = blocks + b;
                int* ia = c->A;
                int* ib = c->B;
                var vA = GatherY(st, ia, 0);
                var wA = GatherY(st, ia, 4);
                var vB = GatherY(st, ib, 0);
                var wB = GatherY(st, ib, 4);
                var dpA = GatherY(st, ia, 8);
                var dpB = GatherY(st, ib, 8);
                var thA = GatherY(st, ia, 12);
                var thB = GatherY(st, ib, 12);
                var mA = Y(c->MA);
                var mB = Y(c->MB);
                var n = LoadY3(c->Nx, c->Ny, c->Nz);
                var t1 = LoadY3(c->T1x, c->T1y, c->T1z);
                var t2 = Cross(n, t1);
                var fr = Y(c->Friction);
                var stiff = Vector256.Equals(mA, zero) | Vector256.Equals(mB, zero);
                var biasRate = Vector256.ConditionalSelect(stiff, biasStiff, biasSoft);
                var massScale = Vector256.ConditionalSelect(stiff, msStiff, msSoft);
                var impulseScale = Vector256.ConditionalSelect(stiff, iscStiff, iscSoft);
                var dpn = Dot(n, dpA - dpB);
                int qe = BlockPoints(c) * ContactBlock.Lanes;
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var rA = LoadY3(c->RAx + q, c->RAy + q, c->RAz + q);
                    var rB = LoadY3(c->RBx + q, c->RBy + q, c->RBz + q);
                    var maxF = fr * Y(c->Nimp + q);
                    var dv = (vA + Cross(wA, rA)) - (vB + Cross(wB, rB));
                    var v1 = Dot(t1, dv);
                    var v2 = Dot(t2, dv);
                    var o1 = Y(c->T1imp + q);
                    var o2 = Y(c->T2imp + q);
                    var n1 = o1 - Y(c->T1Mass + q) * v1;
                    var n2 = o2 - Y(c->T2Mass + q) * v2;
                    var l2 = n1 * n1 + n2 * n2;
                    var clamp = Vector256.GreaterThan(l2, maxF * maxF);
                    var k = maxF / Vector256.Sqrt(l2);
                    n1 = Vector256.ConditionalSelect(clamp, n1 * k, n1);
                    n2 = Vector256.ConditionalSelect(clamp, n2 * k, n2);
                    var d1 = n1 - o1;
                    var d2 = n2 - o2;
                    n1.Store(c->T1imp + q);
                    n2.Store(c->T2imp + q);
                    var P = t1 * d1 + t2 * d2;
                    vA += P * mA;
                    wA += SymY(c->IA, Cross(rA, P));
                    vB -= P * mB;
                    wB -= SymY(c->IB, Cross(rB, P));
                }
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var rA = LoadY3(c->RAx + q, c->RAy + q, c->RAz + q);
                    var rB = LoadY3(c->RBx + q, c->RBy + q, c->RBz + q);
                    var angA = Cross(rA, n);
                    var angB = Cross(rB, n);
                    var sep = Y(c->Sep + q) + dpn + Dot(thA, angA) - Dot(thB, angB);
                    var pos = Vector256.GreaterThan(sep, zero);
                    Vector256<float> bias, ms, isc;
                    if (useBias)
                    {
                        bias = Vector256.ConditionalSelect(pos, sep * invH, Max(biasRate * sep, negPush));
                        ms = Vector256.ConditionalSelect(pos, one, massScale);
                        isc = Vector256.ConditionalSelect(pos, zero, impulseScale);
                    }
                    else
                    {
                        bias = Vector256.ConditionalSelect(pos, sep * invH, zero);
                        ms = one;
                        isc = zero;
                    }
                    var vn = Dot(n, vA - vB) + Dot(wA, angA) - Dot(wB, angB);
                    var old = Y(c->Nimp + q);
                    var imp = -Y(c->NMass + q) * ms * (vn + bias) - isc * old;
                    var next = Max(old + imp, zero);
                    imp = next - old;
                    next.Store(c->Nimp + q);
                    Max(Y(c->MaxN + q), imp).Store(c->MaxN + q);
                    if (!useBias) (Y(c->TotalN + q) + next).Store(c->TotalN + q);
                    vA += n * (imp * mA);
                    wA += SymY(c->IA, angA) * imp;
                    vB -= n * (imp * mB);
                    wB -= SymY(c->IB, angB) * imp;
                }
                uint wa = Vector256.ExtractMostSignificantBits(Vector256.GreaterThan(mA, zero));
                uint wb = Vector256.ExtractMostSignificantBits(Vector256.GreaterThan(mB, zero));
                ScatterY(st, ia, wa, vA, mA, 0);
                ScatterY(st, ia, wa, wA, zero, 4);
                ScatterY(st, ib, wb, vB, mB, 0);
                ScatterY(st, ib, wb, wB, zero, 4);
            }
        }
#endif
    }
}
