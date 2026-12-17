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

    [StructLayout(LayoutKind.Sequential, Size = 1344)]
    public unsafe struct ContactBlock
    {
        public const int Lanes = 4;
        public const int Points = 4;
        public fixed int A[4];
        public fixed int B[4];
        public fixed float Nx[4];
        public fixed float Ny[4];
        public fixed float Nz[4];
        public fixed float T1x[4];
        public fixed float T1y[4];
        public fixed float T1z[4];
        public fixed float MA[4];
        public fixed float MB[4];
        public fixed float IA[24];
        public fixed float IB[24];
        public fixed float Friction[4];
        public fixed float Restitution[4];
        public fixed float RAx[16];
        public fixed float RAy[16];
        public fixed float RAz[16];
        public fixed float RBx[16];
        public fixed float RBy[16];
        public fixed float RBz[16];
        public fixed float Sep[16];
        public fixed float NMass[16];
        public fixed float T1Mass[16];
        public fixed float T2Mass[16];
        public fixed float Nimp[16];
        public fixed float T1imp[16];
        public fixed float T2imp[16];
        public fixed float MaxN[16];
        public fixed float TotalN[16];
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
            i[l] * v.x + i[4 + l] * v.y + i[8 + l] * v.z,
            i[4 + l] * v.x + i[12 + l] * v.y + i[16 + l] * v.z,
            i[8 + l] * v.x + i[16 + l] * v.y + i[20 + l] * v.z);

        public static void ZeroLane(ContactBlock* c, int l)
        {
            c->A[l] = 0;
            c->B[l] = 0;
            c->Nx[l] = c->Ny[l] = c->Nz[l] = 0f;
            c->T1x[l] = c->T1y[l] = c->T1z[l] = 0f;
            c->MA[l] = c->MB[l] = 0f;
            for (int k = 0; k < 6; k++)
            {
                c->IA[k * 4 + l] = 0f;
                c->IB[k * 4 + l] = 0f;
            }
            c->Friction[l] = 0f;
            c->Restitution[l] = 0f;
            for (int q = 0; q < 4; q++) ZeroPoint(c, q * 4 + l);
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
            for (int li = firstLane; li < endLane; li++) WarmStartLane(blocks + (li >> 2), li & 3, st);
        }

        [SkipLocalsInit]
        public static void SolveLanes(ContactBlock* blocks, int firstLane, int endLane, BodyState* st, in SoftParams sp, bool useBias)
        {
            for (int li = firstLane; li < endLane; li++) SolveLane(blocks + (li >> 2), li & 3, st, sp, useBias);
        }

        public static void WarmStartLane(ContactBlock* c, int l, BodyState* st)
        {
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
            for (int q = 0; q < 4; q++)
            {
                int s = q * 4 + l;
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
            for (int q = 0; q < 4; q++)
            {
                int s = q * 4 + l;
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
            for (int q = 0; q < 4; q++)
            {
                int s = q * 4 + l;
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
            float e = c->Restitution[l];
            if (e <= 0f) return;
            ref var SA = ref st[c->A[l]];
            ref var SB = ref st[c->B[l]];
            float mA = c->MA[l], mB = c->MB[l];
            var n = new V3(c->Nx[l], c->Ny[l], c->Nz[l]);
            var vA = SA.V;
            var wA = SA.W;
            var vB = SB.V;
            var wB = SB.W;
            for (int q = 0; q < 4; q++)
            {
                int s = q * 4 + l;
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
            L(i) * v.X + L(i + 4) * v.Y + L(i + 8) * v.Z,
            L(i + 4) * v.X + L(i + 12) * v.Y + L(i + 16) * v.Z,
            L(i + 8) * v.X + L(i + 16) * v.Y + L(i + 20) * v.Z);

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
        static W3 Gather(BodyState* st, int i0, int i1, int i2, int i3, int offset)
        {
            Transpose(L((float*)(st + i0) + offset), L((float*)(st + i1) + offset), L((float*)(st + i2) + offset), L((float*)(st + i3) + offset), out var x, out var y, out var z, out _);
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
            for (int b = first; b < end; b++)
            {
                var c = blocks + b;
                int* ia = c->A;
                int* ib = c->B;
                var vA = Gather(st, ia[0], ia[1], ia[2], ia[3], 0);
                var wA = Gather(st, ia[0], ia[1], ia[2], ia[3], 4);
                var vB = Gather(st, ib[0], ib[1], ib[2], ib[3], 0);
                var wB = Gather(st, ib[0], ib[1], ib[2], ib[3], 4);
                var mA = L(c->MA);
                var mB = L(c->MB);
                var n = LoadW3(c->Nx, c->Ny, c->Nz);
                var t1 = LoadW3(c->T1x, c->T1y, c->T1z);
                var t2 = Cross(n, t1);
                for (int q = 0; q < 16; q += 4)
                {
                    Vector128<float>.Zero.Store(c->MaxN + q);
                    var rA = LoadW3(c->RAx + q, c->RAy + q, c->RAz + q);
                    var rB = LoadW3(c->RBx + q, c->RBy + q, c->RBz + q);
                    var P = n * L(c->Nimp + q) + t1 * L(c->T1imp + q) + t2 * L(c->T2imp + q);
                    vA += P * mA;
                    wA += Sym(c->IA, Cross(rA, P));
                    vB -= P * mB;
                    wB -= Sym(c->IB, Cross(rB, P));
                }
                var zero = Vector128<float>.Zero;
                uint wa = Vector128.ExtractMostSignificantBits(Vector128.GreaterThan(mA, zero));
                uint wb = Vector128.ExtractMostSignificantBits(Vector128.GreaterThan(mB, zero));
                Scatter(st, ia, wa, vA, mA, 0);
                Scatter(st, ia, wa, wA, zero, 4);
                Scatter(st, ib, wb, vB, mB, 0);
                Scatter(st, ib, wb, wB, zero, 4);
            }
        }

        [SkipLocalsInit]
        public static void SolveBlocks(ContactBlock* blocks, int first, int end, BodyState* st, in SoftParams sp, bool useBias)
        {
            var zero = Vector128<float>.Zero;
            var one = Vector128.Create(1f);
            var invH = Vector128.Create(sp.InvH);
            var negPush = Vector128.Create(-sp.Pushout);
            var biasSoft = Vector128.Create(sp.BiasRate);
            var biasStiff = Vector128.Create(sp.StiffBiasRate);
            var msSoft = Vector128.Create(sp.MassScale);
            var msStiff = Vector128.Create(sp.StiffMassScale);
            var iscSoft = Vector128.Create(sp.ImpulseScale);
            var iscStiff = Vector128.Create(sp.StiffImpulseScale);
            for (int b = first; b < end; b++)
            {
                var c = blocks + b;
                int* ia = c->A;
                int* ib = c->B;
                var vA = Gather(st, ia[0], ia[1], ia[2], ia[3], 0);
                var wA = Gather(st, ia[0], ia[1], ia[2], ia[3], 4);
                var vB = Gather(st, ib[0], ib[1], ib[2], ib[3], 0);
                var wB = Gather(st, ib[0], ib[1], ib[2], ib[3], 4);
                var dpA = Gather(st, ia[0], ia[1], ia[2], ia[3], 8);
                var dpB = Gather(st, ib[0], ib[1], ib[2], ib[3], 8);
                var thA = Gather(st, ia[0], ia[1], ia[2], ia[3], 12);
                var thB = Gather(st, ib[0], ib[1], ib[2], ib[3], 12);
                var mA = L(c->MA);
                var mB = L(c->MB);
                var n = LoadW3(c->Nx, c->Ny, c->Nz);
                var t1 = LoadW3(c->T1x, c->T1y, c->T1z);
                var t2 = Cross(n, t1);
                var fr = L(c->Friction);
                var stiff = Vector128.Equals(mA, zero) | Vector128.Equals(mB, zero);
                var biasRate = Vector128.ConditionalSelect(stiff, biasStiff, biasSoft);
                var massScale = Vector128.ConditionalSelect(stiff, msStiff, msSoft);
                var impulseScale = Vector128.ConditionalSelect(stiff, iscStiff, iscSoft);
                var dpn = Dot(n, dpA - dpB);
                for (int q = 0; q < 16; q += 4)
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
                    wA += Sym(c->IA, Cross(rA, P));
                    vB -= P * mB;
                    wB -= Sym(c->IB, Cross(rB, P));
                }
                for (int q = 0; q < 16; q += 4)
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
                    wA += Sym(c->IA, angA) * imp;
                    vB -= n * (imp * mB);
                    wB -= Sym(c->IB, angB) * imp;
                }
                uint wa = Vector128.ExtractMostSignificantBits(Vector128.GreaterThan(mA, zero));
                uint wb = Vector128.ExtractMostSignificantBits(Vector128.GreaterThan(mB, zero));
                Scatter(st, ia, wa, vA, mA, 0);
                Scatter(st, ia, wa, wA, zero, 4);
                Scatter(st, ib, wb, vB, mB, 0);
                Scatter(st, ib, wb, wB, zero, 4);
            }
        }
#endif
    }
}
