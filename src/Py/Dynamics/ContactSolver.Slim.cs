#nullable disable
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
namespace Py
{
    [StructLayout(LayoutKind.Sequential, Size = 320)]
    unsafe struct SlimHeader { public fixed int A[8]; public fixed int B[8]; public fixed float Nx[8]; public fixed float Ny[8]; public fixed float Nz[8]; public fixed float T1x[8]; public fixed float T1y[8]; public fixed float T1z[8]; public fixed float Friction[8]; public fixed int Count[8]; }
    public static unsafe partial class ContactSolver
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int SlimPoints(SlimHeader* c) { int* k = c->Count; int m = k[0]; for (int i = 1; i < 8; i++) m = k[i] > m ? k[i] : m; return m; }
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void GatherSym(float* inv, int* i, float* o)
        {
            var a0 = Vector256.Load(inv + i[0] * 8); var a1 = Vector256.Load(inv + i[1] * 8); var a2 = Vector256.Load(inv + i[2] * 8); var a3 = Vector256.Load(inv + i[3] * 8);
            var a4 = Vector256.Load(inv + i[4] * 8); var a5 = Vector256.Load(inv + i[5] * 8); var a6 = Vector256.Load(inv + i[6] * 8); var a7 = Vector256.Load(inv + i[7] * 8);
            TransposeY(Avx.Permute2x128(a0, a4, 0x20), Avx.Permute2x128(a1, a5, 0x20), Avx.Permute2x128(a2, a6, 0x20), Avx.Permute2x128(a3, a7, 0x20), out var c0, out var c1, out var c2, out var c3);
            TransposeY(Avx.Permute2x128(a0, a4, 0x31), Avx.Permute2x128(a1, a5, 0x31), Avx.Permute2x128(a2, a6, 0x31), Avx.Permute2x128(a3, a7, 0x31), out var c4, out var c5, out _, out _);
            c0.Store(o); c1.Store(o + 8); c2.Store(o + 16); c3.Store(o + 24); c4.Store(o + 32); c5.Store(o + 40);
        }

        [SkipLocalsInit]
        internal static void WarmStartStride(byte* at, int first, int end, BodyState* st, float* inv, int track)
        {
            var zero = Vector256<float>.Zero;
            for (int b = first; b < end; b++)
            {
                var c = (ContactBlock*)at;
                var rows = (float*)(at + 704);
                int* ia = c->A;
                int* ib = c->B;
                var vA = GatherY(st, ia, 0, out var mA);
                var wA = GatherY(st, ia, 4);
                var vB = GatherY(st, ib, 0, out var mB);
                var wB = GatherY(st, ib, 4);
                var n = LoadY3(c->Nx, c->Ny, c->Nz);
                var t1 = LoadY3(c->T1x, c->T1y, c->T1z);
                var t2 = Cross(n, t1);
                int qe = BlockPoints(c) * ContactBlock.Lanes;
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var P = n * Y(r + ContactBlock.Nimp) + t1 * Y(r + ContactBlock.T1imp) + t2 * Y(r + ContactBlock.T2imp);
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
                at += 2368;
            }
        }

        [SkipLocalsInit]
        internal static void SolveStride(byte* at, int first, int end, BodyState* st, float* inv, in SoftParams sp, bool useBias, int track)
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
                var c = (ContactBlock*)at;
                var rows = (float*)(at + 704);
                int* ia = c->A;
                int* ib = c->B;
                var vA = GatherY(st, ia, 0, out var mA);
                var wA = GatherY(st, ia, 4);
                var vB = GatherY(st, ib, 0, out var mB);
                var wB = GatherY(st, ib, 4);
                var dpA = GatherY(st, ia, 8);
                var dpB = GatherY(st, ib, 8);
                var thA = GatherY(st, ia, 12);
                var thB = GatherY(st, ib, 12);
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
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var maxF = fr * Y(r + ContactBlock.Nimp);
                    var dv = (vA + Cross(wA, rA)) - (vB + Cross(wB, rB));
                    var v1 = Dot(t1, dv);
                    var v2 = Dot(t2, dv);
                    var o1 = Y(r + ContactBlock.T1imp);
                    var o2 = Y(r + ContactBlock.T2imp);
                    var n1 = o1 - Y(r + ContactBlock.T1Mass) * v1;
                    var n2 = o2 - Y(r + ContactBlock.T2Mass) * v2;
                    var l2 = n1 * n1 + n2 * n2;
                    var clamp = Vector256.GreaterThan(l2, maxF * maxF);
                    var k = maxF / Vector256.Sqrt(l2);
                    n1 = Vector256.ConditionalSelect(clamp, n1 * k, n1);
                    n2 = Vector256.ConditionalSelect(clamp, n2 * k, n2);
                    var d1 = n1 - o1;
                    var d2 = n2 - o2;
                    n1.Store(r + ContactBlock.T1imp);
                    n2.Store(r + ContactBlock.T2imp);
                    var P = t1 * d1 + t2 * d2;
                    vA += P * mA;
                    wA += SymY(c->IA, Cross(rA, P));
                    vB -= P * mB;
                    wB -= SymY(c->IB, Cross(rB, P));
                }
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var angA = Cross(rA, n);
                    var angB = Cross(rB, n);
                    var sep = Y(r + ContactBlock.Sep) + dpn + Dot(thA, angA) - Dot(thB, angB);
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
                    var old = Y(r + ContactBlock.Nimp);
                    var imp = -Y(r + ContactBlock.NMass) * ms * (vn + bias) - isc * old;
                    var next = Max(old + imp, zero);
                    imp = next - old;
                    next.Store(r + ContactBlock.Nimp);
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
                at += 2368;
            }
        }
        [SkipLocalsInit]
        internal static void WarmStartRows(byte* at, int first, int end, BodyState* st, float* inv, int track)
        {
            var zero = Vector256<float>.Zero;
            for (int b = first; b < end; b++)
            {
                var c = (ContactBlock*)at;
                var rows = (float*)(at + 704);
                int* ia = c->A;
                int* ib = c->B;
                var vA = GatherY(st, ia, 0, out var mA);
                var wA = GatherY(st, ia, 4);
                var vB = GatherY(st, ib, 0, out var mB);
                var wB = GatherY(st, ib, 4);
                var n = LoadY3(c->Nx, c->Ny, c->Nz);
                var t1 = LoadY3(c->T1x, c->T1y, c->T1z);
                var t2 = Cross(n, t1);
                int qe = BlockPoints(c) * ContactBlock.Lanes;
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var P = n * Y(r + ContactBlock.Nimp) + t1 * Y(r + ContactBlock.T1imp) + t2 * Y(r + ContactBlock.T2imp);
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
                at += 704 + (qe >> 3) * 416;
            }
        }

        [SkipLocalsInit]
        internal static void SolveRows(byte* at, int first, int end, BodyState* st, float* inv, in SoftParams sp, bool useBias, int track)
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
                var c = (ContactBlock*)at;
                var rows = (float*)(at + 704);
                int* ia = c->A;
                int* ib = c->B;
                var vA = GatherY(st, ia, 0, out var mA);
                var wA = GatherY(st, ia, 4);
                var vB = GatherY(st, ib, 0, out var mB);
                var wB = GatherY(st, ib, 4);
                var dpA = GatherY(st, ia, 8);
                var dpB = GatherY(st, ib, 8);
                var thA = GatherY(st, ia, 12);
                var thB = GatherY(st, ib, 12);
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
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var maxF = fr * Y(r + ContactBlock.Nimp);
                    var dv = (vA + Cross(wA, rA)) - (vB + Cross(wB, rB));
                    var v1 = Dot(t1, dv);
                    var v2 = Dot(t2, dv);
                    var o1 = Y(r + ContactBlock.T1imp);
                    var o2 = Y(r + ContactBlock.T2imp);
                    var n1 = o1 - Y(r + ContactBlock.T1Mass) * v1;
                    var n2 = o2 - Y(r + ContactBlock.T2Mass) * v2;
                    var l2 = n1 * n1 + n2 * n2;
                    var clamp = Vector256.GreaterThan(l2, maxF * maxF);
                    var k = maxF / Vector256.Sqrt(l2);
                    n1 = Vector256.ConditionalSelect(clamp, n1 * k, n1);
                    n2 = Vector256.ConditionalSelect(clamp, n2 * k, n2);
                    var d1 = n1 - o1;
                    var d2 = n2 - o2;
                    n1.Store(r + ContactBlock.T1imp);
                    n2.Store(r + ContactBlock.T2imp);
                    var P = t1 * d1 + t2 * d2;
                    vA += P * mA;
                    wA += SymY(c->IA, Cross(rA, P));
                    vB -= P * mB;
                    wB -= SymY(c->IB, Cross(rB, P));
                }
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var angA = Cross(rA, n);
                    var angB = Cross(rB, n);
                    var sep = Y(r + ContactBlock.Sep) + dpn + Dot(thA, angA) - Dot(thB, angB);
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
                    var old = Y(r + ContactBlock.Nimp);
                    var imp = -Y(r + ContactBlock.NMass) * ms * (vn + bias) - isc * old;
                    var next = Max(old + imp, zero);
                    imp = next - old;
                    next.Store(r + ContactBlock.Nimp);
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
                at += 704 + (qe >> 3) * 416;
            }
        }
        [SkipLocalsInit]
        internal static void WarmStartInertia(byte* at, int first, int end, BodyState* st, float* inv, int track)
        {
            var zero = Vector256<float>.Zero;
            float* iA = stackalloc float[48];
            float* iB = stackalloc float[48];
            for (int b = first; b < end; b++)
            {
                var c = (SlimHeader*)at;
                var rows = (float*)(at + 320);
                int* ia = c->A;
                int* ib = c->B;
                GatherSym(inv, ia, iA);
                GatherSym(inv, ib, iB);
                var vA = GatherY(st, ia, 0, out var mA);
                var wA = GatherY(st, ia, 4);
                var vB = GatherY(st, ib, 0, out var mB);
                var wB = GatherY(st, ib, 4);
                var n = LoadY3(c->Nx, c->Ny, c->Nz);
                var t1 = LoadY3(c->T1x, c->T1y, c->T1z);
                var t2 = Cross(n, t1);
                int qe = SlimPoints(c) * ContactBlock.Lanes;
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var P = n * Y(r + ContactBlock.Nimp) + t1 * Y(r + ContactBlock.T1imp) + t2 * Y(r + ContactBlock.T2imp);
                    vA += P * mA;
                    wA += SymY(iA, Cross(rA, P));
                    vB -= P * mB;
                    wB -= SymY(iB, Cross(rB, P));
                }
                uint wa = Vector256.ExtractMostSignificantBits(Vector256.GreaterThan(mA, zero));
                uint wb = Vector256.ExtractMostSignificantBits(Vector256.GreaterThan(mB, zero));
                ScatterY(st, ia, wa, vA, mA, 0);
                ScatterY(st, ia, wa, wA, zero, 4);
                ScatterY(st, ib, wb, vB, mB, 0);
                ScatterY(st, ib, wb, wB, zero, 4);
                at += 320 + (qe >> 3) * 416;
            }
        }

        [SkipLocalsInit]
        internal static void SolveInertia(byte* at, int first, int end, BodyState* st, float* inv, in SoftParams sp, bool useBias, int track)
        {
            
            var zero = Vector256<float>.Zero;
            float* iA = stackalloc float[48];
            float* iB = stackalloc float[48];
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
                var c = (SlimHeader*)at;
                var rows = (float*)(at + 320);
                int* ia = c->A;
                int* ib = c->B;
                GatherSym(inv, ia, iA);
                GatherSym(inv, ib, iB);
                var vA = GatherY(st, ia, 0, out var mA);
                var wA = GatherY(st, ia, 4);
                var vB = GatherY(st, ib, 0, out var mB);
                var wB = GatherY(st, ib, 4);
                var dpA = GatherY(st, ia, 8);
                var dpB = GatherY(st, ib, 8);
                var thA = GatherY(st, ia, 12);
                var thB = GatherY(st, ib, 12);
                var n = LoadY3(c->Nx, c->Ny, c->Nz);
                var t1 = LoadY3(c->T1x, c->T1y, c->T1z);
                var t2 = Cross(n, t1);
                var fr = Y(c->Friction);
                var stiff = Vector256.Equals(mA, zero) | Vector256.Equals(mB, zero);
                var biasRate = Vector256.ConditionalSelect(stiff, biasStiff, biasSoft);
                var massScale = Vector256.ConditionalSelect(stiff, msStiff, msSoft);
                var impulseScale = Vector256.ConditionalSelect(stiff, iscStiff, iscSoft);
                var dpn = Dot(n, dpA - dpB);
                int qe = SlimPoints(c) * ContactBlock.Lanes;
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var maxF = fr * Y(r + ContactBlock.Nimp);
                    var dv = (vA + Cross(wA, rA)) - (vB + Cross(wB, rB));
                    var v1 = Dot(t1, dv);
                    var v2 = Dot(t2, dv);
                    var o1 = Y(r + ContactBlock.T1imp);
                    var o2 = Y(r + ContactBlock.T2imp);
                    var n1 = o1 - Y(r + ContactBlock.T1Mass) * v1;
                    var n2 = o2 - Y(r + ContactBlock.T2Mass) * v2;
                    var l2 = n1 * n1 + n2 * n2;
                    var clamp = Vector256.GreaterThan(l2, maxF * maxF);
                    var k = maxF / Vector256.Sqrt(l2);
                    n1 = Vector256.ConditionalSelect(clamp, n1 * k, n1);
                    n2 = Vector256.ConditionalSelect(clamp, n2 * k, n2);
                    var d1 = n1 - o1;
                    var d2 = n2 - o2;
                    n1.Store(r + ContactBlock.T1imp);
                    n2.Store(r + ContactBlock.T2imp);
                    var P = t1 * d1 + t2 * d2;
                    vA += P * mA;
                    wA += SymY(iA, Cross(rA, P));
                    vB -= P * mB;
                    wB -= SymY(iB, Cross(rB, P));
                }
                for (int q = 0; q < qe; q += ContactBlock.Lanes)
                {
                    var r = rows + (q >> ContactBlock.Shift) * ContactBlock.Row + (q & ContactBlock.Mask);
                    var rA = LoadY3(r + ContactBlock.RAx, r + ContactBlock.RAy, r + ContactBlock.RAz);
                    var rB = LoadY3(r + ContactBlock.RBx, r + ContactBlock.RBy, r + ContactBlock.RBz);
                    var angA = Cross(rA, n);
                    var angB = Cross(rB, n);
                    var sep = Y(r + ContactBlock.Sep) + dpn + Dot(thA, angA) - Dot(thB, angB);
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
                    var old = Y(r + ContactBlock.Nimp);
                    var imp = -Y(r + ContactBlock.NMass) * ms * (vn + bias) - isc * old;
                    var next = Max(old + imp, zero);
                    imp = next - old;
                    next.Store(r + ContactBlock.Nimp);
                    vA += n * (imp * mA);
                    wA += SymY(iA, angA) * imp;
                    vB -= n * (imp * mB);
                    wB -= SymY(iB, angB) * imp;
                }
                uint wa = Vector256.ExtractMostSignificantBits(Vector256.GreaterThan(mA, zero));
                uint wb = Vector256.ExtractMostSignificantBits(Vector256.GreaterThan(mB, zero));
                ScatterY(st, ia, wa, vA, mA, 0);
                ScatterY(st, ia, wa, wA, zero, 4);
                ScatterY(st, ib, wb, vB, mB, 0);
                ScatterY(st, ib, wb, wB, zero, 4);
                at += 320 + (qe >> 3) * 416;
            }
        }
    }
}
