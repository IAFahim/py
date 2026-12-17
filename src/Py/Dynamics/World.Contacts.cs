using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        void PrepareContacts(Soft contactSoft, Soft staticSoft)
        {
            dyn.Constraints.Clear();
            dyn.Points.Clear();
            var sb = dyn.SolverBodies.Ptr;
            var map = dyn.SolverMap.Ptr;
            var bodies = Bodies.Ptr;
            var warm = WarmContacts.Ptr;
            int warmCount = WarmContacts.Length;
            int cursor = 0;
            for (int p = 0; p < dyn.PairInfos.Length; p++)
            {
                ref var info = ref dyn.PairInfos.Ptr[p];
                if (info.ConstraintCount == 0)
                {
                    info.FirstConstraint = dyn.Constraints.Length;
                    continue;
                }
                int a = info.A, b = info.B;
                while (cursor < warmCount && (warm[cursor].BodyA < a || (warm[cursor].BodyA == a && warm[cursor].BodyB < b))) cursor++;
                int warmEnd = cursor;
                while (warmEnd < warmCount && warm[warmEnd].BodyA == a && warm[warmEnd].BodyB == b) warmEnd++;
                ref var ma = ref Materials.Ptr[bodies[a].Material];
                ref var mb = ref Materials.Ptr[bodies[b].Material];
                float friction = Material.Combine(ma.Friction, mb.Friction, ma.FrictionCombine, mb.FrictionCombine);
                float restitution = Material.Combine(ma.Restitution, mb.Restitution, ma.RestitutionCombine, mb.RestitutionCombine);
                int ia = map[a], ib = map[b];
                ref var A = ref sb[ia];
                ref var B = ref sb[ib];
                var soft = A.InvMass == 0f || B.InvMass == 0f ? staticSoft : contactSoft;
                int firstManifold = info.FirstConstraint;
                info.FirstConstraint = dyn.Constraints.Length;
                for (int k = 0; k < info.ConstraintCount; k++)
                {
                    int mi = firstManifold + k;
                    ref var m = ref dyn.Manifolds.Ptr[mi];
                    var n = m.Normal;
                    M.OrthonormalBasis(n, out var t1, out var t2);
                    var c = new ContactConstraint
                    {
                        A = ia,
                        B = ib,
                        First = dyn.Points.Length,
                        Count = m.Count,
                        Manifold = mi,
                        N = n,
                        T1 = t1,
                        T2 = t2,
                        Friction = friction,
                        Restitution = restitution,
                        Soft = soft
                    };
                    for (int q = 0; q < m.Count; q++)
                    {
                        var cp = Contacts.Get(m, q);
                        var pb = cp.Position;
                        var pa = pb + n * cp.Distance;
                        var rA = ia == 0 ? default : pa - A.Com;
                        var rB = ib == 0 ? default : pb - B.Com;
                        var sp = new SolverPoint { Sep = cp.Distance };
                        sp.AngA = M.Cross(rA, n);
                        sp.AngB = M.Cross(rB, n);
                        sp.DwA = A.InvI * sp.AngA;
                        sp.DwB = B.InvI * sp.AngB;
                        float kn = A.InvMass + B.InvMass + M.Dot(sp.AngA, sp.DwA) + M.Dot(sp.AngB, sp.DwB);
                        sp.NMass = kn > 0f ? 1f / kn : 0f;
                        sp.T1A = M.Cross(rA, t1);
                        sp.T1B = M.Cross(rB, t1);
                        sp.T1dA = A.InvI * sp.T1A;
                        sp.T1dB = B.InvI * sp.T1B;
                        float k1 = A.InvMass + B.InvMass + M.Dot(sp.T1A, sp.T1dA) + M.Dot(sp.T1B, sp.T1dB);
                        sp.T1Mass = k1 > 0f ? 1f / k1 : 0f;
                        sp.T2A = M.Cross(rA, t2);
                        sp.T2B = M.Cross(rB, t2);
                        sp.T2dA = A.InvI * sp.T2A;
                        sp.T2dB = B.InvI * sp.T2B;
                        float k2 = A.InvMass + B.InvMass + M.Dot(sp.T2A, sp.T2dA) + M.Dot(sp.T2B, sp.T2dB);
                        sp.T2Mass = k2 > 0f ? 1f / k2 : 0f;
                        sp.RelVel = M.Dot(n, A.V - B.V) + M.Dot(A.W, sp.AngA) - M.Dot(B.W, sp.AngB);
                        for (int w = cursor; w < warmEnd; w++)
                        {
                            ref var e = ref warm[w];
                            if (e.Feature != cp.Feature || e.KeyA != m.KeyA || e.KeyB != m.KeyB) continue;
                            sp.Nimp = e.Normal;
                            sp.T1imp = M.Dot(e.Friction, t1);
                            sp.T2imp = M.Dot(e.Friction, t2);
                            break;
                        }
                        dyn.Points.Add(sp);
                    }
                    dyn.Constraints.Add(c);
                }
                cursor = warmEnd;
            }
        }

        void WarmStartContacts()
        {
            var sb = dyn.SolverBodies.Ptr;
            var cs = dyn.Constraints.Ptr;
            var ps = dyn.Points.Ptr;
            int n = dyn.Constraints.Length;
            for (int i = 0; i < n; i++)
            {
                ref var c = ref cs[i];
                ref var A = ref sb[c.A];
                ref var B = ref sb[c.B];
                for (int q = 0; q < c.Count; q++)
                {
                    ref var p = ref ps[c.First + q];
                    p.MaxN = 0f;
                    var P = c.N * p.Nimp + c.T1 * p.T1imp + c.T2 * p.T2imp;
                    A.V += P * A.InvMass;
                    A.W += p.DwA * p.Nimp + p.T1dA * p.T1imp + p.T2dA * p.T2imp;
                    B.V -= P * B.InvMass;
                    B.W -= p.DwB * p.Nimp + p.T1dB * p.T1imp + p.T2dB * p.T2imp;
                }
            }
        }

        void SolveContacts(float h, float pushout, bool useBias)
        {
            var sb = dyn.SolverBodies.Ptr;
            var cs = dyn.Constraints.Ptr;
            var ps = dyn.Points.Ptr;
            int n = dyn.Constraints.Length;
            float invH = 1f / h;
            for (int i = 0; i < n; i++)
            {
                ref var c = ref cs[i];
                ref var A = ref sb[c.A];
                ref var B = ref sb[c.B];
                var vA = A.V;
                var wA = A.W;
                var vB = B.V;
                var wB = B.W;
                float mA = A.InvMass, mB = B.InvMass;
                var nrm = c.N;
                float dpn = M.Dot(nrm, A.Dp - B.Dp);
                for (int q = 0; q < c.Count; q++)
                {
                    ref var p = ref ps[c.First + q];
                    var dv = vA - vB;
                    float maxF = c.Friction * p.Nimp;
                    float v1 = M.Dot(c.T1, dv) + M.Dot(wA, p.T1A) - M.Dot(wB, p.T1B);
                    float v2 = M.Dot(c.T2, dv) + M.Dot(wA, p.T2A) - M.Dot(wB, p.T2B);
                    float n1 = p.T1imp - p.T1Mass * v1;
                    float n2 = p.T2imp - p.T2Mass * v2;
                    float l2 = n1 * n1 + n2 * n2;
                    if (l2 > maxF * maxF)
                    {
                        float s = l2 > 0f ? maxF / MathF.Sqrt(l2) : 0f;
                        n1 *= s;
                        n2 *= s;
                    }
                    float d1 = n1 - p.T1imp, d2 = n2 - p.T2imp;
                    p.T1imp = n1;
                    p.T2imp = n2;
                    var P = c.T1 * d1 + c.T2 * d2;
                    vA += P * mA;
                    wA += p.T1dA * d1 + p.T2dA * d2;
                    vB -= P * mB;
                    wB -= p.T1dB * d1 + p.T2dB * d2;
                }
                for (int q = 0; q < c.Count; q++)
                {
                    ref var p = ref ps[c.First + q];
                    float s = p.Sep + dpn + M.Dot(A.Th, p.AngA) - M.Dot(B.Th, p.AngB);
                    float bias = 0f, ms = 1f, isc = 0f;
                    if (s > 0f) bias = s * invH;
                    else if (useBias)
                    {
                        bias = M.Max(c.Soft.BiasRate * s, -pushout);
                        ms = c.Soft.MassScale;
                        isc = c.Soft.ImpulseScale;
                    }
                    float vn = M.Dot(nrm, vA - vB) + M.Dot(wA, p.AngA) - M.Dot(wB, p.AngB);
                    float imp = -p.NMass * ms * (vn + bias) - isc * p.Nimp;
                    float next = M.Max(p.Nimp + imp, 0f);
                    imp = next - p.Nimp;
                    p.Nimp = next;
                    p.MaxN = M.Max(p.MaxN, imp);
                    vA += nrm * (imp * mA);
                    wA += p.DwA * imp;
                    vB -= nrm * (imp * mB);
                    wB -= p.DwB * imp;
                }
                A.V = vA;
                A.W = wA;
                B.V = vB;
                B.W = wB;
            }
            sb[0] = new SolverBody { Rot = Q.Identity, Rot0 = Q.Identity, Body = -1 };
        }

        void AccumulateTotals()
        {
            var ps = dyn.Points.Ptr;
            for (int i = 0; i < dyn.Points.Length; i++) ps[i].TotalN += ps[i].Nimp;
        }

        void ApplyRestitution(float threshold)
        {
            var sb = dyn.SolverBodies.Ptr;
            var cs = dyn.Constraints.Ptr;
            var ps = dyn.Points.Ptr;
            for (int i = 0; i < dyn.Constraints.Length; i++)
            {
                ref var c = ref cs[i];
                if (c.Restitution <= 0f) continue;
                ref var A = ref sb[c.A];
                ref var B = ref sb[c.B];
                for (int q = 0; q < c.Count; q++)
                {
                    ref var p = ref ps[c.First + q];
                    if (p.RelVel > -threshold || p.MaxN <= 0f) continue;
                    float vn = M.Dot(c.N, A.V - B.V) + M.Dot(A.W, p.AngA) - M.Dot(B.W, p.AngB);
                    float imp = -p.NMass * (vn + c.Restitution * p.RelVel);
                    float next = M.Max(p.Nimp + imp, 0f);
                    imp = next - p.Nimp;
                    p.Nimp = next;
                    p.TotalN += imp;
                    A.V += c.N * (imp * A.InvMass);
                    A.W += p.DwA * imp;
                    B.V -= c.N * (imp * B.InvMass);
                    B.W -= p.DwB * imp;
                }
            }
            sb[0] = new SolverBody { Rot = Q.Identity, Rot0 = Q.Identity, Body = -1 };
        }

        void StoreWarm()
        {
            dyn.WarmNext.Clear();
            var cs = dyn.Constraints.Ptr;
            var ps = dyn.Points.Ptr;
            for (int i = 0; i < dyn.Constraints.Length; i++)
            {
                ref var c = ref cs[i];
                ref var m = ref dyn.Manifolds.Ptr[c.Manifold];
                for (int q = 0; q < c.Count; q++)
                {
                    ref var p = ref ps[c.First + q];
                    dyn.WarmNext.Add(new WarmContact
                    {
                        BodyA = m.BodyA,
                        BodyB = m.BodyB,
                        KeyA = m.KeyA,
                        KeyB = m.KeyB,
                        Feature = Contacts.Get(m, q).Feature,
                        Normal = p.Nimp,
                        Friction = c.T1 * p.T1imp + c.T2 * p.T2imp
                    });
                }
            }
            (WarmContacts, dyn.WarmNext) = (dyn.WarmNext, WarmContacts);
        }
    }
}
