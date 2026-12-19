using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        const float MinCone = 0.001f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ConeTwistRows(Q qa, Q qb, float coneY, float coneZ, out V3 swingAxis, out float swingGap, out V3 twistAxis, out float twist)
        {
            var r = M.Conjugate(qa) * qb;
            if (r.w < 0f) r = new Q(-r.x, -r.y, -r.z, -r.w);
            float ly = 2f * (r.x * r.y + r.w * r.z);
            float lz = 2f * (r.x * r.z - r.w * r.y);
            float lx = 1f - 2f * (r.y * r.y + r.z * r.z);
            float s = MathF.Sqrt(ly * ly + lz * lz);
            float swing = M.Atan2(s, lx);
            float cy = M.Max(coneY, MinCone);
            float cz = M.Max(coneZ, MinCone);
            V3 local;
            if (s <= 1e-6f)
            {
                local = AxisY;
                swingGap = M.Min(cy, cz) - swing;
            }
            else if (cy == cz)
            {
                local = new V3(0f, -lz / s, ly / s);
                swingGap = cy - swing;
            }
            else
            {
                float k = swing / s;
                float qy = -lz * k / cy, qz = ly * k / cz;
                float e = MathF.Sqrt(qy * qy + qz * qz);
                float ny = qy / cy, nz = qz / cz;
                float nn = MathF.Sqrt(ny * ny + nz * nz);
                float ay = -lz / s, az = ly / s;
                ny /= nn;
                nz /= nn;
                float gr = ny * ay + nz * az;
                float gt = (nz * ay - ny * az) * swing;
                float c = lx / (s * s);
                local = new V3(gt, gr * ay - gt * c * ly, gr * az - gt * c * lz);
                swingGap = (1f - e) * e / nn;
            }
            swingAxis = qa * local;
            twist = 2f * M.Atan2(r.x, r.w);
            twistAxis = (qa * AxisX + qb * AxisX) * (1f / M.Max(1f + lx, 0.05f));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool TwistFree(in Joint j) => j.LowerAngle <= -M.Pi && j.UpperAngle >= M.Pi;

        static void WarmStartConeTwist(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B)
        {
            ConeTwistRows((A.Rot * M.Conjugate(A.Rot0)) * jp.QA, (B.Rot * M.Conjugate(B.Rot0)) * jp.QB, j.MinDistance, j.MaxDistance, out var n, out _, out var t, out _);
            ApplyAngular(ref SA, A, ref SB, B, t * (j.LowerImpulse - j.UpperImpulse) - n * j.AxialImpulse);
        }

        static void SolveConeTwist(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, Soft soft, bool useBias, float invH)
        {
            ConeTwistRows((A.Rot * M.Conjugate(A.Rot0)) * jp.QA, (B.Rot * M.Conjugate(B.Rot0)) * jp.QB, j.MinDistance, j.MaxDistance, out var n, out float gap, out var t, out float twist);
            {
                float mass = AngularMass(A, B, n);
                float gdot = -M.Dot(SB.W - SA.W, n);
                float l = Limit(gap, gdot, mass, j.AxialImpulse, soft, useBias, invH);
                float next = M.Max(j.AxialImpulse + l, 0f);
                l = next - j.AxialImpulse;
                j.AxialImpulse = next;
                ApplyAngular(ref SA, A, ref SB, B, n * -l);
            }
            if (TwistFree(j)) return;
            float tm = AngularMass(A, B, t);
            {
                float g = twist - j.LowerAngle;
                float gdot = M.Dot(SB.W - SA.W, t);
                float l = Limit(g, gdot, tm, j.LowerImpulse, soft, useBias, invH);
                float next = M.Max(j.LowerImpulse + l, 0f);
                l = next - j.LowerImpulse;
                j.LowerImpulse = next;
                ApplyAngular(ref SA, A, ref SB, B, t * l);
            }
            {
                float g = j.UpperAngle - twist;
                float gdot = -M.Dot(SB.W - SA.W, t);
                float l = Limit(g, gdot, tm, j.UpperImpulse, soft, useBias, invH);
                float next = M.Max(j.UpperImpulse + l, 0f);
                l = next - j.UpperImpulse;
                j.UpperImpulse = next;
                ApplyAngular(ref SA, A, ref SB, B, t * -l);
            }
        }
    }
}
