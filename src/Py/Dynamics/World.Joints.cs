using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        static readonly V3 AxisX = new V3(1f, 0f, 0f);
        static readonly V3 AxisY = new V3(0f, 1f, 0f);
        static readonly V3 AxisZ = new V3(0f, 0f, 1f);

        int SolverIndex(int body)
        {
            if ((uint)body >= (uint)Bodies.Length) return 0;
            return dyn.SolverMap.Ptr[body];
        }

        void PrepareJoints(float h)
        {
            int n = Joints.Length;
            dyn.JointPreps.Resize(n);
            var sb = dyn.SolverBodies.Ptr;
            var bodies = Bodies.Ptr;
            for (int i = 0; i < n; i++)
            {
                ref var j = ref Joints.Ptr[i];
                ref var jp = ref dyn.JointPreps.Ptr[i];
                jp = default;
                j.StepImpulse = 0f;
                if (j.Enabled == 0 || j.Broken != 0) continue;
                bool hasA = j.BodyA >= 0 && j.BodyA < Bodies.Length && bodies[j.BodyA].IsAlive;
                bool hasB = j.BodyB >= 0 && j.BodyB < Bodies.Length && bodies[j.BodyB].IsAlive;
                if ((j.BodyA >= 0 && !hasA) || (j.BodyB >= 0 && !hasB) || (!hasA && !hasB)) continue;
                int ia = hasA ? SolverIndex(j.BodyA) : 0;
                int ib = hasB ? SolverIndex(j.BodyB) : 0;
                ref var A = ref sb[ia];
                ref var B = ref sb[ib];
                if (A.InvMass == 0f && B.InvMass == 0f && M.LengthSq(A.InvI.c0) + M.LengthSq(B.InvI.c0) == 0f) continue;
                var poseA = hasA ? bodies[j.BodyA].Pose : Pose.Identity;
                var poseB = hasB ? bodies[j.BodyB].Pose : Pose.Identity;
                var pa = poseA.Apply(j.FrameA.pos);
                var pb = poseB.Apply(j.FrameB.pos);
                jp.Active = 1;
                jp.A = ia;
                jp.B = ib;
                jp.RA = ia == 0 ? default : pa - A.Com;
                jp.RB = ib == 0 ? default : pb - B.Com;
                jp.D0 = pb - pa;
                var qa = poseA.rot * j.FrameA.rot;
                var qb = poseB.rot * j.FrameB.rot;
                var angK = Mat.Add(A.InvI, B.InvI);
                switch (j.Type)
                {
                    case JointType.Hinge:
                    {
                        jp.Axis = qa * AxisX;
                        jp.Perp1 = qa * AxisY;
                        jp.Perp2 = qa * AxisZ;
                        var aB = qb * AxisX;
                        jp.Align0 = M.Cross(jp.Axis, aB);
                        var yB = qb * AxisY;
                        jp.Angle0 = M.Atan2(M.Dot(M.Cross(jp.Perp1, yB), jp.Axis), M.Dot(jp.Perp1, yB));
                        break;
                    }
                    case JointType.Fixed:
                        jp.AngMass = Mat.Inverse(angK);
                        jp.Rot0 = M.AngularDelta(qa, qb);
                        break;
                    case JointType.BallSocket:
                        if (j.EnableDrive != 0)
                        {
                            float k = j.Drive.Stiffness, c = j.Drive.Damping;
                            float den = h * (c + h * k);
                            jp.DriveGamma = den > 0f ? 1f / den : 0f;
                            jp.DriveBeta = h * k * jp.DriveGamma;
                            var g = new M3(new V3(jp.DriveGamma, 0f, 0f), new V3(0f, jp.DriveGamma, 0f), new V3(0f, 0f, jp.DriveGamma));
                            jp.DriveMass = Mat.Inverse(Mat.Add(angK, g));
                            jp.Drive0 = M.AngularDelta(qa * j.Drive.Target, qb);
                        }
                        break;
                }
            }
        }

        static M3 PointK(in SolverBody a, in SolverBody b, V3 ra, V3 rb)
        {
            float m = a.InvMass + b.InvMass;
            return new M3(PointColumn(a, b, ra, rb, AxisX, m), PointColumn(a, b, ra, rb, AxisY, m), PointColumn(a, b, ra, rb, AxisZ, m));
        }

        static V3 PointColumn(in SolverBody a, in SolverBody b, V3 ra, V3 rb, V3 e, float m) =>
            e * m + M.Cross(a.InvI * M.Cross(ra, e), ra) + M.Cross(b.InvI * M.Cross(rb, e), rb);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyPoint(ref SolverBody a, ref SolverBody b, V3 ra, V3 rb, V3 p)
        {
            a.V -= p * a.InvMass;
            a.W -= a.InvI * M.Cross(ra, p);
            b.V += p * b.InvMass;
            b.W += b.InvI * M.Cross(rb, p);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyAngular(ref SolverBody a, ref SolverBody b, V3 l)
        {
            a.W -= a.InvI * l;
            b.W += b.InvI * l;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 PointVelocity(in SolverBody a, in SolverBody b, V3 ra, V3 rb) => b.V + M.Cross(b.W, rb) - a.V - M.Cross(a.W, ra);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float AngularMass(in SolverBody a, in SolverBody b, V3 axis)
        {
            float k = M.Dot(axis, a.InvI * axis) + M.Dot(axis, b.InvI * axis);
            return k > 0f ? 1f / k : 0f;
        }

        void WarmStartJoints()
        {
            var sb = dyn.SolverBodies.Ptr;
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var jp = ref dyn.JointPreps.Ptr[i];
                if (jp.Active == 0) continue;
                ref var j = ref Joints.Ptr[i];
                ref var A = ref sb[jp.A];
                ref var B = ref sb[jp.B];
                var rA = jp.A == 0 ? default : (A.Rot * M.Conjugate(A.Rot0)) * jp.RA;
                var rB = jp.B == 0 ? default : (B.Rot * M.Conjugate(B.Rot0)) * jp.RB;
                switch (j.Type)
                {
                    case JointType.Distance:
                    {
                        var d = jp.D0 + (B.Dp + rB - jp.RB) - (A.Dp + rA - jp.RA);
                        var u = M.NormalizeSafe(d, AxisY);
                        ApplyPoint(ref A, ref B, rA, rB, u * (j.AxialImpulse + j.LowerImpulse - j.UpperImpulse));
                        break;
                    }
                    case JointType.BallSocket:
                        ApplyPoint(ref A, ref B, rA, rB, j.LinearImpulse);
                        ApplyAngular(ref A, ref B, j.AngularImpulse);
                        break;
                    case JointType.Hinge:
                        ApplyPoint(ref A, ref B, rA, rB, j.LinearImpulse);
                        ApplyAngular(ref A, ref B, jp.Perp1 * j.AngularImpulse.x + jp.Perp2 * j.AngularImpulse.y + jp.Axis * (j.LowerImpulse - j.UpperImpulse + j.MotorImpulse));
                        break;
                    case JointType.Fixed:
                        ApplyPoint(ref A, ref B, rA, rB, j.LinearImpulse);
                        ApplyAngular(ref A, ref B, j.AngularImpulse);
                        break;
                }
            }
            sb[0] = new SolverBody { Rot = Q.Identity, Rot0 = Q.Identity, Body = -1 };
        }

        void SolveJoints(float h, Soft soft, bool useBias)
        {
            var sb = dyn.SolverBodies.Ptr;
            float invH = 1f / h;
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var jp = ref dyn.JointPreps.Ptr[i];
                if (jp.Active == 0) continue;
                ref var j = ref Joints.Ptr[i];
                ref var A = ref sb[jp.A];
                ref var B = ref sb[jp.B];
                var rA = jp.A == 0 ? default : (A.Rot * M.Conjugate(A.Rot0)) * jp.RA;
                var rB = jp.B == 0 ? default : (B.Rot * M.Conjugate(B.Rot0)) * jp.RB;
                var d = jp.D0 + (B.Dp + rB - jp.RB) - (A.Dp + rA - jp.RA);
                if (j.Type == JointType.Distance)
                {
                    SolveDistance(ref j, ref A, ref B, rA, rB, d, soft, useBias, invH);
                    continue;
                }
                if (j.Type == JointType.Hinge) SolveHinge(ref j, ref jp, ref A, ref B, soft, useBias, h, invH);
                else if (j.Type == JointType.Fixed)
                {
                    var e = jp.Rot0 + B.Th - A.Th;
                    var cdot = B.W - A.W;
                    var l = useBias ? -(jp.AngMass * ((cdot + e * soft.BiasRate) * soft.MassScale)) - j.AngularImpulse * soft.ImpulseScale : -(jp.AngMass * cdot);
                    j.AngularImpulse += l;
                    ApplyAngular(ref A, ref B, l);
                }
                else if (j.EnableDrive != 0 && useBias)
                {
                    var e = jp.Drive0 + B.Th - A.Th;
                    var cdot = B.W - A.W;
                    var l = -(jp.DriveMass * (cdot + e * jp.DriveBeta + j.AngularImpulse * jp.DriveGamma));
                    var acc = j.AngularImpulse + l;
                    float lim = j.Drive.MaxTorque * h;
                    if (j.Drive.MaxTorque > 0f) acc = M.ClampLength(acc, lim);
                    l = acc - j.AngularImpulse;
                    j.AngularImpulse = acc;
                    ApplyAngular(ref A, ref B, l);
                }
                {
                    var mass = Mat.Inverse(PointK(A, B, rA, rB));
                    var cdot = PointVelocity(A, B, rA, rB);
                    var p = useBias
                        ? -(mass * ((cdot + d * soft.BiasRate) * soft.MassScale)) - j.LinearImpulse * soft.ImpulseScale
                        : -(mass * cdot);
                    j.LinearImpulse += p;
                    ApplyPoint(ref A, ref B, rA, rB, p);
                }
            }
            sb[0] = new SolverBody { Rot = Q.Identity, Rot0 = Q.Identity, Body = -1 };
        }

        static void SolveDistance(ref Joint j, ref SolverBody A, ref SolverBody B, V3 rA, V3 rB, V3 d, Soft soft, bool useBias, float invH)
        {
            float len = M.Length(d);
            if (len < 1e-9f) return;
            var u = d / len;
            var cA = M.Cross(rA, u);
            var cB = M.Cross(rB, u);
            float k = A.InvMass + B.InvMass + M.Dot(cA, A.InvI * cA) + M.Dot(cB, B.InvI * cB);
            if (k <= 0f) return;
            float mass = 1f / k;
            if (j.MaxDistance > 0f && j.MinDistance >= j.MaxDistance)
            {
                float c = len - j.MaxDistance;
                float cdot = M.Dot(u, PointVelocity(A, B, rA, rB));
                float l = useBias ? -mass * soft.MassScale * (cdot + soft.BiasRate * c) - soft.ImpulseScale * j.AxialImpulse : -mass * cdot;
                j.AxialImpulse += l;
                ApplyPoint(ref A, ref B, rA, rB, u * l);
                return;
            }
            if (j.MinDistance > 0f)
            {
                float g = len - j.MinDistance;
                float gdot = M.Dot(u, PointVelocity(A, B, rA, rB));
                float l = Limit(g, gdot, mass, j.LowerImpulse, soft, useBias, invH);
                float next = M.Max(j.LowerImpulse + l, 0f);
                l = next - j.LowerImpulse;
                j.LowerImpulse = next;
                ApplyPoint(ref A, ref B, rA, rB, u * l);
            }
            if (j.MaxDistance > 0f)
            {
                float g = j.MaxDistance - len;
                float gdot = -M.Dot(u, PointVelocity(A, B, rA, rB));
                float l = Limit(g, gdot, mass, j.UpperImpulse, soft, useBias, invH);
                float next = M.Max(j.UpperImpulse + l, 0f);
                l = next - j.UpperImpulse;
                j.UpperImpulse = next;
                ApplyPoint(ref A, ref B, rA, rB, u * -l);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Limit(float g, float gdot, float mass, float acc, Soft soft, bool useBias, float invH)
        {
            if (g > 0f) return -mass * (gdot + g * invH);
            if (useBias) return -mass * soft.MassScale * (gdot + soft.BiasRate * g) - soft.ImpulseScale * acc;
            return -mass * gdot;
        }

        static void SolveHinge(ref Joint j, ref JointPrep jp, ref SolverBody A, ref SolverBody B, Soft soft, bool useBias, float h, float invH)
        {
            var axis = jp.Axis;
            if (j.EnableMotor != 0)
            {
                float mass = AngularMass(A, B, axis);
                float cdot = M.Dot(B.W - A.W, axis) - j.MotorSpeed;
                float l = -mass * cdot;
                float lim = j.MaxMotorTorque * h;
                float next = M.Clamp(j.MotorImpulse + l, -lim, lim);
                l = next - j.MotorImpulse;
                j.MotorImpulse = next;
                ApplyAngular(ref A, ref B, axis * l);
            }
            if (j.EnableLimit != 0)
            {
                float mass = AngularMass(A, B, axis);
                float angle = jp.Angle0 + M.Dot(B.Th - A.Th, axis);
                {
                    float g = angle - j.LowerAngle;
                    float gdot = M.Dot(B.W - A.W, axis);
                    float l = Limit(g, gdot, mass, j.LowerImpulse, soft, useBias, invH);
                    float next = M.Max(j.LowerImpulse + l, 0f);
                    l = next - j.LowerImpulse;
                    j.LowerImpulse = next;
                    ApplyAngular(ref A, ref B, axis * l);
                }
                {
                    float g = j.UpperAngle - angle;
                    float gdot = -M.Dot(B.W - A.W, axis);
                    float l = Limit(g, gdot, mass, j.UpperImpulse, soft, useBias, invH);
                    float next = M.Max(j.UpperImpulse + l, 0f);
                    l = next - j.UpperImpulse;
                    j.UpperImpulse = next;
                    ApplyAngular(ref A, ref B, axis * -l);
                }
            }
            var rel = B.Th - A.Th;
            for (int k = 0; k < 2; k++)
            {
                var b = k == 0 ? jp.Perp1 : jp.Perp2;
                float mass = AngularMass(A, B, b);
                float c = M.Dot(jp.Align0, b) + M.Dot(rel, b);
                float cdot = M.Dot(B.W - A.W, b);
                float acc = k == 0 ? j.AngularImpulse.x : j.AngularImpulse.y;
                float l = useBias ? -mass * soft.MassScale * (cdot + soft.BiasRate * c) - soft.ImpulseScale * acc : -mass * cdot;
                if (k == 0) j.AngularImpulse.x += l;
                else j.AngularImpulse.y += l;
                ApplyAngular(ref A, ref B, b * l);
            }
        }

        void AccumulateJointTotals()
        {
            for (int i = 0; i < Joints.Length; i++)
            {
                if (dyn.JointPreps.Ptr[i].Active == 0) continue;
                ref var j = ref Joints.Ptr[i];
                j.StepImpulse += j.Type == JointType.Distance
                    ? MathF.Abs(j.AxialImpulse + j.LowerImpulse - j.UpperImpulse)
                    : M.Length(j.LinearImpulse);
            }
        }

        void BreakJoints()
        {
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var j = ref Joints.Ptr[i];
                if (dyn.JointPreps.Ptr[i].Active == 0) continue;
                if (j.BreakImpulse > 0f && j.StepImpulse > j.BreakImpulse)
                {
                    j.Broken = 1;
                    j.Enabled = 0;
                }
            }
        }
    }
}
