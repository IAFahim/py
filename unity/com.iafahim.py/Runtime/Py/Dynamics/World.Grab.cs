using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        Joint* ActiveGrab(int index)
        {
            if ((uint)index >= (uint)Joints.Length) return null;
            var j = Joints.Ptr + index;
            return j->Type == JointType.Grab && j->Enabled != 0 && j->Broken == 0 ? j : null;
        }

        public bool SetGrabTarget(int index, V3 target)
        {
            var j = ActiveGrab(index);
            if (j == null) return false;
            if (!j->FrameB.pos.Equals(target))
            {
                j->FrameB.pos = target;
                Wake(j->BodyA);
                Wake(j->BodyB);
            }
            return true;
        }

        public bool RemoveGrab(int index)
        {
            var j = ActiveGrab(index);
            if (j == null) return false;
            j->Enabled = 0;
            j->LinearImpulse = j->AngularImpulse = default;
            j->StepImpulse = 0f;
            Wake(j->BodyA);
            Wake(j->BodyB);
            return true;
        }

        static M3 SoftMass(in M3 k, float gamma)
        {
            var g = new M3(AxisX * gamma, AxisY * gamma, AxisZ * gamma);
            return Mat.Inverse(Mat.Add(k, g));
        }

        [SkipLocalsInit]
        static void PrepareGrab(ref Joint j, ref JointPrep jp, Q qa, Q qb, in M3 angK, float h)
        {
            j.LinearImpulse = j.GrabStiffness > 0f || j.GrabDamping > 0f
                ? M.ClampLength(j.LinearImpulse, j.GrabMaxForce * h)
                : default;
            if (j.EnableDrive != 0 && j.Drive.MaxTorque > 0f)
            {
                DriveRates(j.Drive, h, ref jp);
                jp.DriveMass = SoftMass(angK, jp.DriveGamma);
                jp.Drive0 = M.AngularDelta(qa, qb * j.Drive.Target);
                j.AngularImpulse = M.ClampLength(j.AngularImpulse, j.Drive.MaxTorque * h);
            }
            else j.AngularImpulse = default;
        }

        [SkipLocalsInit]
        static void SolveGrab(ref Joint j, in JointPrep jp, ref BodyState sa, in SolverBody a,
            ref BodyState sb, in SolverBody b, V3 ra, V3 rb, V3 error, float h)
        {
            if (j.EnableDrive != 0 && j.Drive.MaxTorque > 0f) SolveAngularDrive(ref j, jp, ref sa, a, ref sb, b, h);
            float den = h * (j.GrabDamping + h * j.GrabStiffness);
            if (den <= 0f || j.GrabMaxForce <= 0f) return;
            float gamma = 1f / den;
            float beta = h * j.GrabStiffness * gamma;
            var mass = SoftMass(PointK(a, b, ra, rb), gamma);
            var velocity = PointVelocity(sa, sb, ra, rb);
            var impulse = -(mass * (velocity + error * beta + j.LinearImpulse * gamma));
            var accumulated = M.ClampLength(j.LinearImpulse + impulse, j.GrabMaxForce * h);
            ApplyPoint(ref sa, a, ref sb, b, ra, rb, accumulated - j.LinearImpulse);
            j.LinearImpulse = accumulated;
        }
    }
}
