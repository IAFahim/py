using System;
using System.Runtime.CompilerServices;

namespace Py.Character
{
    public static class CharacterMath
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 ProjectOnVector(V3 a, V3 b)
        {
            float bb = M.Dot(b, b);
            return bb > CharacterConstants.Epsilon * CharacterConstants.Epsilon ? b * (M.Dot(a, b) / bb) : default;
        }

        public static V3 ReorientVectorOnPlaneAlongDirection(V3 v, V3 planeNormal, V3 along)
        {
            float len = M.Length(v);
            if (len <= CharacterConstants.Epsilon) return default;
            return M.NormalizeSafe(M.Cross(planeNormal, M.Cross(v, along))) * len;
        }

        public static V3 ReverseProjectOnVector(V3 projected, V3 direction, float maxLength)
        {
            float ratio = M.Dot(M.NormalizeSafe(projected), direction);
            if (MathF.Abs(ratio) <= CharacterConstants.Epsilon) return projected;
            return direction * M.Clamp(M.Length(projected) / ratio, 0f, maxLength);
        }

        public static float AngleRadians(V3 a, V3 b)
        {
            float denom = MathF.Sqrt(M.LengthSq(a) * M.LengthSq(b));
            if (denom < CharacterConstants.Epsilon) return 0f;
            return M.Acos(M.Clamp(M.Dot(a, b) / denom, -1f, 1f));
        }

        public static float Exp(float x)
        {
            if (x > 88f) return float.PositiveInfinity;
            if (x < -87f) return 0f;
            float kf = x * 1.44269504f;
            int k = (int)(kf < 0f ? kf - 0.5f : kf + 0.5f);
            float r = x - k * 0.693145752f - k * 1.42860677e-6f;
            float p = 1f + r * (1f + r * (0.5f + r * (0.166666672f + r * (0.0416666679f + r * (0.00833333377f + r * (0.00138888892f + r * 0.000198412701f))))));
            return p * BitConverter.Int32BitsToSingle((k + 127) << 23);
        }

        public static V3 ClampToMaxLength(V3 v, float max)
        {
            return M.LengthSq(v) > max * max ? M.NormalizeSafe(v) * max : v;
        }

        public static float GetSharpnessInterpolant(float sharpness, float dt)
        {
            return M.Saturate(1f - Exp(-sharpness * dt));
        }

        public static void ProjectVelocityOnGrounding(ref V3 v, V3 groundNormal, V3 up)
        {
            float l2 = M.LengthSq(v);
            if (l2 <= 0f) return;
            float len = MathF.Sqrt(l2);
            float inv = 1f / len;
            var reoriented = len <= CharacterConstants.Epsilon ? default : M.NormalizeSafe(M.Cross(groundNormal, M.Cross(v, up)));
            float dotOrig = M.Dot(v, up) * inv;
            float dotReor = M.Dot(reoriented, up);
            float num, den;
            if (dotOrig < dotReor)
            {
                num = MathF.Abs(dotOrig + 1f);
                den = MathF.Abs(dotReor + 1f);
            }
            else
            {
                num = MathF.Abs(dotOrig - 1f);
                den = MathF.Abs(dotReor - 1f);
            }
            float ratio = den < CharacterConstants.Epsilon ? 1f : num / den;
            v = reoriented * (len * ratio);
        }

        public static Q LookRotationSafe(V3 forward, V3 up)
        {
            float fl = M.LengthSq(forward), ul = M.LengthSq(up);
            if (fl <= 1e-24f || ul <= 1e-24f) return Q.Identity;
            var f = forward * (1f / MathF.Sqrt(fl));
            var u = up * (1f / MathF.Sqrt(ul));
            var r = M.Cross(u, f);
            float rl = M.LengthSq(r);
            if (rl <= 1e-12f) return Q.Identity;
            r = r * (1f / MathF.Sqrt(rl));
            return M.FromBasis(r, M.Cross(f, r), f);
        }

        public static Q CreateRotationWithUpPriority(V3 up, V3 forward)
        {
            if (MathF.Abs(M.Dot(forward, up)) >= 1f) forward = up.x == 0f && up.y == 0f && MathF.Abs(up.z) == 1f ? V3.Right : V3.Forward;
            return LookRotationSafe(M.ProjectOnPlane(forward, up), up);
        }

        public static void SetRotationAroundPoint(ref Q rotation, ref V3 position, V3 aroundPoint, Q targetRotation)
        {
            var delta = targetRotation * M.Conjugate(rotation);
            position = aroundPoint + delta * (position - aroundPoint);
            rotation = targetRotation;
        }

        public static V3 CalculatePointDisplacement(in Pose previous, in Pose current, V3 point)
        {
            return current.Apply(previous.InverseApply(point)) - point;
        }

        public static V3 CalculatePointDisplacementFromVelocity(float dt, in Pose body, V3 linear, V3 angular, V3 point)
        {
            var next = new Pose(M.Normalize(body.rot * M.EulerXyz(angular * dt)), body.pos + linear * dt);
            return CalculatePointDisplacement(body, next, point);
        }

        public static void GetAxisSystemFromForward(V3 forward, out V3 right, out V3 up)
        {
            var up0 = MathF.Abs(M.Dot(forward, V3.Up)) > 0.9f ? V3.Right : V3.Up;
            right = M.NormalizeSafe(M.Cross(up0, forward));
            up = M.Cross(forward, right);
        }

        public static float CalculateAngleOfHitWithGroundUp(V3 groundNormal, V3 hitNormal, V3 velocityDirection, V3 up)
        {
            var right = M.NormalizeSafe(M.Cross(velocityDirection, -up));
            var g = M.NormalizeSafe(M.ProjectOnPlane(groundNormal, right));
            var h = M.NormalizeSafe(M.ProjectOnPlane(hitNormal, right));
            float a = AngleRadians(g, h);
            if (M.Dot(g, velocityDirection) < M.Dot(h, velocityDirection)) a = -a;
            return a;
        }

        public static Q AddVariableRateRotationFromFixedRateRotation(Q rotation, Q fixedRateRotation, float frameDt, float fixedDt)
        {
            if (fixedRateRotation.x == 0f && fixedRateRotation.y == 0f && fixedRateRotation.z == 0f) return rotation;
            float t = fixedDt > 0f ? M.Saturate(frameDt / fixedDt) : 1f;
            return M.Normalize(rotation * M.Slerp(Q.Identity, fixedRateRotation, t));
        }
    }
}
