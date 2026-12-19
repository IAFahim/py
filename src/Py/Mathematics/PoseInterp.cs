using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct PoseOffset
    {
        public V3 Position;
        public V3 Rotation;

        public readonly bool IsZero
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => Position.x == 0f && Position.y == 0f && Position.z == 0f && Rotation.x == 0f && Rotation.y == 0f && Rotation.z == 0f;
        }

        public readonly Q Quaternion
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => new Q(Rotation.x, Rotation.y, Rotation.z, MathF.Sqrt(M.Max(1f - M.LengthSq(Rotation), 0f)));
        }
    }

    public static unsafe class PoseInterp
    {
        const float PositionSnap = 1e-12f;
        const float RotationSnap = 1e-14f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q Nlerp(Q a, Q b, float t)
        {
            if (M.Dot(a, b) < 0f) b = new Q(-b.x, -b.y, -b.z, -b.w);
            return M.Normalize(new Q(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose Lerp(in Pose a, in Pose b, float t)
        {
            if (!(t > 0f)) return a;
            if (t >= 1f) return b;
            return new Pose(Nlerp(a.rot, b.rot, t), a.pos + (b.pos - a.pos) * t);
        }

        public static Pose Slerp(in Pose a, in Pose b, float t)
        {
            if (!(t > 0f)) return a;
            if (t >= 1f) return b;
            return new Pose(M.Slerp(a.rot, b.rot, t), a.pos + (b.pos - a.pos) * t);
        }

        [SkipLocalsInit]
        public static void LerpAll(Pose* a, Pose* b, float t, Pose* dst, int count)
        {
            for (int i = 0; i < count; i++) dst[i] = Lerp(a[i], b[i], t);
        }

        public static PoseOffset Correct(in Pose previousRendered, in Pose corrected)
        {
            var d = previousRendered.rot * M.Conjugate(corrected.rot);
            if (d.w < 0f) d = new Q(-d.x, -d.y, -d.z, -d.w);
            float l2 = M.Dot(d, d);
            float s = l2 > 1e-30f ? 1f / MathF.Sqrt(l2) : 0f;
            var o = new PoseOffset
            {
                Position = previousRendered.pos - corrected.pos,
                Rotation = new V3(d.x * s, d.y * s, d.z * s)
            };
            Snap(ref o);
            return o;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Snap(ref PoseOffset o)
        {
            if (M.LengthSq(o.Position) < PositionSnap) o.Position = default;
            if (M.LengthSq(o.Rotation) < RotationSnap) o.Rotation = default;
        }

        [SkipLocalsInit]
        public static void Decay(PoseOffset* offsets, int count, float ratePerTick)
        {
            float keep = 1f - M.Saturate(ratePerTick);
            for (int i = 0; i < count; i++)
            {
                ref var o = ref offsets[i];
                o.Position = o.Position * keep;
                o.Rotation = o.Rotation * keep;
                Snap(ref o);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose Apply(in Pose pose, in PoseOffset offset)
        {
            var r = offset.Rotation;
            var rot = r.x == 0f && r.y == 0f && r.z == 0f ? pose.rot : M.Normalize(offset.Quaternion * pose.rot);
            var o = offset.Position;
            return new Pose(rot, o.x == 0f && o.y == 0f && o.z == 0f ? pose.pos : pose.pos + o);
        }

        [SkipLocalsInit]
        public static void ApplyAll(Pose* poses, PoseOffset* offsets, Pose* dst, int count)
        {
            for (int i = 0; i < count; i++) dst[i] = Apply(poses[i], offsets[i]);
        }
    }
}
