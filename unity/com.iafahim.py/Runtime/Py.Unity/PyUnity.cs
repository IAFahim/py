using System.Runtime.CompilerServices;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Mathematics;

namespace Py.Unity
{
    public static unsafe class PyUnity
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float3 ToUnity(this V3 v) => *(float3*)&v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 ToPy(this float3 v) => *(V3*)&v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static quaternion ToUnity(this Q q) => *(quaternion*)&q;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q ToPy(this quaternion q) => *(Q*)&q;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static RigidTransform ToUnity(this Pose p) => *(RigidTransform*)&p;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose ToPy(this RigidTransform t) => *(Pose*)&t;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ref float3 AsUnity(ref V3 v) => ref UnsafeUtility.As<V3, float3>(ref v);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ref V3 AsPy(ref float3 v) => ref UnsafeUtility.As<float3, V3>(ref v);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ref quaternion AsUnity(ref Q q) => ref UnsafeUtility.As<Q, quaternion>(ref q);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ref Q AsPy(ref quaternion q) => ref UnsafeUtility.As<quaternion, Q>(ref q);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ref RigidTransform AsUnity(ref Pose p) => ref UnsafeUtility.As<Pose, RigidTransform>(ref p);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static ref Pose AsPy(ref RigidTransform t) => ref UnsafeUtility.As<RigidTransform, Pose>(ref t);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static float3* AsUnity(V3* p) => (float3*)p;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3* AsPy(float3* p) => (V3*)p;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static quaternion* AsUnity(Q* p) => (quaternion*)p;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Q* AsPy(quaternion* p) => (Q*)p;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static RigidTransform* AsUnity(Pose* p) => (RigidTransform*)p;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Pose* AsPy(RigidTransform* p) => (Pose*)p;
    }

    public static unsafe class PyUnityLayout
    {
        public const int V3Size = 12;
        public const int QSize = 16;
        public const int PoseSize = 28;

        public static int Check()
        {
            int bad = 0;
            var v = default(V3);
            var f = default(float3);
            if (sizeof(V3) != V3Size || sizeof(float3) != V3Size) bad |= 1;
            if ((byte*)&v.y - (byte*)&v != (byte*)&f.y - (byte*)&f || (byte*)&v.z - (byte*)&v != (byte*)&f.z - (byte*)&f) bad |= 2;
            var q = default(Q);
            var u = default(quaternion);
            if (sizeof(Q) != QSize || sizeof(quaternion) != QSize) bad |= 4;
            if ((byte*)&q.y - (byte*)&q != (byte*)&u.value.y - (byte*)&u || (byte*)&q.z - (byte*)&q != (byte*)&u.value.z - (byte*)&u || (byte*)&q.w - (byte*)&q != (byte*)&u.value.w - (byte*)&u) bad |= 8;
            var p = default(Pose);
            var t = default(RigidTransform);
            if (sizeof(Pose) != PoseSize || sizeof(RigidTransform) != PoseSize) bad |= 16;
            if ((byte*)&p.rot - (byte*)&p != (byte*)&t.rot - (byte*)&t || (byte*)&p.pos - (byte*)&p != (byte*)&t.pos - (byte*)&t) bad |= 32;
            return bad;
        }
    }
}
