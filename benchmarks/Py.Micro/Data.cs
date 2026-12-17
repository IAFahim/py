using System.Runtime.InteropServices;

namespace Py.Micro
{
    static unsafe class Data
    {
        public const int N = 1024;

        public static T* Alloc<T>(int count) where T : unmanaged => (T*)NativeMemory.AlignedAlloc((nuint)(count * sizeof(T)), 64);

        public static void Free(void* p) => NativeMemory.AlignedFree(p);

        public static float Next(ref ulong s)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            return (s >> 40) * (2f / 16777216f) - 1f;
        }

        public static V3 Vector(ref ulong s, float scale) => new V3(Next(ref s) * scale, Next(ref s) * scale, Next(ref s) * scale);

        public static Q Rotation(ref ulong s) => M.Normalize(new Q(Next(ref s), Next(ref s), Next(ref s), Next(ref s) + 1.5f));

        public static V3* Vectors(ulong seed, float scale)
        {
            var p = Alloc<V3>(N);
            for (int i = 0; i < N; i++) p[i] = Vector(ref seed, scale);
            return p;
        }

        public static V3* Units(ulong seed)
        {
            var p = Alloc<V3>(N);
            for (int i = 0; i < N; i++) p[i] = M.Normalize(Vector(ref seed, 1f) + new V3(0.01f, 0.02f, 0.03f));
            return p;
        }

        public static float* Floats(ulong seed, float scale)
        {
            var p = Alloc<float>(N);
            for (int i = 0; i < N; i++) p[i] = Next(ref seed) * scale;
            return p;
        }

        public static Q* Rotations(ulong seed)
        {
            var p = Alloc<Q>(N);
            for (int i = 0; i < N; i++) p[i] = Rotation(ref seed);
            return p;
        }

        public static Pose* Poses(ulong seed, float scale)
        {
            var p = Alloc<Pose>(N);
            for (int i = 0; i < N; i++) p[i] = new Pose(Rotation(ref seed), Vector(ref seed, scale));
            return p;
        }

        public static Aabb* Boxes(ulong seed, float scale)
        {
            var p = Alloc<Aabb>(N);
            for (int i = 0; i < N; i++)
            {
                var c = Vector(ref seed, scale);
                var e = M.Abs(Vector(ref seed, 1f)) + new V3(0.1f);
                p[i] = new Aabb(c - e, c + e);
            }
            return p;
        }

        public static float Sum(V3 v) => v.x + v.y + v.z;

        public static float Sum(Q q) => q.x + q.y + q.z + q.w;
    }
}
