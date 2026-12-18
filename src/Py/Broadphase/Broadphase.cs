using System.Runtime.CompilerServices;

namespace Py
{
    public static unsafe class Broadphase
    {
        [SkipLocalsInit]
        public static void DynamicBounds(Body* bodies, Shape* shapes, Aabb* bounds, int start, int end)
        {
            for (int i = start; i < end; i++)
            {
                ref var b = ref bodies[i];
                if ((b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Sleeping)) != (BodyFlags.Alive | BodyFlags.Dynamic)) continue;
                bounds[i] = Aabb.Transform(b.Pose, shapes[b.Shape].LocalBounds);
            }
        }

        [SkipLocalsInit]
        public static bool RestBounds(Body* bodies, Shape* shapes, Aabb* bounds, int start, int end, int* ids, int idCount)
        {
            int k = LowerBound(ids, idCount, start), stop = LowerBound(ids, idCount, end);
            int diff = 0;
            for (int i = start; i < end; i++)
            {
                ref var b = ref bodies[i];
                if ((b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic)) != (BodyFlags.Alive | BodyFlags.Dynamic)) continue;
                bounds[i] = Aabb.Transform(b.Pose, shapes[b.Shape].LocalBounds);
                diff |= k < stop ? ids[k] ^ i : 1;
                k++;
            }
            return diff == 0 && k == stop;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int LowerBound(int* ids, int count, int value)
        {
            int lo = 0, hi = count;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (ids[mid] < value) lo = mid + 1;
                else hi = mid;
            }
            return lo;
        }
    }
}
