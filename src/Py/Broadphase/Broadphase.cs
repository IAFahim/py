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

        public static void RestBounds(Body* bodies, Shape* shapes, Aabb* bounds, int start, int end)
        {
            for (int i = start; i < end; i++)
            {
                ref var b = ref bodies[i];
                if ((b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic)) != (BodyFlags.Alive | BodyFlags.Dynamic)) continue;
                bounds[i] = Aabb.Transform(b.Pose, shapes[b.Shape].LocalBounds);
            }
        }
    }
}
