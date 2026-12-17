using System;
using System.Runtime.InteropServices;
using Py;

namespace Py.Golden
{
    public unsafe struct Crowd : IDisposable
    {
        public const int Chunk = 64;
        public const float StepUp = 0.35f;
        public const float Drop = 1.5f;
        public int Count;
        public V3* Position;
        public V3* Velocity;
        public int Shape;
        public float Radius;
        public Filter Filter;

        public static Crowd Create(int count, int shape, float radius, Filter filter)
        {
            var c = default(Crowd);
            c.Count = count;
            c.Position = (V3*)NativeMemory.AlignedAlloc((nuint)((long)count * sizeof(V3) + 64), 64);
            c.Velocity = (V3*)NativeMemory.AlignedAlloc((nuint)((long)count * sizeof(V3) + 64), 64);
            c.Shape = shape;
            c.Radius = radius;
            c.Filter = filter;
            return c;
        }

        public void Place(int i, V3 position, float heading, float speed)
        {
            M.SinCos(heading, out float s, out float co);
            Position[i] = position;
            Velocity[i] = new V3(s * speed, 0f, co * speed);
        }

        public static void Step(World* world, Crowd* crowd, int start, int end, float dt)
        {
            var probes = stackalloc RayCastInput[Chunk];
            var hits = stackalloc RayCastHit[Chunk];
            var pos = crowd->Position;
            var vel = crowd->Velocity;
            int shape = crowd->Shape;
            float radius = crowd->Radius;
            var filter = crowd->Filter;
            var up = new V3(0f, StepUp, 0f);
            for (int c0 = start; c0 < end; c0 += Chunk)
            {
                int c1 = c0 + Chunk < end ? c0 + Chunk : end;
                for (int i = c0; i < c1; i++)
                {
                    var p = pos[i] + up;
                    var v = vel[i];
                    var d = new V3(v.x * dt, 0f, v.z * dt);
                    var input = new CastInput(shape, new Pose(Q.Identity, p), d, filter);
                    if (world->CastShape(input, out var hit))
                    {
                        p += d * hit.Fraction;
                        var n = new V3(hit.Normal.x, 0f, hit.Normal.z);
                        float l2 = M.LengthSq(n);
                        if (l2 > 1e-6f)
                        {
                            n *= 1f / MathF.Sqrt(l2);
                            float vn = M.Dot(v, n);
                            if (vn < 0f) v -= n * (2f * vn);
                            p += n * 0.001f;
                        }
                        vel[i] = v;
                    }
                    else p += d;
                    ref var probe = ref probes[i - c0];
                    probe.Origin = p;
                    probe.Direction = new V3(0f, -1f, 0f);
                    probe.MaxDistance = StepUp + Drop + radius;
                    probe.Filter = filter;
                    probe.IgnoreBody = -1;
                }
                world->CastRays(probes, hits, 0, c1 - c0);
                for (int i = c0; i < c1; i++)
                {
                    ref var h = ref hits[i - c0];
                    var o = probes[i - c0].Origin;
                    pos[i] = h.Body >= 0 ? new V3(o.x, h.Point.y + radius, o.z) : new V3(o.x, o.y - StepUp, o.z);
                }
            }
        }

        public readonly ulong Digest()
        {
            ulong a = PyHash.Of((byte*)Position, (long)Count * sizeof(V3));
            ulong b = PyHash.Of((byte*)Velocity, (long)Count * sizeof(V3));
            return PyHash.Mix(a ^ PyHash.Mix(b));
        }

        public void Dispose()
        {
            if (Position != null) NativeMemory.AlignedFree(Position);
            if (Velocity != null) NativeMemory.AlignedFree(Velocity);
            Position = null;
            Velocity = null;
        }
    }
}
