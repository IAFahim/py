using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct RayCastInput
    {
        public V3 Origin;
        public V3 Direction;
        public float MaxDistance;
        public Filter Filter;
        public int IgnoreBody;
    }

    [Serializable]
    public struct RayCastHit
    {
        public int Body;
        public float Distance;
        public V3 Point;
        public V3 Normal;
        public V3 PointVelocity;
        public ushort Material;
        public int SubKey;
    }

    public unsafe partial struct World
    {
        [SkipLocalsInit]
        public readonly void CastRays(RayCastInput* inputs, RayCastHit* hits, int start, int count)
        {
            var v = new SolidRayVisitor();
            v.Bodies = Bodies.Ptr;
            v.Bounds = Bounds.Ptr;
            v.Materials = Materials.Ptr;
            v.Shapes = Shapes;
            int end = start + count;
            for (int i = start; i < end; i++)
            {
                ref var input = ref inputs[i];
                var delta = input.Direction * input.MaxDistance;
                v.Start = input.Origin;
                v.Delta = delta;
                v.InvDelta = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
                v.Filter = input.Filter;
                v.Ignore = input.IgnoreBody;
                v.Best = 1f;
                v.Body = -1;
                v.SubKey = 0;
                v.Normal = default;
                StaticTree.Sweep(input.Origin, delta, default, 1f, ref v);
                DynamicTree.Sweep(input.Origin, delta, default, v.Best, ref v);
                ref var hit = ref hits[i];
                hit.Body = v.Body;
                if (v.Body < 0)
                {
                    hit.Distance = input.MaxDistance;
                    hit.Point = input.Origin + delta;
                    hit.Normal = default;
                    hit.PointVelocity = default;
                    hit.Material = 0;
                    hit.SubKey = 0;
                    continue;
                }
                var p = input.Origin + delta * v.Best;
                hit.Distance = v.Best * input.MaxDistance;
                hit.Point = p;
                hit.Normal = v.Normal;
                hit.SubKey = v.SubKey;
                ref var b = ref v.Bodies[v.Body];
                hit.Material = b.Material;
                hit.PointVelocity = default;
                if (b.IsDynamic)
                {
                    ref var m = ref Motions.Ptr[v.Body];
                    var w = (b.Pose.rot * m.CenterOfMass.rot) * m.Angular;
                    hit.PointVelocity = m.Linear + M.Cross(w, p - b.Pose.Apply(m.CenterOfMass.pos));
                }
            }
        }

        struct SolidRayVisitor : ISweepVisitor
        {
            public Body* Bodies;
            public Aabb* Bounds;
            public Material* Materials;
            public ShapeStore Shapes;
            public V3 Start;
            public V3 Delta;
            public V3 InvDelta;
            public Filter Filter;
            public int Ignore;
            public float Best;
            public V3 Normal;
            public int Body;
            public int SubKey;

            public bool Visit(int body, ref float maxFraction)
            {
                if (!Accept(Bodies, body, Filter, Ignore)) return true;
                ref var b = ref Bodies[body];
                var r = Materials[b.Material].Response;
                if (r != CollisionResponse.Collide && r != CollisionResponse.CollideRaiseEvents) return true;
                float max = Best;
                if (!Bounds[body].RayHit(Start, InvDelta, max, out _)) return true;
                if (!Narrow.RayShape(Shapes, b.Shape, b.Pose, Start, Delta, max, out float f, out var n, out int sk)) return true;
                if (f > Best || (f == Best && Body >= 0 && body >= Body)) return true;
                Best = f;
                Normal = n;
                Body = body;
                SubKey = sk;
                maxFraction = f;
                return true;
            }
        }
    }
}
