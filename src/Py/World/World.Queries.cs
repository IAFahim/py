using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Accept(Body* bodies, int body, in Filter filter, int ignore)
        {
            ref var b = ref bodies[body];
            return body != ignore && b.IsAlive && (b.Mode & Modes.NoQuery) == 0 && Filter.IsEnabled(filter, b.Filter);
        }

        [SkipLocalsInit]
        public readonly bool CastRay<C>(in RayInput input, ref C collector) where C : struct, ICollector<RayHit>
        {
            var v = new RayVisitor<C>();
            v.Bodies = Bodies.Ptr;
            v.Bounds = Bounds.Ptr;
            v.Shapes = Shapes;
            v.Input = input;
            v.Collector = collector;
            var delta = input.End - input.Start;
            v.InvDelta = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            v.Above = Aabb.RayAbove(input.Start, v.InvDelta);
            v.Below = Aabb.RayBelow(input.Start, v.InvDelta);
            float max = collector.MaxFraction;
            StaticTree.SweepPruned(input.Start, delta, default, max, ref v);
            if (!v.Stop) DynamicTree.Sweep(input.Start, delta, default, max, ref v);
            collector = v.Collector;
            return collector.Count > 0;
        }

        public readonly bool CastRay(in RayInput input, out RayHit hit)
        {
            var c = new ClosestCollector<RayHit>(1f);
            bool r = CastRay(input, ref c);
            hit = c.Hit;
            return r;
        }

        [SkipLocalsInit]
        struct RayVisitor<C> : ISweepVisitor where C : struct, ICollector<RayHit>
        {
            public Body* Bodies;
            public Aabb* Bounds;
            public V3 InvDelta;
            public V3 Above;
            public V3 Below;
            public ShapeStore Shapes;
            public RayInput Input;
            public C Collector;
            public bool Stop;

            public bool Visit(int body, ref float maxFraction)
            {
                if (!Accept(Bodies, body, Input.Filter, Input.IgnoreBody)) return true;
                float max = M.Min(maxFraction, Collector.MaxFraction);
                if (!Bounds[body].RayHit(Above, Below, InvDelta, max, out _)) return true;
                ref var b = ref Bodies[body];
                var delta = Input.End - Input.Start;
                if (!Narrow.RayShape(Shapes, b.Shape, b.Pose, Input.Start, delta, max, out float f, out var n, out int sk)) return true;
                var hit = new RayHit { Fraction = f, Position = Input.Start + delta * f, Normal = n, Body = body, SubKey = sk, Material = b.Material };
                if (Collector.Add(hit))
                {
                    if (Collector.EarlyOutOnFirstHit)
                    {
                        Stop = true;
                        return false;
                    }
                    maxFraction = Collector.MaxFraction;
                }
                return true;
            }
        }

        [SkipLocalsInit]
        public readonly bool CastShape<C>(in CastInput input, ref C collector) where C : struct, ICollector<CastHit>
        {
            fixed (CastInput* ip = &input)
            fixed (ShapeStore* shapes = &Shapes)
            {
                CastVisitor<C> v;
                v.Stop = false;
                v.Bodies = Bodies.Ptr;
                v.Bounds = Bounds.Ptr;
                v.Shapes = shapes;
                v.Input = ip;
                v.Collector = collector;
                var bb = Aabb.Transform(ip->Start, shapes->Shapes.Ptr[ip->Shape].LocalBounds);
                v.Origin = bb.Center;
                v.Inflate = bb.Extents * 0.5f;
                v.InvDelta = new V3(1f / ip->Translation.x, 1f / ip->Translation.y, 1f / ip->Translation.z);
                v.Above = Aabb.RayAbove(v.Origin, v.InvDelta);
                v.Below = Aabb.RayBelow(v.Origin, v.InvDelta);
                float max = collector.MaxFraction;
                StaticTree.SweepPruned(v.Origin, ip->Translation, v.Inflate, max, ref v);
                if (!v.Stop) DynamicTree.Sweep(v.Origin, ip->Translation, v.Inflate, max, ref v);
                collector = v.Collector;
                return collector.Count > 0;
            }
        }

        public readonly bool CastShape(in CastInput input, out CastHit hit)
        {
            var c = new ClosestCollector<CastHit>(1f);
            bool r = CastShape(input, ref c);
            hit = c.Hit;
            return r;
        }

        [SkipLocalsInit]
        struct CastVisitor<C> : ISweepVisitor where C : struct, ICollector<CastHit>
        {
            public Body* Bodies;
            public Aabb* Bounds;
            public V3 Origin;
            public V3 Inflate;
            public V3 InvDelta;
            public V3 Above;
            public V3 Below;
            public ShapeStore* Shapes;
            public CastInput* Input;
            public C Collector;
            public bool Stop;

            public bool Visit(int body, ref float maxFraction)
            {
                if (!Accept(Bodies, body, Input->Filter, Input->IgnoreBody)) return true;
                float max = M.Min(maxFraction, Collector.MaxFraction);
                var bb = Bounds[body];
                if (!new Aabb(bb.min - Inflate, bb.max + Inflate).RayHit(Above, Below, InvDelta, max, out _)) return true;
                ref var b = ref Bodies[body];
                if (!Narrow.CastShape(*Shapes, Input->Shape, Input->Start, Input->Translation, b.Shape, b.Pose, max, out float f, out var p, out var n, out int sk)) return true;
                var hit = new CastHit { Fraction = f, Position = p, Normal = n, Body = body, SubKey = sk, Material = b.Material };
                if (Collector.Add(hit))
                {
                    if (Collector.EarlyOutOnFirstHit)
                    {
                        Stop = true;
                        return false;
                    }
                    maxFraction = Collector.MaxFraction;
                }
                return true;
            }
        }

        [SkipLocalsInit]
        public readonly bool Distance<C>(in DistanceInput input, ref C collector) where C : struct, ICollector<DistanceHit>
        {
            var box = Aabb.Transform(input.Pose, Shapes[input.Shape].LocalBounds).Expanded(M.Max(input.MaxDistance, 0f));
            var v = new DistanceVisitor<C>();
            v.Bodies = Bodies.Ptr;
            v.Bounds = Bounds.Ptr;
            v.Box = box;
            v.Shapes = Shapes;
            v.Input = input;
            v.Collector = collector;
            StaticTree.OverlapPruned(box, ref v);
            if (!v.Stop) DynamicTree.Overlap(box, ref v);
            collector = v.Collector;
            return collector.Count > 0;
        }

        public readonly bool Distance(in DistanceInput input, out DistanceHit hit)
        {
            var c = new ClosestCollector<DistanceHit>(input.MaxDistance);
            bool r = Distance(input, ref c);
            hit = c.Hit;
            return r;
        }

        [SkipLocalsInit]
        struct DistanceVisitor<C> : IBodyCollector where C : struct, ICollector<DistanceHit>
        {
            public Body* Bodies;
            public Aabb* Bounds;
            public Aabb Box;
            public ShapeStore Shapes;
            public DistanceInput Input;
            public C Collector;
            public bool Stop;

            public bool Add(int body)
            {
                if (!Accept(Bodies, body, Input.Filter, Input.IgnoreBody)) return true;
                if (!Bounds[body].Overlaps(Box)) return true;
                ref var b = ref Bodies[body];
                float max = M.Min(Input.MaxDistance, Collector.MaxFraction);
                if (!Narrow.DistanceShape(Shapes, Input.Shape, Input.Pose, b.Shape, b.Pose, max, out float d, out var p, out var n, out int sk)) return true;
                var hit = new DistanceHit { Distance = d, Position = p, Normal = n, Body = body, SubKey = sk, Material = b.Material };
                if (Collector.Add(hit) && Collector.EarlyOutOnFirstHit)
                {
                    Stop = true;
                    return false;
                }
                return true;
            }
        }

        public readonly void OverlapAabb<C>(in Aabb box, in Filter filter, ref C collector) where C : struct, IBodyCollector
        {
            var v = new FilterCollector<C>();
            v.Bodies = Bodies.Ptr;
            v.Bounds = Bounds.Ptr;
            v.Box = box;
            v.Filter = filter;
            v.Inner = collector;
            StaticTree.OverlapPruned(box, ref v);
            if (!v.Stop) DynamicTree.Overlap(box, ref v);
            collector = v.Inner;
        }

        struct FilterCollector<C> : IBodyCollector where C : struct, IBodyCollector
        {
            public Body* Bodies;
            public Aabb* Bounds;
            public Aabb Box;
            public Filter Filter;
            public C Inner;
            public bool Stop;

            public bool Add(int body)
            {
                if (!Bounds[body].Overlaps(Box) || !Accept(Bodies, body, Filter, -1)) return true;
                if (Inner.Add(body)) return true;
                Stop = true;
                return false;
            }
        }
    }
}
