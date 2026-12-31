using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics.X86;
#endif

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
        public const int RayBlock = 16;
        const int RayLanes = 16;
        const int RayPending = 64;

        struct RaySlot
        {
            public V3 Start;
            public V3 Delta;
            public float Best;
            public V3 Normal;
            public int Body;
            public int SubKey;
        }

        struct RayDeferred
        {
            public int Slot;
            public int Body;
        }

        struct RayLane
        {
            public int Deferred;
            public int Sp;
            public int Leaf;
            public int Stage;
            public V3 Origin;
            public V3 Above;
            public V3 Below;
            public V3 Delta;
            public V3 Inv;
            public float Max;
            public float Best;
            public V3 Normal;
            public int SubKey;
            public byte Hit;
            public WideNode* Nodes;
            public int Shape;
        }

        public readonly void CastRays(RayCastInput* inputs, RayCastHit* hits, int start, int count)
        {
            if (count > 0 && StaticTree.Nodes.Length == 1 &&
                (count >= 4 || (DynamicTree.Layered && WatchedDynamics > 8 * count && WatchedDynamics <= 32)) &&
                TryCastSingleStatic(inputs + start, hits + start, count)) return;
            CastTreeRays(inputs, hits, start, count);
        }

        const int LayerReadsPerRay = 128;

        readonly bool ExcludesDynamics(in Filter filter, int rays)
        {
            if (!CurrentLayers) return false;
            int count = WatchedDynamics;
            if (count > WatchLimit && count * 2 >= DynamicIds.Length)
            {
                if ((DynamicIds.Length - 1) / LayerReadsPerRay >= rays || filter.GroupIndex > 0) return false;
                uint layers = 0;
                var bodies = Bodies.Ptr;
                var ids = DynamicIds.Ptr;
                int prefix = Math.Min(16, DynamicIds.Length);
                for (int i = 0; i < prefix; i++)
                    if ((bodies[ids[i]].Filter.BelongsTo & filter.CollidesWith) != 0) return false;
                for (int i = prefix; i < DynamicIds.Length; i++)
                    layers |= bodies[ids[i]].Filter.BelongsTo;
                return (layers & filter.CollidesWith) == 0;
            }
            if (!DynamicTree.Excludes(filter)) return false;
            if (count == 0 || count > WatchLimit) return true;
            if ((count - 1) / LayerReadsPerRay >= rays) return false;
            if (filter.GroupIndex > 0) return (count - 1) / 16 < rays && FiltersMatch(count);
            var checks = DynamicTree.LayerChecks;
            var live = Bodies.Ptr;
            uint belongs = 0;
            for (int i = 0; i < count; i++)
                belongs |= live[checks[i].Body].Filter.BelongsTo;
            return (belongs & filter.CollidesWith) == 0;
        }

        [SkipLocalsInit]
        readonly bool TryCastSingleStatic(RayCastInput* inputs, RayCastHit* hits, int count)
        {
            var filter = inputs[0].Filter;
            if (DynamicTree.Wide.Length != 0 && !ExcludesDynamics(filter, count)) return false;
            int id = -1;
            for (int i = 0; i < StaticTree.Items.Length; i++)
            {
                int candidate = StaticTree.Items.Ptr[i];
                if (!Accept(Bodies.Ptr, candidate, filter, -1)) continue;
                var response = Materials.Ptr[Bodies.Ptr[candidate].Material].Response;
                if (response != CollisionResponse.Collide && response != CollisionResponse.CollideRaiseEvents) continue;
                if (id >= 0) return false;
                id = candidate;
            }
            if (id < 0) return false;
            ref var body = ref Bodies.Ptr[id];
            ref var shape = ref Shapes.Shapes.Ptr[body.Shape];
            if (!shape.IsConvex || shape.Type == ShapeType.ConvexHull || body.IsDynamic) return false;
            for (int i = 1; i < count; i++)
                if (!inputs[i].Filter.Equals(filter)) return false;
            Convex target = Convex.FromShape(Shapes, shape, body.Pose);
            CastSingleStatic(inputs, hits, count, id, body.Material, Bounds.Ptr[id], target);
            return true;
        }

        [SkipLocalsInit]
        static void CastSingleStatic(RayCastInput* inputs, RayCastHit* hits, int count, int id, ushort material, in Aabb bounds, in Convex target)
        {
            for (int i = 0; i < count; i++)
            {
                ref var input = ref inputs[i];
                ref var hit = ref hits[i];
                var delta = input.Direction * input.MaxDistance;
                var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
                if (input.IgnoreBody != id && bounds.RayHit(Aabb.RayAbove(input.Origin, inv), Aabb.RayBelow(input.Origin, inv), inv, 1f, out _) &&
                    Narrow.RayConvex(input.Origin, delta, target, 1f, out float t, out var n) && !(t > 1f))
                    hit = new RayCastHit { Body = id, Distance = t * input.MaxDistance, Point = input.Origin + delta * t, Normal = n, Material = material };
                else
                    hit = new RayCastHit { Body = -1, Distance = input.MaxDistance, Point = input.Origin + delta };
            }
        }

        [SkipLocalsInit]
        readonly void CastTreeRays(RayCastInput* inputs, RayCastHit* hits, int start, int count)
        {
            var slots = stackalloc RaySlot[RayBlock];
            var deferred = stackalloc RayDeferred[RayPending];
            var fields = stackalloc RayDeferred[RayPending];
            var lanes = stackalloc RayLane[RayLanes];
            int* stacks = stackalloc int[RayLanes * Wide.StackSize];
            float* dists = stackalloc float[RayLanes * Wide.StackSize];
            var v = new SolidRayVisitor();
            v.Bodies = Bodies.Ptr;
            v.Bounds = Bounds.Ptr;
            v.Materials = Materials.Ptr;
            v.Shapes = Shapes;
            v.Deferred = deferred;
#if NET
            v.Fields = fields;
#else
            v.Fields = null;
#endif
            bool layered = CanPruneRays(count);
            int singleStatic = StaticTree.Items.Length == 1 && StaticTree.Wide.Length != 0 ? StaticTree.Items.Ptr[0] : -1;
            int end = start + count;
            for (int b0 = start; b0 < end; b0 += RayBlock)
            {
                int b1 = b0 + RayBlock < end ? b0 + RayBlock : end;
                v.DeferredCount = 0;
                v.FieldCount = 0;
                for (int i = b0; i < b1; i++)
                {
                    ref var input = ref inputs[i];
                    float len = input.MaxDistance;
                    v.Delta.x = input.Direction.x * len;
                    v.Delta.y = input.Direction.y * len;
                    v.Delta.z = input.Direction.z * len;
                    v.Start = input.Origin;
                    v.InvDelta = new V3(1f / v.Delta.x, 1f / v.Delta.y, 1f / v.Delta.z);
                    v.Above = Aabb.RayAbove(v.Start, v.InvDelta);
                    v.Below = Aabb.RayBelow(v.Start, v.InvDelta);
                    v.Filter = input.Filter;
                    v.Ignore = input.IgnoreBody;
                    v.Best = 1f;
                    v.Body = -1;
                    v.SubKey = 0;
                    v.Normal = default;
                    v.Slot = i - b0;
                    if (singleStatic >= 0)
                    {
                        float max = 1f;
                        v.Visit(singleStatic, ref max);
                    }
                    else StaticTree.SweepPruned(input.Origin, v.Delta, default, 1f, ref v);
                    if (layered) DynamicTree.SweepLayered(input.Origin, v.Delta, default, v.Best, input.Filter, ref v);
                    else DynamicTree.Sweep(input.Origin, v.Delta, default, v.Best, ref v);
                    ref var slot = ref slots[i - b0];
                    slot.Start = input.Origin;
                    slot.Delta = v.Delta;
                    slot.Best = v.Best;
                    slot.Normal = v.Normal;
                    slot.Body = v.Body;
                    slot.SubKey = v.SubKey;
                }
                if (v.FieldCount > 0) FieldRays(slots, fields, v.FieldCount);
                if (v.DeferredCount > 0) RunDeferred(slots, deferred, v.DeferredCount, lanes, stacks, dists);
                for (int i = b0; i < b1; i++)
                {
                    ref var input = ref inputs[i];
                    ref var slot = ref slots[i - b0];
                    ref var hit = ref hits[i];
                    hit.Body = slot.Body;
                    if (slot.Body < 0)
                    {
                        hit.Distance = input.MaxDistance;
                        hit.Point = input.Origin + slot.Delta;
                        hit.Normal = default;
                        hit.PointVelocity = default;
                        hit.Material = 0;
                        hit.SubKey = 0;
                        continue;
                    }
                    var p = input.Origin + slot.Delta * slot.Best;
                    hit.Distance = slot.Best * input.MaxDistance;
                    hit.Point = p;
                    hit.Normal = slot.Normal;
                    hit.SubKey = slot.SubKey;
                    ref var b = ref Bodies.Ptr[slot.Body];
                    hit.Material = Shapes.HitMaterial(b.Shape, slot.SubKey, b.Material);
                    hit.PointVelocity = default;
                    if (b.IsDynamic)
                    {
                        ref var m = ref Motions.Ptr[slot.Body];
                        var w = (b.Pose.rot * m.CenterOfMass.rot) * m.Angular;
                        hit.PointVelocity = m.Linear + M.Cross(w, p - b.Pose.Apply(m.CenterOfMass.pos));
                    }
                }
            }
        }

        [SkipLocalsInit]
        readonly void RunDeferred(RaySlot* slots, RayDeferred* deferred, int count, RayLane* lanes, int* stacks, float* dists)
        {
            float* enter = stackalloc float[4];
            int* order = stackalloc int[4];
            var items = Shapes.NodeItems.Ptr;
            var tris = Shapes.Triangles.Ptr;
            var verts = Shapes.Vertices.Ptr;
            var shapes = Shapes.Shapes.Ptr;
            int next = 0, active = 0;
            for (int l = 0; l < RayLanes; l++)
            {
                lanes[l].Deferred = -1;
                if (next < count)
                {
                    StartLane(ref lanes[l], next++, slots, deferred, stacks + l * Wide.StackSize, dists + l * Wide.StackSize);
                    active++;
                }
            }
            while (active > 0)
            {
                for (int l = 0; l < RayLanes; l++)
                {
                    ref var lane = ref lanes[l];
                    if (lane.Deferred < 0) continue;
                    int* st = stacks + l * Wide.StackSize;
                    float* sd = dists + l * Wide.StackSize;
                    ref var s = ref shapes[lane.Shape];
                    if (lane.Stage == 1)
                    {
                        int leaf = ~lane.Leaf;
                        int first = leaf >> 3, last = first + (leaf & 7);
                        for (int i = first; i < last; i++)
                        {
                            ref var t = ref tris[s.Data2 + items[i]];
                            Prefetch(verts + t.I0);
                            Prefetch(verts + t.I1);
                            Prefetch(verts + t.I2);
                        }
                        lane.Stage = 2;
                        continue;
                    }
                    if (lane.Stage == 2)
                    {
                        int leaf = ~lane.Leaf;
                        int first = leaf >> 3, last = first + (leaf & 7);
                        for (int i = first; i < last; i++)
                        {
                            int item = items[i];
                            ref var t = ref tris[s.Data2 + item];
                            RayLeaf(lane.Origin, lane.Delta, verts[t.I0], verts[t.I1], verts[t.I2], s.Radius, item, ref lane);
                        }
                        lane.Stage = 0;
                    }
                    else if (lane.Sp > 0)
                    {
                        int sp = --lane.Sp;
                        if (!(sd[sp] > lane.Max))
                        {
                            int code = st[sp];
                            if (code < 0)
                            {
                                int leaf = ~code;
                                int first = leaf >> 3, last = first + (leaf & 7);
                                for (int i = first; i < last; i++) Prefetch(tris + s.Data2 + items[i]);
                                lane.Leaf = code;
                                lane.Stage = 1;
                                continue;
                            }
                            var n = lane.Nodes + code;
                            int mask = Wide.RayMask(n, lane.Above, lane.Below, lane.Inv, default, lane.Max, enter);
                            lane.Sp = Wide.PushNear(n, mask, enter, order, st, sd, lane.Sp);
                        }
                    }
                    if (lane.Sp > 0)
                    {
                        int top = st[lane.Sp - 1];
                        if (top >= 0)
                        {
                            Prefetch(lane.Nodes + top);
                            Prefetch((byte*)(lane.Nodes + top) + 64);
                        }
                        else Prefetch(items + ((~top) >> 3));
                        continue;
                    }
                    FinishLane(ref lane, slots, deferred);
                    if (next < count) StartLane(ref lane, next++, slots, deferred, st, sd);
                    else
                    {
                        lane.Deferred = -1;
                        active--;
                    }
                }
            }
        }

        readonly void StartLane(ref RayLane lane, int d, RaySlot* slots, RayDeferred* deferred, int* st, float* sd)
        {
            ref var slot = ref slots[deferred[d].Slot];
            ref var b = ref Bodies.Ptr[deferred[d].Body];
            ref var s = ref Shapes.Shapes.Ptr[b.Shape];
            lane.Deferred = d;
            lane.Shape = b.Shape;
            lane.Origin = b.Pose.InverseApply(slot.Start);
            lane.Delta = b.Pose.InverseRotate(slot.Delta);
            lane.Inv = new V3(1f / lane.Delta.x, 1f / lane.Delta.y, 1f / lane.Delta.z);
            lane.Above = Aabb.RayAbove(lane.Origin, lane.Inv);
            lane.Below = Aabb.RayBelow(lane.Origin, lane.Inv);
            lane.Max = slot.Best;
            lane.Best = slot.Best;
            lane.Normal = default;
            lane.SubKey = 0;
            lane.Hit = 0;
            lane.Stage = 0;
            lane.Nodes = Shapes.Nodes.Ptr + s.Data;
            lane.Sp = 0;
            if (s.Count == 0) return;
            st[0] = 0;
            sd[0] = float.NegativeInfinity;
            lane.Sp = 1;
            Prefetch(lane.Nodes);
            Prefetch((byte*)lane.Nodes + 64);
        }

        readonly void FinishLane(ref RayLane lane, RaySlot* slots, RayDeferred* deferred)
        {
            if (lane.Hit == 0) return;
            int body = deferred[lane.Deferred].Body;
            ref var slot = ref slots[deferred[lane.Deferred].Slot];
            float f = lane.Best;
            if (f > slot.Best || (f == slot.Best && slot.Body >= 0 && body >= slot.Body)) return;
            slot.Best = f;
            slot.Normal = Bodies.Ptr[body].Pose.Rotate(lane.Normal);
            slot.Body = body;
            slot.SubKey = lane.SubKey;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void RayLeaf(V3 origin, V3 delta, V3 a, V3 b, V3 c, float radius, int item, ref RayLane lane)
        {
            float f;
            V3 n;
            bool hit = radius == 0f
                ? Narrow.RayTriangle(origin, delta, a, b, c, lane.Max, out f, out n)
                : Narrow.RayConvex(origin, delta, Convex.Triangle(a, b, c, radius), lane.Max, out f, out n);
            if (!hit) return;
            if (lane.Hit != 0 && !(f < lane.Best) && !(f == lane.Best && item < lane.SubKey)) return;
            lane.Best = f;
            lane.Normal = n;
            lane.SubKey = item;
            lane.Hit = 1;
            lane.Max = f;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Prefetch(void* p)
        {
#if NET
            if (Sse.IsSupported) Sse.Prefetch0(p);
#endif
        }

        [SkipLocalsInit]
        struct SolidRayVisitor : ISweepVisitor
        {
            public Body* Bodies;
            public Aabb* Bounds;
            public Material* Materials;
            public ShapeStore Shapes;
            public V3 Start;
            public V3 Delta;
            public V3 InvDelta;
            public V3 Above;
            public V3 Below;
            public Filter Filter;
            public int Ignore;
            public float Best;
            public V3 Normal;
            public int Body;
            public int SubKey;
            public int Slot;
            public RayDeferred* Deferred;
            public int DeferredCount;
            public RayDeferred* Fields;
            public int FieldCount;

            public bool Visit(int body, ref float maxFraction)
            {
                if (!Accept(Bodies, body, Filter, Ignore)) return true;
                ref var b = ref Bodies[body];
                var r = Materials[b.Material].Response;
                if (r != CollisionResponse.Collide && r != CollisionResponse.CollideRaiseEvents) return true;
                float max = Best;
                if (!Bounds[body].RayHit(Above, Below, InvDelta, max, out _)) return true;
                ref var s = ref Shapes.Shapes.Ptr[b.Shape];
                if (Deferred != null && DeferredCount < RayPending && s.Type == ShapeType.Mesh)
                {
                    Deferred[DeferredCount++] = new RayDeferred { Slot = Slot, Body = body };
                    return true;
                }
                if (Fields != null && FieldCount < RayPending && s.Type == ShapeType.Heightfield && s.Radius == 0f &&
                    s.Count <= ShapeTraverse.MaxExactFloatCells + 1 && s.Count2 <= ShapeTraverse.MaxExactFloatCells + 1)
                {
                    Fields[FieldCount++] = new RayDeferred { Slot = Slot, Body = body };
                    return true;
                }
                if (!Narrow.RayShape(Shapes, b.Shape, b.Pose, Start, Delta, max, out float f, out var n, out int sk)) return true;
                if (f > Best || (f == Best && Body >= 0 && body >= Body)) return true;
                Best = f;
                Normal = new V3(n.x, n.y, n.z);
                Body = body;
                SubKey = sk;
                maxFraction = f;
                return true;
            }
        }
    }
}
