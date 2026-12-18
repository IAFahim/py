#if PY_UNITY_PHYSICS
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Physics;
using UCollider = Unity.Physics.Collider;
using URayHit = Unity.Physics.RaycastHit;
using UCastHit = Unity.Physics.ColliderCastHit;
using UDistanceHit = Unity.Physics.DistanceHit;

namespace Py.Unity
{
    public unsafe struct UnityPhysicsQueries : IQueries
    {
        public CollisionWorld World;
        [ReadOnly] public NativeArray<BlobAssetReference<UCollider>> Shapes;
        [NativeDisableUnsafePtrRestriction] public ushort* BodyMaterials;
        public int BodyMaterialCount;
        public NativeList<int> Overlaps;

        public UnityPhysicsQueries(CollisionWorld world, NativeArray<BlobAssetReference<UCollider>> shapes)
        {
            World = world;
            Shapes = shapes;
            BodyMaterials = null;
            BodyMaterialCount = 0;
            Overlaps = default;
        }

        public UnityPhysicsQueries(CollisionWorld world, NativeArray<BlobAssetReference<UCollider>> shapes, NativeList<int> overlaps)
        {
            World = world;
            Shapes = shapes;
            BodyMaterials = null;
            BodyMaterialCount = 0;
            Overlaps = overlaps;
        }

        public bool IsDynamic(int body) => (uint)body < (uint)World.NumDynamicBodies;

        public Aabb BodyBounds(int body) => World.Bodies[body].CalculateAabb().ToPy();

        public void OverlapAabb<C>(in Aabb box, in Filter filter, ref C collector) where C : struct, IBodyCollector
        {
            if (!Overlaps.IsCreated) return;
            Overlaps.Clear();
            World.OverlapAabb(PyPhysics.ToUnity(box, filter), ref Overlaps);
            for (int i = 0; i < Overlaps.Length; i++)
                if (!collector.Add(Overlaps[i])) return;
        }

        public static ushort MaterialOf(ushort* materials, int count, int body) => (uint)body < (uint)count ? materials[body] : (ushort)0;

        public static bool Accepts(in NativeArray<RigidBody> bodies, int body, ColliderKey key, in Filter filter, int ignore)
        {
            if (body == ignore || (uint)body >= (uint)bodies.Length) return false;
            var collider = bodies[body].Collider;
            return collider.IsCreated && CollisionFilter.IsCollisionEnabled(filter.ToUnity(), collider.Value.GetCollisionFilter(key));
        }

        public bool CastRay<C>(in RayInput input, ref C collector) where C : struct, ICollector<RayHit>
        {
            var u = PyPhysics.ToUnity(input);
            var a = new RayAdapter<C> { Inner = collector, Ignore = input.IgnoreBody, Materials = BodyMaterials, MaterialCount = BodyMaterialCount };
            World.CastRay(u, ref a);
            collector = a.Inner;
            return collector.Count > 0;
        }

        public bool CastShape<C>(in CastInput input, ref C collector) where C : struct, ICollector<CastHit>
        {
            if ((uint)input.Shape >= (uint)Shapes.Length || !Shapes[input.Shape].IsCreated) return false;
            var start = input.Start.pos.ToUnity();
            var u = new ColliderCastInput(Shapes[input.Shape], start, start + input.Translation.ToUnity(), input.Start.rot.ToUnity());
            var a = new CastAdapter<C> { Inner = collector, Ignore = input.IgnoreBody, Filter = input.Filter, Bodies = World.Bodies, Materials = BodyMaterials, MaterialCount = BodyMaterialCount };
            World.CastCollider(u, ref a);
            collector = a.Inner;
            return collector.Count > 0;
        }

        public bool Distance<C>(in DistanceInput input, ref C collector) where C : struct, ICollector<DistanceHit>
        {
            if ((uint)input.Shape >= (uint)Shapes.Length || !Shapes[input.Shape].IsCreated) return false;
            var u = new ColliderDistanceInput(Shapes[input.Shape], input.MaxDistance, input.Pose.ToUnity());
            var a = new DistanceAdapter<C> { Inner = collector, Ignore = input.IgnoreBody, Filter = input.Filter, Bodies = World.Bodies, Materials = BodyMaterials, MaterialCount = BodyMaterialCount };
            World.CalculateDistance(u, ref a);
            collector = a.Inner;
            return collector.Count > 0;
        }

        public bool PointDistance<C>(in PointInput input, ref C collector) where C : struct, ICollector<DistanceHit>
        {
            var u = PyPhysics.ToUnity(input);
            var a = new DistanceAdapter<C> { Inner = collector, Ignore = input.IgnoreBody, Filter = input.Filter, Materials = BodyMaterials, MaterialCount = BodyMaterialCount, Prefiltered = true };
            World.CalculateDistance(u, ref a);
            collector = a.Inner;
            return collector.Count > 0;
        }

        public bool CastRay(in RayInput input, out RayHit hit)
        {
            var c = new ClosestCollector<RayHit>(1f);
            bool r = CastRay(input, ref c);
            hit = c.Hit;
            return r;
        }

        public bool CastShape(in CastInput input, out CastHit hit)
        {
            var c = new ClosestCollector<CastHit>(1f);
            bool r = CastShape(input, ref c);
            hit = c.Hit;
            return r;
        }

        public bool Distance(in DistanceInput input, out DistanceHit hit)
        {
            var c = new ClosestCollector<DistanceHit>(input.MaxDistance);
            bool r = Distance(input, ref c);
            hit = c.Hit;
            return r;
        }

        struct RayAdapter<C> : global::Unity.Physics.ICollector<URayHit> where C : struct, ICollector<RayHit>
        {
            public C Inner;
            public int Ignore;
            public ushort* Materials;
            public int MaterialCount;

            public bool EarlyOutOnFirstHit => Inner.EarlyOutOnFirstHit;
            public float MaxFraction => Inner.MaxFraction;
            public int NumHits => Inner.Count;

            public bool AddHit(URayHit hit)
            {
                if (hit.RigidBodyIndex == Ignore) return false;
                return Inner.Add(PyPhysics.ToPy(hit, MaterialOf(Materials, MaterialCount, hit.RigidBodyIndex)));
            }
        }

        struct CastAdapter<C> : global::Unity.Physics.ICollector<UCastHit> where C : struct, ICollector<CastHit>
        {
            public C Inner;
            public int Ignore;
            public Filter Filter;
            [ReadOnly] public NativeArray<RigidBody> Bodies;
            public ushort* Materials;
            public int MaterialCount;

            public bool EarlyOutOnFirstHit => Inner.EarlyOutOnFirstHit;
            public float MaxFraction => Inner.MaxFraction;
            public int NumHits => Inner.Count;

            public bool AddHit(UCastHit hit)
            {
                if (!Accepts(Bodies, hit.RigidBodyIndex, hit.ColliderKey, Filter, Ignore)) return false;
                return Inner.Add(PyPhysics.ToPy(hit, MaterialOf(Materials, MaterialCount, hit.RigidBodyIndex)));
            }
        }

        struct DistanceAdapter<C> : global::Unity.Physics.ICollector<UDistanceHit> where C : struct, ICollector<DistanceHit>
        {
            public C Inner;
            public int Ignore;
            public Filter Filter;
            [ReadOnly] public NativeArray<RigidBody> Bodies;
            public ushort* Materials;
            public int MaterialCount;
            public bool Prefiltered;

            public bool EarlyOutOnFirstHit => Inner.EarlyOutOnFirstHit;
            public float MaxFraction => Inner.MaxFraction;
            public int NumHits => Inner.Count;

            public bool AddHit(UDistanceHit hit)
            {
                if (Prefiltered ? hit.RigidBodyIndex == Ignore : !Accepts(Bodies, hit.RigidBodyIndex, hit.ColliderKey, Filter, Ignore)) return false;
                return Inner.Add(PyPhysics.ToPy(hit, MaterialOf(Materials, MaterialCount, hit.RigidBodyIndex)));
            }
        }
    }
}
#endif
