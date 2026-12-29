#if PY_UNITY_PHYSICS
using Py.Vehicles;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Physics;
using Unity.Physics.Extensions;
using UCollider = Unity.Physics.Collider;
using URayHit = Unity.Physics.RaycastHit;
using UCastHit = Unity.Physics.ColliderCastHit;

namespace Py.Unity
{
    public unsafe struct UnityWheelGround : IWheelGround
    {
        public PhysicsWorld World;
        [ReadOnly] public NativeArray<BlobAssetReference<UCollider>> Shapes;
        [NativeDisableUnsafePtrRestriction] public float* SurfaceGrip;
        public int SurfaceCount;

        public UnityWheelGround(PhysicsWorld world, NativeArray<BlobAssetReference<UCollider>> shapes)
        {
            World = world;
            Shapes = shapes;
            SurfaceGrip = null;
            SurfaceCount = 0;
        }

        public bool CastWheel(in WheelCast cast, out WheelGroundHit hit)
        {
            hit = default;
            float distance;
            if (cast.Shape < 0)
            {
                float reach = cast.Length + cast.Radius;
                var input = new RaycastInput { Start = cast.Origin.ToUnity(), End = (cast.Origin + cast.Direction * reach).ToUnity(), Filter = cast.Filter.ToUnity() };
                var c = new SolidRay { Ignore = cast.IgnoreBody, Max = 1f };
                if (!World.CollisionWorld.CastRay(input, ref c)) return false;
                distance = c.Hit.Fraction * reach - cast.Radius;
                if (distance < 0f) distance = 0f;
                Fill(ref hit, c.Hit.Position, c.Hit.SurfaceNormal, c.Hit.RigidBodyIndex, c.Hit.Material.CustomTags, distance);
            }
            else
            {
                if ((uint)cast.Shape >= (uint)Shapes.Length || !Shapes[cast.Shape].IsCreated) return false;
                var start = cast.Origin.ToUnity();
                var input = new ColliderCastInput(Shapes[cast.Shape], start, start + (cast.Direction * cast.Length).ToUnity(), cast.Rotation.ToUnity());
                var c = new SolidCast { Ignore = cast.IgnoreBody, Max = 1f, Filter = cast.Filter, Bodies = World.Bodies };
                if (!World.CollisionWorld.CastCollider(input, ref c)) return false;
                distance = c.Hit.Fraction * cast.Length;
                Fill(ref hit, c.Hit.Position, c.Hit.SurfaceNormal, c.Hit.RigidBodyIndex, c.Hit.Material.CustomTags, distance);
            }
            return true;
        }

        void Fill(ref WheelGroundHit hit, global::Unity.Mathematics.float3 point, global::Unity.Mathematics.float3 normal, int body, byte surface, float distance)
        {
            hit.Point = point.ToPy();
            hit.Normal = normal.ToPy();
            hit.Body = body;
            hit.Distance = distance;
            hit.BodyVelocity = World.GetLinearVelocity(body, point).ToPy();
            hit.Surface = surface;
            if (hit.Surface < (uint)SurfaceCount)
            {
                float grip = SurfaceGrip[hit.Surface];
                hit.GripLoss = grip >= 1f ? 0f : grip <= 0f ? 1f : 1f - grip;
            }
        }

        static bool Solid(in global::Unity.Physics.Material m) => VehicleWorld.IsSolid(m.CollisionResponse.ToPy());

        struct SolidRay : global::Unity.Physics.ICollector<URayHit>
        {
            public URayHit Hit;
            public float Max;
            public int Ignore;
            public int Count;

            public bool EarlyOutOnFirstHit => false;
            public float MaxFraction => Max;
            public int NumHits => Count;

            public bool AddHit(URayHit hit)
            {
                if (hit.RigidBodyIndex == Ignore || hit.Fraction > Max || (Count > 0 && hit.Fraction == Max && hit.RigidBodyIndex >= Hit.RigidBodyIndex)) return false;
                if (!Solid(hit.Material)) return false;
                Max = hit.Fraction;
                Hit = hit;
                Count = 1;
                return true;
            }
        }

        struct SolidCast : global::Unity.Physics.ICollector<UCastHit>
        {
            public UCastHit Hit;
            public float Max;
            public int Ignore;
            public int Count;
            public Filter Filter;
            [ReadOnly] public NativeArray<RigidBody> Bodies;

            public bool EarlyOutOnFirstHit => false;
            public float MaxFraction => Max;
            public int NumHits => Count;

            public bool AddHit(UCastHit hit)
            {
                if (hit.Fraction > Max || (Count > 0 && hit.Fraction == Max && hit.RigidBodyIndex >= Hit.RigidBodyIndex)) return false;
                if (!UnityPhysicsQueries.Accepts(Bodies, hit.RigidBodyIndex, hit.ColliderKey, Filter, Ignore) || !Solid(hit.Material)) return false;
                Max = hit.Fraction;
                Hit = hit;
                Count = 1;
                return true;
            }
        }
    }

    public struct UnityImpulseSink : IImpulseSink
    {
        public PhysicsWorld World;

        public UnityImpulseSink(PhysicsWorld world) => World = world;

        public void ApplyImpulse(int body, V3 impulse, V3 point)
        {
            if ((uint)body < (uint)World.NumDynamicBodies) World.ApplyImpulse(body, impulse.ToUnity(), point.ToUnity());
        }
    }
}
#endif
