using System;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

namespace Unity.Physics
{
    public struct CollisionFilter : IEquatable<CollisionFilter>
    {
        public uint BelongsTo;
        public uint CollidesWith;
        public int GroupIndex;

        public static readonly CollisionFilter Default = new CollisionFilter { BelongsTo = 0xffffffff, CollidesWith = 0xffffffff, GroupIndex = 0 };

        public static bool IsCollisionEnabled(CollisionFilter filterA, CollisionFilter filterB)
        {
            if (filterA.GroupIndex > 0 && filterA.GroupIndex == filterB.GroupIndex) return true;
            if (filterA.GroupIndex < 0 && filterA.GroupIndex == filterB.GroupIndex) return false;
            return (filterA.BelongsTo & filterB.CollidesWith) != 0 && (filterB.BelongsTo & filterA.CollidesWith) != 0;
        }

        public bool Equals(CollisionFilter o) => BelongsTo == o.BelongsTo && CollidesWith == o.CollidesWith && GroupIndex == o.GroupIndex;
        public override bool Equals(object? o) => o is CollisionFilter f && Equals(f);
        public override int GetHashCode() => HashCode.Combine(BelongsTo, CollidesWith, GroupIndex);
    }

    public enum CollisionResponsePolicy : byte
    {
        Collide = 0,
        CollideRaiseCollisionEvents = 1,
        RaiseTriggerEvents = 3,
        None = byte.MaxValue - 1
    }

    public struct Material
    {
        internal MaterialFlags Flags;
        public CombinePolicy FrictionCombinePolicy;
        public CombinePolicy RestitutionCombinePolicy;
        public byte CustomTags;
        public float Friction;
        public float Restitution;

        public CollisionResponsePolicy CollisionResponse
        {
            get
            {
                if ((Flags & MaterialFlags.DisableCollisions) != 0) return CollisionResponsePolicy.None;
                if ((Flags & MaterialFlags.IsTrigger) != 0) return CollisionResponsePolicy.RaiseTriggerEvents;
                if ((Flags & MaterialFlags.EnableCollisionEvents) != 0) return CollisionResponsePolicy.CollideRaiseCollisionEvents;
                return CollisionResponsePolicy.Collide;
            }
            set
            {
                Flags &= ~(MaterialFlags.DisableCollisions | MaterialFlags.IsTrigger | MaterialFlags.EnableCollisionEvents);
                if (value == CollisionResponsePolicy.None) Flags |= MaterialFlags.DisableCollisions;
                else if (value == CollisionResponsePolicy.RaiseTriggerEvents) Flags |= MaterialFlags.IsTrigger;
                else if (value == CollisionResponsePolicy.CollideRaiseCollisionEvents) Flags |= MaterialFlags.EnableCollisionEvents;
            }
        }

        [Flags]
        internal enum MaterialFlags : byte
        {
            None = 0,
            IsTrigger = 1 << 0,
            EnableCollisionEvents = 1 << 1,
            EnableMassFactors = 1 << 2,
            EnableSurfaceVelocity = 1 << 3,
            DisableCollisions = 1 << 4,
            EnableDetailedStaticMeshCollision = 1 << 5
        }

        public enum CombinePolicy : byte
        {
            GeometricMean,
            Minimum,
            Maximum,
            ArithmeticMean
        }
    }

    public struct ColliderKey
    {
        public uint Value { get; internal set; }

        public static readonly ColliderKey Empty = new ColliderKey { Value = uint.MaxValue };

        public static ColliderKey Of(uint value) => new ColliderKey { Value = value };
    }

    public interface IQueryResult
    {
        float Fraction { get; }
        int RigidBodyIndex { get; }
        ColliderKey ColliderKey { get; }
        Material Material { get; }
        Entity Entity { get; }
        float3 Position { get; }
        float3 SurfaceNormal { get; }
    }

    public interface ICollector<T> where T : struct, IQueryResult
    {
        bool EarlyOutOnFirstHit { get; }
        float MaxFraction { get; }
        int NumHits { get; }
        bool AddHit(T hit);
    }

    public struct RaycastHit : IQueryResult
    {
        public float Fraction { get; set; }
        public int RigidBodyIndex { get; set; }
        public ColliderKey ColliderKey { get; set; }
        public Material Material { get; set; }
        public Entity Entity { get; set; }
        public float3 Position { get; set; }
        public float3 SurfaceNormal { get; set; }
    }

    public struct ColliderCastHit : IQueryResult
    {
        public float Fraction { get; set; }
        public int RigidBodyIndex { get; set; }
        public ColliderKey ColliderKey { get; set; }
        public Material Material { get; set; }
        public Entity Entity { get; set; }
        public float3 Position { get; set; }
        public float3 SurfaceNormal { get; set; }
    }

    public struct DistanceHit : IQueryResult
    {
        public float Fraction { get; set; }
        public int RigidBodyIndex { get; set; }
        public ColliderKey ColliderKey { get; set; }
        public Material Material { get; set; }
        public Entity Entity { get; set; }
        public float3 Position { get; set; }
        public float3 SurfaceNormal { get; set; }
        public float Distance => Fraction;
    }

    public struct RaycastInput
    {
        float3 origin;
        float3 displacement;
        public CollisionFilter Filter;

        public float3 Start
        {
            get => origin;
            set
            {
                float3 end = origin + displacement;
                origin = value;
                displacement = end - value;
            }
        }

        public float3 End
        {
            get => origin + displacement;
            set => displacement = value - origin;
        }
    }

    public unsafe struct ColliderCastInput
    {
        public Collider* Collider;
        public quaternion Orientation { get; set; }
        public float3 Start { get; set; }
        public float3 End { get; set; }
        public float QueryColliderScale { get; set; }

        public ColliderCastInput(BlobAssetReference<Collider> collider, float3 start, float3 end, quaternion orientation, float queryColliderScale = 1f)
        {
            Collider = (Collider*)collider.GetUnsafePtr();
            Orientation = orientation;
            Start = start;
            End = end;
            QueryColliderScale = queryColliderScale;
        }
    }

    public unsafe struct ColliderDistanceInput
    {
        public Collider* Collider;
        public RigidTransform Transform;
        public float Scale;
        public float MaxDistance;

        public ColliderDistanceInput(BlobAssetReference<Collider> collider, float maxDistance, RigidTransform transform, float uniformScale = 1f)
        {
            Collider = (Collider*)collider.GetUnsafePtr();
            MaxDistance = maxDistance;
            Transform = transform;
            Scale = uniformScale;
        }
    }

    public struct PointDistanceInput
    {
        public float3 Position;
        public float MaxDistance;
        public CollisionFilter Filter;
    }

    public struct Collider
    {
        public CollisionFilter Filter;
        public float Radius;
        public float3 Center;
        public float3 Size;

        public CollisionFilter GetCollisionFilter(ColliderKey colliderKey) => Filter;
    }

    public struct BoxGeometry
    {
        public float3 Center { get; set; }
        public quaternion Orientation { get; set; }
        public float3 Size { get; set; }
        public float BevelRadius { get; set; }
    }

    public struct SphereGeometry
    {
        public float3 Center { get; set; }
        public float Radius { get; set; }
    }

    public static class BoxCollider
    {
        public static BlobAssetReference<Collider> Create(BoxGeometry geometry) => BlobAssetReference<Collider>.Create(new Collider { Filter = CollisionFilter.Default, Center = geometry.Center, Size = geometry.Size });
    }

    public static class SphereCollider
    {
        public static BlobAssetReference<Collider> Create(SphereGeometry geometry) => BlobAssetReference<Collider>.Create(new Collider { Filter = CollisionFilter.Default, Center = geometry.Center, Radius = geometry.Radius });
    }

    public struct RigidBody
    {
        public BlobAssetReference<Collider> Collider;
        public RigidTransform WorldFromBody;
        public Entity Entity;
        public byte CustomTags;
        public float Scale;
    }

    public struct CollisionWorld
    {
        public NativeArray<RigidBody> AllBodies;
        public int DynamicCount;
        public NativeArray<RaycastHit> PlantedRays;
        public NativeArray<ColliderCastHit> PlantedCasts;
        public NativeArray<DistanceHit> PlantedDistances;

        public int NumBodies => AllBodies.Length;
        public int NumDynamicBodies => DynamicCount;
        public NativeArray<RigidBody> Bodies => AllBodies;

        public bool CastRay<T>(RaycastInput input, ref T collector) where T : struct, ICollector<RaycastHit>
        {
            for (int i = 0; i < PlantedRays.Length; i++)
            {
                var h = PlantedRays[i];
                var f = AllBodies[h.RigidBodyIndex].Collider.Value.Filter;
                if (!CollisionFilter.IsCollisionEnabled(input.Filter, f) || h.Fraction > collector.MaxFraction) continue;
                if (collector.AddHit(h) && collector.EarlyOutOnFirstHit) break;
            }
            return collector.NumHits > 0;
        }

        public bool CastCollider<T>(ColliderCastInput input, ref T collector) where T : struct, ICollector<ColliderCastHit>
        {
            for (int i = 0; i < PlantedCasts.Length; i++)
            {
                var h = PlantedCasts[i];
                if (h.Fraction > collector.MaxFraction) continue;
                if (collector.AddHit(h) && collector.EarlyOutOnFirstHit) break;
            }
            return collector.NumHits > 0;
        }

        public bool CalculateDistance<T>(ColliderDistanceInput input, ref T collector) where T : struct, ICollector<DistanceHit>
        {
            for (int i = 0; i < PlantedDistances.Length; i++)
            {
                var h = PlantedDistances[i];
                if (h.Fraction > collector.MaxFraction) continue;
                if (collector.AddHit(h) && collector.EarlyOutOnFirstHit) break;
            }
            return collector.NumHits > 0;
        }

        public bool CalculateDistance<T>(PointDistanceInput input, ref T collector) where T : struct, ICollector<DistanceHit>
        {
            for (int i = 0; i < PlantedDistances.Length; i++)
            {
                var h = PlantedDistances[i];
                var f = AllBodies[h.RigidBodyIndex].Collider.Value.Filter;
                if (!CollisionFilter.IsCollisionEnabled(input.Filter, f) || h.Fraction > collector.MaxFraction) continue;
                if (collector.AddHit(h) && collector.EarlyOutOnFirstHit) break;
            }
            return collector.NumHits > 0;
        }

        public void BuildBroadphase(ref PhysicsWorld world, float timeStep, float3 gravity, bool buildStaticTree = true)
        {
        }
    }

    public struct PhysicsWorld : IDisposable
    {
        public CollisionWorld CollisionWorld;
        public NativeArray<float3> LinearVelocities;

        public PhysicsWorld(int numStaticBodies, int numDynamicBodies, int numJoints)
        {
            CollisionWorld = default;
            CollisionWorld.AllBodies = new NativeArray<RigidBody>(numStaticBodies + numDynamicBodies, Allocator.Persistent);
            CollisionWorld.DynamicCount = numDynamicBodies;
            LinearVelocities = new NativeArray<float3>(numDynamicBodies, Allocator.Persistent);
        }

        public int NumDynamicBodies => CollisionWorld.NumDynamicBodies;
        public NativeArray<RigidBody> Bodies => CollisionWorld.Bodies;
        public NativeArray<RigidBody> StaticBodies => CollisionWorld.Bodies;

        public void Dispose()
        {
            CollisionWorld.AllBodies.Dispose();
            LinearVelocities.Dispose();
        }
    }
}

namespace Unity.Physics.Extensions
{
    public static class PhysicsWorldExtensions
    {
        public static float3 GetLinearVelocity(this in PhysicsWorld world, int rigidBodyIndex, float3 point) =>
            0 <= rigidBodyIndex && rigidBodyIndex < world.NumDynamicBodies ? world.LinearVelocities[rigidBodyIndex] : default;

        public static void ApplyImpulse(this PhysicsWorld world, int rigidBodyIndex, float3 linearImpulse, float3 point)
        {
            var v = world.LinearVelocities;
            v[rigidBodyIndex] = v[rigidBodyIndex] + linearImpulse;
        }
    }
}
