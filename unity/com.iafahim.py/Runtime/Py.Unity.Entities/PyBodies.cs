#if PY_ENTITIES
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Entities;
using Unity.Transforms;

namespace Py.Unity
{
    public enum PyShapeKind : byte
    {
        Box,
        Sphere,
        Capsule
    }

    public enum PyBodyMode : byte
    {
        Static,
        Dynamic,
        Kinematic
    }

    public struct PyBodyDefinition : IComponentData
    {
        public Pose Pose;
        public V3 Center;
        public V3 Size;
        public Material Material;
        public Filter Filter;
        public float Mass;
        public PyShapeKind Shape;
        public PyBodyMode Mode;
    }

    public struct PyBodyCleanup : ICleanupComponentData
    {
        public int Id;
    }

    public static unsafe class PyBodies
    {
        public static int AddShape(ref ShapeStore shapes, in PyBodyDefinition body)
        {
            switch (body.Shape)
            {
                case PyShapeKind.Sphere:
                    return shapes.AddSphere(body.Center, body.Size.x);
                case PyShapeKind.Capsule:
                    var halfSegment = new V3(0f, body.Size.y, 0f);
                    return shapes.AddCapsule(body.Center - halfSegment, body.Center + halfSegment, body.Size.x);
                default:
                    return shapes.AddBox(body.Center, body.Size, Q.Identity);
            }
        }

        public static ushort MaterialIndex(ref World world, in Material material)
        {
            for (int i = 0; i < world.Materials.Length; i++)
                if (world.Materials.Ptr[i].Equals(material)) return (ushort)i;
            return world.AddMaterial(material);
        }

        public static int Add(ref World world, in PyBodyDefinition body, Pose pose)
        {
            int shape = AddShape(ref world.Shapes, body);
            ushort material = MaterialIndex(ref world, body.Material);
            switch (body.Mode)
            {
                case PyBodyMode.Dynamic:
                    return world.AddDynamic(shape, pose, body.Mass, body.Filter, material);
                case PyBodyMode.Kinematic:
                    return world.AddKinematic(shape, pose, body.Filter, material);
                default:
                    return world.AddStatic(shape, pose, body.Filter, material);
            }
        }

        internal static EntityQuery RemovedQuery<TCleanup, TDefinition>(ref SystemState state)
            where TCleanup : unmanaged, ICleanupComponentData
            where TDefinition : unmanaged, IComponentData
        {
            var cleanup = new[] { ComponentType.ReadOnly<TCleanup>() };
            return state.GetEntityQuery(
                new EntityQueryDesc { All = cleanup, None = new[] { ComponentType.ReadOnly<PyBody>() }, Options = EntityQueryOptions.IncludeDisabledEntities },
                new EntityQueryDesc { All = cleanup, None = new[] { ComponentType.ReadOnly<TDefinition>() }, Options = EntityQueryOptions.IncludeDisabledEntities });
        }

        internal static void CollectLiveChunks(EntityQuery query, ref NativeList<ArchetypeChunk> chunks)
        {
            if (!chunks.IsCreated) chunks = new NativeList<ArchetypeChunk>(8, Allocator.Persistent);
            chunks.Clear();
            query.CompleteDependency();
            new CollectChunks { Chunks = chunks }.Run(query);
        }

        struct CollectChunks : IJobChunk
        {
            public NativeList<ArchetypeChunk> Chunks;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask) => Chunks.Add(chunk);
        }

        public static Pose PoseOf(in LocalTransform transform) => new Pose(transform.Rotation.ToPy(), transform.Position.ToPy());
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateBefore(typeof(PyStepSystem))]
    public unsafe partial struct PyBodySpawnSystem : ISystem
    {
        EntityQuery worldQuery;
        EntityQuery pendingQuery;
        EntityQuery removedQuery;

        public void OnCreate(ref SystemState state)
        {
            worldQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyWorld>());
            pendingQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyBodyDefinition>(), ComponentType.Exclude<PyBody>());
            removedQuery = PyBodies.RemovedQuery<PyBodyCleanup, PyBodyDefinition>(ref state);
            state.RequireForUpdate(worldQuery);
        }

        public void OnUpdate(ref SystemState state)
        {
            if (pendingQuery.IsEmptyIgnoreFilter && removedQuery.IsEmptyIgnoreFilter) return;
            var world = worldQuery.GetSingleton<PyWorld>().Value;
            if (world == null) return;
            var entities = state.EntityManager;
            entities.CompleteDependencyBeforeRW<LocalTransform>();
            if (!removedQuery.IsEmptyIgnoreFilter)
            {
                var removed = removedQuery.ToEntityArray(Allocator.Temp);
                for (int i = 0; i < removed.Length; i++)
                {
                    var e = removed[i];
                    world->Remove(entities.GetComponentData<PyBodyCleanup>(e).Id);
                    entities.RemoveComponent<PyBody>(e);
                    entities.RemoveComponent<PyDriven>(e);
                }
                removed.Dispose();
                entities.RemoveComponent<PyBodyCleanup>(removedQuery);
            }
            if (pendingQuery.IsEmptyIgnoreFilter) return;
            var pending = pendingQuery.ToEntityArray(Allocator.Temp);
            for (int i = 0; i < pending.Length; i++)
            {
                var e = pending[i];
                var body = entities.GetComponentData<PyBodyDefinition>(e);
                var pose = body.Mode != PyBodyMode.Static && entities.HasComponent<LocalTransform>(e) ? PyBodies.PoseOf(entities.GetComponentData<LocalTransform>(e)) : body.Pose;
                int id = PyBodies.Add(ref *world, body, pose);
                entities.AddComponentData(e, new PyBody { Id = id });
                entities.AddComponentData(e, new PyBodyCleanup { Id = id });
                if (body.Mode == PyBodyMode.Kinematic) entities.AddComponent<PyDriven>(e);
            }
            pending.Dispose();
        }
    }
}
#endif
