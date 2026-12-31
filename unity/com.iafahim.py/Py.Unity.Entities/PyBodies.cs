#if PY_ENTITIES
using System;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Transforms;

namespace Py.Unity
{
    public enum PyShapeKind : byte
    {
        Box = 0,
        Sphere = 1,
        Capsule = 2,
        Cylinder = 3
    }

    public enum PyBodyMode : byte
    {
        Static,
        Dynamic,
        Kinematic
    }

    public struct PySpawnOrder : IComponentData
    {
        public int Value;

        struct Entry : IComparable<Entry>
        {
            public Entity Entity;
            public int Index;
            public int Order;

            public readonly int CompareTo(Entry other)
            {
                int order = Order.CompareTo(other.Order);
                return order != 0 ? order : Index.CompareTo(other.Index);
            }
        }

        internal static void Sort(EntityManager entities, NativeArray<Entity> batch)
        {
            if (batch.Length < 2) return;
            int first = 0;
            while (first < batch.Length && !entities.HasComponent<PySpawnOrder>(batch[first])) first++;
            if (first == batch.Length) return;
            var list = new NativeList<Entry>(batch.Length, Allocator.Temp);
            for (int i = 0; i < batch.Length; i++)
            {
                var e = batch[i];
                int order = i >= first && entities.HasComponent<PySpawnOrder>(e)
                    ? entities.GetComponentData<PySpawnOrder>(e).Value : int.MaxValue;
                list.Add(new Entry { Entity = e, Index = i, Order = order });
            }
            list.Sort();
            for (int i = 0; i < batch.Length; i++) batch[i] = list[i].Entity;
            list.Dispose();
        }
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
        public byte OverrideMotion;
        public byte ReportTriggers;
        public V3 InitialLinearVelocity;
        public V3 InitialAngularVelocity;
        public float LinearDamping;
        public float AngularDamping;
        public float GravityFactor;
    }

    public struct PyBodyCleanup : ICleanupComponentData
    {
        public int Id;
        internal int SpawnShapePlusOne;
        internal int SpawnNumber;

        public readonly int Generation => SpawnNumber;
    }

    struct PySuspendedShape : IComponentData
    {
        int indexPlusOne;

        internal static void Save(EntityManager entities, Entity e, in World world, int body, bool suspended = false, int spawnShapePlusOne = 0)
        {
            if (suspended || entities.HasComponent<Disabled>(e))
                entities.AddComponentData(e, new PySuspendedShape
                {
                    indexPlusOne = spawnShapePlusOne > 0 ? spawnShapePlusOne : world.Bodies[body].Shape + 1
                });
        }

        internal static PySuspendedShape Take(EntityManager entities, Entity e)
        {
            if (!entities.HasComponent<PySuspendedShape>(e)) return default;
            var saved = entities.GetComponentData<PySuspendedShape>(e);
            entities.RemoveComponent<PySuspendedShape>(e);
            return saved;
        }

        readonly bool Matches(in ShapeStore shapes, ShapeType type, V3 a, V3 b, float radius)
        {
            if ((uint)(indexPlusOne - 1) >= (uint)shapes.Shapes.Length) return false;
            ref var s = ref shapes[indexPlusOne - 1];
            return s.Type == type && s.A.Equals(a) && s.B.Equals(b) && s.Radius == radius && s.Orientation.Equals(Q.Identity);
        }

        internal readonly int Sphere(ref ShapeStore shapes, V3 center, float radius) =>
            Matches(shapes, ShapeType.Sphere, center, default, radius) ? indexPlusOne - 1 : shapes.AddSphere(center, radius);

        internal readonly int Capsule(ref ShapeStore shapes, V3 a, V3 b, float radius) =>
            Matches(shapes, ShapeType.Capsule, a, b, radius) ? indexPlusOne - 1 : shapes.AddCapsule(a, b, radius);

        internal readonly int Cylinder(ref ShapeStore shapes, V3 center, float radius, float halfHeight)
        {
            const int sides = 20;
            if (Matches(shapes, ShapeType.Cylinder, center, default, 0f) &&
                shapes[indexPlusOne - 1].C.Equals(new V3(radius, halfHeight, sides))) return indexPlusOne - 1;
            return shapes.AddCylinder(center, Q.Identity, radius, halfHeight, sides);
        }

        internal readonly int Box(ref ShapeStore shapes, V3 center, V3 size) =>
            Matches(shapes, ShapeType.Box, center, size, 0f) ? indexPlusOne - 1 : shapes.AddBox(center, size, Q.Identity);
    }

    unsafe struct PyBodyRetirements
    {
        readonly PyCharacterHost* host;
        readonly byte* mask;
        readonly int size;

        internal PyBodyRetirements(PyCharacterHost* characters, int bodies, int removed)
        {
            host = characters;
            size = bodies;
            mask = host != null && removed > 1 ? (byte*)UnsafeUtility.Malloc(size, 16, Allocator.Temp) : null;
            if (mask != null) new Span<byte>(mask, size).Clear();
        }

        internal readonly void Retire(int id)
        {
            if (mask != null) mask[id] = 1;
            else if (host != null) host->ReleaseBodyReferences(id);
        }

        internal readonly void Finish()
        {
            if (mask == null) return;
            host->ReleaseBodyReferences(new ReadOnlySpan<byte>(mask, size));
            UnsafeUtility.Free(mask, Allocator.Temp);
        }
    }

    unsafe struct PyDrivenFrame
    {
        internal Buf<int> Platforms;
        internal Buf<byte> Seen;
        internal bool Changed;
        internal bool Prepared;

        internal void Begin(bool changed)
        {
            Platforms.Clear();
            Changed = changed;
        }

        internal void Apply(ref World world, int id, Pose target)
        {
            if ((uint)id >= (uint)world.Bodies.Length) return;
            ref var body = ref world.Bodies.Ptr[id];
            if (!body.IsAlive) return;
            Changed |= !body.Pose.pos.Equals(target.pos) || !body.Pose.rot.Equals(target.rot);
            body.Pose = target;
            if ((body.Flags & (BodyFlags.Kinematic | BodyFlags.Character)) == BodyFlags.Kinematic) Platforms.Add(id);
        }

        internal void Dispose()
        {
            Platforms.Dispose();
            Seen.Dispose();
        }
    }

    enum PyControllerPass : byte
    {
        Combined,
        Gather,
        Simulate
    }

    public static unsafe class PyBodies
    {
        internal static int WorkersFor(int workers, int count, int grain)
        {
            if (workers == 1 || count <= grain) return 1;
            int limit = workers <= 0 ? PyJobs.Workers : Math.Min(workers, World.MaxWorkers);
            return Math.Min(limit, 1 + (count - 1) / grain);
        }

        internal const int PiecesPerWorker = 4;

        internal static int PiecesFor(int workers, int count, int grain)
        {
            if (workers <= 1) return 1;
            int pieces = workers * PiecesPerWorker;
            int most = count / grain;
            if (most < pieces) pieces = most;
            return pieces < workers ? workers : pieces;
        }

        public static int AddShape(ref ShapeStore shapes, in PyBodyDefinition body) => AddShape(ref shapes, body, default);

        static int AddShape(ref ShapeStore shapes, in PyBodyDefinition body, PySuspendedShape saved)
        {
            switch (body.Shape)
            {
                case PyShapeKind.Sphere:
                    return saved.Sphere(ref shapes, body.Center, body.Size.x);
                case PyShapeKind.Cylinder:
                    return saved.Cylinder(ref shapes, body.Center, body.Size.x, body.Size.y);
                case PyShapeKind.Capsule:
                    var halfSegment = new V3(0f, body.Size.y, 0f);
                    return saved.Capsule(ref shapes, body.Center - halfSegment, body.Center + halfSegment, body.Size.x);
                default:
                    return saved.Box(ref shapes, body.Center, body.Size);
            }
        }

        public static ushort MaterialIndex(ref World world, in Material material)
        {
            for (int i = 0; i < world.Materials.Length; i++)
                if (world.Materials.Ptr[i].Equals(material)) return (ushort)i;
            return world.AddMaterial(material);
        }

        public static int Add(ref World world, in PyBodyDefinition body, Pose pose) => Add(ref world, body, pose, default);

        internal static int Add(ref World world, in PyBodyDefinition body, Pose pose, PySuspendedShape saved)
        {
            int shape = AddShape(ref world.Shapes, body, saved);
            ushort material = MaterialIndex(ref world, body.Material);
            int id;
            switch (body.Mode)
            {
                case PyBodyMode.Dynamic:
                    id = world.AddDynamic(shape, pose, body.Mass, body.Filter, material);
                    if (body.OverrideMotion != 0)
                    {
                        ref var motion = ref world.MotionRef(id);
                        motion.Linear = body.InitialLinearVelocity;
                        if (!body.InitialAngularVelocity.Equals(V3.Zero))
                            motion.Angular = M.Conjugate(pose.rot * motion.CenterOfMass.rot) * body.InitialAngularVelocity;
                        motion.LinearDamping = body.LinearDamping;
                        motion.AngularDamping = body.AngularDamping;
                        motion.GravityFactor = body.GravityFactor;
                    }
                    break;
                case PyBodyMode.Kinematic:
                    id = world.AddKinematic(shape, pose, body.Filter, material);
                    break;
                default:
                    id = world.AddStatic(shape, pose, body.Filter, material);
                    break;
            }
            if (body.Material.Response == CollisionResponse.CollideRaiseEvents)
                world.BodyRef(id).Flags |= BodyFlags.ReportContacts;
            if (body.ReportTriggers != 0 || body.Material.Response == CollisionResponse.RaiseTriggerEvents)
                world.BodyRef(id).Flags |= BodyFlags.ReportTriggers;
            return id;
        }

        internal static EntityQuery RemovedQuery<TCleanup, TDefinition>(ref SystemState state, params ComponentType[] required)
            where TCleanup : unmanaged, ICleanupComponentData
            where TDefinition : unmanaged, IComponentData
        {
            var cleanup = new[] { ComponentType.ReadOnly<TCleanup>() };
            var removed = new EntityQueryDesc[3 + required.Length];
            removed[0] = new EntityQueryDesc { All = cleanup, None = new[] { ComponentType.ReadOnly<PyBody>() }, Options = EntityQueryOptions.IncludeDisabledEntities };
            removed[1] = new EntityQueryDesc { All = cleanup, None = new[] { ComponentType.ReadOnly<TDefinition>() }, Options = EntityQueryOptions.IncludeDisabledEntities };
            removed[2] = new EntityQueryDesc { All = new[] { ComponentType.ReadOnly<TCleanup>(), ComponentType.ReadOnly<Disabled>() }, Options = EntityQueryOptions.IncludeDisabledEntities };
            for (int i = 0; i < required.Length; i++)
                removed[i + 3] = new EntityQueryDesc { All = cleanup, None = new[] { required[i] }, Options = EntityQueryOptions.IncludeDisabledEntities };
            return state.GetEntityQuery(removed);
        }

        internal static void ControllerQueries<TCleanup, TDefinition>(ref SystemState state, out EntityQuery pending, out EntityQuery removed, params ComponentType[] required)
            where TCleanup : unmanaged, ICleanupComponentData
            where TDefinition : unmanaged, IComponentData
        {
            removed = RemovedQuery<TCleanup, TDefinition>(ref state, required);
            var all = new ComponentType[required.Length + 2];
            required.CopyTo(all, 0);
            all[required.Length] = ComponentType.ReadOnly<TDefinition>();
            all[required.Length + 1] = ComponentType.Exclude<PyBody>();
            pending = state.GetEntityQuery(all);
        }

        public static Pose PoseOf(in LocalTransform transform) => new Pose(transform.Rotation.ToPy(), transform.Position.ToPy());
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateBefore(typeof(PyStepSystem))]
    public unsafe partial struct PyBodySpawnSystem : ISystem, ISystemStartStop
    {
        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Drive : IJobChunk
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public PyDrivenFrame* Frame;
            [ReadOnly] public ComponentTypeHandle<PyBody> Ids;
            [ReadOnly] public ComponentTypeHandle<LocalTransform> Transforms;
            public bool StructuralChange;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                if (unfilteredChunkIndex == 0) Frame->Begin(StructuralChange || World->BroadphaseStamp == 0);
                var ids = chunk.GetComponentDataPtrRO(ref Ids);
                var transforms = chunk.GetComponentDataPtrRO(ref Transforms);
                for (int i = 0; i < chunk.Count; i++)
                    Frame->Apply(ref *World, ids[i].Id, PyBodies.PoseOf(transforms[i]));
            }
        }

        PyWorldBindings bindings;
        EntityQuery pendingQuery;
        EntityQuery removedQuery;
        EntityQuery drivenQuery;
        ComponentTypeHandle<PyBody> ids;
        ComponentTypeHandle<LocalTransform> transforms;
        PyDrivenFrame* frame;
        Entity frameBinding;

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            pendingQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyBodyDefinition>(), ComponentType.Exclude<PyBody>());
            removedQuery = PyBodies.RemovedQuery<PyBodyCleanup, PyBodyDefinition>(ref state);
            drivenQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<LocalTransform>(), ComponentType.ReadOnly<PyDriven>());
            ids = state.GetComponentTypeHandle<PyBody>(true);
            transforms = state.GetComponentTypeHandle<LocalTransform>(true);
            state.RequireForUpdate(bindings.Worlds);
        }

        public void OnUpdate(ref SystemState state)
        {
            var world = bindings.Resolve(state.EntityManager).Value;
            if (world == null) return;
            var entities = state.EntityManager;
            if (frame != null && !frameBinding.Equals(bindings.Session)) ReleaseFrame(entities);
            bool structural = !pendingQuery.IsEmptyIgnoreFilter || !removedQuery.IsEmptyIgnoreFilter;
            if (structural) UpdateBodies(entities, world);
            if (drivenQuery.IsEmptyIgnoreFilter)
            {
                if (frame != null) frame->Prepared = false;
                return;
            }
            if (frame == null)
            {
                entities.CompleteDependencyBeforeRW<PyWorld>();
                frame = (PyDrivenFrame*)UnsafeUtility.Malloc(sizeof(PyDrivenFrame), 64, Allocator.Persistent);
                *frame = default;
                frameBinding = bindings.Session;
                bindings.Binding.Driven = frame;
                entities.SetComponentData(frameBinding, bindings.Binding);
            }
            ids.Update(ref state);
            transforms.Update(ref state);
            frame->Prepared = true;
            state.Dependency = new Drive
            {
                World = world, Frame = frame, Ids = ids, Transforms = transforms, StructuralChange = structural
            }.Schedule(drivenQuery, state.Dependency);
        }

        void UpdateBodies(EntityManager entities, World* world)
        {
            entities.CompleteDependencyBeforeRW<PyWorld>();
            if (!removedQuery.IsEmptyIgnoreFilter)
            {
                var removed = removedQuery.ToEntityArray(Allocator.Temp);
                PySpawnOrder.Sort(entities, removed);
                var retired = new PyBodyRetirements(bindings.Binding.Characters, world->Bodies.Length, removed.Length);
                for (int i = 0; i < removed.Length; i++)
                {
                    var e = removed[i];
                    var cleanup = entities.GetComponentData<PyBodyCleanup>(e);
                    int id = cleanup.Id;
                    PySuspendedShape.Save(entities, e, *world, id, spawnShapePlusOne: cleanup.SpawnShapePlusOne);
                    retired.Retire(id);
                    world->Remove(id);
                    entities.RemoveComponent<PyBody>(e);
                    entities.RemoveComponent<PyDriven>(e);
                }
                retired.Finish();
                removed.Dispose();
                entities.RemoveComponent<PyBodyCleanup>(removedQuery);
            }
            if (!pendingQuery.IsEmptyIgnoreFilter)
            {
                var pending = pendingQuery.ToEntityArray(Allocator.Temp);
                PySpawnOrder.Sort(entities, pending);
                int spawned = bindings.Binding.SpawnedBodies;
                bindings.Binding.SpawnedBodies = spawned + pending.Length;
                entities.SetComponentData(bindings.Session, bindings.Binding);
                for (int i = 0; i < pending.Length; i++)
                {
                    var e = pending[i];
                    var body = entities.GetComponentData<PyBodyDefinition>(e);
                    var pose = body.Mode != PyBodyMode.Static && entities.HasComponent<LocalTransform>(e) ? PyBodies.PoseOf(entities.GetComponentData<LocalTransform>(e)) : body.Pose;
                    int id = PyBodies.Add(ref *world, body, pose, PySuspendedShape.Take(entities, e));
                    entities.AddComponentData(e, new PyBody { Id = id });
                    entities.AddComponentData(e, new PyBodyCleanup { Id = id, SpawnShapePlusOne = world->Bodies[id].Shape + 1, SpawnNumber = ++spawned });
                    if (body.Mode == PyBodyMode.Kinematic) entities.AddComponent<PyDriven>(e);
                }
                pending.Dispose();
            }
            if (!world->StaticTreeCurrent) world->UpdateBroadphase();
        }

        public void OnStartRunning(ref SystemState state)
        {
        }

        public void OnStopRunning(ref SystemState state)
        {
            if (frame != null && !state.EntityManager.Exists(frameBinding)) ReleaseFrame(state.EntityManager);
        }

        public void OnDestroy(ref SystemState state) => ReleaseFrame(state.EntityManager);

        void ReleaseFrame(EntityManager entities)
        {
            if (frame == null) return;
            entities.CompleteDependencyBeforeRW<PyWorld>();
            if (entities.Exists(frameBinding) && entities.HasComponent<PyWorldBinding>(frameBinding))
            {
                var bound = entities.GetComponentData<PyWorldBinding>(frameBinding);
                if (bound.Driven == frame)
                {
                    bound.Driven = null;
                    entities.SetComponentData(frameBinding, bound);
                }
            }
            frame->Dispose();
            UnsafeUtility.Free(frame, Allocator.Persistent);
            frame = null;
        }
    }
}
#endif
