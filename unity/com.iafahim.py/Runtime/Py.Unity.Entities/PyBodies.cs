#if PY_ENTITIES
using System;
using Unity.Collections;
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
    }

    struct PySuspendedShape : IComponentData
    {
        int indexPlusOne;

        internal static void Save(EntityManager entities, Entity e, in World world, int body, bool suspended = false)
        {
            if (suspended || entities.HasComponent<Disabled>(e))
                entities.AddComponentData(e, new PySuspendedShape { indexPlusOne = world.BodyRef(body).Shape + 1 });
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
    public unsafe partial struct PyBodySpawnSystem : ISystem
    {
        PyWorldBindings bindings;
        EntityQuery pendingQuery;
        EntityQuery removedQuery;

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            pendingQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyBodyDefinition>(), ComponentType.Exclude<PyBody>());
            removedQuery = PyBodies.RemovedQuery<PyBodyCleanup, PyBodyDefinition>(ref state);
            state.RequireForUpdate(bindings.Worlds);
        }

        public void OnUpdate(ref SystemState state)
        {
            var world = bindings.Resolve(state.EntityManager).Value;
            if (world == null) return;
            if (pendingQuery.IsEmptyIgnoreFilter && removedQuery.IsEmptyIgnoreFilter) return;
            var entities = state.EntityManager;
            entities.CompleteDependencyBeforeRW<PyWorld>();
            if (!removedQuery.IsEmptyIgnoreFilter)
            {
                var removed = removedQuery.ToEntityArray(Allocator.Temp);
                for (int i = 0; i < removed.Length; i++)
                {
                    var e = removed[i];
                    int id = entities.GetComponentData<PyBodyCleanup>(e).Id;
                    PySuspendedShape.Save(entities, e, *world, id);
                    world->Remove(id);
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
                int id = PyBodies.Add(ref *world, body, pose, PySuspendedShape.Take(entities, e));
                entities.AddComponentData(e, new PyBody { Id = id });
                entities.AddComponentData(e, new PyBodyCleanup { Id = id });
                if (body.Mode == PyBodyMode.Kinematic) entities.AddComponent<PyDriven>(e);
            }
            pending.Dispose();
        }
    }
}
#endif
