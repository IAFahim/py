using System;
using System.Collections.Generic;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;
using Unity.Mathematics;
using Unity.Physics;
using Unity.Physics.Systems;
using Unity.Transforms;
using EcsWorld = Unity.Entities.World;
using UBoxCollider = Unity.Physics.BoxCollider;
using USphereCollider = Unity.Physics.SphereCollider;
using UCollider = Unity.Physics.Collider;

namespace Py.Unity.Bench
{
    public struct RayResult
    {
        public float Fraction;
        public float3 Normal;
    }

    public interface IEngineRun : IDisposable
    {
        string Engine { get; }
        int DynamicBodiesInEngine { get; }
        void Step();
        void ReadPoses(float3[] positions, quaternion[] rotations);
        void CastRays(NativeArray<float3> starts, NativeArray<float3> ends, NativeArray<RayResult> results, int threads);
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyRayJob : IJobParallelFor
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [ReadOnly] public NativeArray<float3> Starts;
        [ReadOnly] public NativeArray<float3> Ends;
        public NativeArray<RayResult> Results;

        public void Execute(int index)
        {
            var input = new RayInput(Starts[index].ToPy(), Ends[index].ToPy(), Filter.Default);
            Results[index] = World->CastRay(input, out RayHit hit)
                ? new RayResult { Fraction = hit.Fraction, Normal = hit.Normal.ToUnity() }
                : new RayResult { Fraction = -1f };
        }
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyRayPerIndexJob : IJobParallelFor
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [NativeDisableUnsafePtrRestriction] public RayCastInput* Inputs;
        [NativeDisableUnsafePtrRestriction] public RayCastHit* Hits;

        public void Execute(int index)
        {
            ref var ray = ref Inputs[index];
            var input = new RayInput(ray.Origin, ray.Origin + ray.Direction * ray.MaxDistance, ray.Filter, ray.IgnoreBody);
            Hits[index] = World->CastRay(input, out RayHit hit)
                ? new RayCastHit { Body = hit.Body, Distance = hit.Fraction * ray.MaxDistance, Normal = hit.Normal }
                : new RayCastHit { Body = -1, Distance = ray.MaxDistance };
        }
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyRayOneCallJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [NativeDisableUnsafePtrRestriction] public RayCastInput* Inputs;
        [NativeDisableUnsafePtrRestriction] public RayCastHit* Hits;
        public int Count;

        public void Execute() => World->CastRays(Inputs, Hits, 0, Count);
    }

    [BurstCompile]
    public struct UnityRayJob : IJobParallelFor
    {
        [ReadOnly] public CollisionWorld World;
        [ReadOnly] public NativeArray<float3> Starts;
        [ReadOnly] public NativeArray<float3> Ends;
        public NativeArray<RayResult> Results;

        public void Execute(int index)
        {
            var input = new RaycastInput { Start = Starts[index], End = Ends[index], Filter = CollisionFilter.Default };
            Results[index] = World.CastRay(input, out global::Unity.Physics.RaycastHit hit)
                ? new RayResult { Fraction = hit.Fraction, Normal = hit.SurfaceNormal }
                : new RayResult { Fraction = -1f };
        }
    }

    public sealed unsafe class PyRun : IEngineRun
    {
        readonly EcsWorld ecs;
        readonly SceneSpec scene;
        readonly Entity[] bodyEntities;
        readonly SystemHandle stepSystem;
        PyWorld py;

        public string Engine { get; }

        public World* World => py.Value;

        public PyRun(SceneSpec scene, int workers, bool sleeping)
        {
            this.scene = scene;
            Engine = sleeping ? "py sleeping on" : "py";
            ecs = new EcsWorld("py bench");
            var entities = ecs.EntityManager;
            py = PyWorld.Create(scene.Bodies.Length + 64, workers);
            var world = py.Value;
            world->Gravity = scene.Gravity;
            if (!sleeping) world->Solver.SleepVelocity = -1f;
            var shapeIds = new Dictionary<(ShapeKind, V3, float), int>();
            var bodyIds = new int[scene.Bodies.Length];
            bodyEntities = new Entity[scene.Bodies.Length];
            for (int i = 0; i < scene.Bodies.Length; i++)
            {
                var spec = scene.Bodies[i];
                var key = (spec.Kind, spec.Kind == ShapeKind.Box ? spec.HalfExtents : V3.Zero, spec.Kind == ShapeKind.Sphere ? spec.Radius : 0f);
                if (!shapeIds.TryGetValue(key, out int shape))
                {
                    shape = spec.Kind == ShapeKind.Box
                        ? world->Shapes.AddBox(V3.Zero, spec.HalfExtents, Q.Identity)
                        : world->Shapes.AddSphere(V3.Zero, spec.Radius);
                    shapeIds.Add(key, shape);
                }
                if (!spec.Dynamic)
                {
                    bodyIds[i] = world->AddStatic(shape, spec.Pose, Filter.Default);
                    continue;
                }
                bodyIds[i] = world->AddDynamic(shape, spec.Pose, spec.Mass, Filter.Default);
                var entity = entities.CreateEntity();
                entities.AddComponentData(entity, new PyBody { Id = bodyIds[i] });
                entities.AddComponentData(entity, LocalTransform.FromPositionRotation(spec.Pose.pos.ToUnity(), spec.Pose.rot.ToUnity()));
                bodyEntities[i] = entity;
            }
            foreach (var joint in scene.Joints)
                world->AddJoint(Joint.Ball(bodyIds[joint.BodyA], joint.AnchorA, joint.BodyB < 0 ? Joint.World : bodyIds[joint.BodyB], joint.AnchorB));
            entities.AddComponentData(entities.CreateEntity(), py);
            stepSystem = ecs.CreateSystem<PyStepSystem>();
        }

        public int DynamicBodiesInEngine
        {
            get
            {
                int dynamicBodies = 0;
                var world = py.Value;
                for (int i = 0; i < world->BodyCount; i++) if (world->Bodies[i].IsDynamic) dynamicBodies++;
                return dynamicBodies;
            }
        }

        public void Step()
        {
            stepSystem.Update(ecs.Unmanaged);
            ecs.EntityManager.CompleteAllTrackedJobs();
        }

        public void ReadPoses(float3[] positions, quaternion[] rotations)
        {
            var entities = ecs.EntityManager;
            for (int i = 0; i < scene.Bodies.Length; i++)
            {
                if (!scene.Bodies[i].Dynamic)
                {
                    positions[i] = scene.Bodies[i].Pose.pos.ToUnity();
                    rotations[i] = scene.Bodies[i].Pose.rot.ToUnity();
                    continue;
                }
                var transform = entities.GetComponentData<LocalTransform>(bodyEntities[i]);
                positions[i] = transform.Position;
                rotations[i] = transform.Rotation;
            }
        }

        public void CastRays(NativeArray<float3> starts, NativeArray<float3> ends, NativeArray<RayResult> results, int threads)
        {
            var job = new PyRayJob { World = py.Value, Starts = starts, Ends = ends, Results = results };
            if (threads <= 1) job.Run(starts.Length);
            else job.Schedule(starts.Length, 64).Complete();
        }

        public void Dispose()
        {
            ecs.Dispose();
            py.Dispose();
        }
    }

    public sealed class UnityPhysicsRun : IEngineRun
    {
        const float StepSeconds = 1f / 60f;
        readonly EcsWorld ecs;
        readonly SceneSpec scene;
        readonly Entity[] bodyEntities;
        readonly ComponentSystemGroup physicsGroup;
        readonly List<BlobAssetReference<UCollider>> colliders = new List<BlobAssetReference<UCollider>>();
        readonly EntityQuery physicsWorldQuery;
        double elapsed;

        public string Engine { get; }

        public UnityPhysicsRun(SceneSpec scene, bool multiThreaded, bool stabilized = false)
        {
            Engine = stabilized ? "Unity Physics stabilized" : "Unity Physics";
            this.scene = scene;
            ecs = new EcsWorld("Unity Physics bench");
            var physicsSystems = new List<Type>();
            foreach (var system in DefaultWorldInitialization.GetAllSystems(WorldSystemFilterFlags.Default))
                if (system.Namespace != null && system.Namespace.StartsWith("Unity.Physics", StringComparison.Ordinal)) physicsSystems.Add(system);
            DefaultWorldInitialization.AddSystemsToRootLevelSystemGroups(ecs, physicsSystems);
            physicsGroup = ecs.GetExistingSystemManaged<PhysicsSystemGroup>();
            var entities = ecs.EntityManager;
            var step = PhysicsStep.Default;
            step.Gravity = scene.Gravity.ToUnity();
            step.MultiThreaded = (byte)(multiThreaded ? 1 : 0);
            step.SolverStabilizationHeuristicSettings.EnableSolverStabilization = stabilized;
            entities.AddComponentData(entities.CreateEntity(), step);
            var colliderByShape = new Dictionary<(ShapeKind, V3, float), BlobAssetReference<UCollider>>();
            bodyEntities = new Entity[scene.Bodies.Length];
            for (int i = 0; i < scene.Bodies.Length; i++)
            {
                var spec = scene.Bodies[i];
                var key = (spec.Kind, spec.Kind == ShapeKind.Box ? spec.HalfExtents : V3.Zero, spec.Kind == ShapeKind.Sphere ? spec.Radius : 0f);
                if (!colliderByShape.TryGetValue(key, out var collider))
                {
                    collider = spec.Kind == ShapeKind.Box
                        ? UBoxCollider.Create(new BoxGeometry { Center = float3.zero, Orientation = quaternion.identity, Size = 2f * spec.HalfExtents.ToUnity(), BevelRadius = 0.05f })
                        : USphereCollider.Create(new SphereGeometry { Center = float3.zero, Radius = spec.Radius });
                    colliderByShape.Add(key, collider);
                    colliders.Add(collider);
                }
                var entity = entities.CreateEntity();
                entities.AddComponentData(entity, LocalTransform.FromPositionRotation(spec.Pose.pos.ToUnity(), spec.Pose.rot.ToUnity()));
                entities.AddComponentData(entity, new PhysicsCollider { Value = collider });
                entities.AddSharedComponent(entity, new PhysicsWorldIndex(0));
                if (spec.Dynamic)
                {
                    entities.AddComponentData(entity, new PhysicsVelocity());
                    entities.AddComponentData(entity, PhysicsMass.CreateDynamic(collider.Value.MassProperties, spec.Mass));
                    entities.AddComponentData(entity, new PhysicsDamping { Linear = 0.01f, Angular = 0.05f });
                }
                bodyEntities[i] = entity;
            }
            foreach (var joint in scene.Joints)
            {
                var entity = entities.CreateEntity();
                entities.AddComponentData(entity, PhysicsJoint.CreateBallAndSocket(joint.AnchorA.ToUnity(), joint.AnchorB.ToUnity()));
                entities.AddComponentData(entity, new PhysicsConstrainedBodyPair(bodyEntities[joint.BodyA], joint.BodyB < 0 ? Entity.Null : bodyEntities[joint.BodyB], false));
                entities.AddSharedComponent(entity, new PhysicsWorldIndex(0));
            }
            physicsWorldQuery = entities.CreateEntityQuery(ComponentType.ReadOnly<PhysicsWorldSingleton>());
        }

        public int DynamicBodiesInEngine => physicsWorldQuery.GetSingleton<PhysicsWorldSingleton>().PhysicsWorld.NumDynamicBodies;

        public void Step()
        {
            elapsed += StepSeconds;
            ecs.SetTime(new global::Unity.Core.TimeData(elapsed, StepSeconds));
            physicsGroup.Update();
            ecs.EntityManager.CompleteAllTrackedJobs();
        }

        public void ReadPoses(float3[] positions, quaternion[] rotations)
        {
            var entities = ecs.EntityManager;
            for (int i = 0; i < scene.Bodies.Length; i++)
            {
                var transform = entities.GetComponentData<LocalTransform>(bodyEntities[i]);
                positions[i] = transform.Position;
                rotations[i] = transform.Rotation;
            }
        }

        public void CastRays(NativeArray<float3> starts, NativeArray<float3> ends, NativeArray<RayResult> results, int threads)
        {
            var job = new UnityRayJob { World = physicsWorldQuery.GetSingleton<PhysicsWorldSingleton>().CollisionWorld, Starts = starts, Ends = ends, Results = results };
            if (threads <= 1) job.Run(starts.Length);
            else job.Schedule(starts.Length, 64).Complete();
        }

        public void Dispose()
        {
            ecs.Dispose();
            foreach (var collider in colliders) collider.Dispose();
        }
    }
}
