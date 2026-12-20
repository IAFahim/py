#if PY_ENTITIES
using System;
using Py.Vehicles;
using Unity.Burst;
using Unity.Jobs;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Transforms;

namespace Py.Unity
{
    public struct PyVehicleDefinition : IComponentData
    {
        public VehicleSpec Spec;
        public V3 HalfExtents;
        public V3 CenterOfMass;
        public Filter Filter;
        public float Mass;
        public float LinearDamping;
        public float AngularDamping;
    }

    [InternalBufferCapacity(4)]
    public struct PyWheel : IBufferElementData
    {
        public WheelSpec Spec;
        public WheelState State;
        public WheelContact Contact;
    }

    [InternalBufferCapacity(16)]
    public struct PyVehicleTable : IBufferElementData
    {
        public float Value;
    }

    public struct PyVehicleInput : IComponentData
    {
        public float Steering;
        public float Throttle;
        public float Brake;
        public float Handbrake;
    }

    public struct PyVehicleState : IComponentData
    {
        public VehicleState State;
        public VehicleTelemetry Telemetry;
    }

    public struct PyVehicleCleanup : ICleanupComponentData
    {
        public int Body;
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyVehicleTickJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [NativeDisableUnsafePtrRestriction] public PyVehicleHost* Host;
        public float DeltaTime;

        public void Execute() => Host->Step(ref *World, DeltaTime);
    }

    public unsafe struct PyVehicleHost : IDisposable
    {
        public Buf<int> Bodies;
        public Buf<VehicleBody> Chassis;
        public Buf<VehicleSpec> Specs;
        public Buf<VehicleState> States;
        public Buf<VehicleInput> Inputs;
        public Buf<VehicleTelemetry> Telemetry;
        public Buf<WheelSpec> WheelSpecs;
        public Buf<WheelState> Wheels;
        public Buf<WheelContact> Contacts;
        public Buf<float> Table;

        public static PyVehicleHost Create() => new PyVehicleHost
        {
            Bodies = new Buf<int>(8),
            Chassis = new Buf<VehicleBody>(8),
            Specs = new Buf<VehicleSpec>(8),
            States = new Buf<VehicleState>(8),
            Inputs = new Buf<VehicleInput>(8),
            Telemetry = new Buf<VehicleTelemetry>(8),
            WheelSpecs = new Buf<WheelSpec>(32),
            Wheels = new Buf<WheelState>(32),
            Contacts = new Buf<WheelContact>(32),
            Table = new Buf<float>(128)
        };

        public readonly int Count => Bodies.Length;

        public static int AddChassis(ref World world, in PyVehicleDefinition vehicle, Pose pose) => AddChassis(ref world, vehicle, pose, default);

        internal static int AddChassis(ref World world, in PyVehicleDefinition vehicle, Pose pose, PySuspendedShape saved)
        {
            int shape = saved.Box(ref world.Shapes, V3.Zero, vehicle.HalfExtents);
            int body = world.AddDynamic(shape, pose, vehicle.Mass, vehicle.Filter);
            ref var motion = ref world.MotionRef(body);
            motion.CenterOfMass = new Pose(Q.Identity, vehicle.CenterOfMass);
            motion.LinearDamping = vehicle.LinearDamping;
            motion.AngularDamping = vehicle.AngularDamping;
            return body;
        }

        public void Clear()
        {
            Bodies.Clear();
            Chassis.Clear();
            Specs.Clear();
            States.Clear();
            Inputs.Clear();
            Telemetry.Clear();
            WheelSpecs.Clear();
            Wheels.Clear();
            Contacts.Clear();
            Table.Clear();
        }

        public int Gather(int body, in VehicleSpec spec, in PyVehicleState state, in PyVehicleInput input, PyWheel* wheels, int wheelCount, float* table, int tableCount)
        {
            var placed = spec;
            int tableStart = Table.Length;
            placed.FirstWheel = WheelSpecs.Length;
            placed.WheelCount = wheelCount;
            placed.TorqueCurveStart += tableStart;
            placed.ForwardGearStart += tableStart;
            placed.ReverseGearStart += tableStart;
            for (int w = 0; w < wheelCount; w++)
            {
                WheelSpecs.Add(wheels[w].Spec);
                Wheels.Add(wheels[w].State);
                Contacts.Add(wheels[w].Contact);
            }
            Table.AddRange(table, tableCount);
            Chassis.Add(default);
            Specs.Add(placed);
            States.Add(state.State);
            Telemetry.Add(state.Telemetry);
            Inputs.Add(new VehicleInput { Steering = input.Steering, Throttle = input.Throttle, Brake = input.Brake, Handbrake = input.Handbrake });
            return Bodies.Add(body);
        }

        public void Step(ref World world, float deltaTime)
        {
            int count = Bodies.Length;
            if (count == 0) return;
            world.UpdateBroadphase();
            VehicleWorld.Step(in world, Bodies.AsSpan(), Chassis.AsSpan(), Specs.AsSpan(), States.AsSpan(), Inputs.AsSpan(), Wheels.AsSpan(), WheelSpecs.AsSpan(), Contacts.AsSpan(), Telemetry.AsSpan(), Table.AsSpan(), deltaTime, 0, count);
            VehicleWorld.StoreMotions(in world, Bodies.AsSpan(), Chassis.AsSpan(), Telemetry.AsSpan(), 0, count);
            VehicleWorld.Wake(ref world, Bodies.AsSpan(), Telemetry.AsSpan());
            VehicleWorld.ApplyReactions(ref world, Specs.AsSpan(), Telemetry.AsSpan(), Contacts.AsSpan());
        }

        public readonly void Scatter(int index, ref PyVehicleState state, PyWheel* wheels)
        {
            state.State = States.Ptr[index];
            state.Telemetry = Telemetry.Ptr[index];
            ref var spec = ref Specs.Ptr[index];
            for (int w = 0; w < spec.WheelCount; w++)
            {
                wheels[w].State = Wheels.Ptr[spec.FirstWheel + w];
                wheels[w].Contact = Contacts.Ptr[spec.FirstWheel + w];
            }
        }

        public void Dispose()
        {
            Bodies.Dispose();
            Chassis.Dispose();
            Specs.Dispose();
            States.Dispose();
            Inputs.Dispose();
            Telemetry.Dispose();
            WheelSpecs.Dispose();
            Wheels.Dispose();
            Contacts.Dispose();
            Table.Dispose();
        }
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateAfter(typeof(PyCharacterSystem))]
    [UpdateBefore(typeof(PyStepSystem))]
    public unsafe partial struct PyVehicleSystem : ISystem
    {
        PyWorldBindings bindings;
        EntityQuery pendingQuery;
        EntityQuery liveQuery;
        EntityQuery removedQuery;
        EntityTypeHandle entityType;
        NativeList<ArchetypeChunk> liveChunks;
        PyVehicleHost* host;

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            pendingQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyVehicleDefinition>(), ComponentType.ReadOnly<LocalTransform>(), ComponentType.Exclude<PyBody>());
            liveQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyVehicleCleanup>(), ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<PyVehicleDefinition>(), ComponentType.ReadOnly<PyVehicleInput>(), ComponentType.ReadOnly<PyVehicleTable>(), ComponentType.ReadWrite<PyVehicleState>(), ComponentType.ReadWrite<PyWheel>());
            removedQuery = PyBodies.RemovedQuery<PyVehicleCleanup, PyVehicleDefinition>(ref state);
            entityType = state.GetEntityTypeHandle();
            state.RequireForUpdate(bindings.Worlds);
        }

        public void OnUpdate(ref SystemState state)
        {
            var world = bindings.Resolve(state.EntityManager).Value;
            if (world == null) return;
            if (pendingQuery.IsEmptyIgnoreFilter && liveQuery.IsEmptyIgnoreFilter && removedQuery.IsEmptyIgnoreFilter) return;
            var entities = state.EntityManager;
            entities.CompleteDependencyBeforeRW<LocalTransform>();
            if (!removedQuery.IsEmptyIgnoreFilter)
            {
                var removed = removedQuery.ToEntityArray(Allocator.Temp);
                for (int i = 0; i < removed.Length; i++)
                {
                    var e = removed[i];
                    int id = entities.GetComponentData<PyVehicleCleanup>(e).Body;
                    PySuspendedShape.Save(entities, e, *world, id);
                    world->Remove(id);
                    entities.RemoveComponent<PyBody>(e);
                }
                removed.Dispose();
                entities.RemoveComponent<PyVehicleCleanup>(removedQuery);
            }
            if (!pendingQuery.IsEmptyIgnoreFilter)
            {
                var pending = pendingQuery.ToEntityArray(Allocator.Temp);
                for (int i = 0; i < pending.Length; i++)
                {
                    var e = pending[i];
                    int body = PyVehicleHost.AddChassis(ref *world, entities.GetComponentData<PyVehicleDefinition>(e), PyBodies.PoseOf(entities.GetComponentData<LocalTransform>(e)), PySuspendedShape.Take(entities, e));
                    entities.AddComponentData(e, new PyBody { Id = body });
                    entities.AddComponentData(e, new PyVehicleCleanup { Body = body });
                }
                pending.Dispose();
            }
            if (liveQuery.IsEmptyIgnoreFilter) return;
            if (host == null)
            {
                host = (PyVehicleHost*)UnsafeUtility.Malloc(sizeof(PyVehicleHost), 64, Allocator.Persistent);
                *host = PyVehicleHost.Create();
            }
            PyBodies.CollectLiveChunks(liveQuery, ref liveChunks);
            entityType.Update(ref state);
            host->Clear();
            for (int chunkIndex = 0; chunkIndex < liveChunks.Length; chunkIndex++)
            {
                var live = liveChunks[chunkIndex].GetNativeArray(entityType);
                for (int i = 0; i < live.Length; i++)
                {
                    var e = live[i];
                    var wheels = entities.GetBuffer<PyWheel>(e);
                    var table = entities.GetBuffer<PyVehicleTable>(e, true);
                    host->Gather(entities.GetComponentData<PyBody>(e).Id, entities.GetComponentData<PyVehicleDefinition>(e).Spec, entities.GetComponentData<PyVehicleState>(e), entities.GetComponentData<PyVehicleInput>(e),
                        (PyWheel*)wheels.GetUnsafePtr(), wheels.Length, (float*)table.GetUnsafeReadOnlyPtr(), table.Length);
                }
            }
            new PyVehicleTickJob { World = world, Host = host, DeltaTime = world->FixedDelta }.Run();
            int vehicleIndex = 0;
            for (int chunkIndex = 0; chunkIndex < liveChunks.Length; chunkIndex++)
            {
                var live = liveChunks[chunkIndex].GetNativeArray(entityType);
                for (int i = 0; i < live.Length; i++)
                {
                    var e = live[i];
                    var vehicle = entities.GetComponentData<PyVehicleState>(e);
                    var wheels = entities.GetBuffer<PyWheel>(e);
                    host->Scatter(vehicleIndex++, ref vehicle, (PyWheel*)wheels.GetUnsafePtr());
                    entities.SetComponentData(e, vehicle);
                }
            }
        }

        public void OnDestroy(ref SystemState state)
        {
            if (liveChunks.IsCreated) liveChunks.Dispose();
            if (host == null) return;
            host->Dispose();
            UnsafeUtility.Free(host, Allocator.Persistent);
            host = null;
        }
    }
}
#endif
