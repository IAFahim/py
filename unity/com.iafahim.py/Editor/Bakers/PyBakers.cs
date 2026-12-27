#if PY_ENTITIES
using Unity.Collections;
using Unity.Entities;
using UnityEngine.Pool;
using UnityEngine;

namespace Py.Unity
{
    public sealed class PyWorldBaker : Baker<PyWorldAuthoring>
    {
        public override void Bake(PyWorldAuthoring authoring)
        {
            var settings = DependsOn(authoring.Settings);
            if (settings == null)
            {
                Debug.LogError("py World on '" + authoring.name + "' has no Settings. Assign a py World Settings asset (Create > py > World Settings); no py world runs until then.", authoring);
                return;
            }
            AddComponent(GetEntity(TransformUsageFlags.None), settings.ToSettings());
        }
    }

    public sealed class PyBodyBaker : Baker<PyBodyAuthoring>
    {
        public override void Bake(PyBodyAuthoring authoring)
        {
            var body = DependsOn(authoring.Body);
            if (body == null)
            {
                Debug.LogError("py Body on '" + authoring.name + "' has no Body asset. Assign one (Create > py > Body); this object stays out of the py world until then.", authoring);
                return;
            }
            var t = GetComponent<Transform>();
            var definition = body.ToDefinition(t.position, t.rotation, t.lossyScale);
            var flags = definition.Mode == PyBodyMode.Static ? TransformUsageFlags.None : TransformUsageFlags.Dynamic | TransformUsageFlags.WorldSpace;
            var entity = GetEntity(flags);
            AddComponent(entity, definition);
            if (definition.ReportTriggers != 0 || definition.Material.Response == CollisionResponse.RaiseTriggerEvents)
                AddBuffer<PyTriggerEvent>(entity);
            if (definition.Material.Response == CollisionResponse.CollideRaiseEvents)
                AddBuffer<PyContactEvent>(entity);
        }
    }

    public sealed class PyJointBaker : Baker<PyJointAuthoring>
    {
        public override void Bake(PyJointAuthoring authoring)
        {
            var a = DependsOn(authoring.BodyA);
            var b = DependsOn(authoring.BodyB);
            if (a == null || b == null || a == b)
            {
                Debug.LogError("py Joint on '" + authoring.name + "' needs two different py Body references.", authoring);
                return;
            }
            var first = GetEntity(a, TransformUsageFlags.None);
            var second = GetEntity(b, TransformUsageFlags.None);
            var scaleA = GetComponent<Transform>(a).lossyScale;
            var scaleB = GetComponent<Transform>(b).lossyScale;
            var link = authoring.ToDefinition(first, second, scaleA, scaleB);
            var entity = GetEntity(TransformUsageFlags.None);
            AddComponent(entity, link);
            AddComponent(entity, new PyJointSource { Owner = authoring });
        }
    }

    [BakingType]
    struct PyJointSource : IComponentData
    {
        public UnityObjectRef<PyJointAuthoring> Owner;
    }

    [WorldSystemFilter(WorldSystemFilterFlags.BakingSystem)]
    public partial struct PyJointOrderBakingSystem : ISystem
    {
        EntityQuery joints;
        ComponentLookup<PyJointSource> sources;
        ComponentLookup<PyJoint> definitions;

        public void OnCreate(ref SystemState state)
        {
            joints = state.GetEntityQuery(new EntityQueryDesc
            {
                All = new[] { ComponentType.ReadOnly<PyJointSource>(), ComponentType.ReadWrite<PyJoint>() },
                Options = EntityQueryOptions.IncludeDisabledEntities | EntityQueryOptions.IncludePrefab
            });
            state.RequireForUpdate(joints);
            sources = state.GetComponentLookup<PyJointSource>(true);
            definitions = state.GetComponentLookup<PyJoint>();
        }

        public void OnUpdate(ref SystemState state)
        {
            state.CompleteDependency();
            sources.Update(ref state);
            definitions.Update(ref state);
            using var map = DictionaryPool<UnityObjectRef<PyJointAuthoring>, ulong>.Get(out var order);
            using var list = ListPool<PyJointAuthoring>.Get(out var links);
            using var entities = joints.ToEntityArray(Allocator.Temp);
            for (int i = 0; i < entities.Length; i++)
            {
                var entity = entities[i];
                var source = sources[entity].Owner;
                if (!order.TryGetValue(source, out var rank))
                {
                    var owner = source.Value;
                    if (owner == null) continue;
                    var root = owner.transform.root;
                    root.GetComponentsInChildren(true, links);
                    ulong prefix = (ulong)(uint)root.GetSiblingIndex() << 32;
                    for (int j = 0; j < links.Count; j++) order[links[j]] = prefix | (uint)(j + 1);
                    rank = order[source];
                }
                var joint = definitions[entity];
                if (joint.StableId == rank) continue;
                joint.StableId = rank;
                definitions[entity] = joint;
            }
        }
    }

    public sealed class PyCharacterBaker : Baker<PyCharacterAuthoring>
    {
        public override void Bake(PyCharacterAuthoring authoring)
        {
            var character = DependsOn(authoring.Character);
            if (character == null)
            {
                Debug.LogError("py Character on '" + authoring.name + "' has no Character asset. Assign one (Create > py > Character); this object stays out of the py world until then.", authoring);
                return;
            }
            var entity = GetEntity(TransformUsageFlags.Dynamic | TransformUsageFlags.WorldSpace);
            var definition = character.ToDefinition();
            var control = character.ToControl();
            AddComponent(entity, definition);
            AddComponent(entity, control);
            AddComponent(entity, new PyCharacterInput());
            AddComponent(entity, new PyCharacterState());
            var platformer = DependsOn(authoring.Platformer);
            if (platformer == null) return;
            AddComponent(entity, platformer.ToDefinition(definition, control));
            AddComponent(entity, new PyPlatformerInput());
            AddComponent(entity, new PyPlatformerState());
        }
    }

    public sealed class PyVehicleBaker : Baker<PyVehicleAuthoring>
    {
        public override void Bake(PyVehicleAuthoring authoring)
        {
            var vehicle = DependsOn(authoring.Vehicle);
            if (vehicle == null)
            {
                Debug.LogError("py Vehicle on '" + authoring.name + "' has no Vehicle asset. Assign one (Create > py > Vehicle); this object stays out of the py world until then.", authoring);
                return;
            }
            if (vehicle.Wheels == null || vehicle.Wheels.Length == 0 || vehicle.Wheels.Length > Vehicles.VehicleSimulation.MaxWheelsPerVehicle ||
                vehicle.TorqueCurve == null || vehicle.TorqueCurve.Length == 0 || vehicle.ForwardGears == null || vehicle.ForwardGears.Length == 0)
            {
                Debug.LogError("py Vehicle asset '" + vehicle.name + "' needs 1 to " + Vehicles.VehicleSimulation.MaxWheelsPerVehicle + " wheels, at least one torque curve point and at least one forward gear.", vehicle);
                return;
            }
            var entity = GetEntity(TransformUsageFlags.Dynamic | TransformUsageFlags.WorldSpace);
            AddComponent(entity, vehicle.ToDefinition());
            AddComponent(entity, new PyVehicleInput());
            AddComponent(entity, new PyVehicleState());
            var wheels = AddBuffer<PyWheel>(entity);
            for (int i = 0; i < vehicle.Wheels.Length; i++) wheels.Add(new PyWheel { Spec = vehicle.ToWheel(i) });
            var table = AddBuffer<PyVehicleTable>(entity);
            for (int i = 0; i < vehicle.TableLength; i++) table.Add(new PyVehicleTable { Value = vehicle.TableValue(i) });
        }
    }
}
#endif
