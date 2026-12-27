using System.Reflection;
using Py.Character;
using Py.Vehicles;
using Unity.Mathematics;
using Xunit;
using UQuaternion = UnityEngine.Quaternion;
using UVector3 = UnityEngine.Vector3;

namespace Py.Unity.Tests;

public unsafe class SetupTests : IDisposable
{
    const float Dt = 1f / 60f;
    World w;

    public SetupTests()
    {
        w = World.Create(64);
        w.FixedDelta = Dt;
        var ground = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        ground.Mode = PyBodyMode.Static;
        PyBodies.Add(ref w, Defined(ground, new UVector3(0f, -0.5f, 0f), new UVector3(80f, 1f, 80f)), Defined(ground, new UVector3(0f, -0.5f, 0f), new UVector3(80f, 1f, 80f)).Pose);
    }

    public void Dispose() => w.Dispose();

    static PyBodyDefinition Defined(PyBodyAsset asset, UVector3 position, UVector3 scale) => asset.ToDefinition(position, UQuaternion.identity, scale);

    int Add(PyBodyAsset asset, UVector3 position) => PyBodies.Add(ref w, Defined(asset, position, UVector3.one), Defined(asset, position, UVector3.one).Pose);

    void Run(int ticks)
    {
        for (int i = 0; i < ticks; i++) w.Step();
    }

    [Theory]
    [InlineData(CollisionResponse.CollideRaiseEvents, BodyFlags.ReportContacts)]
    [InlineData(CollisionResponse.RaiseTriggerEvents, BodyFlags.ReportTriggers)]
    public void EventFlagsDoNotExposeBodyRefs(CollisionResponse response, BodyFlags flag)
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        asset.Response = response;
        int id = Add(asset, new UVector3(0f, 5f, 0f));
        Assert.Equal(flag, w.Bodies[id].Flags & flag);
        var stamps = (Buf<int>)typeof(World).GetField("stamps", BindingFlags.NonPublic | BindingFlags.Instance)!.GetValue(w)!;
        int count = (int)typeof(World).GetField("WatchCount", BindingFlags.NonPublic | BindingFlags.Static)!.GetRawConstantValue()!;
        Assert.Equal(0, stamps[count]);
    }

    [Fact]
    public void WorldAssetDefaultsAreTheWorldsOwn()
    {
        var settings = UnityEngine.ScriptableObject.CreateInstance<PyWorldAsset>().ToSettings();
        var fresh = World.Create();
        try
        {
            Assert.Equal(fresh.Gravity, settings.Gravity);
            Assert.Equal(fresh.SolverIterations, settings.SolverIterations);
            Assert.Equal(fresh.Substeps, settings.Substeps);
            Assert.Equal(1024, settings.Capacity);
            Assert.True(PyWorldSetup.Differs(w, settings, Dt * 2f));
            PyWorldSetup.Apply(ref w, settings, Dt * 2f);
            Assert.False(PyWorldSetup.Differs(w, settings, Dt * 2f));
            Assert.Equal(Dt * 2f, w.FixedDelta);
        }
        finally
        {
            fresh.Dispose();
        }
    }

    [Fact]
    public void BoxSphereAndCapsuleFallAndRest()
    {
        var box = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        var sphere = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        sphere.Shape = PyShapeKind.Sphere;
        var capsule = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        capsule.Shape = PyShapeKind.Capsule;
        int a = Add(box, new UVector3(-4f, 3f, 0f));
        int b = Add(sphere, new UVector3(0f, 3f, 0f));
        int c = Add(capsule, new UVector3(4f, 3f, 0f));
        Run(240);
        Assert.Equal(0.5f, w.BodyRef(a).Pose.pos.y, 0.02f);
        Assert.Equal(0.5f, w.BodyRef(b).Pose.pos.y, 0.02f);
        Assert.InRange(w.BodyRef(c).Pose.pos.y, 0.45f, 1.05f);
        Assert.Equal(-4f, w.BodyRef(a).Pose.pos.x, 0.02f);
    }

    [Fact]
    public void ScaleStretchesTheShape()
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        asset.Center = new UVector3(0f, 1f, 0f);
        var box = Defined(asset, default, new UVector3(2f, -1f, 3f));
        Assert.Equal(new V3(1f, 0.5f, 1.5f), box.Size);
        Assert.Equal(new V3(0f, 1f, 0f), box.Center);
        asset.Shape = PyShapeKind.Sphere;
        Assert.Equal(1.5f, Defined(asset, default, new UVector3(1f, 3f, 2f)).Size.x);
        asset.Shape = PyShapeKind.Capsule;
        var capsule = Defined(asset, default, new UVector3(0.5f, 2f, 0.5f));
        Assert.Equal(0.25f, capsule.Size.x);
        Assert.Equal(1.75f, capsule.Size.y);
        Assert.Equal(0f, Defined(asset, default, new UVector3(4f, 1f, 1f)).Size.y);
    }

    [Fact]
    public void ModesLayersAndMaterialsReachTheWorld()
    {
        var crate = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        crate.Friction = 0.9f;
        crate.BelongsTo = 2;
        crate.CollidesWith = 6;
        int a = Add(crate, new UVector3(0f, 5f, 0f));
        int b = Add(crate, new UVector3(3f, 5f, 0f));
        Assert.Equal(w.BodyRef(a).Material, w.BodyRef(b).Material);
        Assert.Equal(0.9f, w.Materials[w.BodyRef(a).Material].Friction);
        Assert.Equal(new Filter(2u, 6u), w.BodyRef(a).Filter);
        crate.Friction = 0.1f;
        int c = Add(crate, new UVector3(6f, 5f, 0f));
        Assert.NotEqual(w.BodyRef(a).Material, w.BodyRef(c).Material);
        crate.Mode = PyBodyMode.Kinematic;
        int k = Add(crate, new UVector3(9f, 5f, 0f));
        Assert.True((w.BodyRef(k).Flags & BodyFlags.Kinematic) != 0);
        crate.Mode = PyBodyMode.Static;
        int s = Add(crate, new UVector3(12f, 5f, 0f));
        Assert.False(w.BodyRef(s).IsDynamic);
        Assert.True(w.BodyRef(a).IsDynamic);
        Run(10);
        Assert.Equal(5f, w.BodyRef(k).Pose.pos.y);
        Assert.True(w.BodyRef(a).Pose.pos.y < 5f);
    }

    [Fact]
    public void ExistingShapeNumbersAndDefaultMotionStayCompatible()
    {
        Assert.Equal(0, (int)PyShapeKind.Box);
        Assert.Equal(1, (int)PyShapeKind.Sphere);
        Assert.Equal(2, (int)PyShapeKind.Capsule);
        Assert.Equal(3, (int)PyShapeKind.Cylinder);
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        var definition = Defined(asset, new UVector3(2f, 5f, 0f), UVector3.one);
        Assert.Equal(Material.Default, definition.Material);
        Assert.Equal(Filter.Default, definition.Filter);
        var legacy = new PyBodyDefinition
        {
            Mode = PyBodyMode.Dynamic,
            Material = Material.Default,
            Filter = Filter.Default,
            Mass = 1f,
            Size = new V3(0.5f)
        };
        int a = PyBodies.Add(ref w, definition, definition.Pose);
        int b = PyBodies.Add(ref w, legacy, definition.Pose);
        var defaults = Motion.FromMass(w.Shapes[w.BodyRef(a).Shape].Mass, 1f);
        Assert.Equal(defaults, w.MotionRef(a));
        Assert.Equal(defaults, w.MotionRef(b));
        Assert.Equal(BodyFlags.Alive | BodyFlags.Dynamic, w.BodyRef(a).Flags);
    }

    [Fact]
    public void CylinderUsesFullHeightAndWidestRadialScale()
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        asset.Shape = PyShapeKind.Cylinder;
        asset.Radius = 0.25f;
        asset.Height = 2f;
        asset.Center = new UVector3(0.5f, 1f, -1f);
        var definition = Defined(asset, new UVector3(0f, 6f, 0f), new UVector3(-2f, -3f, 4f));
        int id = PyBodies.Add(ref w, definition, definition.Pose);
        ref var shape = ref w.Shapes[w.BodyRef(id).Shape];
        Assert.Equal(ShapeType.Cylinder, shape.Type);
        Assert.Equal(new V3(1f, 3f, -4f), shape.A);
        Assert.Equal(new V3(1f, 3f, 20f), shape.C);
        Assert.Equal(new V3(0f, 0f, -5f), shape.LocalBounds.min);
        Assert.Equal(new V3(2f, 6f, -3f), shape.LocalBounds.max);
        w.UpdateBroadphase();
        Assert.True(w.CastRay(new RayInput(new V3(1, 14, -4), new V3(1, 10, -4), Filter.Default), out RayHit hit));
        Assert.Equal(id, hit.Body);
        Assert.Equal(12f, hit.Position.y, 1e-4f);
    }

    [Theory]
    [InlineData(PyShapeKind.Box)]
    [InlineData(PyShapeKind.Capsule)]
    [InlineData(PyShapeKind.Cylinder)]
    public void StartingSpinUsesWorldDegreesAndTheActualSpawnRotation(PyShapeKind shape)
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        asset.Shape = shape;
        asset.InitialLinearVelocity = new UVector3(3f, 0f, -1f);
        asset.InitialAngularVelocity = new UVector3(0f, 180f, 0f);
        asset.LinearDamping = 0f;
        asset.AngularDamping = 0.4f;
        asset.GravityFactor = 0f;
        var definition = Defined(asset, default, UVector3.one);
        var pose = new Pose(M.AxisAngle(V3.Right, M.Pi * 0.5f), new V3(3f, 7f, 0f));
        int id = PyBodies.Add(ref w, definition, pose);
        var motion = w.MotionRef(id);
        Assert.Equal(new V3(3f, 0f, -1f), motion.Linear);
        var spin = (pose.rot * motion.CenterOfMass.rot) * motion.Angular;
        Assert.InRange(M.Length(spin - V3.Up * M.Pi), 0f, 1e-5f);
        Assert.Equal(0f, motion.LinearDamping);
        Assert.Equal(0.4f, motion.AngularDamping);
        Assert.Equal(0f, motion.GravityFactor);
        w.Step();
        Assert.Equal(7f, w.BodyRef(id).Pose.pos.y, 1e-5f);
        Assert.True(w.BodyRef(id).Pose.pos.x > pose.pos.x);
        asset.Mode = PyBodyMode.Kinematic;
        int platform = Add(asset, new UVector3(-4f, 7f, 0f));
        Assert.Equal(Motion.Kinematic, w.MotionRef(platform));
    }

    [Theory]
    [InlineData(CollisionResponse.CollideRaiseEvents, 5, false, true)]
    [InlineData(CollisionResponse.RaiseTriggerEvents, 5, false, true)]
    [InlineData(CollisionResponse.RaiseTriggerEvents, 5, true, true)]
    [InlineData(CollisionResponse.RaiseTriggerEvents, -5, false, false)]
    [InlineData(CollisionResponse.None, 5, false, false)]
    public void SurfacePolicyAndGroupReachRealContacts(CollisionResponse response, int group, bool kinematic, bool reports)
    {
        var sensor = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        sensor.Mode = PyBodyMode.Static;
        sensor.Shape = PyShapeKind.Cylinder;
        sensor.Response = response;
        sensor.FrictionCombine = CombinePolicy.Minimum;
        sensor.RestitutionCombine = CombinePolicy.ArithmeticMean;
        sensor.GroupIndex = group;
        if (group > 0) sensor.CollidesWith = 0;
        int target = Add(sensor, new UVector3(0f, 5f, 0f));
        var material = w.Materials[w.BodyRef(target).Material];
        Assert.Equal(response, material.Response);
        Assert.Equal(CombinePolicy.Minimum, material.FrictionCombine);
        Assert.Equal(CombinePolicy.ArithmeticMean, material.RestitutionCombine);
        Assert.Equal(group, w.BodyRef(target).Filter.GroupIndex);
        var mover = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        mover.Shape = PyShapeKind.Sphere;
        mover.Mode = kinematic ? PyBodyMode.Kinematic : PyBodyMode.Dynamic;
        mover.ReportTriggers = kinematic;
        mover.GroupIndex = group;
        int actor = Add(mover, new UVector3(0.75f, 5f, 0f));
        w.Step();
        Assert.Equal(reports ? 1 : 0, w.Events.Length);
        if (!reports) return;
        var contact = w.Events[0];
        Assert.Equal(target, contact.BodyA);
        Assert.Equal(actor, contact.BodyB);
        Assert.Equal(ContactKind.Enter, contact.Kind);
        Assert.Equal(response == CollisionResponse.RaiseTriggerEvents, contact.IsTrigger != 0);
        if (contact.IsTrigger != 0) Assert.Equal(0.75f, w.BodyRef(actor).Pose.pos.x);
    }

    [Fact]
    public void CylinderDefinitionPreviewAndSpawnReuseReservedStorage()
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        asset.Shape = PyShapeKind.Cylinder;
        asset.Response = CollisionResponse.RaiseTriggerEvents;
        w.Shapes.Shapes.Reserve(64);
        int first = Add(asset, default);
        PyGizmos.Body(Defined(asset, default, UVector3.one), default, UQuaternion.identity);
        var shapes = w.Shapes.Shapes.Ptr;
        var bodies = w.Bodies.Ptr;
        long start = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++)
        {
            var position = new UVector3(i, 8f, 0f);
            var definition = Defined(asset, position, UVector3.one);
            PyGizmos.Body(definition, position, UQuaternion.identity);
            PyBodies.Add(ref w, definition, definition.Pose);
        }
        long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
        Assert.Equal(0, bytes);
        Assert.True(shapes == w.Shapes.Shapes.Ptr && bodies == w.Bodies.Ptr);
        Assert.Equal(w.BodyRef(first).Material, w.BodyRef(first + 60).Material);
        Assert.Equal(2, w.Materials.Length);
    }

    [Fact]
    public void CharacterAssetDefaultsAreTheLibrarysOwn()
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyCharacterAsset>();
        var definition = asset.ToDefinition();
        var control = asset.ToControl();
        var expected = CharacterProperties.Default;
        Assert.Equal(expected.MaxGroundedSlopeDotProduct, definition.Properties.MaxGroundedSlopeDotProduct, 1e-6f);
        definition.Properties.MaxGroundedSlopeDotProduct = expected.MaxGroundedSlopeDotProduct;
        AssertFieldsEqual(expected, definition.Properties);
        AssertFieldsEqual(BasicControlParams.Default, control.Control);
        AssertFieldsEqual(StepParams.Default, control.Steps);
        Assert.Equal(DefaultRules.Create().GravityVector, control.Gravity);
        Assert.Equal(Filter.Default, definition.Filter);
    }

    [Fact]
    public void CharacterWalksJumpsAndLeaves()
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyCharacterAsset>();
        var host = PyCharacterHost.Create();
        try
        {
            int body = host.Add(ref w, asset.ToDefinition(), new Pose(Q.Identity, new V3(0f, 0.05f, 0f)));
            Assert.Equal(1, host.Count);
            Assert.True((w.BodyRef(body).Flags & BodyFlags.Character) != 0);
            var control = asset.ToControl();
            void Tick(float3 move, bool jump)
            {
                host.BeginInputs();
                host.SetInput(body, new PyCharacterInput { Move = move, Jump = jump }, control);
                host.Tick(ref w, Dt);
                w.Step();
            }
            for (int i = 0; i < 30; i++) Tick(default, false);
            Assert.True(host.StateOf(body).IsGrounded);
            Assert.Equal(0f, w.BodyRef(body).Pose.pos.y, 0.05f);
            for (int i = 0; i < 60; i++) Tick(new float3(1f, 0f, 0f), false);
            Assert.InRange(w.BodyRef(body).Pose.pos.x, 5f, 10.5f);
            Assert.Equal(asset.GroundMaxSpeed, host.StateOf(body).Velocity.x, 0.5f);
            Tick(default, true);
            for (int i = 0; i < 10; i++) Tick(default, false);
            Assert.True(w.BodyRef(body).Pose.pos.y > 0.5f);
            Assert.False(host.StateOf(body).IsGrounded);
            host.Remove(ref w, body);
            Assert.Equal(0, host.Count);
            Assert.False(w.BodyRef(body).IsAlive);
        }
        finally
        {
            host.Dispose();
        }
    }

    [Fact]
    public void VehicleAssetDefaultsAreThePresetCar()
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyVehicleAsset>();
        var definition = asset.ToDefinition();
        AssertFieldsEqual(VehiclePresets.Car(0, 0), definition.Spec);
        Assert.Equal(VehiclePresets.CarSize * 0.5f, definition.HalfExtents);
        Assert.Equal(VehiclePresets.CarCenterOfMass, definition.CenterOfMass);
        Assert.Equal(VehiclePresets.CarMass, definition.Mass);
        var wheels = new WheelSpec[VehiclePresets.CarWheelCount];
        VehiclePresets.WriteCarWheels(wheels, 0, true, false);
        for (int i = 0; i < wheels.Length; i++)
        {
            var wheel = asset.ToWheel(i);
            Assert.Equal(wheels[i].MaxSteerAngle, wheel.MaxSteerAngle, 1e-6f);
            wheel.MaxSteerAngle = wheels[i].MaxSteerAngle;
            AssertFieldsEqual(wheels[i], wheel);
        }
        var table = new float[VehiclePresets.CarTableLength];
        VehiclePresets.WriteCarTable(table, 0);
        Assert.Equal(VehiclePresets.CarTableLength - 1, asset.TableLength);
        for (int i = 0; i < asset.TableLength; i++) Assert.Equal(table[i], asset.TableValue(i));
    }

    [Fact]
    public void VehicleHostDrivesBitForBitLikeTheDirectStep()
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyVehicleAsset>();
        var definition = asset.ToDefinition();
        var wheels = new PyWheel[asset.Wheels.Length];
        for (int i = 0; i < wheels.Length; i++) wheels[i] = new PyWheel { Spec = asset.ToWheel(i) };
        var table = new float[asset.TableLength];
        for (int i = 0; i < table.Length; i++) table[i] = asset.TableValue(i);
        var start = new Pose(Q.Identity, new V3(0f, 0.75f, 0f));

        var direct = World.Create(64);
        direct.FixedDelta = Dt;
        var ground = UnityEngine.ScriptableObject.CreateInstance<PyBodyAsset>();
        ground.Mode = PyBodyMode.Static;
        var slab = Defined(ground, new UVector3(0f, -0.5f, 0f), new UVector3(80f, 1f, 80f));
        PyBodies.Add(ref direct, slab, slab.Pose);
        int directBody = PyVehicleHost.AddChassis(ref direct, definition, start);
        var bodies = new[] { directBody };
        var chassis = new VehicleBody[1];
        var specs = new[] { definition.Spec };
        var states = new VehicleState[1];
        var inputs = new[] { new VehicleInput { Throttle = 1f, Steering = 0.3f } };
        var wheelStates = new WheelState[wheels.Length];
        var wheelSpecs = new WheelSpec[wheels.Length];
        for (int i = 0; i < wheels.Length; i++) wheelSpecs[i] = wheels[i].Spec;
        var contacts = new WheelContact[wheels.Length];
        var telemetry = new VehicleTelemetry[1];

        int hostBody = PyVehicleHost.AddChassis(ref w, definition, start);
        var host = PyVehicleHost.Create();
        var state = new PyVehicleState();
        var input = new PyVehicleInput { Throttle = 1f, Steering = 0.3f };
        try
        {
            Assert.Equal(directBody, hostBody);
            for (int t = 0; t < 180; t++)
            {
                direct.UpdateBroadphase();
                VehicleWorld.Step(in direct, bodies, chassis, specs, states, inputs, wheelStates, wheelSpecs, contacts, telemetry, table, Dt, 0, 1);
                VehicleWorld.StoreMotions(in direct, bodies, chassis, telemetry, 0, 1);
                VehicleWorld.Wake(ref direct, bodies, telemetry);
                VehicleWorld.ApplyReactions(ref direct, specs, telemetry, contacts);
                direct.Step();

                host.Clear();
                fixed (PyWheel* wp = wheels)
                fixed (float* tp = table)
                {
                    host.Gather(hostBody, definition.Spec, state, input, wp, wheels.Length, tp, table.Length);
                    host.Step(ref w, Dt);
                    host.Scatter(0, ref state, wp);
                }
                w.Step();
                Assert.Equal(direct.Digest(1), w.Digest(1));
            }
            Assert.True(w.BodyRef(hostBody).Pose.pos.z > 5f);
            Assert.True(state.State.Gear > 0);
            Assert.Equal(states[0].EngineAngularVelocity, state.State.EngineAngularVelocity);
            for (int i = 0; i < wheels.Length; i++) Assert.Equal(wheelStates[i].SuspensionLength, wheels[i].State.SuspensionLength);
        }
        finally
        {
            host.Dispose();
            direct.Dispose();
        }
    }

    [Fact]
    public void VehicleHostPlacesEachVehiclesWheelsAndTable()
    {
        var host = PyVehicleHost.Create();
        try
        {
            var wheels = new PyWheel[3];
            var table = new float[] { 1f, 2f, 3f, 4f };
            var spec = new VehicleSpec { TorqueCurveStart = 0, ForwardGearStart = 2, ReverseGearStart = 3 };
            fixed (PyWheel* wp = wheels)
            fixed (float* tp = table)
            {
                Assert.Equal(0, host.Gather(7, spec, default, default, wp, 3, tp, 4));
                Assert.Equal(1, host.Gather(9, spec, default, default, wp, 2, tp, 4));
            }
            Assert.Equal(2, host.Count);
            Assert.Equal(3, host.Specs[1].FirstWheel);
            Assert.Equal(2, host.Specs[1].WheelCount);
            Assert.Equal(4, host.Specs[1].TorqueCurveStart);
            Assert.Equal(6, host.Specs[1].ForwardGearStart);
            Assert.Equal(7, host.Specs[1].ReverseGearStart);
            Assert.Equal(5, host.WheelSpecs.Length);
            Assert.Equal(8, host.Table.Length);
        }
        finally
        {
            host.Dispose();
        }
    }

    [Fact]
    public void MixedWheelRangesGrowOnceAndKeepEveryColumnTogether()
    {
        var host = PyVehicleHost.Create();
        var wheels = stackalloc PyWheel[VehicleSimulation.MaxWheelsPerVehicle];
        try
        {
            for (int w = 0; w < VehicleSimulation.MaxWheelsPerVehicle; w++)
                wheels[w] = new PyWheel
                {
                    Spec = new WheelSpec { Radius = w + 1f },
                    State = new WheelState { AngularVelocity = w + 2f },
                    Contact = new WheelContact { Body = w + 3 }
                };
            void GatherAll(PyWheel* input)
            {
                host.Clear();
                for (int count = 1; count <= VehicleSimulation.MaxWheelsPerVehicle; count++)
                    host.Gather(count, new VehicleSpec { WheelCount = count }, default, default, input, count, null, 0);
            }
            GatherAll(wheels);
            var specs = host.WheelSpecs.Ptr;
            var states = host.Wheels.Ptr;
            var contacts = host.Contacts.Ptr;
            long allocated = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 120; i++) GatherAll(wheels);
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - allocated);
            Assert.True(specs == host.WheelSpecs.Ptr && states == host.Wheels.Ptr && contacts == host.Contacts.Ptr);
            int next = 0;
            for (int car = 0; car < host.Count; car++)
            {
                Assert.Equal(next, host.Specs[car].FirstWheel);
                Assert.Equal(0, host.Specs[car].Disabled);
                for (int w = 0; w <= car; w++, next++)
                {
                    Assert.Equal(w + 1f, host.WheelSpecs[next].Radius);
                    Assert.Equal(w + 2f, host.Wheels[next].AngularVelocity);
                    Assert.Equal(w + 3, host.Contacts[next].Body);
                }
            }
            Assert.Equal(next, host.WheelSpecs.Length);
            Assert.Equal(next, host.Wheels.Length);
            Assert.Equal(next, host.Contacts.Length);
        }
        finally
        {
            host.Dispose();
        }
    }

    [Fact]
    public void MalformedBuffersCannotUseAnotherCarsTorqueOrGears()
    {
        var host = PyVehicleHost.Create();
        try
        {
            var asset = UnityEngine.ScriptableObject.CreateInstance<PyVehicleAsset>();
            var def = asset.ToDefinition();
            var wheels = stackalloc PyWheel[asset.Wheels.Length];
            for (int i = 0; i < asset.Wheels.Length; i++) wheels[i] = new PyWheel { Spec = asset.ToWheel(i) };
            var table = stackalloc float[asset.TableLength];
            for (int i = 0; i < asset.TableLength; i++) table[i] = asset.TableValue(i);
            for (int fault = 0; fault < 9; fault++)
            {
                var spec = def.Spec;
                int values = asset.TableLength;
                int count = asset.Wheels.Length;
                switch (fault)
                {
                    case 0: values = 0; break;
                    case 1: values--; break;
                    case 2: spec.TorqueCurveStart = -1; break;
                    case 3: spec.ForwardGearCount = int.MaxValue; break;
                    case 4: spec.ReverseGearStart = int.MaxValue; break;
                    case 5: spec.TorqueCurveCount = -1; break;
                    case 6: count--; break;
                    case 7: count = 0; break;
                    case 8: spec.ForwardGearStart = -1; break;
                }
                host.Clear();
                host.Gather(3, spec, default, default, wheels, count, table, values);
                host.Gather(5, def.Spec, default, default, wheels, asset.Wheels.Length, table, asset.TableLength);
                Assert.NotEqual(0, host.Specs[0].Disabled);
                Assert.Equal(0, host.Specs[1].Disabled);
                Assert.Equal(asset.TableLength, host.Table.Length);
                Assert.Equal(asset.ReverseGear, host.Table[host.Specs[1].ReverseGearStart]);
                Assert.Equal(5, host.Bodies[1]);
            }
        }
        finally
        {
            host.Dispose();
        }
    }

    static void AssertFieldsEqual<T>(T expected, T actual) where T : struct
    {
        foreach (var f in typeof(T).GetFields(BindingFlags.Public | BindingFlags.Instance))
            Assert.True(Equals(f.GetValue(expected), f.GetValue(actual)), $"{typeof(T).Name}.{f.Name}: expected {f.GetValue(expected)}, got {f.GetValue(actual)}");
    }
}
