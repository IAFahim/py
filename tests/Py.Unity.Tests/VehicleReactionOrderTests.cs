using Py.Vehicles;
using UnityEngine;
using Xunit;

namespace Py.Unity.Tests;

public unsafe class VehicleReactionOrderTests
{
    [Fact]
    public void TwoCarsOnOneRaftMatchAcrossGatherOrderAndWorkerRanges()
    {
        var reference = Raft(false, false);
        Assert.Equal(reference, Raft(true, false));
        Assert.Equal(reference, Raft(true, true));
        Assert.Equal(reference, Raft(false, true));
    }

    static ulong[] Raft(bool reverse, bool split)
    {
        var asset = ScriptableObject.CreateInstance<PyVehicleAsset>();
        var definition = asset.ToDefinition();
        var wheels = new PyWheel[2 * asset.Wheels.Length];
        for (int i = 0; i < wheels.Length; i++) wheels[i].Spec = asset.ToWheel(i % asset.Wheels.Length);
        var table = new float[asset.TableLength];
        for (int i = 0; i < table.Length; i++) table[i] = asset.TableValue(i);
        var world = World.Create(16);
        var host = PyVehicleHost.Create();
        try
        {
            int deck = world.Shapes.AddBox(V3.Zero, new V3(9f, 0.35f, 17f), Q.Identity);
            int raft = world.AddDynamic(deck, new Pose(Q.Identity, new V3(0, -0.35f, 0)), 9600f, Filter.Default);
            world.MotionRef(raft).GravityFactor = 0;
            var cars = new[]
            {
                PyVehicleHost.AddChassis(ref world, definition, new Pose(Q.Identity, new V3(-2.55f, 0.722f, -1.13f))),
                PyVehicleHost.AddChassis(ref world, definition, new Pose(Q.Identity, new V3(2.17f, 0.741f, 0.62f)))
            };
            var states = new PyVehicleState[2];
            var hashes = new ulong[96];
            fixed (PyWheel* wp = wheels)
            fixed (float* tp = table)
            {
                for (int tick = 0; tick < hashes.Length; tick++)
                {
                    host.Clear();
                    int flip = reverse && tick % 3 != 2 ? 1 : 0;
                    for (int j = 0; j < 2; j++)
                    {
                        int i = j ^ flip;
                        var input = new PyVehicleInput { Throttle = 1, Steering = i == 0 ? -0.25f : 0.16f };
                        host.Gather(cars[i], definition.Spec, states[i], input, wp + i * 4, 4, tp, table.Length);
                    }
                    if (split)
                    {
                        world.UpdateBroadphase();
                        host.Advance(world, 1, 2, world.FixedDelta);
                        host.Advance(world, 0, 1, world.FixedDelta);
                        host.Finish(ref world);
                    }
                    else host.Step(ref world, world.FixedDelta);
                    if (tick == 0) Assert.Equal(8, world.Pushes.Length);
                    for (int j = 0; j < 2; j++)
                    {
                        int i = j ^ flip;
                        Assert.Equal(cars[i], host.Bodies[j]);
                        host.Scatter(j, ref states[i], wp + i * 4);
                    }
                    world.Step();
                    hashes[tick] = world.Digest();
                }
            }
            return hashes;
        }
        finally
        {
            host.Dispose();
            world.Dispose();
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(137)]
    public void WakesAndReactionsAreOrderedWithoutWarmAllocation(int count)
    {
        var host = PyVehicleHost.Create();
        var world = World.Create(count + 1);
        try
        {
            int shape = world.Shapes.AddSphere(V3.Zero, 0.5f);
            int deck = world.AddDynamic(shape, Pose.Identity, 100f, Filter.Default);
            for (int i = 0; i < count; i++) world.AddDynamic(shape, Pose.Identity, 1f, Filter.Default);
            for (int id = count; id > 0; id--)
            {
                host.Bodies.Add(id);
                host.Chassis.Add(default);
                host.Specs.Add(new VehicleSpec { FirstWheel = host.Contacts.Length, WheelCount = 2 });
                host.Telemetry.Add(new VehicleTelemetry { Reactions = 2, Store = VehicleStore.WriteAndWake });
                for (int j = 0; j < 2; j++)
                    host.Contacts.Add(new WheelContact { Body = deck, Grounded = 1, SuspensionImpulse = new V3(id, j, 0) });
            }
            host.Finish(ref world);
            Assert.Equal(count * 3, world.Pushes.Length);
            for (int i = 0; i < count; i++)
            {
                Assert.Equal(i + 1, world.Pushes[i].Body);
                for (int j = 0; j < 2; j++)
                {
                    var push = world.Pushes[count + 2 * i + j];
                    Assert.Equal(deck, push.Body);
                    Assert.Equal(new V3(-i - 1, -j, 0), push.Impulse);
                }
            }
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int repeat = 0; repeat < 64; repeat++)
            {
                world.Pushes.Clear();
                host.Finish(ref world);
            }
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(0, allocated);
            for (int i = 0; i < count; i++) host.Telemetry[i] = default;
            world.Pushes.Clear();
            host.Finish(ref world);
            Assert.Equal(0, world.Pushes.Length);
            if (count > 2)
            {
                world.AddPush(new Push { Body = deck, Force = V3.Up });
                host.Telemetry[0].Store = VehicleStore.WriteAndWake;
                host.Telemetry[1] = new VehicleTelemetry { Reactions = 2, Store = VehicleStore.WriteAndWake };
                host.Telemetry[count - 1].Reactions = 2;
                host.Finish(ref world);
                Assert.Equal(7, world.Pushes.Length);
                Assert.Equal(V3.Up, world.Pushes[0].Force);
                Assert.Equal(count - 1, world.Pushes[1].Body);
                Assert.Equal(count, world.Pushes[2].Body);
                Assert.Equal(-1f, world.Pushes[3].Impulse.x);
                Assert.Equal(1f - count, world.Pushes[5].Impulse.x);
            }
        }
        finally
        {
            host.Dispose();
            world.Dispose();
        }
    }
}
