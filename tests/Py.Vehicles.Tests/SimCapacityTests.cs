using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests;

public class SimCapacityTests
{
    [Theory]
    [InlineData(1)]
    [InlineData(3)]
    [InlineData(8)]
    [InlineData(19)]
    public void VehicleColumnsStartAtRequestedSizeAndGrowTogether(int count)
    {
        var sim = NetScene.Build(count);
        try
        {
            Assert.Equal(count, sim.BodyIds.Capacity);
            Assert.Equal(count, sim.Chassis.Capacity);
            Assert.Equal(count, sim.Specs.Capacity);
            Assert.Equal(count, sim.States.Capacity);
            Assert.Equal(count, sim.Inputs.Capacity);
            Assert.Equal(count, sim.Telemetry.Capacity);
            Assert.Equal(count, sim.Templates.Capacity);
            Assert.Equal(count, sim.MotionTemplates.Capacity);
            Assert.Equal(count * 4, sim.Wheels.Capacity);
            Assert.Equal(count * 4, sim.WheelSpecs.Capacity);
            Assert.Equal(count * 4, sim.Contacts.Capacity);
            int shape = sim.Templates[0].Shape;
            int id = sim.World.AddDynamic(shape, new Pose(Q.Identity, V3.Up * 10), VehiclePresets.CarMass, Filter.Default);
            WheelSpec[] wheels = sim.WheelSpecs.AsSpan().Slice(0, 4).ToArray();
            Assert.Equal(count, sim.AddCar(id, sim.Specs[0], wheels));
            sim.Step();
            Assert.Equal(count + 1, sim.CarCount);
            Assert.Equal(count + 1, sim.ActiveCount);
            Assert.Equal(count * 4, sim.Specs[count].FirstWheel);
            Assert.Equal(id, sim.BodyIds[count]);
        }
        finally
        {
            sim.Dispose();
        }
    }
}
