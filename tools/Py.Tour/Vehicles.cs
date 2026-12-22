using System;
using System.Diagnostics;
using Py.Vehicles;

namespace Py.Tour;

public static class Vehicles
{
    public static VehicleSim Fleet(int cars)
    {
        var world = World.Create(cars + 16);
        int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(5000f, 0.5f, 5000f), Q.Identity);
        world.AddStatic(ground, Pose.Identity, new Filter(1u, ~0u));
        int chassis = world.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
        var sim = VehicleSim.Create(world, cars, Scenes.Dt);
        Span<float> table = stackalloc float[VehiclePresets.CarTableLength];
        VehiclePresets.WriteCarTable(table, 0);
        int tableStart = sim.AddTable(table);
        Span<WheelSpec> wheels = stackalloc WheelSpec[VehiclePresets.CarWheelCount];
        for (int car = 0; car < cars; car++)
        {
            VehiclePresets.WriteCarWheels(wheels, 0, true, false);
            for (int w = 0; w < wheels.Length; w++) wheels[w].Filter = new Filter(1u, 1u);
            var pose = new Pose(Q.Identity, new V3((car % 100) * 10f, 0.75f, (car / 100) * 20f));
            int body = sim.World.AddDynamic(chassis, pose, VehiclePresets.CarMass, new Filter(2u, ~0u));
            sim.World.MotionRef(body).CenterOfMass = new Pose(Q.Identity, VehiclePresets.CarCenterOfMass);
            sim.AddCar(body, VehiclePresets.Car(0, tableStart), wheels);
        }

        sim.World.UpdateBroadphase();
        return sim;
    }

    public static void Run(Stop stop, bool quick)
    {
        Braking(stop);
        int cars = quick ? 100 : 1000;
        int ticks = quick ? 120 : 240;
        var sim = Fleet(cars);
        try
        {
            var times = new double[ticks];
            for (int t = 0; t < ticks; t++)
            {
                for (int c = 0; c < cars; c++) sim.Inputs[c] = new VehicleInput { Throttle = 1f, Steering = (c % 3 - 1) * 0.2f };
                long t0 = Stopwatch.GetTimestamp();
                sim.Step();
                times[t] = Tour.ElapsedMs(t0);
            }

            int driving = 0;
            for (int c = 0; c < cars; c++)
            {
                var p = sim.CarPose(c).pos;
                var start = new V3((c % 100) * 10f, 0.75f, (c / 100) * 20f);
                if (M.Distance(p, start) > 10f && p.y > 0.2f && p.y < 2f) driving++;
            }

            var warm = new double[ticks - 30];
            Array.Copy(times, 30, warm, 0, warm.Length);
            stop.Line($"{cars:N0} cars with 4 raycast wheels, suspension, tyres and an engine each, on one thread: {Tour.Ms(Tour.Median(warm, warm.Length))} per frame for the whole fleet");
            stop.Check(driving == cars, $"every car drove off upright ({driving:N0} of {cars:N0})");
        }
        finally
        {
            sim.Dispose();
        }
    }

    static void Braking(Stop stop)
    {
        var sim = Fleet(1);
        try
        {
            V3 start = sim.CarPose(0).pos;
            float topSpeed = 0f;
            V3 brakeAt = default;
            int stopped = -1;
            for (int t = 0; t < 900 && stopped < 0; t++)
            {
                bool braking = t >= 300;
                if (t == 300) brakeAt = sim.CarPose(0).pos;
                sim.Inputs[0] = new VehicleInput { Throttle = braking ? 0f : 1f, Brake = braking ? 1f : 0f };
                sim.Step();
                float speed = M.Length(sim.World.Motions[sim.BodyIds[0]].Linear);
                if (!braking) topSpeed = MathF.Max(topSpeed, speed);
                if (braking && speed < 0.5f) stopped = t;
            }

            var end = sim.CarPose(0).pos;
            float launch = M.Distance(brakeAt, start);
            float brake = M.Distance(end, brakeAt);
            stop.Line($"one car, full throttle for 5 s: {launch:0} m covered, {topSpeed * 3.6f:0} km/h; then full brakes: down to walking pace in {brake:0.0} m and {(stopped - 300) / 60.0:0.0} s, {MathF.Abs(end.x - start.x):0.00} m off its line");
            stop.Check(topSpeed > 15f && stopped > 300 && M.Distance(end, brakeAt) < 80f && MathF.Abs(end.x - start.x) < 0.5f, "the car accelerates through its gears and brakes to a straight stop");
        }
        finally
        {
            sim.Dispose();
        }
    }
}
