using Py.Vehicles;

namespace Py.Showcase;

internal static partial class Motion
{
    internal static VehicleSim Car(V3 position, V3 road, V3 size, float damping = 3200f, Q? rotation = null)
    {
        var sim = VehicleSim.Create(World.Create(16), 1, Dt);
        int strip = sim.World.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        sim.World.AddStatic(strip, new Pose(Q.Identity, road), new Filter(1, ~0u));
        int chassis = sim.World.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
        Span<float> table = stackalloc float[VehiclePresets.CarTableLength];
        VehiclePresets.WriteCarTable(table, 0);
        Span<WheelSpec> wheels = stackalloc WheelSpec[VehiclePresets.CarWheelCount];
        VehiclePresets.WriteCarWheels(wheels, 0, true, false);
        for (int i = 0; i < wheels.Length; i++)
        {
            wheels[i].Filter = new Filter(1, 1);
            wheels[i].SpringDamping = damping;
        }
        int car = sim.World.AddDynamic(chassis, new Pose(rotation ?? Q.Identity, position), VehiclePresets.CarMass, new Filter(2, ~0u));
        sim.World.MotionRef(car).CenterOfMass = new Pose(Q.Identity, VehiclePresets.CarCenterOfMass);
        sim.AddCar(car, VehiclePresets.Car(0, sim.AddTable(table)), wheels);
        sim.World.UpdateBroadphase();
        return sim;
    }

    static void Markings(Take take, float x, float end)
    {
        for (int z = -2; z <= end; z += 2)
            take.Add("box", "white", new V3(0.12f, 0.02f, 1), "Lane marking", new V3(x, 0.01f, z));
    }

    static Take Braking(float pressure)
    {
        var take = new Take($"{pressure * 100:0}%", new V3(0, 0.5f, 10), new V3(-24, 16, 7), 30,
            "Speed · km/h", "Braking · m", "Brake · %");
        V3 road = new V3(0, -0.2f, 10);
        V3 size = new V3(6, 0.4f, 28);
        take.Add("box", "ground", size, "Brake strip", road);
        Markings(take, -2.5f, 22);
        Markings(take, 2.5f, 22);
        const float line = 9f;
        take.Add("box", "coral", new V3(6, 0.02f, 0.24f), "Brake line", new V3(0, 0.01f, line));
        int car = take.Add("car", "amber", VehiclePresets.CarSize, "Test car");
        var sim = Car(new V3(0, 0.75f, 0), road, size);
        try
        {
            bool braking = false;
            float lineZ = 0, initial = 0;
            bool stopped = false;
            for (int t = 0; t < 300; t++)
            {
                if (!braking && sim.CarPose(0).pos.z >= line)
                {
                    braking = true;
                    lineZ = sim.CarPose(0).pos.z;
                    initial = sim.World.MotionRef(sim.BodyIds[0]).Linear.z;
                }
                sim.Inputs[0] = new VehicleInput
                {
                    Throttle = t >= 18 && !braking ? 1f : 0f,
                    Brake = braking && !stopped ? pressure : 0f,
                    Handbrake = stopped ? 1f : 0f
                };
                sim.Step();
                var pose = sim.CarPose(0);
                float speed = sim.World.MotionRef(sim.BodyIds[0]).Linear.z;
                if (braking && speed < 0.25f) stopped = true;
                if ((t & 1) != 0) continue;
                take.Set(car, pose);
                string note = t < 18 ? "Settling" : !braking ? "Full throttle" : stopped ? "Parked" : "Braking";
                take.Capture(note, MathF.Abs(speed) * 3.6f, braking ? pose.pos.z - lineZ : 0, sim.Inputs[0].Brake * 100);
            }
            float distance = sim.CarPose(0).pos.z - lineZ;
            if (!stopped || initial < 9 || (distance < 8f) != (pressure == 1f))
                throw new InvalidOperationException("Only full braking should park the car within eight metres.");
            take.Result = $"Braked from {initial * 3.6f:0.0} km/h in {distance:0.00} m.";
            return take;
        }
        finally
        {
            sim.Dispose();
        }
    }

    static Take Gates(float steering)
    {
        var take = new Take($"{steering * 100:0}%", new V3(3, 0.2f, 9), new V3(-13, 26, 2), 30,
            "Gates", "Speed · km/h", "Steer · °");
        V3 road = new V3(5, -0.2f, 10);
        V3 size = new V3(18, 0.4f, 28);
        take.Add("box", "ground", size, "Test track", road);
        Gate[] gates =
        [
            new(new Pose(Q.Identity, new V3(0, 1.2f, 3)), 2, 1.2f),
            new(new Pose(M.AxisAngle(V3.Up, 0.5f), new V3(1.9f, 1.2f, 9)), 2, 1.2f),
            new(new Pose(M.AxisAngle(V3.Up, 1.2f), new V3(7, 1.2f, 13)), 2, 1.2f)
        ];
        foreach (var gate in gates)
        {
            foreach (var side in new[] { -1, 1 })
                take.Set(take.Add("box", "teal", new V3(0.18f, gate.HalfHeight * 2, 0.18f), "Gate post"),
                    gate.Pose.Apply(V3.Right * side * gate.HalfWidth), gate.Pose.rot);
            take.Set(take.Add("box", "white", new V3(gate.HalfWidth * 2, 0.02f, 0.24f), "Checkpoint"),
                gate.Pose.Apply(-V3.Up * (gate.HalfHeight - 0.01f)), gate.Pose.rot);
        }
        int car = take.Add("car", "amber", VehiclePresets.CarSize, "Racer");
        var sim = Car(new V3(0, 0.75f, 0), road, size);
        try
        {
            var progress = new RaceProgress();
            for (int t = 0; t < 240; t++)
            {
                var previous = sim.CarPose(0);
                sim.Inputs[0] = new VehicleInput
                {
                    Throttle = t is >= 14 and < 140 ? 0.68f : 0,
                    Steering = t is >= 94 and < 178 ? steering : 0,
                    Handbrake = t >= 178 ? 1 : 0,
                    Brake = t >= 178 ? 1 : 0
                };
                sim.Step();
                var pose = sim.CarPose(0);
                Race.Advance(gates, ref progress, previous.pos, pose.pos, t);
                if ((t & 1) != 0) continue;
                int score = Race.Score(progress, gates.Length);
                take.Set(car, pose);
                take.Capture(score == gates.Length ? "Course complete" : $"Target gate {score + 1}",
                    score, M.Length(sim.World.MotionRef(sim.BodyIds[0]).Linear) * 3.6f,
                    sim.Wheels[1].SteerAngle * M.RadToDeg);
            }
            int total = Race.Score(progress, gates.Length);
            if (total != (steering > 0.5f ? 3 : 2)) throw new InvalidOperationException("Unexpected number of checkpoints.");
            take.Result = $"Crossed {total} of {gates.Length} gates in order.";
            return take;
        }
        finally
        {
            sim.Dispose();
        }
    }

    static Take Suspension(float damping)
    {
        var take = new Take($"{damping:0} N·s/m", new V3(0, 1.1f, 0), new V3(-6.6f, 2.5f, -3.7f), 30,
            "Height · m", "Front · cm", "Rear · cm");
        V3 road = new V3(0, -0.25f, 0);
        V3 size = new V3(6, 0.5f, 8);
        take.Add("box", "ground", size, "Drop test rig", road);
        int car = take.Add("car", "blue", VehiclePresets.CarSize, "Chassis");
        int front = take.Add("link", "coral", new V3(0.075f), "Front suspension");
        int rear = take.Add("link", "teal", new V3(0.075f), "Rear suspension");
        for (int i = 0; i < 8; i++)
            take.Add("box", i % 2 == 0 ? "white" : "slate", new V3(0.12f, 0.25f, 0.12f), "Height ruler", new V3(0.8f, 0.125f + i * 0.25f, -3));
        var sim = Car(new V3(0, 1.5f, 0), road, size, damping, M.AxisAngle(V3.Right, 0.14f));
        try
        {
            float peak = 0;
            sim.Inputs[0].Handbrake = 1;
            for (int t = 0; t < 204; t++)
            {
                sim.Step();
                var pose = sim.CarPose(0);
                if (t >= 36) peak = M.Max(peak, pose.pos.y);
                if ((t & 1) != 0) continue;
                take.Set(car, pose);
                for (int i = 0; i < 4; i += 2)
                {
                    var mount = sim.WheelSpecs[i].SuspensionPosition;
                    mount.x = -1.2f;
                    var hub = mount - V3.Up * sim.Wheels[i].SuspensionLength;
                    take.Link(i == 0 ? front : rear, pose.Apply(mount), pose.Apply(hub));
                }
                string note = sim.Wheels[0].Grounded == 0 ? "Front airborne" :
                    sim.Wheels[2].Grounded == 0 ? "Rear airborne" : "Both axles in contact";
                take.Capture(note, pose.pos.y, sim.Wheels[0].SuspensionLength * 100, sim.Wheels[2].SuspensionLength * 100);
            }
            if ((peak > 0.75f) != (damping < 3200f))
                throw new InvalidOperationException("The stronger dampers should limit the rebound.");
            take.Result = $"Peak height after 0.6 s was {peak:0.000} m. Final height {sim.CarPose(0).pos.y:0.000} m.";
            return take;
        }
        finally
        {
            sim.Dispose();
        }
    }
}
