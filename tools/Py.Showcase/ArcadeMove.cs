using Py.Character;
using Py.Vehicles;

namespace Py.Showcase;

internal static class ArcadeMove
{
    public static IEnumerable<Game> Build() =>
    [
        new("sky-hop", "Sky hop", "Land inside the white ring on the teal island. Set aim to 50 to jump straight ahead.",
            "Aim left to right", "Jump power", Jump, JumpHint),
        new("park-it", "Park it", "Stop inside the teal bay without hitting the red bumper. Set steering to 50 to drive straight. Brake later to go farther.",
            "Steer left to right", "Brake timing", Park, ParkHint)
    ];

    static (int X, int Y) JumpHint(int level) => (12 + (level * 37 + 23) % 77, 20 + level * 43 % 68);
    static (int X, int Y) ParkHint(int level) => (10 + level * 31 % 81, 23 + level * 59 % 67);

    static V3 Heading(int aim)
    {
        float yaw = (50 - aim) * M.DegToRad;
        return new V3(M.Sin(yaw), 0, M.Cos(yaw));
    }

    static float Launch(int power) => 6f + 0.11f * power;

    static Round Jump(int level, int aim, int power)
    {
        const float speed = 8f;
        const float gravity = 30f;
        var (direction, strength) = JumpHint(level);
        float height = (level * 17 % 23 - 6) * 0.055f;
        float radius = 1.45f - level * 0.004f;
        float launch = Launch(strength);
        float flight = (launch + MathF.Sqrt(launch * launch - 2 * gravity * height)) / gravity;
        var heading = Heading(direction);
        V3 target = heading * (speed * flight);
        var take = new Take($"Island {level}", new V3(0, 2.9f, 4), new V3(0, 16, -8), 30,
            "Height · m", "To centre · m", "Rise · m/s");
        using var runner = new Motion.Runner(take, V3.Up * 2.01f, speed);
        runner.Controller.Params.JumpSpeed = Launch(power);
        runner.Controller.Params.GroundSharpness = 90;
        runner.Controller.Base.GravityVector = -gravity * V3.Up;
        runner.Block("Below the gap", "ground", new V3(18, 0.4f, 16), new V3(0, -0.2f, 5));
        runner.Block("Launch pad", "slate", new V3(3, 2, 3), V3.Up);
        var forward = Heading(aim);
        int arrow = take.Add("link", "amber", new V3(0.12f), "Jump direction");
        take.Link(arrow, V3.Up * 2.04f, V3.Up * 2.04f + forward * 1.4f);
        float half = (2 + height) * 0.5f;
        var centre = target + V3.Up * half;
        int shape = runner.World.Shapes.AddCylinder(V3.Zero, Q.Identity, radius + 0.2f, half, 32);
        int pad = runner.World.AddStatic(shape, new Pose(Q.Identity, centre), Filter.Default);
        take.Add("cylinder", "teal", new V3(2 * radius + 0.4f, 2 * half, 2 * radius + 0.4f), "Destination", centre);
        take.Add("ring", "white", new V3(2 * radius, 0.08f, 2 * radius), "Landing zone", target + V3.Up * (height + 2.04f));
        for (int i = 0; i < 4; i++)
            take.Add("box", "coral", new V3(18, 0.02f, 0.12f), "Gap marker", new V3(0, 0.012f, 2 + i * 2));
        const int start = 26;
        float? touchdown = null;
        bool landed = false;
        for (int t = 0; t < 150; t++)
        {
            runner.Tick(t >= start && !touchdown.HasValue ? forward : default, t == start ? PlatformerButtons.Jump : default);
            var offset = runner.Feet - target;
            offset.y = 0;
            float distance = M.Length(offset);
            if (t > start && runner.State.IsGrounded && !touchdown.HasValue)
            {
                touchdown = distance;
                landed = runner.State.GroundHit.Body == pad && distance <= radius;
            }
            if ((t & 1) != 0) continue;
            var note = t < start ? "Ready" : !touchdown.HasValue ? "In flight" : landed ? "On target" : "Outside the ring";
            take.Capture(note, runner.Feet.y, distance, runner.State.Velocity.y);
        }
        bool won = landed && runner.State.IsGrounded && runner.State.GroundHit.Body == pad;
        float signed = M.Dot(runner.Feet - target, heading);
        float lateral = M.Dot(runner.Feet - target, M.Cross(V3.Up, heading));
        string feedback = won ? $"Landed {touchdown:0.00} m from centre." :
            MathF.Abs(lateral) > MathF.Abs(signed) ? lateral > 0 ? "Aim farther right." : "Aim farther left." :
            signed < 0 ? "Add more jump power." : "Use less jump power.";
        take.Result = $"The ring has a {radius:0.00} m radius. {feedback}";
        return new Round(take, won, feedback);
    }

    static Round Park(int level, int steer, int brake)
    {
        var (x, y) = ParkHint(level);
        var road = new V3(0, -0.2f, 9);
        var size = new V3(26, 0.4f, 26);
        float grip = 1 - (level * 7 % 9) * 0.025f;
        float margin = 1.25f - level * 0.004f;
        var bay = Drive(road, size, grip, x, y).Pose;
        var facing = bay.Rotate(V3.Forward);
        bay.rot = M.AxisAngle(V3.Up, M.Atan2(facing.x, facing.z));
        var take = new Take($"Bay {level}", new V3(0, 0, 8), new V3(0, 25, -13), 20,
            "Speed · km/h", "To bay · m", "Grip · %");
        take.Add("box", "ground", size, "Asphalt", road);
        var spot = VehiclePresets.CarSize + new V3(2 * margin, 0, 2 * margin);
        take.Set(take.Add("box", "teal", new V3(spot.x, 0.02f, spot.z), "Parking bay"),
            new V3(bay.pos.x, 0.01f, bay.pos.z), bay.rot);
        for (int i = -1; i <= 1; i += 2)
        {
            take.Set(take.Add("box", "white", new V3(0.1f, 0.03f, spot.z), "Boundary"),
                bay.Apply(V3.Right * i * spot.x * 0.5f) - V3.Up * (bay.pos.y - 0.025f), bay.rot);
            take.Add("box", "white", new V3(0.1f, 0.02f, 24), "Outer line", new V3(12.25f * i, 0.01f, 9));
            take.Add("box", "amber", new V3(0.12f, 0.02f, 4.4f), "Start line", new V3(1.35f * i, 0.01f, 0));
        }
        var (parked, stopped, hit) = Drive(road, size, grip, steer, brake, take, bay);
        var relative = bay.Inverse() * parked;
        var delta = relative.pos;
        var half = VehiclePresets.CarSize * 0.5f;
        var bounds = Aabb.Transform(relative, new Aabb(-half, half));
        var reach = M.Max(M.Abs(bounds.min), M.Abs(bounds.max));
        bool inside = reach.x <= spot.x * 0.5f && reach.z <= spot.z * 0.5f;
        bool won = stopped && !hit && inside && relative.Rotate(V3.Forward).z > 0;
        string feedback = won ? $"Parked {M.Length(delta):0.00} m from centre." :
            hit ? "Hit the bumper. Brake earlier." : !stopped ? "Still moving. Brake earlier." :
            MathF.Abs(delta.x) > MathF.Abs(delta.z) ? delta.x > 0 ? "Steer farther right." : "Steer farther left." :
            delta.z > 0 ? "Brake earlier." : "Brake later.";
        take.Result = $"The bay leaves {margin:0.00} m on each side. {feedback}";
        return new Round(take, won, feedback);
    }

    static (Pose Pose, bool Stopped, bool Hit) Drive(V3 road, V3 size, float grip, int steer, int brake, Take? take = null, Pose bay = default)
    {
        var sim = Motion.Car(new V3(0, 0.75f, 0), road, size);
        try
        {
            sim.SurfaceGrip.Add(grip);
            sim.Specs[0].SwapThrottleAndBrakeInReverse = false;
            int car = -1;
            if (take != null)
            {
                var end = bay.Apply(V3.Forward * 3.8f);
                end.y = 0.35f;
                var barrier = new V3(5, 0.7f, 0.35f);
                var pose = new Pose(bay.rot, end);
                int shape = sim.World.Shapes.AddBox(V3.Zero, barrier * 0.5f, Q.Identity);
                int bumper = sim.World.AddStatic(shape, pose, new Filter(4, ~0u));
                sim.World.BodyRef(bumper).Flags |= BodyFlags.ReportContacts;
                take.Set(take.Add("box", "coral", barrier, "Backstop"), pose);
                car = take.Add("car", "amber", VehiclePresets.CarSize, "Car");
            }
            int trigger = 78 + brake * 3 / 5;
            bool parked = false, hit = false;
            float speed = 0;
            for (int t = 0; t < 228; t++)
            {
                sim.Inputs[0] = new VehicleInput
                {
                    Throttle = t >= 16 && t < trigger ? 1 : 0,
                    Steering = t is >= 42 and < 116 ? (50 - steer) * 0.012f : 0,
                    Brake = t >= trigger && !parked ? 1 : 0,
                    Handbrake = parked ? 1 : 0
                };
                sim.Step();
                for (int i = 0; i < sim.World.Events.Length; i++) hit |= sim.World.Events[i].Impulse > 0f;
                speed = M.Length(sim.World.MotionRef(sim.BodyIds[0]).Linear);
                if (t >= trigger && speed < 0.25f) parked = true;
                if (take == null || t % 3 != 0) continue;
                var current = sim.CarPose(0);
                take.Set(car, current);
                string note = hit ? "Bumper contact" : t < 16 ? "Ready" : t < trigger ? "Accelerating" : parked ? "Stopped" : "Braking";
                take.Capture(note, speed * 3.6f, M.Distance(current.pos, bay.pos), grip * 100f);
            }
            return (sim.CarPose(0), parked && speed < 0.25f, hit);
        }
        finally
        {
            sim.Dispose();
        }
    }
}
