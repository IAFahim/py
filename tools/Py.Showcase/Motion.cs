using Py.Character;

namespace Py.Showcase;

internal static partial class Motion
{
    const float Dt = 1f / 60f;

    public static IEnumerable<Stage> Build() =>
    [
        new("jump-hold", "Movement", "Clear the wall",
            "Hold jump to keep accelerating upwards. The approach and the 2.2 m wall stay the same.",
            "Hold time", "Set the obstacle between the two measured peaks to reward a deliberate jump.",
            ["PlatformerSystem.Tick", "PlatformerParams.HeldJumpAcceleration", "PlatformerParams.MaxHeldJumpTime"],
            [Jump(10), Jump(1)]),
        new("stair-climb", "Movement", "Stair climb",
            "Run into six 40 cm steps with no jump input. The capsule probes the next tread before moving up.",
            "Step limit", "Allow a small margin above the tallest intended step and check the next higher obstacle still blocks the runner.",
            ["StepParams.StepHandling", "StepParams.MaxStepHeight", "CharacterDefaults.CheckForSteppingUpHit"],
            [Stairs(0.5f), Stairs(0.1f)]),
        new("rope-release", "Movement", "Swing and release",
            "Let go of a fixed rope at different points in the arc. The runner keeps the velocity from the swing.",
            "Release time", "Place the landing pad near the measured touchdown point for the timing you want players to learn.",
            ["PlatformerEnv", "PlatformerAbilities.Rope", "PlatformerButtons.Interact"],
            [Swing(60), Swing(30), Swing(90)]),
        new("platform-carry", "Movement", "Moving platform",
            "Ride the platform with no movement input. The tracked platform carries the runner and adds its velocity at takeoff.",
            "Deck speed", "Account for the platform speed when spacing the landing platform, even when the player jumps straight up.",
            ["CharacterSystem.AddPlatform", "CharacterSystem.UpdatePlatforms", "CharacterState.ParentVelocity"],
            [Lift(3f), Lift(1f)]),
        new("braking", "Machines", "Braking distance",
            "Accelerate to the red line and apply a fixed brake input on the same dry surface.",
            "Brake input", "Leave enough space for the gentler stop if players use analog triggers.",
            ["VehicleInput.Brake", "VehicleSim.Step", "VehiclePresets.Car"],
            [Braking(1f), Braking(0.25f)]),
        new("steering-gates", "Machines", "Racing gates",
            "Steer into the bend at the same tick. Each gate counts when the chassis centre crosses its plane in order.",
            "Steer input", "Adjust steering sensitivity and gate width together to leave room for corrections.",
            ["VehicleInput.Steering", "WheelState.SteerAngle", "Race.Advance", "Race.Score"],
            [Gates(0.6f), Gates(0.1f)]),
        new("suspension", "Machines", "Suspension drop",
            "Drop a nose-down chassis onto the wheel springs. Red and teal gauges follow front and rear suspension travel.",
            "Damping", "Compare the rebound after touchdown before you change spring stiffness.",
            ["WheelSpec.SpringDamping", "WheelState.SuspensionLength", "VehicleSim.Step"],
            [Suspension(800), Suspension(4800)]),
        new("car-prediction", "Multiplayer", "Prediction and rollback",
            "The teal server car gets a sideways kick. A second lane shows the amber client's view of the same car, rendered eight ticks ahead.",
            "One-way delay", "Compare replay cost and correction size at different delays before tuning prediction lead.",
            ["VehicleNetServer.WriteSnapshot", "VehicleNetClient.Step", "NetLink", "VehicleNetClient.ResimTicks"],
            [Prediction(6), Prediction(2), Prediction(18)])
    ];

    internal sealed class Runner : IDisposable
    {
        public World World = World.Create(16);
        public PlatformerSystem Controller = PlatformerSystem.Create(1);
        public CharacterSystem Characters = CharacterSystem.Create(1);
        CharacterContext context = CharacterContext.Create(16);
        public ref CharacterState State => ref Characters.States[0];
        public V3 Feet => State.Pose.pos;
        readonly Take take;
        readonly int model;

        public Runner(Take recording, V3 spawn, float speed = 6f)
        {
            take = recording;
            World.FixedDelta = Dt;
            int shape = World.Shapes.AddCapsule(V3.Up * 0.5f, V3.Up * 1.5f, 0.5f);
            Characters.Add(ref World, shape, new Pose(Q.Identity, spawn), Filter.Default, CharacterProperties.Default);
            Controller.Add(V3.Up);
            Controller.Params.Abilities = PlatformerAbilities.None;
            Controller.Params.GroundMaxSpeed = Controller.Params.AirMaxSpeed = speed;
            model = take.Add("character", "amber", new V3(1f, 2f, 1f), "Runner");
        }

        public void Block(string name, string color, V3 size, V3 center)
        {
            int shape = World.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
            World.AddStatic(shape, new Pose(Q.Identity, center), Filter.Default);
            take.Add("box", color, size, name, center);
        }

        public void Tick(V3 move, PlatformerButtons buttons = default, PlatformerEnv env = default)
        {
            World.Step();
            Characters.UpdatePlatforms(World);
            Controller.Inputs[0] = new PlatformerInput { Move = move, Buttons = buttons };
            Controller.Tick(ref World, ref Characters, ref context, env, Dt);
            take.Set(model, State.Pose.Apply(V3.Up), State.Pose.rot);
        }

        public void Dispose()
        {
            context.Dispose();
            Characters.Dispose();
            Controller.Dispose();
            World.Dispose();
        }
    }

    static Take Jump(int held)
    {
        var take = new Take($"{held * 1000 / 60f:0} ms", new V3(0, 1.8f, 7), new V3(-19, 7, 2), 30,
            "Height · m", "Rise · m/s", "Travel · m");
        using var runner = new Runner(take, new V3(0, 0.01f, 0));
        runner.Block("Runway", "ground", new V3(4, 0.6f, 18), new V3(0, -0.3f, 7));
        runner.Block("Hurdle", "coral", new V3(4, 2.2f, 1.2f), new V3(0, 1.1f, 7.5f));
        take.Add("box", "white", new V3(4, 0.02f, 0.15f), "Jump line", new V3(0, 0.01f, 5.25f));
        take.Add("ring", "teal", new V3(2.8f, 0.08f, 2.8f), "Finish", new V3(0, 0.04f, 13));
        float peak = 0;
        for (int t = 0; t < 216; t++)
        {
            bool press = t >= 76 && t < 76 + held;
            runner.Tick(t is >= 20 and < 150 ? V3.Forward : default, press ? PlatformerButtons.Jump : default);
            var p = runner.Feet;
            peak = M.Max(peak, p.y);
            if ((t & 1) == 0)
            {
                string note = t < 20 ? "Ready" : t < 76 ? "Approach" : press ? "Jump held" :
                    !runner.State.IsGrounded ? runner.State.Velocity.y > 0 ? "Rising" : "Falling" :
                    p.z > 8 ? "Past the wall" : "Blocked by the wall";
                take.Capture(note, p.y, runner.State.Velocity.y, p.z);
            }
        }
        if (!runner.State.IsGrounded || (runner.Feet.z > 8) != (held > 1))
            throw new InvalidOperationException("Only the held jump should clear the wall.");
        string outcome = runner.Feet.z > 8 ? "Cleared" : "Blocked";
        take.Result = $"{outcome} with a {peak:0.00} m peak and {runner.Feet.z:0.0} m of travel.";
        return take;
    }

    static Take Stairs(float limit)
    {
        var take = new Take($"{limit * 100:0} cm", new V3(0, 1.8f, 6), new V3(-15, 7, 0), 30,
            "Height · m", "Travel · m", "Speed · m/s");
        using var runner = new Runner(take, new V3(0, 0.01f, 0), 4f);
        runner.Controller.Base.StepAndSlope.StepHandling = true;
        runner.Controller.Base.StepAndSlope.MaxStepHeight = limit;
        runner.Block("Base", "ground", new V3(4, 0.4f, 16), new V3(0, -0.2f, 6));
        for (int i = 0; i < 6; i++)
        {
            float depth = i == 5 ? 4.5f : 1.3f;
            float height = (i + 1) * 0.4f;
            var pos = new V3(0, height * 0.5f, 3 + i * 1.3f + depth * 0.5f);
            runner.Block($"Step {i + 1}", i == 5 ? "teal" : i % 2 == 0 ? "slate" : "blue", new V3(4, height, depth), pos);
            take.Add("box", "white", new V3(4, 0.015f, 0.07f), "Edge", new V3(0, height, pos.z - depth * 0.5f + 0.05f));
        }
        for (int t = 0; t < 234; t++)
        {
            runner.Tick(t is >= 10 and < 188 ? V3.Forward : default);
            if ((t & 1) != 0) continue;
            var p = runner.Feet;
            string note = p.z < 2.4f ? "Approach" : p.y > 2.35f ? "Top landing" : p.y < 0.1f ? "At first step" : "Climbing";
            take.Capture(note, p.y, p.z, runner.State.Velocity.z);
        }
        float climbed = MathF.Round(runner.Feet.y / 0.4f);
        if (!runner.State.IsGrounded || climbed != (limit > 0.4f ? 6 : 0))
            throw new InvalidOperationException("Step limit did not control access to the landing.");
        take.Result = $"Climbed {climbed} of 6 steps and travelled {runner.Feet.z:0.0} m.";
        return take;
    }

    static unsafe Take Swing(int release)
    {
        var take = new Take($"{release * Dt:0.0} s", new V3(0, 4.6f, 2), new V3(-23, 9, 0), 30,
            "Height · m", "Forward · m/s", "Position · m");
        using var runner = new Runner(take, new V3(0, 6, -6));
        runner.Controller.Params.Abilities = PlatformerAbilities.Rope;
        runner.Block("Deck", "ground", new V3(5, 0.6f, 22), new V3(0, -0.3f, 2));
        take.Add("box", "teal", new V3(5, 0.02f, 4), "Landing pad", new V3(0, 0.01f, 7));
        V3 anchor = new V3(0, 10, 0);
        var env = new PlatformerEnv { Anchors = &anchor, AnchorCount = 1 };
        take.Add("ball", "violet", new V3(0.65f), "Anchor", anchor);
        int rope = take.Add("link", "white", new V3(0.095f), "Tether");
        float? landing = null;
        for (int t = 0; t < 210; t++)
        {
            runner.Tick(default, t == 0 || t == release ? PlatformerButtons.Interact : default, env);
            bool attached = runner.Controller.States[0].Mode == PlatformerMode.Rope;
            if (attached != (t < release)) throw new InvalidOperationException("Rope input missed its scheduled tick.");
            if (runner.State.IsGrounded) landing ??= runner.Feet.z;
            if ((t & 1) != 0) continue;
            if (attached) take.Link(rope, anchor, runner.Feet + V3.Up);
            else take.Hide(rope);
            string note = attached ? "Swinging" : landing.HasValue ? "Touchdown" : "Released";
            take.Capture(note, runner.Feet.y, runner.State.Velocity.z, runner.Feet.z);
        }
        if (!landing.HasValue || (landing is >= 5 and <= 9) != (release == 90))
            throw new InvalidOperationException("Only the late release should reach the landing pad.");
        take.Result = $"Landed at {landing:0.00} m. The teal pad spans 5 to 9 m.";
        return take;
    }

    static Take Lift(float speed)
    {
        var take = new Take($"{speed:0} m/s", new V3(0, 2, 4), new V3(-12, 5, 1), 30,
            "Height · m", "Runner · m", "Deck · m");
        using var runner = new Runner(take, new V3(0, 1.01f, 0));
        runner.Block("Floor", "ground", new V3(4, 0.5f, 16), new V3(0, -0.25f, 4));
        var size = new V3(3, 0.4f, 3);
        int shape = runner.World.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        int deck = runner.World.AddKinematic(shape, new Pose(Q.Identity, new V3(0, 0.8f, 0)), Filter.Default);
        runner.Characters.AddPlatform(runner.World, deck);
        int model = take.Add("box", "violet", size, "Platform");
        for (int i = -1; i <= 1; i += 2)
            take.Add("box", "teal", new V3(0.1f, 0.1f, 12), "Guide rail", new V3(i * 1.6f, 0.6f, 4));
        float atJump = 0;
        float? landing = null;
        for (int t = 0; t < 220; t++)
        {
            runner.World.MotionRef(deck).Linear = t is >= 18 and < 138 ? V3.Forward * speed : default;
            runner.Tick(default, t == 134 ? PlatformerButtons.Jump : default);
            if (t == 134) atJump = runner.Feet.z;
            if (t > 135 && runner.State.IsGrounded) landing ??= runner.Feet.z;
            if ((t & 1) != 0) continue;
            var pose = runner.World.BodyRef(deck).Pose;
            take.Set(model, pose);
            string note = runner.State.Parent == deck ? "On the platform" : runner.State.IsGrounded ? "On the floor" : "In the air";
            take.Capture(note, runner.Feet.y, runner.Feet.z, pose.pos.z);
        }
        if (!landing.HasValue || landing <= atJump || (landing - atJump > 1.5f) != (speed > 2f))
            throw new InvalidOperationException("Jump did not preserve horizontal platform velocity.");
        take.Result = $"The jump carried the runner {landing - atJump:0.00} m forwards without movement input.";
        return take;
    }
}
