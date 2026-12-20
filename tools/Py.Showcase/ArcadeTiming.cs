using Py.Character;
using Py.Vehicles;

namespace Py.Showcase;

internal static class ArcadeTiming
{
    public static IEnumerable<Game> Build() =>
    [
        new("double-dash", "Double dash", "Reach both pads by dashing through the shutters. Increase a delay to dash later in that half of the run.",
            "First delay", "Second delay", Dash, DashHint),
        new("slalom", "Slalom", "Drive the centre of the car through each amber gate. Set 50 to steer straight, lower to turn left or higher to turn right.",
            "First turn", "Second turn", Slalom, SlalomHint)
    ];

    static (int X, int Y) DashHint(int level) => (21 + (level * 17 + 36) % 58, 22 + (level * 37 + 24) % 57);

    static int Delay(int setting) => 14 + (setting * 3 + 2) / 5;

    static Round Dash(int level, int first, int second)
    {
        var hint = DashHint(level);
        float stride = 4.1f + (level * 7 % 31) * 0.04f;
        float width = 3.2f + (level * 13 % 19) * 0.05f;
        var take = new Take($"Run {level}", new V3(0, 1, stride), new V3(-10, 9, -6), 30,
            "Gate 1 · m", "Gate 2 · m", "Travel · m");
        using var runner = new Motion.Runner(take, V3.Up * 0.01f);
        ref var p = ref runner.Controller.Params;
        p.Abilities = PlatformerAbilities.Dash;
        p.DashSpeed = stride * 5;
        p.DashDuration = 0.2f;
        p.DashCooldown = 0.3f;
        p.DashEndSpeed = 0f;
        runner.Block("Track", "ground", new V3(width + 1, 0.4f, stride * 2 + 3), new V3(0, -0.2f, stride));
        var panels = new (int Body, int Model)[4];
        var size = new V3(width * 0.5f, 2.35f, 0.3f);
        int box = runner.World.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        for (int i = 0; i < panels.Length; i++)
        {
            int gate = i / 2;
            var centre = new V3(i % 2 == 0 ? -width / 4 : width / 4, size.y / 2, (gate + 0.5f) * stride);
            panels[i] = (runner.World.AddKinematic(box, new Pose(Q.Identity, centre), Filter.Default),
                take.Add("box", gate == 0 ? "coral" : "violet", size, $"Shutter {gate + 1}"));
        }
        for (int i = 0; i <= 2; i++)
            take.Add("ring", i == 2 ? "teal" : "white", new V3(1.9f, 0.09f, 1.9f), "Dash pad", new V3(0, 0.05f, stride * i));
        bool OnPad(int index)
        {
            var delta = runner.Feet - V3.Forward * (stride * index);
            return delta.x * delta.x + delta.z * delta.z <= 0.95f * 0.95f;
        }
        float Gap(int left)
        {
            float x0 = runner.World.BodyRef(panels[left].Body).Pose.pos.x;
            float x1 = runner.World.BodyRef(panels[left + 1].Body).Pose.pos.x;
            return M.Max(0, x1 - x0 - size.x);
        }

        int a = Delay(first), b = Delay(second) + 90;
        int openA = Delay(hint.X) + 6, openB = Delay(hint.Y) + 96;
        bool firstClear = false;
        for (int t = 0; t < 180; t++)
        {
            float gapA = Opening(t - openA, level), gapB = Opening(t - openB, level);
            for (int i = 0; i < panels.Length; i++)
            {
                float gap = i < 2 ? gapA : gapB;
                float x = (width * 0.25f + gap * 0.5f) * (i % 2 == 0 ? -1 : 1);
                int body = panels[i].Body;
                float current = runner.World.BodyRef(body).Pose.pos.x;
                runner.World.MotionRef(body).Linear = V3.Right * ((x - current) * 60);
            }
            runner.Tick(default, t == a || t == b ? PlatformerButtons.Dash : default);
            if (t == a + 14) firstClear = OnPad(1);
            if ((t & 1) != 0) continue;
            foreach (var panel in panels) take.Set(panel.Model, runner.World.BodyRef(panel.Body).Pose);
            string note = t < a ? "Waiting for dash 1" : t < a + 12 ? "First dash" :
                t < b ? "Waiting for dash 2" : t < b + 12 ? "Second dash" : "Run complete";
            take.Capture(note, Gap(0), Gap(2), runner.Feet.z);
        }
        bool won = firstClear && OnPad(2);
        string feedback = won ? "Both dashes reached their pads." :
            !firstClear ? a + 6 < openA ? "First dash was early. Raise its delay." : "First dash was late. Lower its delay." :
            b + 6 < openB ? "Second dash was early. Raise its delay." : "Second dash was late. Lower its delay.";
        take.Result = $"Travelled {runner.Feet.z:0.0} of {stride * 2:0.0} m. {feedback}";
        return new Round(take, won, feedback);
    }

    static float Opening(int ticks, int level)
    {
        float phase = ticks / (12f - level * 0.025f);
        return 3f * M.Max(0f, 1 - phase * phase);
    }

    static (int X, int Y) SlalomHint(int level)
    {
        int first = 18 + level * 13 % 21;
        int second = 70 + level * 7 % 25;
        return (level & 1) == 0 ? (first, second) : (100 - first, 100 - second);
    }

    static Round Slalom(int level, int first, int second)
    {
        var hint = SlalomHint(level);
        var take = new Take($"Course {level}", new V3(0, 0.5f, 10), new V3(0, 34, -12), 30,
            "Gates", "Speed · km/h", "Next gate · m");
        var size = new V3(36, 0.4f, 36);
        var road = new V3(0, -0.2f, 10);
        take.Add("box", "ground", size, "Track", road);
        for (int side = -1; side <= 1; side += 2)
        {
            take.Add("box", "white", new V3(0.18f, 0.02f, 35), "Track edge", new V3(15.7f * side, 0.01f, 10));
            for (int z = 0; z <= 24; z += 6)
                take.Add("box", "coral", new V3(0.35f, 0.03f, 3), "Kerb", new V3(16 * side, 0.015f, z));
        }
        take.Add("box", "white", new V3(5, 0.02f, 0.25f), "Start line", new V3(0, 0.01f, 0));
        var gates = new Gate[4];
        float half = 1.75f - level * 0.0035f;
        RunCourse(road, size, gates, half, hint.X, hint.Y, null);
        foreach (var gate in gates)
        {
            for (int side = -1; side <= 1; side += 2)
            {
                int post = take.Add("cylinder", "teal", new V3(0.35f, 1.6f, 0.35f), "Gate post");
                take.Set(post, gate.Pose.Apply(new V3(half * side, 0, 0)));
            }
            int stripe = take.Add("box", "white", new V3(half * 2, 0.025f, 0.22f), "Checkpoint");
            take.Set(stripe, gate.Pose.Apply(V3.Up * -0.78f), gate.Pose.rot);
        }
        int score = RunCourse(road, size, gates, half, first, second, take);
        bool won = score == gates.Length;
        bool adjustFirst = score < 2 && first != hint.X || second == hint.Y;
        string feedback = won ? "Cleared all four gates." :
            adjustFirst ? first > hint.X ? "Turn farther left on the first bend." : "Turn farther right on the first bend." :
            second > hint.Y ? "Turn farther left on the second bend." : "Turn farther right on the second bend.";
        take.Result = won ? feedback : $"Passed {score} of {gates.Length} gates. {feedback}";
        return new Round(take, won, feedback);
    }

    static int RunCourse(V3 road, V3 size, Gate[] gates, float half, int first, int second, Take? take)
    {
        var sim = Motion.Car(new V3(0, 0.75f, 0), road, size);
        try
        {
            int car = take?.Add("car", "amber", VehiclePresets.CarSize, "Racer") ?? -1;
            int beacon = take?.Add("box", "amber", new V3(half * 2, 0.04f, 0.3f), "Next gate") ?? -1;
            var progress = new RaceProgress();
            int score = 0;
            ReadOnlySpan<int> marks = [94, 123, 158, 193];
            for (int t = 0; t < 204; t++)
            {
                float turn = t < 40 ? 0 : t < 102 ? (50 - first) * 0.018f : t < 160 ? (50 - second) * 0.018f : 0;
                sim.Inputs[0] = new VehicleInput { Throttle = t is >= 10 and < 142 ? 0.94f : 0, Steering = turn };
                var previous = sim.CarPose(0);
                sim.Step();
                var current = sim.CarPose(0);
                if (take == null)
                {
                    if (score < gates.Length && marks[score] == t)
                    {
                        var direction = current.Rotate(V3.Forward);
                        var pose = new Pose(M.AxisAngle(V3.Up, M.Atan2(direction.x, direction.z)), new V3(current.pos.x, 0.8f, current.pos.z));
                        gates[score++] = new Gate(pose, half, 0.8f);
                    }
                    continue;
                }
                if (score < gates.Length && Race.Advance(gates, ref progress, previous.pos, current.pos, t))
                    score = Race.Score(progress, gates.Length);
                if ((t & 1) != 0) continue;
                take.Set(car, current);
                if (score == gates.Length) take.Hide(beacon);
                else
                {
                    var pose = gates[score].Pose;
                    take.Set(beacon, pose.Apply(V3.Up * -0.75f), pose.rot);
                }
                string note = t < 40 ? "Approach" : t < 102 ? "First turn" : t < 160 ? "Second turn" : "Exit";
                float remaining = score == gates.Length ? 0 : Race.Remaining(gates, progress, current.pos);
                take.Capture(note, score, M.Length(sim.World.MotionRef(sim.BodyIds[0]).Linear) * 3.6f, remaining);
            }
            return score;
        }
        finally
        {
            sim.Dispose();
        }
    }
}
