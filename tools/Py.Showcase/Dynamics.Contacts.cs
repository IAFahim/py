namespace Py.Showcase;

internal static partial class Dynamics
{
    static Take Tumble(int speed)
    {
        var t = new Take($"{speed} m/s", new(0.55f, 1.9f, 0), new(2.5f, 4.4f, 10.5f), 30,
            "Hip travel (m)", "Head height (m)", "Joint gap (mm)");
        var w = World.Create(32);
        try
        {
            Floor(ref w, t, 16, 5);
            for (int step = 0; step < 6; step++)
            {
                float height = (6 - step) * 0.36f;
                Solid(ref w, t, new(0.65f, height, 3), new(-2.8f + step * 0.65f, height * 0.5f, 0),
                    step % 2 == 0 ? "slate" : "dark", "Step");
            }
            const int count = Ragdoll.HumanoidBones;
            Span<RagdollBone> bones = stackalloc RagdollBone[count];
            Span<int> shapes = stackalloc int[count];
            Span<int> bodies = stackalloc int[count];
            Span<int> joints = stackalloc int[count];
            Span<Pose> poses = stackalloc Pose[count];
            Ragdoll.Humanoid(1.8f, 70f, bones);
            Ragdoll.AddShapes(ref w.Shapes, bones, shapes);
            var start = new Pose(M.AxisAngle(V3.Forward, -0.22f) * M.AxisAngle(V3.Up, 1.1f), new(-2.6f, 2.7f, 0));
            Ragdoll.BindPose(bones, start, poses);
            Ragdoll.Create(ref w, bones, shapes, poses, new Filter(~0u, ~0u, -1), bodies, joints);
            string[] names = ["Pelvis", "Spine", "Chest", "Head", "Left upper arm", "Left forearm",
                "Right upper arm", "Right forearm", "Left thigh", "Left shin", "Right thigh", "Right shin"];
            var ids = new int[count];
            for (int i = 0; i < count; i++)
            {
                float width = bones[i].Radius * 2;
                float height = MathF.Max(width, bones[i].Length);
                string color = i == Ragdoll.Head ? "white" : i < 4 ? "amber" : i % 2 == 0 ? "teal" : "blue";
                ids[i] = t.Add(height == width ? "ball" : "capsule", color, new(width, height, width), names[i]);
                w.MotionRef(bodies[i]).Linear = V3.Right * speed;
            }
            var upToBone = M.FromTo(V3.Up, V3.Right);
            float startX = poses[Ragdoll.Pelvis].pos.x;
            float worst = 0;
            for (int tick = 0; tick <= 270; tick++)
            {
                Ragdoll.GetPoses(w, bodies, poses);
                float gap = 0;
                for (int i = 0; i < count; i++)
                {
                    ref readonly var bone = ref bones[i];
                    if (bone.Parent >= 0)
                        gap = MathF.Max(gap, M.Distance(poses[bone.Parent].Apply(bone.Local.pos), poses[i].pos));
                    if (tick % 2 == 0)
                        t.Set(ids[i], poses[i].Apply(V3.Right * (bone.Length * 0.5f)), poses[i].rot * upToBone);
                }
                worst = MathF.Max(worst, gap);
                if (tick % 2 == 0)
                {
                    var hip = poses[Ragdoll.Pelvis].pos;
                    t.Capture(hip.y > 3.04f ? "Above the stairs" : hip.y > 0.4f ? "Tumbling down" : "On the landing",
                        hip.x - startX, poses[Ragdoll.Head].Apply(V3.Right * (bones[Ragdoll.Head].Length * 0.5f)).y, gap * 1000);
                }
                if (tick < 270) w.Step();
            }
            float travel = poses[Ragdoll.Pelvis].pos.x - startX;
            if (worst > 0.06f || (speed == 4 ? travel < 4 : travel > 4))
                throw new InvalidOperationException($"Ragdoll traveled {travel} m, worst joint gap {worst} m.");
            t.Result = $"The hips traveled {travel:F2} m forward. The largest gap across 11 joints was {worst * 1000:F1} mm.";
            return t;
        }
        finally { w.Dispose(); }
    }

    static Take Masonry(int mass)
    {
        var t = new Take($"{mass} kg", new(0, 1.2f, -1.7f), new(-9.3f, 5.2f, -8.7f), 30,
            "Ball speed (m/s)", "Damage (N·s)", "Loose bricks");
        var w = World.Create(64);
        var walls = Destructibles.Create(1, 32);
        try
        {
            Floor(ref w, t, 9, 16);
            var origin = new Pose(Q.Identity, new(0, 1.5f, 0));
            int id;
            var wallSettings = DestructibleDesc.Default(300);
            wallSettings.Scatter = 1.2f;
            wallSettings.Reach = 1;
            using (var bricks = Fracture.Bricks(ref w.Shapes, new(2, 1.5f, 0.25f), 5, 4, 1, 600))
                id = walls.Add(ref w, bricks, origin, wallSettings);
            var pieces = new int[walls[id].PieceCount];
            for (int i = 0; i < pieces.Length; i++)
                pieces[i] = t.Add("box", i % 2 == 0 ? "blue" : "teal", new(0.78f, 0.73f, 0.5f), "Brick");
            int ball = w.AddDynamic(w.Shapes.AddSphere(V3.Zero, 0.4f), new Pose(Q.Identity, new(0.25f, 1.7f, -6)), mass, Filter.Default);
            w.MotionRef(ball).Linear = V3.Forward * 15;
            int sphere = t.Add("ball", "amber", new(0.8f), "Impact ball");
            for (int tick = 0; tick <= 240; tick++)
            {
                ref readonly var wall = ref walls[id];
                if (tick % 2 == 0)
                {
                    for (int i = 0; i < pieces.Length; i++)
                    {
                        int piece = wall.FirstPiece + i;
                        t.Set(pieces[i], wall.IsIntact ? origin * walls.Pieces[piece].Local : w.BodyRef(walls.PieceBodies[piece]).Pose);
                    }
                    t.Set(sphere, w.BodyRef(ball).Pose);
                    t.Capture(!wall.IsIntact ? "Wall fractured" : wall.Damage > 0 ? "Wall holds" : "Approaching the wall",
                        M.Length(w.MotionRef(ball).Linear), wall.Damage, wall.IsIntact ? 0 : wall.PieceCount);
                }
                if (tick == 240) break;
                w.Step();
                walls.Update(ref w);
            }
            if (walls[id].IsIntact != (mass == 8) || walls[id].Damage <= 0)
                throw new InvalidOperationException($"Impact at {mass} kg did {walls[id].Damage} N·s of damage.");
            t.Result = walls[id].IsIntact ? $"The wall held after {walls[id].Damage:F0} N·s of damage." :
                $"At {walls[id].BrokenTick * w.FixedDelta:F2} s the wall split into {pieces.Length} rigid bodies.";
            return t;
        }
        finally
        {
            walls.Dispose();
            w.Dispose();
        }
    }

    static Take Tank(int density)
    {
        var t = new Take($"{density} kg/m³", new(0, 2.1f, 0), new(3.1f, 4.8f, 9), 30,
            "Above water (m)", "Vertical speed (m/s)", "Drift (m)");
        var w = World.Create(16);
        var volumes = VolumeSet.Create();
        try
        {
            Floor(ref w, t, 8, 5);
            const float surface = 2.5f;
            t.Add("box", "glass", new(8, surface, 5), "Water", new(0, surface / 2, 0));
            for (int side = -1; side <= 1; side += 2)
            {
                t.Add("box", "blue", new(8, 0.035f, 0.035f), "Waterline", new(0, surface, side * 2.5f));
                t.Add("box", "blue", new(0.035f, 0.035f, 5), "Waterline", new(side * 4, surface, 0));
            }
            volumes.Water.Add(new WaterVolume
            {
                Region = new(new(-4, 0, -2.5f), new(4, surface, 2.5f)),
                Surface = surface, Up = V3.Up, Density = 1000, Current = V3.Forward * 0.5f,
                LinearDrag = 4, AngularDrag = 4, Filter = Filter.Default
            });
            int box = w.Shapes.AddBox(V3.Zero, new(0.5f), Q.Identity);
            int[] densities = [300, density, 1600];
            string[] colors = ["teal", "amber", "coral"];
            var crates = new (int Body, int Id)[3];
            for (int i = 0; i < crates.Length; i++)
            {
                var pos = new V3(2.2f * (i - 1), 4.3f, -1);
                crates[i] = (w.AddDynamic(box, new Pose(Q.Identity, pos), densities[i], Filter.Default),
                    t.Add("box", colors[i], V3.One, $"{densities[i]} kg/m³"));
            }
            int subject = crates[1].Body;
            for (int tick = 0; tick <= 300; tick++)
            {
                if (tick % 2 == 0)
                {
                    foreach (var (body, id) in crates) t.Set(id, w.BodyRef(body).Pose);
                    var p = w.BodyRef(subject).Pose.pos;
                    t.Capture(p.y > surface + 0.5f ? "Above the water" : p.y < 0.55f ? "Resting on the bottom" :
                        p.y < surface - 0.5f ? "Fully submerged" : "Crossing the waterline",
                        p.y - surface, w.MotionRef(subject).Linear.y, p.z + 1);
                }
                if (tick == 300) break;
                volumes.Apply(ref w);
                w.Step();
            }
            var end = w.BodyRef(subject).Pose.pos;
            if ((density < 1000 ? end.y < 2 : end.y > 0.6f) || end.z <= -1)
                throw new InvalidOperationException($"Crate at {density} kg/m³ ended at height {end.y} m, z {end.z} m.");
            t.Result = $"The amber crate finished {surface - end.y:F2} m below the surface after drifting {end.z + 1:F2} m.";
            return t;
        }
        finally
        {
            volumes.Dispose();
            w.Dispose();
        }
    }

    static Take Shots(bool continuous)
    {
        var t = new Take(continuous ? "Continuous" : "Standard", new(0, 2.3f, 0), new(3, 5.6f, 14), 20,
            "Launched", "Stopped", "Passed");
        var w = World.Create(16);
        try
        {
            w.Gravity = V3.Zero;
            Floor(ref w, t, 12, 4);
            Solid(ref w, t, new(0.04f, 4.8f, 2), new(0, 2.4f, 0), "teal", "4 cm wall");
            var dart = new V3(0.55f, 0.09f, 0.26f);
            int projectile = w.Shapes.AddBox(V3.Zero, dart * 0.5f, Q.Identity);
            const int count = 6;
            var shots = new (int Body, int Id)[count];
            int trail = t.Add("link", "amber", new(0.045f), "Flight path");
            for (int i = 0; i < count; i++)
            {
                var pos = new V3(-5f, 0.65f + i * 0.7f, 0);
                int body = w.AddDynamic(projectile, new Pose(M.EulerXyz(new V3(0.3f, 0.2f, 0.4f)), pos), 0.2f, Filter.Default);
                w.SetBullet(body, continuous);
                shots[i] = (body, t.Add("box", "amber", dart, "Shot"));
                t.Add("box", "slate", new(0.5f, 0.56f, 0.56f), "Launcher", pos - V3.Right * 0.5f);
            }
            foreach (var (body, id) in shots) t.Set(id, w.BodyRef(body).Pose);
            t.Hide(trail);
            int passed = 0, stopped = 0;
            for (int shot = 0; shot < count; shot++)
            {
                var (body, id) = shots[shot];
                w.Wake(body);
                w.MotionRef(body).Linear = V3.Right * 120;
                w.MotionRef(body).Angular = new(37, 61, 43);
                for (int tick = 0; tick < 20; tick++)
                {
                    var pose = w.BodyRef(body).Pose;
                    if (pose.pos.x > 5.8f || pose.pos.x < -5)
                    {
                        t.Hide(id);
                        t.Hide(trail);
                    }
                    else t.Set(id, pose);
                    if (stopped + passed == shot)
                    {
                        if (pose.pos.x > 0) passed++;
                        else if (w.MotionRef(body).Linear.x < 1) stopped++;
                    }
                    t.Capture(stopped + passed == shot ? "In flight" : pose.pos.x < 0 ? "Intercepted at the wall" :
                        "Passed through the wall", shot + 1, stopped, passed);
                    w.Step();
                    t.Link(trail, pose.pos, w.BodyRef(body).Pose.pos);
                }
                w.Remove(body);
                t.Hide(id);
                t.Hide(trail);
            }
            if (continuous ? stopped != count : passed != count)
                throw new InvalidOperationException($"{t.Label} detection stopped {stopped} shots and missed {passed}.");
            t.Result = $"{stopped} of {count} shots were intercepted by the 4 cm wall. The launch speed covers 2 m per tick.";
            return t;
        }
        finally { w.Dispose(); }
    }
}
