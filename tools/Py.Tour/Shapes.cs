using System;

namespace Py.Tour;

public static class Shapes
{
    const uint Terrain = 2u;
    const uint Props = 1u;
    const int Side = 33;
    const float Half = 16f;

    public static float Valley(float x, float z) => 0.02f * (x * x + z * z) + 0.4f * M.Sin(x * 0.7f) * M.Cos(z * 0.6f);

    public static void Run(Stop stop, bool quick)
    {
        var world = World.Create(64);
        try
        {
            Scenes.Sleepy(ref world);
            Span<float> heights = stackalloc float[Side * Side];
            for (int z = 0; z < Side; z++)
                for (int x = 0; x < Side; x++)
                    heights[x + z * Side] = Valley(x - Half, z - Half);
            int field = world.Shapes.AddHeightfield(heights, Side, Side, new V3(1f));
            world.AddStatic(field, new Pose(Q.Identity, new V3(-Half, 0f, -Half)), new Filter(Terrain, ~0u));

            Span<int> bodies = stackalloc int[7];
            string[] names = { "sphere", "capsule", "box", "cylinder", "convex hull rock", "compound table", "closed triangle mesh" };
            var props = new Filter(Props, ~0u);
            bodies[0] = world.AddDynamic(world.Shapes.AddSphere(V3.Zero, 0.4f), Drop(0), 2f, props);
            bodies[1] = world.AddDynamic(world.Shapes.AddCapsule(new V3(0f, -0.4f, 0f), new V3(0f, 0.4f, 0f), 0.3f), Drop(1), 2f, props);
            bodies[2] = world.AddDynamic(world.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.3f, 0.4f), Q.Identity), Drop(2), 3f, props);
            bodies[3] = world.AddDynamic(world.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.4f, 0.3f), Drop(3), 3f, props);
            bodies[4] = world.AddDynamic(Rock(ref world.Shapes), Drop(4), 4f, props);
            bodies[5] = world.AddDynamic(Table(ref world.Shapes), Drop(5), 6f, props);
            bodies[6] = world.AddDynamic(Cube(ref world.Shapes), Drop(6), 2f, props);
            Ramp(ref world, out int ball, out V3 ballStart);

            int ticks = quick ? 360 : 600;
            for (int t = 0; t < ticks; t++) world.Step();

            int above = 0;
            for (int i = 0; i < bodies.Length; i++)
            {
                var p = world.Bodies[bodies[i]].Pose.pos;
                var ray = new RayInput(new V3(p.x, 50f, p.z), new V3(p.x, -50f, p.z), new Filter(~0u, Terrain));
                float ground = world.CastRay(ray, out RayHit hit) ? hit.Position.y : float.NaN;
                float speed = M.Length(world.Motions[bodies[i]].Linear);
                bool ok = p.y > ground + 0.05f;
                if (ok) above++;
                stop.Line($"{names[i],-21} rests {p.y - ground:0.00} m above the terrain under it, moving at {speed:0.00} m/s{(world.IsSleeping(bodies[i]) ? ", asleep" : "")}");
            }

            stop.Check(above == bodies.Length, "all seven shapes landed on the heightfield and none fell through it");
            var end = world.Bodies[ball].Pose.pos;
            stop.Line($"a ball rolled down a 20° triangle-mesh ramp, dropping {ballStart.y - end.y:0.0} m, and on {end.x - ballStart.x:0} m across the floor");
            stop.Check(end.x - ballStart.x > 8f && end.y > 0f, "the ball rolled down the mesh ramp and on along the floor");
        }
        finally
        {
            world.Dispose();
        }
    }

    static Pose Drop(int i)
    {
        float a = i * M.Pi * 2f / 7f;
        return new Pose(M.AxisAngle(M.Normalize(new V3(1f, 0.3f, 0.5f)), 0.4f * i), new V3(5f * M.Cos(a), 8f + i * 0.5f, 5f * M.Sin(a)));
    }

    static int Rock(ref ShapeStore shapes)
    {
        ReadOnlySpan<V3> points = stackalloc V3[]
        {
            new V3(-0.5f, 0f, -0.4f), new V3(0.6f, 0f, -0.3f), new V3(0f, 0f, 0.6f),
            new V3(-0.3f, 0.5f, 0f), new V3(0.3f, 0.6f, 0.1f), new V3(0f, 0.9f, -0.1f),
        };
        return shapes.AddConvexHull(points);
    }

    static int Table(ref ShapeStore shapes)
    {
        int top = shapes.AddBox(V3.Zero, new V3(0.8f, 0.05f, 0.5f), Q.Identity);
        int leg = shapes.AddBox(V3.Zero, new V3(0.05f, 0.35f, 0.05f), Q.Identity);
        ReadOnlySpan<ChildShape> parts = stackalloc ChildShape[]
        {
            new ChildShape { Shape = top, Local = new Pose(Q.Identity, new V3(0f, 0.75f, 0f)) },
            new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(-0.7f, 0.35f, -0.4f)) },
            new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(0.7f, 0.35f, -0.4f)) },
            new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(-0.7f, 0.35f, 0.4f)) },
            new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(0.7f, 0.35f, 0.4f)) },
        };
        return shapes.AddCompound(parts);
    }

    static int Cube(ref ShapeStore shapes)
    {
        Span<V3> corners = stackalloc V3[8];
        for (int i = 0; i < 8; i++) corners[i] = new V3((i & 1) != 0 ? 0.4f : -0.4f, (i & 2) != 0 ? 0.4f : -0.4f, (i & 4) != 0 ? 0.4f : -0.4f);
        ReadOnlySpan<int> faces = stackalloc int[] { 1, 3, 7, 1, 7, 5, 0, 6, 2, 0, 4, 6, 2, 6, 7, 2, 7, 3, 0, 1, 5, 0, 5, 4, 4, 5, 7, 4, 7, 6, 0, 2, 3, 0, 3, 1 };
        return shapes.AddClosedMesh(corners, faces);
    }

    static void Ramp(ref World world, out int ball, out V3 start)
    {
        const int cols = 12;
        Span<V3> vertices = stackalloc V3[(cols + 1) * 2];
        Span<int> indices = stackalloc int[cols * 6];
        float slope = M.Sin(20f * M.Pi / 180f) / M.Cos(20f * M.Pi / 180f);
        for (int i = 0; i <= cols; i++)
        {
            float x = i;
            float y = (cols - i) * slope;
            vertices[i * 2] = new V3(x, y, -1.5f);
            vertices[i * 2 + 1] = new V3(x, y, 1.5f);
        }

        for (int i = 0; i < cols; i++)
        {
            int a = i * 2, b = a + 1, c = a + 2, d = a + 3;
            indices[i * 6] = a;
            indices[i * 6 + 1] = b;
            indices[i * 6 + 2] = c;
            indices[i * 6 + 3] = b;
            indices[i * 6 + 4] = d;
            indices[i * 6 + 5] = c;
        }

        var origin = new V3(30f, 0f, 0f);
        int mesh = world.Shapes.AddMesh(vertices, indices);
        world.AddStatic(mesh, new Pose(Q.Identity, origin), Filter.Default);
        int floor = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(30f, 0.5f, 3f), Q.Identity);
        world.AddStatic(floor, new Pose(Q.Identity, origin + new V3(30f, 0f, 0f)), Filter.Default);
        start = origin + new V3(0.5f, (cols - 0.5f) * slope + 0.35f, 0f);
        ball = world.AddDynamic(world.Shapes.AddSphere(V3.Zero, 0.3f), new Pose(Q.Identity, start), 1f, Filter.Default);
    }
}
