using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class VolumeTests
{
    static readonly Aabb Everywhere = new Aabb(new V3(-1e6f), new V3(1e6f));

    static WaterVolume Water(float density, float drag) => new WaterVolume
    {
        Region = Everywhere,
        Up = V3.Up,
        Surface = 0f,
        Density = density,
        LinearDrag = drag,
        AngularDrag = drag,
        Filter = Filter.Default
    };

    static void Run(ref World w, ref VolumeSet v, int steps)
    {
        for (int i = 0; i < steps; i++)
        {
            v.Apply(ref w);
            w.Step();
        }
    }

    [Fact]
    public void SubmergedVolumesAreExactForSpheresAndBoxes()
    {
        float sv = VolumeKernels.Sphere(new V3(1f, 0f, 2f), 0.5f, V3.Up, 0f, out var sc);
        Assert.Equal(0.5f * 4f / 3f * M.Pi * 0.125f, sv, 5);
        Assert.Equal(-3f / 16f, sc.y, 5);
        Assert.Equal(0f, VolumeKernels.Sphere(new V3(0f, 0.6f, 0f), 0.5f, V3.Up, 0f, out _));
        var tilt = new Pose(M.AxisAngle(new V3(0f, 0f, 1f), 0.7f), new V3(0.3f, 0f, -1f));
        float bv = VolumeKernels.Box(tilt, new V3(0.5f, 1f, 0.25f), V3.Up, 0f, 1f, out var bc);
        Assert.Equal(0.5f, bv, 4);
        Assert.True(bc.y < -0.05f);
        float quarter = VolumeKernels.Box(new Pose(Q.Identity, new V3(0f, 0.25f, 0f)), new V3(0.5f), V3.Up, 0f, 1f, out var qc);
        Assert.Equal(0.25f, quarter, 5);
        Assert.Equal(-0.125f, qc.y, 5);
        var oblique = new Pose(M.Normalize(M.EulerXyz(new V3(0.4f, 1.1f, -0.3f))), new V3(0f, 0f, 0f));
        float ov = VolumeKernels.Box(oblique, new V3(0.5f, 0.3f, 0.7f), V3.Up, 0f, 1f, out _);
        Assert.Equal(0.5f * 8f * 0.5f * 0.3f * 0.7f, ov, 4);
        float total = ShapeStore.CapsuleMass(new V3(-1f, 0f, 0f), new V3(1f, 0f, 0f), 0.5f).Volume;
        float flat = VolumeKernels.Capsule(new V3(-1f, 0f, 0f), new V3(1f, 0f, 0f), 0.5f, total, V3.Up, 0f, out var fc);
        Assert.InRange(flat / total, 0.49f, 0.51f);
        Assert.True(fc.y < 0f);
        float upright = VolumeKernels.Capsule(new V3(0f, -1f, 0f), new V3(0f, 1f, 0f), 0.5f, total, V3.Up, 0f, out _);
        Assert.InRange(upright / total, 0.48f, 0.52f);
        Assert.Equal(total, VolumeKernels.Capsule(new V3(0f, -3f, 0f), new V3(0f, -2f, 0f), 0.5f, total, V3.Up, 0f, out _));
    }

    [Fact]
    public void CompoundsSumTheirChildren()
    {
        var w = World.Create(64);
        try
        {
            int s = w.Shapes.AddSphere(V3.Zero, 0.5f);
            Span<ChildShape> kids = stackalloc ChildShape[2];
            kids[0] = new ChildShape { Local = new Pose(Q.Identity, new V3(-1f, 0f, 0f)), Shape = s };
            kids[1] = new ChildShape { Local = new Pose(Q.Identity, new V3(1f, 0f, 0f)), Shape = s };
            int c = w.Shapes.AddCompound(kids);
            float v = VolumeKernels.Submerged(w.Shapes.Shapes.Ptr, w.Shapes.Children.Ptr, c, new Pose(Q.Identity, new V3(0f, 0f, 0f)), V3.Up, 0f, out var cc);
            Assert.Equal(w.Shapes[c].Mass.Volume * 0.5f, v, 4);
            Assert.True(cc.y < 0f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void BoxOfHalfDensityFloatsAtHalfDepth()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int id = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.4f, 0f)), 500f, Filter.Default);
            v.Water.Add(Water(1000f, 8f));
            Run(ref w, ref v, 900);
            float depth = 0.5f - w.Bodies[id].Pose.pos.y;
            Assert.InRange(depth, 0.495f, 0.505f);
            Assert.InRange(w.Motions[id].Linear.y, -0.07f, 0.01f);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void DenseSphereSinks()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        try
        {
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            float vol = w.Shapes[ball].Mass.Volume;
            int id = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0f, 0f)), 2000f * vol, Filter.Default);
            v.Water.Add(Water(1000f, 1f));
            Run(ref w, ref v, 120);
            Assert.True(w.Bodies[id].Pose.pos.y < -1f);
            Assert.True(w.Motions[id].Linear.y < -1f);
            Assert.True(w.Motions[id].Linear.y > -9.81f * 0.5f);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void TiltedBoatRightsItself()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        try
        {
            int hull = w.Shapes.AddBox(V3.Zero, new V3(2f, 0.25f, 0.5f), Q.Identity);
            var tilt = M.AxisAngle(V3.Right, 30f * M.Pi / 180f);
            int id = w.AddDynamic(hull, new Pose(tilt, new V3(0f, 0f, 0f)), 500f * 2f, Filter.Default);
            v.Water.Add(Water(1000f, 1f));
            Assert.True((tilt * V3.Up).y < 0.87f);
            Run(ref w, ref v, 600);
            var up = w.Bodies[id].Pose.rot * V3.Up;
            Assert.True(up.y > 0.995f, $"up {up.y}");
            Assert.InRange(w.Bodies[id].Pose.pos.y, -0.03f, 0.03f);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void WaterDragSlowsBodiesAndCurrentCarriesThem()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        try
        {
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            float vol = w.Shapes[ball].Mass.Volume;
            int sunk = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, -5f, 0f)), 1000f * vol, Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int raft = w.AddDynamic(box, new Pose(Q.Identity, new V3(10f, 0f, 0f)), 500f, Filter.Default);
            w.MotionRef(sunk).Linear = new V3(3f, 0f, 0f);
            var still = Water(1000f, 2f);
            still.Region = new Aabb(new V3(-100f, -100f, -100f), new V3(5f, 10f, 100f));
            v.Water.Add(still);
            var current = Water(1000f, 2f);
            current.Region = new Aabb(new V3(5.01f, -100f, -100f), new V3(100f, 10f, 100f));
            current.Current = new V3(1f, 0f, 0f);
            v.Water.Add(current);
            Run(ref w, ref v, 60);
            Assert.True(w.Motions[sunk].Linear.x < 3f * 0.2f);
            Assert.True(w.Motions[sunk].Linear.x > 0f);
            Run(ref w, ref v, 240);
            Assert.InRange(w.Motions[raft].Linear.x, 0.9f, 1.1f);
            Assert.True(w.Bodies[raft].Pose.pos.x > 12f);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void WindPushesLightBoxesMoreThanHeavyOnes()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        try
        {
            w.Gravity = V3.Zero;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int light = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0f, 0f)), 1f, Filter.Default);
            int heavy = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0f, 5f)), 20f, Filter.Default);
            int calm = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 50f, 0f)), 1f, Filter.Default);
            v.Wind.Add(new WindVolume { Region = new Aabb(new V3(-100f, -10f, -10f), new V3(100f, 10f, 10f)), Velocity = new V3(5f, 0f, 0f), Drag = 0.5f, Filter = Filter.Default });
            Run(ref w, ref v, 300);
            Assert.True(w.Motions[light].Linear.x > 4f);
            Assert.True(w.Motions[light].Linear.x <= 5f);
            Assert.InRange(w.Motions[heavy].Linear.x, 0.3f, 2f);
            Assert.Equal(0f, w.Motions[calm].Linear.x);
            int sleeper = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, -5f, 0f)), 1000f, Filter.Default);
            Run(ref w, ref v, 60);
            Assert.True(w.IsSleeping(sleeper));
            Assert.Equal(0f, w.Motions[sleeper].Linear.x);
            v.WakeSleeping = 1;
            Run(ref w, ref v, 1);
            Assert.False(w.IsSleeping(sleeper));
            Assert.True(w.Motions[sleeper].Linear.x > 0f);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    static GravityZone Planet(float radius, float surface) => new GravityZone
    {
        Kind = GravityKind.Point,
        Center = V3.Zero,
        Strength = 9.81f,
        Radius = radius,
        InnerRadius = surface,
        Falloff = Falloff.InverseSquare,
        Filter = Filter.Default
    };

    [Fact]
    public void PlanetZoneHoldsAnOrbitAndPullsBodiesIn()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        try
        {
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int orbit = w.AddDynamic(ball, new Pose(Q.Identity, new V3(20f, 0f, 0f)), 1f, Filter.Default);
            int drop = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0f, -30f)), 1f, Filter.Default);
            w.MotionRef(orbit).LinearDamping = 0f;
            w.MotionRef(drop).LinearDamping = 0f;
            float g = 9.81f * (10f / 20f) * (10f / 20f);
            w.MotionRef(orbit).Linear = new V3(0f, 0f, MathF.Sqrt(g * 20f));
            v.Gravity.Add(Planet(100f, 10f));
            float angle = 0f;
            float dropZ = 0f, dropV = 0f;
            var last = new V3(20f, 0f, 0f);
            for (int i = 0; i < 600; i++)
            {
                Run(ref w, ref v, 1);
                var p = w.Bodies[orbit].Pose.pos;
                Assert.InRange(M.Length(p), 19f, 21f);
                Assert.Equal(0f, p.y);
                angle += M.AngleBetween(last, p);
                last = p;
                if (i == 120)
                {
                    dropZ = w.Bodies[drop].Pose.pos.z;
                    dropV = w.Motions[drop].Linear.z;
                    Assert.Equal(0f, w.Bodies[drop].Pose.pos.y);
                }
            }
            Assert.True(angle > 3f);
            Assert.InRange(dropZ, -29.5f, -27f);
            Assert.InRange(dropV, 0.5f, 3f);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void BallRestsOnThePlanetSurface()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        try
        {
            int planet = w.Shapes.AddSphere(V3.Zero, 10f);
            w.AddStatic(planet, Pose.Identity, Filter.Default);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int id = w.AddDynamic(ball, new Pose(Q.Identity, new V3(11f, 0f, 0f)), 1f, Filter.Default);
            v.Gravity.Add(Planet(50f, 10f));
            Run(ref w, ref v, 300);
            var p = w.Bodies[id].Pose.pos;
            Assert.InRange(M.Length(p), 10.45f, 10.55f);
            Assert.True(p.x > 10.3f);
            Assert.InRange(p.y, -0.2f, 0.2f);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void SleepingBodyKeepsItsZoneGravityThroughRestoreAndSpanChanges()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        byte* snap = null;
        try
        {
            int planet = w.Shapes.AddSphere(V3.Zero, 10f);
            w.AddStatic(planet, Pose.Identity, Filter.Default);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int id = w.AddDynamic(ball, new Pose(Q.Identity, new V3(11f, 0f, 0f)), 1f, Filter.Default);
            int other = w.AddDynamic(ball, new Pose(Q.Identity, new V3(40f, 40f, 40f)), 1f, Filter.Default);
            v.Gravity.Add(Planet(50f, 10f));
            for (int t = 0; t < 900 && !w.IsSleeping(id); t++)
            {
                v.Apply(ref w);
                w.Step();
            }
            Assert.True(w.IsSleeping(id));
            const uint zoned = Modes.ZoneGravity | Modes.NoGravity;
            Assert.Equal(zoned, w.Bodies[id].Mode & zoned);
            snap = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
            w.Capture(snap);
            var digests = new ulong[30];
            for (int t = 0; t < digests.Length; t++)
            {
                v.Apply(ref w);
                w.Step();
                digests[t] = w.Digest();
            }
            w.Restore(snap);
            for (int t = 0; t < digests.Length; t++)
            {
                v.Apply(ref w);
                w.Step();
                Assert.Equal(zoned, w.Bodies[id].Mode & zoned);
                Assert.Equal(digests[t], w.Digest());
            }
            w.AddSpan(new ModeSpan { Body = other, StartTick = w.Tick, EndTick = w.Tick + 5, SetMode = Modes.NoQuery });
            v.Apply(ref w);
            w.Step();
            Assert.True(w.IsSleeping(id));
            Assert.Equal(zoned, w.Bodies[id].Mode & zoned);
        }
        finally
        {
            if (snap != null) NativeMemory.AlignedFree(snap);
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void DirectionalZoneReplacesOrAddsToWorldGravity()
    {
        var w = World.Create(64);
        var v = VolumeSet.Create();
        try
        {
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int inside = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0f, 0f)), 2f, Filter.Default);
            int outside = w.AddDynamic(ball, new Pose(Q.Identity, new V3(50f, 0f, 0f)), 2f, Filter.Default);
            var box = new Aabb(new V3(-10f), new V3(10f));
            v.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = box, Gravity = new V3(0f, 5f, 0f), Filter = Filter.Default });
            v.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = box, Gravity = new V3(0f, 3f, 0f), Filter = Filter.Default });
            v.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = box, Gravity = new V3(1f, 0f, 0f), Additive = 1, Filter = Filter.Default });
            v.Apply(ref w);
            Assert.Equal(2f * 5f, w.ForceY[inside], 5);
            Assert.Equal(2f, w.ForceX[inside], 5);
            Assert.Equal(0f, w.ForceY[outside]);
            Assert.Equal(Modes.ZoneGravity | Modes.NoGravity, w.Bodies[inside].Mode);
            Assert.Equal(0u, w.Bodies[outside].Mode);
            w.Step();
            Assert.Equal(5f / 60f, w.Motions[inside].Linear.y, 4);
            Assert.True(w.Motions[outside].Linear.y < 0f);
            w.BodyRef(inside).Pose.pos = new V3(0f, 30f, 0f);
            v.Apply(ref w);
            Assert.Equal(0u, w.Bodies[inside].Mode);
            Assert.Equal(0f, w.ForceY[inside]);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    static World Floor(int fillers)
    {
        var w = World.Create(fillers + 64);
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(500f, 0.5f, 500f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        return w;
    }

    [Fact]
    public void ExplosionPushesAwayWithFalloffAndWakesSleepers()
    {
        foreach (int fillers in new[] { 0, 200 })
        {
            var w = Floor(fillers);
            var v = VolumeSet.Create();
            var pushes = new Buf<Push>(fillers + 16);
            try
            {
                int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
                int near = w.AddDynamic(box, new Pose(Q.Identity, new V3(2f, 0.5f, 0f)), 1f, Filter.Default);
                int mid = w.AddDynamic(box, new Pose(Q.Identity, new V3(-4f, 0.5f, 0f)), 1f, Filter.Default);
                int far = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f, 9f)), 1f, Filter.Default);
                for (int i = 0; i < fillers; i++) w.AddDynamic(box, new Pose(Q.Identity, new V3(100f + (i % 20) * 2f, 0.5f, (i / 20) * 2f)), 1f, Filter.Default);
                for (int i = 0; i < 300 && !w.IsSleeping(near); i++) w.Step();
                Assert.True(w.IsSleeping(near) && w.IsSleeping(mid) && w.IsSleeping(far));
                var e = new Explosion { Center = new V3(0f, 0.5f, 0f), Radius = 7f, Impulse = 10f, Up = V3.Up, UpwardBias = 0.2f, Falloff = Falloff.Linear, Filter = Filter.Default };
                pushes.Resize(w.Bodies.Length);
                int count = VolumeKernels.Explode(w, e, 0, w.Bodies.Length, pushes.Ptr);
                v.Explode(ref w, e);
                Assert.Equal(2, count);
                Assert.Equal(count, w.Pushes.Length);
                for (int i = 0; i < count; i++)
                {
                    Assert.Equal(pushes.Ptr[i].Body, w.Pushes.Ptr[i].Body);
                    Assert.Equal(pushes.Ptr[i].Impulse, w.Pushes.Ptr[i].Impulse);
                }
                w.Step();
                Assert.False(w.IsSleeping(near));
                Assert.False(w.IsSleeping(mid));
                Assert.True(w.IsSleeping(far));
                var vn = w.Motions[near].Linear;
                var vm = w.Motions[mid].Linear;
                Assert.True(vn.x > 0f && vn.y > 0f);
                Assert.True(vm.x < 0f && vm.y > 0f);
                Assert.True(M.Length(vn) > M.Length(vm) * 1.4f);
                Assert.Equal(default, w.Motions[far].Linear);
            }
            finally
            {
                pushes.Dispose();
                v.Dispose();
                w.Dispose();
            }
        }
    }

    [Fact]
    public void ExplosionOcclusionSkipsBodiesBehindWalls()
    {
        var w = Floor(0);
        var v = VolumeSet.Create();
        try
        {
            w.Gravity = V3.Zero;
            int wall = w.Shapes.AddBox(V3.Zero, new V3(0.1f, 3f, 3f), Q.Identity);
            w.AddStatic(wall, new Pose(Q.Identity, new V3(2f, 2f, 0f)), Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int hidden = w.AddDynamic(box, new Pose(Q.Identity, new V3(4f, 2f, 0f)), 1f, Filter.Default);
            int open = w.AddDynamic(box, new Pose(Q.Identity, new V3(-4f, 2f, 0f)), 1f, Filter.Default);
            w.UpdateBroadphase();
            v.Explode(ref w, new Explosion { Center = new V3(0f, 2f, 0f), Radius = 8f, Impulse = 5f, Falloff = Falloff.InverseSquare, InnerRadius = 1f, Occlusion = 1, Filter = Filter.Default });
            Assert.Equal(1, w.Pushes.Length);
            Assert.Equal(open, w.Pushes.Ptr[0].Body);
            Assert.NotEqual(hidden, w.Pushes.Ptr[0].Body);
            Assert.Equal(-5f / 12.25f, w.Pushes.Ptr[0].Impulse.x, 5);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    static World Mixed(int count, ref VolumeSet v)
    {
        var w = Floor(count);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.6f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.45f);
        int cap = w.Shapes.AddCapsule(new V3(-0.4f, 0f, 0f), new V3(0.4f, 0f, 0f), 0.3f);
        int cyl = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.4f, 0.5f);
        ulong s = 0x9E3779B97F4A7C15ul;
        for (int i = 0; i < count; i++)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            float a = (s >> 40) * (1f / 16777216f);
            int shape = (i & 3) == 0 ? box : (i & 3) == 1 ? ball : (i & 3) == 2 ? cap : cyl;
            var pos = new V3((i % 20) * 2.5f - 25f, 1f + (i / 400) * 2f + a, ((i / 20) % 20) * 2.5f - 25f);
            int id = w.AddDynamic(shape, new Pose(M.Normalize(M.EulerXyz(new V3(a, a * 2f, -a))), pos), 1f + a, Filter.Default);
            w.MotionRef(id).Linear = new V3(a - 0.5f, 0f, 0.5f - a);
            w.MotionRef(id).Angular = new V3(a, -a, a * 0.5f);
        }
        v.Water.Add(new WaterVolume { Region = new Aabb(new V3(-26f, -5f, -26f), new V3(0f, 1.5f, 0f)), Up = V3.Up, Surface = 1.2f, Density = 900f, LinearDrag = 0.5f, AngularDrag = 0.5f, Current = new V3(0.3f, 0f, 0f), Filter = Filter.Default });
        v.Wind.Add(new WindVolume { Region = new Aabb(new V3(-5f, -5f, -26f), new V3(26f, 5f, 0f)), Velocity = new V3(0f, 0f, 6f), Drag = 0.3f, Filter = Filter.Default });
        v.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = new Aabb(new V3(-26f, -5f, 5f), new V3(0f, 5f, 26f)), Gravity = new V3(0f, -3f, 0f), Filter = Filter.Default });
        v.Gravity.Add(new GravityZone { Kind = GravityKind.Point, Center = new V3(12f, 0f, 12f), Radius = 9f, Strength = 4f, InnerRadius = 2f, Falloff = Falloff.Linear, Additive = 1, Filter = Filter.Default });
        return w;
    }

    static void ClearForces(ref World w)
    {
        int n = w.Bodies.Length;
        new Span<float>(w.ForceX.Ptr, n).Clear();
        new Span<float>(w.ForceY.Ptr, n).Clear();
        new Span<float>(w.ForceZ.Ptr, n).Clear();
        new Span<float>(w.TorqueX.Ptr, n).Clear();
        new Span<float>(w.TorqueY.Ptr, n).Clear();
        new Span<float>(w.TorqueZ.Ptr, n).Clear();
    }

    static ulong ForceHash(in World w)
    {
        long bytes = (long)w.Bodies.Length * sizeof(float);
        ulong h = PyHash.Of((byte*)w.ForceX.Ptr, bytes);
        h = h * 31 + PyHash.Of((byte*)w.ForceY.Ptr, bytes);
        h = h * 31 + PyHash.Of((byte*)w.ForceZ.Ptr, bytes);
        h = h * 31 + PyHash.Of((byte*)w.TorqueX.Ptr, bytes);
        h = h * 31 + PyHash.Of((byte*)w.TorqueY.Ptr, bytes);
        return h * 31 + PyHash.Of((byte*)w.TorqueZ.Ptr, bytes);
    }

    [Fact]
    public void RangeSplitsTreeAndScanGiveIdenticalBits()
    {
        var v = VolumeSet.Create();
        var w = Mixed(800, ref v);
        try
        {
            w.Step();
            ClearForces(ref w);
            int n = w.Bodies.Length;
            var job = v.Job(w);
            VolumeKernels.ApplyRange(job, 0, n);
            ulong one = ForceHash(w);
            int touched = 0;
            for (int i = 0; i < n; i++) if (w.ForceX[i] != 0f || w.ForceY[i] != 0f || w.ForceZ[i] != 0f) touched++;
            Assert.InRange(touched, n / 4, n - 1);
            ClearForces(ref w);
            int q = n / 4;
            VolumeKernels.ApplyRange(job, 3 * q, n);
            VolumeKernels.ApplyRange(job, q, 2 * q);
            VolumeKernels.ApplyRange(job, 2 * q, 3 * q);
            VolumeKernels.ApplyRange(job, 0, q);
            Assert.Equal(one, ForceHash(w));
            ClearForces(ref w);
            Assert.True(w.DynamicTreeCurrent);
            v.Apply(ref w);
            Assert.Equal(one, ForceHash(w));
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void SleepingBodiesAreSkipped()
    {
        var w = Floor(0);
        var v = VolumeSet.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int id = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f, 0f)), 1f, Filter.Default);
            for (int i = 0; i < 300 && !w.IsSleeping(id); i++) w.Step();
            Assert.True(w.IsSleeping(id));
            v.Water.Add(new WaterVolume { Region = Everywhere, Up = V3.Up, Surface = 2f, Density = 1000f, LinearDrag = 1f, AngularDrag = 1f, Filter = Filter.Default });
            v.Apply(ref w);
            Assert.Equal(0f, w.ForceY[id]);
            w.Step();
            Assert.True(w.IsSleeping(id));
            w.Wake(id);
            v.Apply(ref w);
            Assert.True(w.ForceY[id] > 0f);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void EmptySetLeavesTheWorldUntouched()
    {
        var w = Floor(0);
        var v = VolumeSet.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 3f, 0f)), 1f, Filter.Default);
            ulong before = w.Digest();
            v.Apply(ref w);
            Assert.Equal(before, w.Digest());
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void CaptureRestoreWithVolumesResimulatesBitForBit()
    {
        var v = VolumeSet.Create();
        var w = Mixed(300, ref v);
        byte* snap = null;
        try
        {
            for (int i = 0; i < 20; i++)
            {
                if (i == 5) v.Explode(ref w, new Explosion { Center = new V3(-10f, 1f, -10f), Radius = 8f, Impulse = 6f, Up = V3.Up, UpwardBias = 0.5f, Falloff = Falloff.Linear, Filter = Filter.Default });
                Run(ref w, ref v, 1);
            }
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            long tick = w.Tick;
            for (int i = 0; i < 40; i++)
            {
                if (i == 10) v.Explode(ref w, new Explosion { Center = new V3(10f, 1f, 10f), Radius = 10f, Impulse = 4f, Falloff = Falloff.InverseSquare, InnerRadius = 1f, Filter = Filter.Default });
                Run(ref w, ref v, 1);
            }
            ulong first = w.Digest();
            w.Restore(snap);
            Assert.Equal(tick, w.Tick);
            for (int i = 0; i < 40; i++)
            {
                if (i == 10) v.Explode(ref w, new Explosion { Center = new V3(10f, 1f, 10f), Radius = 10f, Impulse = 4f, Falloff = Falloff.InverseSquare, InnerRadius = 1f, Filter = Filter.Default });
                Run(ref w, ref v, 1);
            }
            Assert.Equal(first, w.Digest());
        }
        finally
        {
            if (snap != null) NativeMemory.Free(snap);
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void WarmVolumesAllocateNothing()
    {
        var v = VolumeSet.Create();
        var w = Mixed(300, ref v);
        var dst = new Buf<Push>(512);
        try
        {
            var e = new Explosion { Center = new V3(0f, 1f, 0f), Radius = 10f, Impulse = 1f, Falloff = Falloff.Linear, Occlusion = 1, Filter = Filter.Default };
            for (int i = 0; i < 3; i++)
            {
                v.Apply(ref w);
                v.Explode(ref w, e);
                w.Step();
            }
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 10; i++)
            {
                v.Apply(ref w);
                v.Explode(ref w, e);
                VolumeKernels.ApplyRange(v.Job(w), 0, w.Bodies.Length);
                Assert.True(VolumeKernels.Explode(w, e, 0, w.Bodies.Length, dst.Ptr) > 0);
                w.Pushes.Clear();
                ClearForces(ref w);
            }
            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally
        {
            dst.Dispose();
            v.Dispose();
            w.Dispose();
        }
    }
}
