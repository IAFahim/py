using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class SolverTests
{
    static World Scene(out int ground, float extent = 50f)
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(extent, 0.5f, extent), Q.Identity);
        ground = w.AddStatic(g, Pose.Identity, Filter.Default);
        return w;
    }

    static float Angle(Q a, Q b) => 2f * M.Acos(MathF.Min(1f, MathF.Abs(M.Dot(a, b))));

    static void Undamped(ref World w, int body)
    {
        w.MotionRef(body).LinearDamping = 0f;
        w.MotionRef(body).AngularDamping = 0f;
    }

    [Fact]
    public void BoxRestsWithoutDrift()
    {
        var w = Scene(out _);
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f, 0f)), 1f, Filter.Default);
            for (int i = 0; i < 30; i++) w.Step();
            var start = w.Bodies[b].Pose;
            for (int i = 0; i < 600; i++) w.Step();
            var end = w.Bodies[b].Pose;
            Assert.InRange(M.Length(end.pos - start.pos), 0f, 1e-3f);
            Assert.InRange(Angle(start.rot, end.rot), 0f, 1e-3f);
            Assert.InRange(end.pos.y, 0.49f, 0.501f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void StackOfTenStands()
    {
        var w = Scene(out _);
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            var ids = new int[10];
            for (int i = 0; i < 10; i++) ids[i] = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f + i, 0f)), 1f, Filter.Default);
            for (int i = 0; i < 600; i++) w.Step();
            for (int i = 0; i < 10; i++)
            {
                var p = w.Bodies[ids[i]].Pose;
                Assert.InRange(MathF.Sqrt(p.pos.x * p.pos.x + p.pos.z * p.pos.z), 0f, 0.02f);
                Assert.InRange(p.pos.y, 0.5f + i - 0.03f, 0.5f + i + 0.01f);
                Assert.InRange(Angle(p.rot, Q.Identity), 0f, 0.01f);
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(1, 1)]
    [InlineData(4, 1)]
    [InlineData(4, 4)]
    [InlineData(8, 4)]
    public void RestitutionKeepsImpactsFromEverySubstep(int iterations, int workers)
    {
        var w = World.Create(270);
        try
        {
            w.Gravity = V3.Zero;
            w.SolverIterations = iterations;
            w.Materials[0].Friction = 0f;
            w.Materials[0].Restitution = 1f;
            w.AddStatic(w.Shapes.AddBox(new V3(0f, 0f, 0.5f), new V3(131f, 5f, 0.5f), Q.Identity), Pose.Identity, Filter.Default);
            int shape = w.Shapes.AddSphere(V3.Zero, 0.25f);
            for (int i = 0; i < 257; i++)
            {
                var pos = new V3(i - 128, 0f, -0.25f - (1 + i % 9) * 0.01f);
                int id = w.AddDynamic(shape, new Pose(Q.Identity, pos), 1f, Filter.Default);
                Undamped(ref w, id);
                w.MotionRef(id).Linear = new V3(0f, 0f, 6f);
            }
            w.Step(workers);
            for (int i = 1; i <= 257; i++) Assert.InRange(w.MotionRef(i).Linear.z, -6.001f, -5.999f);
            w.Step(workers);
            for (int i = 1; i <= 257; i++) Assert.InRange(w.MotionRef(i).Linear.z, -6.001f, -5.999f);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void SphereBouncesToRestitutionHeight()
    {
        var w = Scene(out _);
        try
        {
            var bouncy = Material.Default;
            bouncy.Restitution = 0.5f;
            ushort mat = w.AddMaterial(bouncy);
            w.Materials.Ptr[0] = bouncy;
            int ball = w.Shapes.AddSphere(V3.Zero, 0.25f);
            float drop = 2f;
            int b = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0.25f + drop, 0f)), 1f, Filter.Default, mat);
            Undamped(ref w, b);
            bool bounced = false;
            float peak = 0f;
            for (int i = 0; i < 240; i++)
            {
                float vy = w.Motions[b].Linear.y;
                w.Step();
                if (!bounced && vy < 0f && w.Motions[b].Linear.y > 0f) bounced = true;
                if (bounced) peak = MathF.Max(peak, w.Bodies[b].Pose.pos.y - 0.25f);
                if (bounced && w.Motions[b].Linear.y < 0f) break;
            }
            Assert.True(bounced);
            Assert.InRange(peak, drop * 0.25f * 0.95f, drop * 0.25f * 1.05f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static float SlideAcceleration(float friction, out float travelled)
    {
        var w = World.Create();
        try
        {
            var mat = Material.Default;
            mat.Friction = friction;
            w.Materials.Ptr[0] = mat;
            float angle = 30f * M.DegToRad;
            var tilt = M.AxisAngle(V3.Forward, angle);
            int slope = w.Shapes.AddBox(V3.Zero, new V3(40f, 0.5f, 5f), Q.Identity);
            w.AddStatic(slope, new Pose(tilt, V3.Zero), Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            var up = tilt * V3.Up;
            var down = tilt * V3.Left;
            int b = w.AddDynamic(box, new Pose(tilt, up * 1f), 1f, Filter.Default);
            Undamped(ref w, b);
            for (int i = 0; i < 30; i++) w.Step();
            float v0 = M.Dot(w.Motions[b].Linear, down);
            var p0 = w.Bodies[b].Pose.pos;
            for (int i = 0; i < 60; i++) w.Step();
            float v1 = M.Dot(w.Motions[b].Linear, down);
            travelled = M.Dot(w.Bodies[b].Pose.pos - p0, down);
            return (v1 - v0) / (60f * w.FixedDelta);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void FrictionHoldsOnSlope()
    {
        SlideAcceleration(0.7f, out float travelled);
        Assert.InRange(travelled, -1e-3f, 1e-3f);
    }

    [Fact]
    public void LowFrictionSlidesWithExpectedAcceleration()
    {
        float a = SlideAcceleration(0.2f, out _);
        float angle = 30f * M.DegToRad;
        float expected = 9.81f * (M.Sin(angle) - 0.2f * M.Cos(angle));
        Assert.InRange(a, expected * 0.95f, expected * 1.05f);
    }

    [Fact]
    public void HeadOnCollisionConservesMomentum()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int a = w.AddDynamic(box, new Pose(Q.Identity, new V3(-2f, 0f, 0f)), 2f, Filter.Default);
            int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(2f, 0f, 0f)), 1f, Filter.Default);
            Undamped(ref w, a);
            Undamped(ref w, b);
            w.MotionRef(a).Linear = new V3(3f, 0f, 0f);
            w.MotionRef(b).Linear = new V3(-4f, 0f, 0f);
            var before = w.Motions[a].Linear * 2f + w.Motions[b].Linear;
            var spinBefore = AngularMomentum(ref w, a) + AngularMomentum(ref w, b);
            bool touched = false;
            for (int i = 0; i < 120; i++)
            {
                w.Step();
                if (w.ContactPointCount > 0) touched = true;
            }
            var after = w.Motions[a].Linear * 2f + w.Motions[b].Linear;
            Assert.True(touched);
            Assert.InRange(M.Length(after - before), 0f, 1e-4f);
            Assert.True(w.Motions[b].Linear.x >= w.Motions[a].Linear.x - 1e-4f);
            var spinAfter = AngularMomentum(ref w, a) + AngularMomentum(ref w, b);
            Assert.InRange(M.Length(spinAfter - spinBefore), 0f, 1e-3f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static V3 AngularMomentum(ref World w, int body)
    {
        var b = w.Bodies[body];
        var m = w.Motions[body];
        var frame = b.Pose.rot * m.CenterOfMass.rot;
        var local = new V3(m.Angular.x / m.InvInertia.x, m.Angular.y / m.InvInertia.y, m.Angular.z / m.InvInertia.z);
        var com = b.Pose.Apply(m.CenterOfMass.pos);
        return frame * local + M.Cross(com, m.Linear * (1f / m.InvMass));
    }

    [Fact]
    public void KinematicPlatformPushesBox()
    {
        var w = Scene(out _);
        try
        {
            int pusher = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.5f, 1f), Q.Identity);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int k = w.AddKinematic(pusher, new Pose(Q.Identity, new V3(-3f, 0.5f, 0f)), Filter.Default);
            int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f, 0f)), 1f, Filter.Default);
            w.MotionRef(k).Linear = new V3(2f, 0f, 0f);
            for (int i = 0; i < 120; i++) w.Step();
            Assert.InRange(w.Bodies[k].Pose.pos.x, 0.99f, 1.01f);
            Assert.True(w.Bodies[b].Pose.pos.x > 1.9f);
            Assert.True(w.Bodies[b].Pose.pos.x - w.Bodies[k].Pose.pos.x >= 0.99f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void RopePendulumKeepsSmallAnglePeriod()
    {
        var w = World.Create();
        try
        {
            float length = 2f;
            var anchor = new V3(0f, 5f, 0f);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.05f);
            float theta = 5f * M.DegToRad;
            var start = anchor + new V3(M.Sin(theta) * length, -M.Cos(theta) * length, 0f);
            int b = w.AddDynamic(ball, new Pose(Q.Identity, start), 1f, Filter.Default);
            Undamped(ref w, b);
            w.AddJoint(Joint.Rope(b, V3.Zero, Joint.World, anchor, length));
            float prev = start.x;
            float first = -1f, last = -1f;
            int crossings = 0;
            for (int i = 0; i < 1200; i++)
            {
                w.Step();
                float x = w.Bodies[b].Pose.pos.x;
                if (prev > 0f && x <= 0f)
                {
                    float t = (i + prev / (prev - x)) * w.FixedDelta;
                    if (first < 0f) first = t;
                    else
                    {
                        last = t;
                        crossings++;
                    }
                }
                prev = x;
                Assert.InRange(M.Distance(w.Bodies[b].Pose.pos, anchor), 0f, length + 1e-3f);
            }
            float period = (last - first) / crossings;
            float expected = M.TwoPi * MathF.Sqrt(length / 9.81f);
            Assert.True(crossings >= 5);
            Assert.InRange(period, expected * 0.98f, expected * 1.02f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(0.5f)]
    public void SwingFromStaticAnchorKeepsRopeLength(float hand)
    {
        var w = Scene(out _);
        try
        {
            int post = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int anchorBody = w.AddStatic(post, new Pose(Q.Identity, new V3(0f, 20f, 0f)), Filter.Default);
            int hero = w.Shapes.AddCapsule(new V3(0f, -0.5f, 0f), new V3(0f, 0.5f, 0f), 0.3f);
            float length = 10f;
            int b = w.AddDynamic(hero, new Pose(Q.Identity, new V3(length, 19.8f - hand, 0f)), 70f, Filter.Default);
            w.MotionRef(b).Linear = new V3(0f, 0f, 4f);
            w.AddJoint(Joint.Rope(b, new V3(0f, hand, 0f), anchorBody, new V3(0f, -0.2f, 0f), length));
            float maxLen = 0f;
            for (int i = 0; i < 600; i++)
            {
                w.Step();
                var grip = w.Bodies[b].Pose.Apply(new V3(0f, hand, 0f));
                maxLen = MathF.Max(maxLen, M.Distance(grip, new V3(0f, 19.8f, 0f)));
            }
            Assert.InRange(maxLen, length - 0.01f, length + 2e-3f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void HingeLimitHolds()
    {
        var w = World.Create();
        try
        {
            int plank = w.Shapes.AddBox(V3.Zero, new V3(1f, 0.05f, 0.2f), Q.Identity);
            int b = w.AddDynamic(plank, new Pose(Q.Identity, new V3(1f, 5f, 0f)), 2f, Filter.Default);
            var frame = new Pose(M.AxisAngle(V3.Up, -M.HalfPi), new V3(-1f, 0f, 0f));
            var world = new Pose(M.AxisAngle(V3.Up, -M.HalfPi), new V3(0f, 5f, 0f));
            w.AddJoint(Joint.Hinge(b, frame, Joint.World, world, -0.5f, 0.5f));
            float lo = 0f, hi = 0f;
            for (int i = 0; i < 300; i++)
            {
                w.Step();
                var p = w.Bodies[b].Pose;
                var dir = p.Rotate(V3.Right);
                float angle = M.Atan2(dir.y, dir.x);
                lo = MathF.Min(lo, angle);
                hi = MathF.Max(hi, angle);
                var pivot = p.Apply(new V3(-1f, 0f, 0f));
                Assert.InRange(M.Distance(pivot, new V3(0f, 5f, 0f)), 0f, 0.01f);
                Assert.InRange(MathF.Abs(dir.z), 0f, 0.01f);
            }
            Assert.InRange(MathF.Abs(lo), 0.45f, 0.53f);
            Assert.InRange(hi, -0.01f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void TriggerRaisesEnterStayLeaveWithoutImpulse()
    {
        var w = Scene(out int ground);
        try
        {
            w.Gravity = V3.Zero;
            var trig = Material.Default;
            trig.Response = CollisionResponse.RaiseTriggerEvents;
            ushort tm = w.AddMaterial(trig);
            int zone = w.Shapes.AddBox(V3.Zero, new V3(1f), Q.Identity);
            int z = w.AddStatic(zone, new Pose(Q.Identity, new V3(0f, 5f, 0f)), Filter.Default, tm);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.25f);
            int b = w.AddDynamic(ball, new Pose(Q.Identity, new V3(-3f, 5f, 0f)), 1f, Filter.Default);
            w.BodyRef(b).Flags |= BodyFlags.ReportTriggers;
            Undamped(ref w, b);
            w.MotionRef(b).Linear = new V3(3f, 0f, 0f);
            int enter = 0, stay = 0, leave = 0, enterTick = -1, leaveTick = -1;
            for (int i = 0; i < 120; i++)
            {
                w.Step();
                for (int e = 0; e < w.Events.Length; e++)
                {
                    var ev = w.Events[e];
                    Assert.Equal(z, ev.BodyA);
                    Assert.Equal(b, ev.BodyB);
                    Assert.Equal(1, ev.IsTrigger);
                    Assert.Equal(0f, ev.Impulse);
                    if (ev.Kind == ContactKind.Enter)
                    {
                        enter++;
                        enterTick = i;
                    }
                    else if (ev.Kind == ContactKind.Stay) stay++;
                    else
                    {
                        leave++;
                        leaveTick = i;
                    }
                }
                Assert.Equal(3f, w.Motions[b].Linear.x);
            }
            Assert.Equal(1, enter);
            Assert.Equal(1, leave);
            Assert.True(leaveTick > enterTick);
            Assert.Equal(leaveTick - enterTick - 1, stay);
            Assert.InRange(stay, 40, 60);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void ContactEventsReportImpulse()
    {
        var w = Scene(out int ground);
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)), 1f, Filter.Default);
            w.BodyRef(b).Flags |= BodyFlags.ReportContacts;
            int other = w.AddDynamic(box, new Pose(Q.Identity, new V3(5f, 0.5f, 0f)), 1f, Filter.Default);
            int enter = -1, stays = 0;
            float lastImpulse = 0f;
            for (int i = 0; i < 120; i++)
            {
                w.Step();
                for (int e = 0; e < w.Events.Length; e++)
                {
                    var ev = w.Events[e];
                    Assert.Equal(ground, ev.BodyA);
                    Assert.Equal(b, ev.BodyB);
                    Assert.Equal(0, ev.IsTrigger);
                    if (ev.Kind == ContactKind.Enter) enter = i;
                    if (ev.Kind == ContactKind.Stay)
                    {
                        stays++;
                        lastImpulse = ev.Impulse;
                    }
                    Assert.NotEqual(ContactKind.Leave, ev.Kind);
                }
            }
            Assert.InRange(enter, 20, 40);
            Assert.True(stays > 60);
            Assert.InRange(lastImpulse, 9.81f / 60f * 0.9f, 9.81f / 60f * 1.1f);
            w.Remove(b);
            w.Step();
            Assert.Equal(1, w.Events.Length);
            Assert.Equal(ContactKind.Leave, w.Events[0].Kind);
            Assert.True(other > b);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void FiltersAndNoCollideAreRespected()
    {
        var w = Scene(out int ground);
        try
        {
            w.BodyRef(ground).Filter = new Filter(1u, 1u);
            w.BodyRef(ground).BaseFilter = new Filter(1u, 1u);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.25f);
            int normal = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 1f, 0f)), 1f, Filter.Default);
            int filtered = w.AddDynamic(ball, new Pose(Q.Identity, new V3(2f, 1f, 0f)), 1f, new Filter(2u, 2u));
            int ghost = w.AddDynamic(ball, new Pose(Q.Identity, new V3(4f, 1f, 0f)), 1f, Filter.Default);
            w.BodyRef(ghost).BaseMode = Modes.NoCollide;
            int floating = w.AddDynamic(ball, new Pose(Q.Identity, new V3(6f, 1f, 0f)), 1f, Filter.Default);
            w.BodyRef(floating).BaseMode = Modes.NoGravity;
            int a = w.AddDynamic(ball, new Pose(Q.Identity, new V3(8f, 0.25f, 0f)), 1f, new Filter(1u, 1u, -3));
            int c = w.AddDynamic(ball, new Pose(Q.Identity, new V3(8f, 0.6f, 0f)), 1f, new Filter(1u, 1u, -3));
            for (int i = 0; i < 60; i++) w.Step();
            Assert.InRange(w.Bodies[normal].Pose.pos.y, 0.24f, 0.26f);
            Assert.True(w.Bodies[filtered].Pose.pos.y < -2f);
            Assert.True(w.Bodies[ghost].Pose.pos.y < -2f);
            Assert.InRange(w.Bodies[floating].Pose.pos.y, 0.999f, 1.001f);
            Assert.InRange(w.Bodies[a].Pose.pos.y, 0.24f, 0.26f);
            Assert.InRange(M.Distance(w.Bodies[a].Pose.pos, w.Bodies[c].Pose.pos), 0f, 0.05f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Pile(int count, ulong seed)
    {
        var w = Scene(out _, 100f);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.35f);
        int cap = w.Shapes.AddCapsule(new V3(0f, -0.3f, 0f), new V3(0f, 0.3f, 0f), 0.25f);
        int cyl = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.35f, 0.3f, 12);
        Span<V3> hullPts = stackalloc V3[] { new V3(-0.4f, -0.3f, -0.3f), new V3(0.4f, -0.3f, -0.3f), new V3(0f, -0.3f, 0.4f), new V3(0f, 0.4f, 0f), new V3(0.1f, 0.2f, 0.2f) };
        int hull = w.Shapes.AddConvexHull(hullPts);
        Span<int> shapes = stackalloc int[] { box, ball, cap, cyl, hull };
        ulong s = seed;
        for (int i = 0; i < count; i++)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            float fx = (s >> 40) * (1f / 16777216f);
            float fz = ((s >> 16) & 0xffffff) * (1f / 16777216f);
            var pos = new V3((fx - 0.5f) * 4f, 0.5f + i * 0.35f, (fz - 0.5f) * 4f);
            var rot = M.Normalize(M.EulerXyz(new V3(fx * 6f, fz * 6f, (fx + fz) * 3f)));
            w.AddDynamic(shapes[(int)(s % 5)], new Pose(rot, pos), 1f + fx, Filter.Default);
        }
        return w;
    }

    [Fact]
    public void RandomPileIsBitDeterministic()
    {
        var a = Pile(200, 0x9e3779b97f4a7c15ul);
        var b = Pile(200, 0x9e3779b97f4a7c15ul);
        try
        {
            for (int i = 0; i < 600; i++)
            {
                a.Step();
                b.Step();
            }
            for (int i = 0; i < a.Bodies.Length; i++)
            {
                var pa = a.Bodies[i].Pose;
                var pb = b.Bodies[i].Pose;
                Assert.Equal(Bits(pa.pos.x), Bits(pb.pos.x));
                Assert.Equal(Bits(pa.pos.y), Bits(pb.pos.y));
                Assert.Equal(Bits(pa.pos.z), Bits(pb.pos.z));
                Assert.Equal(Bits(pa.rot.x), Bits(pb.rot.x));
                Assert.Equal(Bits(pa.rot.y), Bits(pb.rot.y));
                Assert.Equal(Bits(pa.rot.z), Bits(pb.rot.z));
                Assert.Equal(Bits(pa.rot.w), Bits(pb.rot.w));
                Assert.Equal(Bits(a.Motions[i].Linear.y), Bits(b.Motions[i].Linear.y));
                Assert.True(float.IsFinite(pa.pos.y));
                if (i > 0) Assert.True(pa.pos.y > -1f);
            }
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    static int Bits(float f) => BitConverter.SingleToInt32Bits(f);

    [Fact]
    public void WarmStepDoesNotAllocate()
    {
        var w = Pile(100, 12345ul);
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.3f), Q.Identity);
            int j0 = w.AddDynamic(box, new Pose(Q.Identity, new V3(10f, 5f, 0f)), 1f, Filter.Default);
            w.AddJoint(Joint.Rope(j0, V3.Zero, Joint.World, new V3(10f, 8f, 0f), 3f));
            w.BodyRef(j0).Flags |= BodyFlags.ReportContacts;
            for (int i = 0; i < 120; i++) w.Step();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 60; i++) w.Step();
            long after = GC.GetAllocatedBytesForCurrentThread();
            Assert.Equal(0L, after - before);
        }
        finally
        {
            w.Dispose();
        }
    }
}
