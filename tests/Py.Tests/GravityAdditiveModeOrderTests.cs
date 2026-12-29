using Py;
using Xunit;

namespace Py.Tests;

public class GravityAdditiveModeOrderTests
{
    const uint OtherModes = Modes.NoQuery | Modes.User0;

    static World Scene(bool noGravity, out int body, out VolumeSet volumes)
    {
        var world = World.Create(64);
        world.Gravity = new V3(0f, -6f, 0f);
        world.Solver.SleepVelocity = -1f;
        int shape = world.Shapes.AddSphere(V3.Zero, 0.5f);
        body = world.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);

        // Establish the authored starting state before there are any volume steps.
        // The tested edits and span boundaries below use only Apply-before-Step.
        world.BodyRef(body).BaseMode = Authored(noGravity);
        world.MarkSpansDirty();
        world.ApplySpans(world.Tick);

        volumes = VolumeSet.Create();
        volumes.Gravity.Add(new GravityZone
        {
            Kind = GravityKind.Directional,
            Region = new Aabb(new V3(-20f), new V3(20f)),
            Gravity = new V3(3f, 0f, 0f),
            Additive = 1,
            Filter = Filter.Default
        });
        return world;
    }

    static uint Authored(bool noGravity) => OtherModes | (noGravity ? Modes.NoGravity : 0u);

    static (V3 Force, uint Before, uint After, V3 Velocity) Tick(ref World world, ref VolumeSet volumes, int body)
    {
        world.MotionRef(body).Linear = V3.Zero;
        volumes.Apply(ref world);
        var force = new V3(world.ForceX[body], world.ForceY[body], world.ForceZ[body]);
        uint before = world.Bodies[body].Mode;
        world.Step();
        return (force, before, world.Bodies[body].Mode, world.Motions[body].Linear);
    }

    static void Check((V3 Force, uint Before, uint After, V3 Velocity) sample, bool noGravity)
    {
        Assert.Equal(noGravity ? 0f : 6f, sample.Force.x, 5);
        Assert.Equal(0f, sample.Force.y);
        Assert.Equal(0f, sample.Force.z);
        Assert.Equal(Authored(noGravity), sample.Before);
        Assert.Equal(Authored(noGravity), sample.After);
        if (noGravity)
        {
            Assert.Equal(V3.Zero, sample.Velocity);
        }
        else
        {
            Assert.True(sample.Velocity.x > 0f);
            Assert.True(sample.Velocity.y < 0f);
            Assert.Equal(0f, sample.Velocity.z);
        }
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void AdditiveGravityUsesCurrentSpanAtItsExactStartAndExpiry(bool baseNoGravity, bool checkExpiry)
    {
        var w = Scene(baseNoGravity, out int body, out var volumes);
        try
        {
            long begin = w.Tick + 1;
            long end = begin + 2;
            w.AddSpan(new ModeSpan
            {
                Body = body,
                StartTick = begin,
                EndTick = end,
                SetMode = baseNoGravity ? 0u : Modes.NoGravity,
                ClearMode = baseNoGravity ? Modes.NoGravity : 0u
            });

            Check(Tick(ref w, ref volumes, body), baseNoGravity); // Before start.
            Assert.Equal(begin, w.Tick);
            if (!checkExpiry)
            {
                Check(Tick(ref w, ref volumes, body), !baseNoGravity);
            }
            else
            {
                // Advance one start tick to isolate expiry from the separate start assertion.
                // Step must already have applied the authored span; no manual mode refresh.
                var firstActive = Tick(ref w, ref volumes, body);
                Assert.Equal(Authored(!baseNoGravity), firstActive.After);
                Check(Tick(ref w, ref volumes, body), !baseNoGravity);
                Assert.Equal(end, w.Tick);
                Check(Tick(ref w, ref volumes, body), baseNoGravity);
            }
            Assert.Equal(Authored(baseNoGravity), w.Bodies[body].BaseMode);
        }
        finally
        {
            volumes.Dispose();
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AdditiveGravityUsesPersistentModeEditMarkedDirtyBeforeTheNextStep(bool baseNoGravity)
    {
        var w = Scene(baseNoGravity, out int body, out var volumes);
        try
        {
            Check(Tick(ref w, ref volumes, body), baseNoGravity);
            w.BodyRef(body).BaseMode = Authored(!baseNoGravity);
            w.MarkSpansDirty();
            Check(Tick(ref w, ref volumes, body), !baseNoGravity);
        }
        finally
        {
            volumes.Dispose();
            w.Dispose();
        }
    }
}
