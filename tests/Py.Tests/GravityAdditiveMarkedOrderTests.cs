using Py;
using Xunit;

namespace Py.Tests;

public unsafe class GravityAdditiveMarkedOrderTests
{
    const int Inside = 70;
    const int Outside = 12;
    const int Target = 64;
    const uint Other = Modes.NoQuery | Modes.User0;

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void AdditiveOnlyMarkedBatchesUseCurrentSpanAndKeepNeighborForces(bool baseNoGravity, bool checkExpiry)
    {
        var w = World.Create(128);
        var volumes = VolumeSet.Create();
        try
        {
            w.Gravity = new V3(0f, -6f, 0f);
            w.Solver.SleepVelocity = -1f;
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            for (int i = 0; i < Inside; i++)
            {
                var position = new V3((i % 10) * 2.5f - 11.25f, 0f, (i / 10) * 2.5f - 7.5f);
                Assert.Equal(i, w.AddDynamic(shape, new Pose(Q.Identity, position), 2f, Filter.Default));
            }
            for (int i = 0; i < Outside; i++)
                Assert.Equal(Inside + i, w.AddDynamic(shape, new Pose(Q.Identity, new V3(100f + i * 3f, 0f, 0f)), 2f, Filter.Default));

            w.BodyRef(0).BaseMode = Modes.NoGravity;
            w.BodyRef(Target).BaseMode = Other | (baseNoGravity ? Modes.NoGravity : 0u);
            w.MarkSpansDirty();
            w.ApplySpans(w.Tick);
            w.UpdateBroadphase();

            var region = new Aabb(new V3(-20f), new V3(20f));
            volumes.Gravity.Add(new GravityZone
            {
                Kind = GravityKind.Directional,
                Region = region,
                Gravity = new V3(3f, 0f, 0f),
                Additive = 1,
                Filter = Filter.Default
            });

            long begin = w.Tick + 1;
            long end = begin + 2;
            w.AddSpan(new ModeSpan
            {
                Body = Target,
                StartTick = begin,
                EndTick = end,
                SetMode = baseNoGravity ? 0u : Modes.NoGravity,
                ClearMode = baseNoGravity ? Modes.NoGravity : 0u
            });

            Check(baseNoGravity);
            Assert.Equal(begin, w.Tick);
            if (checkExpiry)
            {
                Check(!baseNoGravity, false);
                Check(!baseNoGravity);
                Assert.Equal(end, w.Tick);
                Check(baseNoGravity);
            }
            else Check(!baseNoGravity);

            Assert.Equal(Other | (baseNoGravity ? Modes.NoGravity : 0u), w.Bodies[Target].BaseMode);

            void Check(bool noGravity, bool verifyTarget = true)
            {
                Assert.True(w.DynamicTreeCurrent);
                Assert.Equal(Inside + Outside, w.Bodies.Length);
                Assert.True(w.DynamicTree.RootBounds.max.x > region.max.x);
                ulong* marks = stackalloc ulong[2];
                marks[0] = marks[1] = 0;
                w.MarkDynamic(region, marks);
                Assert.Equal(ulong.MaxValue, marks[0]);
                Assert.Equal(63ul, marks[1] & 63ul);
                for (int i = 0; i < w.Bodies.Length; i++)
                    w.MotionRef(i).Linear = V3.Zero;

                volumes.Apply(ref w);
                for (int i = 0; i < w.Bodies.Length; i++)
                {
                    if (i == Target && !verifyTarget) continue;
                    bool disabled = i == 0 || i == Target && noGravity;
                    float expected = i < Inside && !disabled ? 6f : 0f;
                    Assert.Equal(expected, w.ForceX[i], 5);
                    Assert.Equal(0f, w.ForceY[i]);
                    Assert.Equal(0f, w.ForceZ[i]);
                    Assert.Equal((i == Target ? Other : 0u) | (disabled ? Modes.NoGravity : 0u), w.Bodies[i].Mode);
                }

                w.Step();
                for (int i = 0; i < w.Bodies.Length; i++)
                {
                    bool disabled = i == 0 || i == Target && noGravity;
                    Assert.Equal((i == Target ? Other : 0u) | (disabled ? Modes.NoGravity : 0u), w.Bodies[i].Mode);
                    if (i == Target && !verifyTarget) continue;
                    var velocity = w.Motions[i].Linear;
                    if (disabled) Assert.Equal(V3.Zero, velocity);
                    else
                    {
                        if (i < Inside) Assert.True(velocity.x > 0f);
                        else Assert.Equal(0f, velocity.x);
                        Assert.True(velocity.y < 0f);
                        Assert.Equal(0f, velocity.z);
                    }
                }
            }
        }
        finally
        {
            volumes.Dispose();
            w.Dispose();
        }
    }
}
