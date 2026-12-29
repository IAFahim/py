using Py;
using Xunit;

namespace Py.Tests;

public class GravityScopeVolumeTests
{
    [Theory]
    [InlineData(false, false, 0)]
    [InlineData(false, false, 72)]
    [InlineData(true, false, 0)]
    [InlineData(true, false, 72)]
    [InlineData(false, true, 0)]
    [InlineData(false, true, 72)]
    [InlineData(true, true, 0)]
    [InlineData(true, true, 72)]
    public void AuthoredNoGravityIsIndependentOfEnteringAVolumeFirst(bool span, bool additive, int fillers)
    {
        var w = World.Create(fillers + 64);
        var volumes = VolumeSet.Create();
        var scopes = Scopes.Create();
        try
        {
            w.Gravity = V3.Zero;
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int first = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0f, 0f, -3f)), 2f, Filter.Default);
            int second = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0f, 0f, 3f)), 2f, Filter.Default);
            for (int i = 0; i < fillers; i++)
                w.AddDynamic(shape, new Pose(Q.Identity, new V3(100f + i * 3f, 0f, 0f)), 2f, Filter.Default);
            volumes.Gravity.Add(new GravityZone
            {
                Kind = GravityKind.Directional,
                Region = new Aabb(new V3(-20f), new V3(20f)),
                Gravity = new V3(3f, 0f, 0f),
                Filter = Filter.Default,
                Additive = additive ? (byte)1 : (byte)0
            });

            void Disable(int body, ulong key)
            {
                if (span)
                {
                    w.AddSpan(new ModeSpan { Body = body, StartTick = w.Tick, EndTick = 2, SetMode = Modes.NoGravity });
                    w.ApplySpans(w.Tick);
                }
                else
                {
                    scopes.Begin(key, body, ScopeSlots.Mode, ScopeOp.Or, Modes.NoGravity, until: 2);
                    w.ResolveScopes(ref scopes);
                }
            }

            const uint gravityBits = Modes.NoGravity | Modes.ZoneGravity;
            Disable(first, 1);
            volumes.Apply(ref w);
            Assert.Equal(0f, w.ForceX[first]);
            Assert.Equal(6f, w.ForceX[second], 5);
            Assert.Equal(Modes.NoGravity, w.Bodies[first].Mode & gravityBits);
            Assert.Equal(additive ? 0u : gravityBits, w.Bodies[second].Mode & gravityBits);
            w.Step();
            Assert.Equal(V3.Zero, w.Motions[first].Linear);
            Assert.True(w.Motions[second].Linear.x > 0f);
            w.MotionRef(second).Linear = V3.Zero;

            Disable(second, 2);
            // Same authored NoGravity on the same kind of body, now inside
            // the same volume; only their previous zone membership differs.
            volumes.Apply(ref w);
            Assert.Equal(0f, w.ForceX[first]);
            Assert.Equal(0f, w.ForceX[second]);
            Assert.Equal(Modes.NoGravity, w.Bodies[first].Mode & gravityBits);
            Assert.Equal(Modes.NoGravity, w.Bodies[second].Mode & gravityBits);
            w.Step();
            Assert.Equal(V3.Zero, w.Motions[first].Linear);
            Assert.Equal(V3.Zero, w.Motions[second].Linear);

            // Both authored overrides lapse on the same tick. The volume can
            // affect both again; no stale zone mode or lost scope remains.
            if (span) w.ApplySpans(w.Tick);
            else w.ResolveScopes(ref scopes);
            volumes.Apply(ref w);
            Assert.Equal(6f, w.ForceX[first], 5);
            Assert.Equal(6f, w.ForceX[second], 5);
            Assert.Equal(additive ? 0u : gravityBits, w.Bodies[first].Mode & gravityBits);
            Assert.Equal(additive ? 0u : gravityBits, w.Bodies[second].Mode & gravityBits);
            w.Step();
            Assert.Equal(w.Motions[first].Linear, w.Motions[second].Linear);
        }
        finally
        {
            scopes.Dispose();
            volumes.Dispose();
            w.Dispose();
        }
    }
}
