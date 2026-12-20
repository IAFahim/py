using Xunit;

namespace Py.Character.Tests;

public unsafe class BodyRetirementTests
{
    [Fact]
    public void ReusedBodyCannotCarryARiderAcrossTheWorld()
    {
        using var s = new PlatformerScene();
        int deck = s.R.Box(-V3.Up * 0.5f, Q.Identity, new V3(10f, 1f, 4f), Motion3.Kinematic, tracked: true);
        int c = s.Add(V3.Up * 0.01f);
        s.R.Mot(deck).Linear = V3.Right * 3f;
        s.Run(12);
        Assert.Equal(deck, s.S(c).Parent);
        var before = s.S(c).Pose.pos;
        var velocity = s.S(c).Velocity;
        s.R.System.ReleaseBodyReferences(deck);
        s.R.World.Remove(deck);
        int replacement = s.R.Box(V3.Right * 100f, Q.Identity, new V3(10f, 1f, 4f), Motion3.Kinematic);
        Assert.Equal(deck, replacement);
        s.Step();
        Assert.True(M.Distance(before, s.S(c).Pose.pos) < 0.5f, $"x = {s.S(c).Pose.pos.x}");
        Assert.Equal(CharacterConstants.None, s.S(c).Parent);
        Assert.Equal(CharacterConstants.None, s.R.System.PlatformOf(replacement));
        Near.Eq(s.S(c).Velocity.x, velocity.x, 0.01f);
    }

    [Fact]
    public void ReusedBodyStartsANewContactAtTheSamePose()
    {
        using var s = new PlatformerScene();
        int floor = s.Static(-V3.Up * 0.5f, new V3(6f, 1f, 6f));
        int c = s.Add(V3.Up * 0.01f);
        s.R.System.Rest.Enabled = true;
        s.Run(12);
        Assert.Equal(HitState.Stay, s.R.System.StatefulAt(c, 0).State);
        var original = s.R.BodyOf(floor);
        s.R.System.ReleaseBodyReferences(floor);
        s.R.World.Remove(floor);
        int replacement = s.R.World.AddStatic(original.Shape, original.Pose, original.Filter);
        s.R.Sync();
        Assert.Equal(floor, replacement);
        s.Step();
        Assert.Equal(1, s.R.System.StatefulCount(c));
        Assert.Equal(HitState.Enter, s.R.System.StatefulAt(c, 0).State);
    }

    [Fact]
    public void BatchReleasesOnlySelectedParentsContactsAndAnchors()
    {
        using var s = new PlatformerScene();
        var anchors = new Buf<RopeAnchor>(8);
        try
        {
            foreach (int id in new[] { -1, 0, 2, 3, 4, 2, 9 })
            {
                anchors.Add(new RopeAnchor { Body = id });
                if (id >= 0) s.R.System.AddPlatform(id, Pose.Identity);
            }
            int rider = s.Add(V3.Up);
            int survivor = s.Add(V3.Up * 3f);
            ref var b = ref s.S(rider);
            b.Parent = 0;
            b.PreviousParent = 3;
            b.ParentVelocity = V3.Right * 2f;
            b.RelativeVelocity = V3.Forward;
            b.IsGrounded = true;
            b.GroundHit = new BasicHit { Body = 2 };
            s.R.System.RestStates[rider].Frames = 20;
            s.S(survivor).Parent = 9;
            s.S(survivor).PreviousParent = 2;
            foreach (int id in new[] { 0, 3, 2, 9 })
            {
                int j = s.R.System.StatefulCounts[rider]++;
                s.R.System.StatefulAt(rider, j).Hit.Hit.Body = id;
            }
            byte[] retired = [1, 0, 1, 0, 1];
            s.P.ReleaseBodyReferences(ref s.R.System, retired, ref anchors);
            s.P.ReleaseBodyReferences(ref s.R.System, retired, ref anchors);
            Near.Eq(b.RelativeVelocity, V3.Forward + V3.Right * 2f);
            Near.Eq(b.ParentVelocity, default);
            Assert.Equal(-1, b.Parent);
            Assert.Equal(3, b.PreviousParent);
            Assert.False(b.GroundHit.IsValid);
            Assert.False(b.IsGrounded);
            Assert.Equal(0, s.R.System.RestStates[rider].Frames);
            Assert.Equal(9, s.S(survivor).Parent);
            Assert.Equal(-1, s.S(survivor).PreviousParent);
            Assert.Equal(2, s.R.System.StatefulCount(rider));
            Assert.Equal(3, s.R.System.StatefulAt(rider, 0).Hit.Hit.Body);
            Assert.Equal(9, s.R.System.StatefulAt(rider, 1).Hit.Hit.Body);
            Assert.Equal(new[] { -1, 3, 9 }, anchors.AsSpan().ToArray().Select(a => a.Body));
            Assert.Equal(2, s.R.System.PlatformBodies.Length);
            foreach (int id in new[] { 3, 9 }) Assert.Equal(id, s.R.System.PlatformBodies[s.R.System.PlatformOf(id)]);
        }
        finally
        {
            anchors.Dispose();
        }
    }

    [Fact]
    public void ReleasingReferencesDoesNotAllocate()
    {
        using var s = new PlatformerScene();
        int c = s.Add(V3.Up);
        var anchors = new Buf<RopeAnchor>(1);
        try
        {
            Span<byte> retired = stackalloc byte[] { 0, 1 };
            for (int pass = 0; pass < 2; pass++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (int i = 0; i < 100; i++)
                {
                    s.R.System.AddPlatform(1, Pose.Identity);
                    s.S(c).Parent = 1;
                    s.S(c).GroundHit.Body = 1;
                    s.R.System.StatefulCounts[c] = 1;
                    s.R.System.StatefulAt(c, 0).Hit.Hit.Body = 1;
                    s.St(c).Mode = PlatformerMode.Rope;
                    s.St(c).AnchorBody = 1;
                    s.St(c).Flags = PlatformerFlags.Anchored;
                    anchors.Add(new RopeAnchor { Body = 1 });
                    if ((i & 1) == 0) s.P.ReleaseBodyReferences(ref s.R.System, retired, ref anchors);
                    else s.P.ReleaseBodyReferences(ref s.R.System, 1, ref anchors);
                    s.P.ReleaseBodyReferences(ref s.R.System, 1);
                    s.R.System.ReleaseBodyReferences(retired);
                    s.R.System.ReleaseBodyReferences(1);
                }
                long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
                if (pass > 0) Assert.Equal(0, allocated);
            }
            Assert.Equal(0, anchors.Length);
            Assert.False(s.St(c).Anchored);
        }
        finally
        {
            anchors.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RetiringADeckAndRopeReplaysFromTheSameSnapshot(bool packHits)
    {
        using var s = new PlatformerScene();
        int deck = s.R.Box(new V3(0f, -0.5f, -3f), Q.Identity, new V3(10f, 1f, 4f), Motion3.Kinematic, true);
        int ship = s.R.Box(new V3(0f, 12f, 3f), Q.Identity, new V3(4f, 1f, 2f), Motion3.Kinematic);
        int other = s.R.Box(new V3(0f, -0.5f, 9f), Q.Identity, new V3(10f, 1f, 4f), Motion3.Kinematic, true);
        int rider = s.Add(new V3(0f, 0.01f, -3f));
        int swinging = s.Add(new V3(-4f, 6f, 3f));
        int steady = s.Add(new V3(0f, 0.01f, 9f));
        s.R.Mot(deck).Linear = V3.Right * 3f;
        s.R.Mot(other).Linear = -V3.Right;
        var anchors = new Buf<RopeAnchor>(1);
        var physics = new AlignedBuf<byte>();
        var characters = new CharacterSnapshot(packHits);
        var controls = new Buf<PlatformerState>();
        var platforms = new Buf<int>();
        try
        {
            anchors.Add(new RopeAnchor { Body = ship, Point = -V3.Up * 0.5f });
            void Step()
            {
                s.R.World.Step();
                s.R.System.UpdatePlatforms(s.R.World);
                var env = PlatformerEnv.From(s.Volumes, s.Pads, s.Anchors, anchors);
                s.P.Tick(ref s.R.World, ref s.R.System, ref s.R.Context, env, s.R.World.FixedDelta);
            }
            for (int tick = 0; tick < 12; tick++)
            {
                s.In(swinging).Buttons = tick == 3 ? PlatformerButtons.Interact : default;
                Step();
            }
            Assert.Equal(deck, s.S(rider).Parent);
            Assert.Equal(PlatformerMode.Rope, s.St(swinging).Mode);
            physics.Resize(s.R.World.SnapshotSize);
            s.R.World.Capture(physics.Ptr);
            s.R.System.Save(ref characters);
            s.P.Save(ref controls);
            platforms.CopyFrom(s.R.System.PlatformBodies);

            (ulong, ulong, CharacterState, CharacterState)[] Run(bool batch)
            {
                if (batch)
                {
                    Span<byte> retired = stackalloc byte[2];
                    retired[deck] = retired[ship] = 1;
                    s.P.ReleaseBodyReferences(ref s.R.System, retired, ref anchors);
                }
                else
                {
                    s.P.ReleaseBodyReferences(ref s.R.System, deck, ref anchors);
                    s.P.ReleaseBodyReferences(ref s.R.System, ship, ref anchors);
                }
                int shape = s.R.BodyOf(deck).Shape;
                s.R.World.Remove(ship);
                s.R.World.Remove(deck);
                int a = s.R.World.AddKinematic(shape, new Pose(Q.Identity, V3.Right * 80f), Filter.Default);
                int b = s.R.World.AddKinematic(shape, new Pose(Q.Identity, V3.Right * 120f), Filter.Default);
                Assert.Equal(deck, a);
                Assert.Equal(ship, b);
                s.R.System.AddPlatform(s.R.World, a);
                var trace = new (ulong, ulong, CharacterState, CharacterState)[48];
                for (int t = 0; t < trace.Length; t++)
                {
                    Step();
                    Assert.Equal(other, s.S(steady).Parent);
                    Assert.False(s.St(swinging).Anchored);
                    Assert.Equal(-1, s.S(rider).Parent);
                    trace[t] = (s.R.World.Digest(), s.P.Digest(), s.S(rider), s.S(swinging));
                }
                return trace;
            }

            var expected = Run(false);
            s.R.World.Restore(physics.Ptr);
            while (s.R.System.PlatformBodies.Length > 0)
                s.R.System.RemovePlatform(s.R.System.PlatformBodies[0]);
            foreach (int id in platforms.AsSpan()) s.R.System.AddPlatform(s.R.World, id);
            s.R.System.Restore(characters);
            Assert.True(s.P.Restore(controls));
            anchors.Add(new RopeAnchor { Body = ship, Point = -V3.Up * 0.5f });
            Assert.Equal(expected, Run(true));
        }
        finally
        {
            platforms.Dispose();
            controls.Dispose();
            characters.Dispose();
            physics.Dispose();
            anchors.Dispose();
        }
    }
}
