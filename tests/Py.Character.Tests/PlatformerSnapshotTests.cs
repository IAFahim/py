using Xunit;

namespace Py.Character.Tests;

[CollectionDefinition("Writer memory", DisableParallelization = true)]
public class WriterMemoryCollection { }

[Collection("Writer memory")]
public unsafe class PlatformerSnapshotTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void DefaultRosterSharesWriterHistoryAcrossCopiesAndRollback(bool useWriter)
    {
        using var s = new PlatformerScene();
        var roster = default(CharacterSystem);
        var saved = new PlatformerSnapshot();
        var attached = new Buf<RopeAnchor>();
        try
        {
            s.P.Params.StandShape = s.R.Capsule;
            s.P.Params.CrouchShape = s.CrouchShape;
            var writer = new WorldBodyWriter(s.R.W);
            s.P.ApplyShapes(ref writer, ref roster, 0, 0);
            Assert.True(saved.TrySave(s.R.World, ref roster, s.P, s.Anchors, attached));
            Assert.True(saved.TryRestore(s.R.World, ref roster, ref s.P, ref s.Anchors, ref attached));
            Assert.Equal(0, roster.Count);
            int actor = s.Add(default);
            int body = s.R.Body(actor);
            roster.Attach(s.R.World, body, CharacterProperties.Default);
            s.P.States[actor].Flags |= PlatformerFlags.Crouched;
            var copy = roster;
            if (useWriter) s.P.ApplyShapes(ref writer, ref copy, 0, 1);
            Assert.Equal(useWriter, roster.WriterUsed);
            Assert.True(saved.TrySave(s.R.World, ref roster, s.P, s.Anchors, attached));
            roster.Remove(0);
            Assert.False(roster.WriterUsed);
            roster.Dispose();
            roster = default;
            Assert.True(saved.TryRestore(s.R.World, ref roster, ref s.P, ref s.Anchors, ref attached));
            Assert.Equal(useWriter, roster.WriterUsed);
            Assert.Equal(s.R.Capsule, roster.StandShapeOf(0));
            Assert.Equal(useWriter ? s.CrouchShape : s.R.Capsule, roster.Colliders[0].Shape);
            s.P.ApplyShapes(ref writer, ref roster, 0, 1);
            Assert.True(roster.WriterUsed);
            roster.Remove(0);
            Assert.False(roster.WriterUsed);
        }
        finally
        {
            roster.Dispose();
            saved.Dispose();
            attached.Dispose();
        }
    }

    [Fact]
    public void FirstWriterRangesKeepEveryStandingShape()
    {
        using var s = new PlatformerScene();
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        const int workers = 4;
        const int size = 1024;
        for (int i = 0; i < workers * size; i++)
        {
            s.R.System.Add(ref s.R.World, s.R.Capsule, Pose.Identity, Filter.Default, CharacterProperties.Default);
            s.P.Add(V3.Up);
            s.P.States[i].Flags |= PlatformerFlags.Crouched;
        }
        long live = PyMemory.Live;
        using var ready = new System.Threading.Barrier(workers);
        var threads = new System.Threading.Thread[workers];
        for (int i = 0; i < workers; i++)
        {
            int start = i * size;
            threads[i] = new System.Threading.Thread(() =>
            {
                var writer = new WorldBodyWriter(s.R.W);
                ready.SignalAndWait();
                s.P.ApplyShapes(ref writer, ref s.R.System, start, start + size);
            });
            threads[i].Start();
        }
        foreach (var thread in threads) thread.Join();
        for (int i = 0; i < workers * size; i++)
        {
            Assert.Equal(s.R.Capsule, s.R.System.StandShapeOf(i));
            Assert.Equal(s.CrouchShape, s.R.System.Colliders[i].Shape);
            Assert.Equal(s.CrouchShape, s.R.BodyOf(s.R.Body(i)).Shape);
        }
        Assert.Equal(live, PyMemory.Live);
        Assert.False(s.R.System.HasCapsuleSelections);
    }

    [Theory]
    [InlineData(25)]
    [InlineData(35)]
    [InlineData(45)]
    public void WidenOnWalkableRampWithRoofClearance(int angle)
    {
        using var s = new PlatformerScene();
        var rot = Rig.Euler(0, 0, angle);
        s.R.Box(rot * (-0.5f * V3.Up), rot, new V3(40, 1, 40), Motion3.Static);
        int i = s.Add(V3.Up * 0.2f);
        int body = s.R.Body(i);
        int thin = s.R.World.Shapes.AddCapsule(V3.Up * 0.25f, V3.Up * 0.95f, 0.25f);
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, body, thin));
        s.Run(30);
        Assert.True(s.S(i).IsGrounded);
        var feet = s.S(i).Pose;
        int roof = s.Static(feet.pos + V3.Up * 2.101f, new V3(2, 0.2f, 2));
        Assert.False(s.R.System.TrySetCapsule(ref s.R.World, body, -1));
        Assert.Equal(feet, s.S(i).Pose);
        s.R.World.Remove(roof);
        s.R.Sync();
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, body, -1));
        Assert.InRange(s.S(i).Pose.pos.y - feet.pos.y, 0.001f, 0.11f);
        Assert.Equal(s.S(i).Pose, s.R.BodyOf(body).Pose);
    }

    [Fact]
    public void WidenAtSpawnOnDeepBox()
    {
        using var s = new PlatformerScene();
        s.Static(-50f * V3.Up, new V3(100, 100, 100));
        int i = s.Add(default);
        int wide = s.R.World.Shapes.AddCapsule(V3.Up * 0.6f, V3.Up * 1.6f, 0.6f);
        s.S(i).Pose.pos.y = -0.000005f;
        Assert.False(s.R.System.TrySetCapsule(ref s.R.World, s.R.Body(i), wide));
        s.S(i).Pose.pos.y = 0f;
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, s.R.Body(i), wide));
    }

    [Fact]
    public void WorldPassAfterWriterStoresTheStandingCollider()
    {
        using var s = new PlatformerScene();
        int i = s.Add(default);
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        var writer = new WorldBodyWriter(s.R.W);
        s.P.States[i].Flags |= PlatformerFlags.Crouched;
        s.P.ApplyShapes(ref writer, ref s.R.System, i, i + 1);
        s.P.States[i].Flags = default;
        var expected = default(Body);
        int slot = 0;
        long before = GC.GetAllocatedBytesForCurrentThread();
        Platformer.ApplyShapes(&expected, &slot, s.P.States.Ptr, s.R.Capsule, s.CrouchShape, 0, 1);
        s.P.ApplyShapes(ref s.R.World, s.R.System, i, i + 1);
        Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        Assert.Equal(s.R.Capsule, s.R.System.Colliders[i].Shape);
        Assert.Equal(expected.Shape, s.R.BodyOf(s.R.Body(i)).Shape);
    }

    [Fact]
    public void SnapshotStoresOnlyTheShapeStateInUse()
    {
        using var s = new PlatformerScene();
        int i = s.Add(default);
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        var snapshot = new CharacterSnapshot();
        try
        {
            s.P.States[i].Flags |= PlatformerFlags.Crouched;
            s.P.ApplyShapes(ref s.R.World, s.R.System, 0, 1);
            s.R.System.Save(ref snapshot);
            Assert.False(snapshot.Capsules.IsCreated);
            Assert.False(snapshot.Shapes.IsCreated);
            var writer = new WorldBodyWriter(s.R.W);
            s.P.ApplyShapes(ref writer, ref s.R.System, 0, 1);
            s.R.System.Restore(snapshot);
            Assert.Equal(s.R.Capsule, s.R.System.Colliders[i].Shape);
            s.P.ApplyShapes(ref writer, ref s.R.System, 0, 1);
            s.R.System.Save(ref snapshot);
            Assert.False(snapshot.Capsules.IsCreated);
            Assert.Equal(s.CrouchShape, snapshot.Shapes[i]);
        }
        finally
        {
            snapshot.Dispose();
        }
    }

    [Fact]
    public void WriterRollbackRestoresUnevenShapeAndHitColumns()
    {
        using var s = new PlatformerScene();
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        var saved = new CharacterSnapshot(packStatefulHits: true);
        var writer = new WorldBodyWriter(s.R.W);
        try
        {
            for (int i = 0; i < 11; i++)
            {
                s.Add(V3.Right * (4f * i));
                if (i % 2 == 0) s.P.States[i].Flags |= PlatformerFlags.Crouched;
                s.R.System.StatefulCounts[i] = 1;
                s.R.System.StatefulAt(i, 0).Hit.Hit.Body = s.R.Body(i);
            }
            s.P.ApplyShapes(ref writer, ref s.R.System, 0, 11);
            s.R.System.Save(ref saved);
            for (int i = 0; i < 11; i++)
            {
                s.R.System.Colliders[i].Shape = i % 2 == 0 ? s.R.Capsule : s.CrouchShape;
                s.R.System.Colliders[i].Filter = new Filter(2, 4);
                s.R.System.StatefulCounts[i] = 0;
                s.R.System.StatefulAt(i, 0) = default;
            }
            s.R.System.Restore(saved);
            Assert.Equal(11, saved.Stateful.Length);
            for (int i = 0; i < 11; i++)
            {
                Assert.Equal(i % 2 == 0 ? s.CrouchShape : s.R.Capsule, s.R.System.Colliders[i].Shape);
                Assert.Equal(new Filter(2, 4), s.R.System.Colliders[i].Filter);
                Assert.Equal(1, s.R.System.StatefulCount(i));
                Assert.Equal(s.R.Body(i), s.R.System.StatefulAt(i, 0).Hit.Hit.Body);
            }
        }
        finally
        {
            saved.Dispose();
        }
    }

    [Fact]
    public void WriterSnapshotRestoresShapeWithoutOverwritingHostFilter()
    {
        using var s = new PlatformerScene();
        int i = s.Add(default);
        var snapshot = new CharacterSnapshot();
        var writer = new WorldBodyWriter(s.R.W);
        try
        {
            s.P.Params.StandShape = s.R.Capsule;
            s.P.Params.CrouchShape = s.CrouchShape;
            s.P.States[i].Flags |= PlatformerFlags.Crouched;
            s.P.ApplyShapes(ref writer, ref s.R.System, 0, 1);
            s.R.System.Save(ref snapshot);
            s.P.States[i].Flags = default;
            s.P.ApplyShapes(ref writer, ref s.R.System, 0, 1);
            s.R.System.Colliders[i].Filter = new Filter(2, 4);
            s.R.System.Restore(snapshot);
            Assert.Equal(new Filter(2, 4), s.R.System.Colliders[i].Filter);
            Assert.Equal(s.CrouchShape, s.R.System.Colliders[i].Shape);
            Assert.Equal(s.R.Capsule, s.R.System.StandShapeOf(i));
        }
        finally
        {
            snapshot.Dispose();
        }
    }

    [Fact]
    public void RisingSupportChecksTheCarriedFeetAgainstTheRoofBeforeMovement()
    {
        using var s = new PlatformerScene();
        int deck = s.R.Box(-V3.Up * 0.5f, Q.Identity, new V3(8f, 1f, 8f), Motion3.Kinematic, true);
        int i = s.Add(V3.Up * 0.01f);
        s.Run(4);
        Assert.Equal(deck, s.R.S(i).Parent);
        int body = s.R.Body(i);
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, body, s.CrouchShape));
        var feet = s.R.S(i).Pose;
        s.R.World.BodyRef(deck).Pose.pos.y += 0.02f;
        int roof = s.Static(V3.Up * 2.12f, new V3(4f, 0.2f, 4f));
        Assert.False(s.R.System.TrySetCapsule(ref s.R.World, body, -1));
        s.R.World.Remove(roof);
        s.R.Sync();
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, body, -1));
        Assert.Equal(feet, s.R.S(i).Pose);
        s.Step();
        Assert.InRange(s.R.S(i).Pose.pos.y - feet.pos.y, 0.019f, 0.021f);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void StandIdentitySurvivesAnotherActorsOverrideAndCrouchedRollback(bool writer)
    {
        using var s = new PlatformerScene();
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        int a = s.Add(default);
        int b = s.Add(V3.Right * 4f);
        var snapshot = new CharacterSnapshot();
        var bodies = new WorldBodyWriter(s.R.W);
        try
        {
            s.R.System.Save(ref snapshot);
            if (!writer) Assert.True(s.R.System.TrySetCapsule(ref s.R.World, s.R.Body(a), s.CrouchShape));
            s.P.States[b].Flags |= PlatformerFlags.Crouched;
            if (writer) s.P.ApplyShapes(ref bodies, ref s.R.System, a, b + 1);
            else s.P.ApplyShapes(ref s.R.World, s.R.System, a, b + 1);
            Assert.Equal(s.CrouchShape, s.R.BodyOf(s.R.Body(b)).Shape);
            Assert.Equal(s.R.Capsule, s.R.System.StandShapeOf(b));
            if (writer)
            {
                s.R.System.Save(ref snapshot);
                s.P.States[b].Flags = default;
                s.P.ApplyShapes(ref bodies, ref s.R.System, a, b + 1);
            }
            Assert.True(s.R.System.TrySetCapsule(ref s.R.World, s.R.Body(b), s.CrouchShape));
            s.R.System.Restore(snapshot);
            Assert.Equal(writer ? s.CrouchShape : s.R.Capsule, s.R.System.Colliders[b].Shape);
            Assert.Equal(s.R.Capsule, s.R.System.StandShapeOf(b));
            Assert.Equal(0UL, s.R.System.CapsuleDigest());
        }
        finally
        {
            snapshot.Dispose();
        }
    }

    [Fact]
    public void ElevatedFeetAndTallBakedCapsulesAllowExit()
    {
        using var s = new PlatformerScene();
        s.Static(V3.Up * 127.5f, new V3(8f, 1f, 8f));
        int stand = s.R.World.Shapes.AddCapsule(V3.Up * 0.4f, V3.Up * 1.6f, 0.4f);
        int low = s.R.World.Shapes.AddCapsule(V3.Up * 0.4f, V3.Up * 0.6f, 0.4f);
        int actor = s.R.System.Add(ref s.R.World, stand, new Pose(Q.Identity, V3.Up * 128f), Filter.Default, CharacterProperties.Default);
        s.R.Sync();
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, s.R.Body(actor), low));
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, s.R.Body(actor), -1));
        float half = 50f - 0.4f;
        int tall = s.R.World.Shapes.AddCapsule(V3.Up * (50f - half), V3.Up * (50f + half), 0.4f);
        Assert.True(s.R.System.TrySetCapsule(ref s.R.World, s.R.Body(actor), tall));
    }

    [Fact]
    public void RollbackRestoresTheActiveCapsuleAndItsExitAcrossTwoActors()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        int a = s.Add(default);
        int b = s.Add(V3.Right * 4f);
        int first = s.R.Body(a);
        int second = s.R.Body(b);
        int small = s.R.World.Shapes.AddCapsule(V3.Up * 0.3f, V3.Up * 0.7f, 0.3f);
        var attached = new Buf<RopeAnchor>();
        var bytes = new AlignedBuf<byte>();
        var snapshot = new PlatformerSnapshot();
        var initial = new CharacterSnapshot();
        try
        {
            s.Run(3);
            s.R.System.Save(ref initial);
            bool Set(int body, int shape) => s.R.System.TrySetCapsule(ref s.R.World, body, shape);
            ulong idle = s.R.World.Digest();
            Assert.Equal(0UL, s.R.System.CapsuleDigest());
            Assert.True(Set(first, s.R.Capsule));
            Assert.Equal(idle, s.R.World.Digest());
            Assert.NotEqual(0UL, s.R.System.CapsuleDigest());
            Assert.Equal(s.R.Capsule, s.R.System.CapsuleOverride(first));
            Assert.True(Set(first, small));
            Assert.True(Set(second, s.CrouchShape));
            s.In(b).Buttons = PlatformerButtons.Crouch;
            s.Run(2);
            Assert.True(s.St(b).Crouched);
            bytes.Resize(s.R.World.SnapshotSize);
            s.R.World.Capture(bytes.Ptr);
            Assert.True(snapshot.TrySave(s.R.World, ref s.R.System, s.P, s.Anchors, attached));
            ulong active = s.R.World.Digest();
            ulong selection = s.R.System.CapsuleDigest();

            (ulong, ulong) Replay()
            {
                Assert.Equal(active, s.R.World.Digest());
                Assert.Equal(selection, s.R.System.CapsuleDigest());
                Assert.Equal(small, s.R.System.Colliders[a].Shape);
                Assert.True(Set(second, -1));
                Assert.Equal(s.CrouchShape, s.R.BodyOf(second).Shape);
                s.Step();
                Assert.Equal(small, s.R.BodyOf(first).Shape);
                Assert.True(Set(first, -1));
                Assert.Equal(-1, s.R.System.CapsuleOverride(first));
                Assert.Equal(0UL, s.R.System.CapsuleDigest());
                Assert.Equal(s.R.Capsule, s.R.BodyOf(first).Shape);
                s.In(b).Buttons = default;
                s.Run(4);
                return (s.R.World.Digest(), s.P.Digest());
            }

            var expected = Replay();
            Assert.True(Set(first, small));
            s.R.System.Restore(initial);
            Assert.Equal(s.R.Capsule, s.R.System.Colliders[a].Shape);
            s.R.World.Restore(bytes.Ptr);
            Assert.True(snapshot.TryRestore(s.R.World, ref s.R.System, ref s.P, ref s.Anchors, ref attached));
            Assert.Equal(expected, Replay());
        }
        finally
        {
            initial.Dispose();
            snapshot.Dispose();
            bytes.Dispose();
            attached.Dispose();
        }
    }

    [Fact]
    public void ReplayingRidersAfterTradingAnActorForAPlatformIsBitExact()
    {
        using var s = new PlatformerScene();
        int deck = s.R.Box(new V3(0f, -0.5f, -3f), Q.Identity, new V3(12f, 1f, 4f), Motion3.Kinematic, true);
        int other = s.R.Box(new V3(0f, -0.5f, 9f), Q.Identity, new V3(12f, 1f, 4f), Motion3.Kinematic, true);
        int ship = s.R.Box(new V3(0f, 12f, 3f), Q.Identity, new V3(4f, 1f, 2f), Motion3.Kinematic);
        int rider = s.Add(new V3(0f, 0.01f, -3f));
        int leaving = s.Add(new V3(0f, 0.01f, 9f));
        int swinging = s.Add(new V3(-4f, 6f, 3f));
        int departingBody = s.R.Body(leaving);
        s.R.Mot(deck).Linear = V3.Right * 3f;
        s.R.Mot(other).Linear = -V3.Right;
        s.R.Mot(ship).Linear = V3.Right;
        s.R.System.Colliders[leaving].Filter = new Filter(2, 1);
        s.R.System.Rest.Enabled = true;
        s.R.System.PlanarGround = true;
        s.In(rider).Move = V3.Right * 0.1f;
        s.Anchors.Add(V3.Up * 80f);
        var anchors = new Buf<RopeAnchor>();
        var world = new AlignedBuf<byte>();
        var snapshot = new PlatformerSnapshot();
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
            Assert.Equal(other, s.S(leaving).Parent);
            Assert.Equal(PlatformerMode.Rope, s.St(swinging).Mode);
            Assert.True(s.R.System.StatefulCount(rider) > 0);
            int[] actors = s.R.System.Bodies.AsSpan().ToArray();
            var deckPoses = s.R.System.Tracked(deck);
            var input = s.In(rider);
            var contact = s.R.System.StatefulAt(rider, 0);
            world.Resize(s.R.World.SnapshotSize);
            s.R.World.Capture(world.Ptr);
            Assert.True(snapshot.TrySave(s.R.World, ref s.R.System, s.P, s.Anchors, anchors));

            (ulong, ulong, CharacterState, CharacterState, CharacterState)[] Run()
            {
                var trace = new (ulong, ulong, CharacterState, CharacterState, CharacterState)[40];
                for (int tick = 0; tick < trace.Length; tick++)
                {
                    if (tick == 8)
                    {
                        int shape = s.R.BodyOf(deck).Shape;
                        s.P.ReleaseBodyReferences(ref s.R.System, deck, ref anchors);
                        s.P.ReleaseBodyReferences(ref s.R.System, departingBody, ref anchors);
                        s.P.Remove(leaving);
                        s.R.System.Remove(leaving);
                        s.R.World.Remove(departingBody);
                        s.R.World.Remove(deck);
                        int joining = s.Add(new V3(2f, 1f, -3f));
                        Assert.Equal(deck, s.R.Body(joining));
                        int replacement = s.R.World.AddKinematic(shape, new Pose(Q.Identity, new V3(2f, -0.5f, -3f)), Filter.Default);
                        Assert.Equal(departingBody, replacement);
                        s.R.System.AddPlatform(s.R.World, replacement);
                        s.R.Mot(replacement).Linear = V3.Forward;
                        s.In(joining).Move = -V3.Right * 0.3f;
                    }
                    Step();
                    trace[tick] = (s.R.World.Digest(), s.P.Digest(), s.S(0), s.S(1), s.S(2));
                }
                return trace;
            }

            var expected = Run();
            Assert.Equal(0, s.R.System.PlatformOf(other));
            Assert.Equal(2, s.R.System.CharacterOf(deck));
            s.In(rider) = default;
            s.R.System.Rest.Enabled = false;
            s.R.System.PlanarGround = false;
            s.R.System.Colliders[leaving] = default;
            s.P.Params.DashSpeed = 0f;
            s.P.Base.GravityVector = default;
            s.Anchors.Clear();
            anchors.Clear();
            s.R.World.Restore(world.Ptr);
            s.R.System.Neighbors.Stamp = s.R.World.BroadphaseStamp;
            s.R.System.Neighbors.Source = s.R.World.Bounds.Ptr;
            Assert.True(s.R.System.Neighbors.IsCurrent(s.R.World));
            Assert.True(snapshot.TryRestore(s.R.World, ref s.R.System, ref s.P, ref s.Anchors, ref anchors));
            Assert.False(s.R.System.Neighbors.IsCurrent(s.R.World));
            Assert.Equal(actors, s.R.System.Bodies.AsSpan().ToArray());
            Assert.Equal(new[] { deck, other }, s.R.System.PlatformBodies.AsSpan().ToArray());
            for (int i = 0; i < actors.Length; i++) Assert.Equal(i, s.R.System.CharacterOf(actors[i]));
            Assert.Equal(0, s.R.System.PlatformOf(deck));
            Assert.Equal(1, s.R.System.PlatformOf(other));
            Assert.Equal(-1, s.R.System.CharacterOf(deck));
            Assert.Equal(-1, s.R.System.PlatformOf(departingBody));
            Assert.Equal(deckPoses, s.R.System.Tracked(deck));
            Assert.Equal(new Filter(2, 1), s.R.System.Colliders[leaving].Filter);
            Assert.Equal(input, s.In(rider));
            Assert.Equal(contact, s.R.System.StatefulAt(rider, 0));
            Assert.True(s.R.System.Rest.Enabled);
            Assert.True(s.R.System.PlanarGround);
            Assert.Equal(PlatformerParams.Default, s.P.Params);
            Assert.Equal(DefaultRules.Create(), s.P.Base);
            Assert.Equal(V3.Up * 80f, s.Anchors[0]);
            Assert.Equal(ship, anchors[0].Body);
            Assert.Equal(-V3.Up * 0.5f, anchors[0].Point);
            var actual = Run();
            Assert.Equal(expected[0].Item1, actual[0].Item1);
            Assert.Equal(expected, actual);
        }
        finally
        {
            snapshot.Dispose();
            anchors.Dispose();
            world.Dispose();
        }
    }

    [Theory]
    [InlineData(1, false, false)]
    [InlineData(1, true, false)]
    [InlineData(40, false, false)]
    [InlineData(40, true, false)]
    [InlineData(40, true, true)]
    public void RollbackRestoresTheRegisteredShapeAndTheCurrentStance(int count, bool writer, bool selected)
    {
        using var s = new PlatformerScene();
        s.P.Params.StandShape = s.R.Capsule;
        s.P.Params.CrouchShape = s.CrouchShape;
        var attached = new Buf<RopeAnchor>();
        var saved = new PlatformerSnapshot();
        var world = new AlignedBuf<byte>();
        try
        {
            for (int i = 0; i < count; i++)
            {
                s.Add(V3.Right * (4f * i));
                if (i % 2 == 0) s.P.States[i].Flags |= PlatformerFlags.Crouched;
            }
            var bodies = new WorldBodyWriter(s.R.W);
            if (writer) s.P.ApplyShapes(ref bodies, ref s.R.System, 0, count);
            else s.P.ApplyShapes(ref s.R.World, s.R.System, 0, count);
            s.R.World.UpdateBroadphase();
            if (selected) Assert.True(s.R.System.TrySetCapsule(ref s.R.World, s.R.Body(0), s.CrouchShape));
            var actors = s.R.System.Bodies.AsSpan().ToArray();
            var expected = s.R.System.Colliders.AsSpan().ToArray();
            world.Resize(s.R.World.SnapshotSize);
            s.R.World.Capture(world.Ptr);
            Assert.True(saved.TrySave(s.R.World, ref s.R.System, s.P, s.Anchors, attached));
            Assert.True(s.R.System.TrySetCapsule(ref s.R.World, actors[0], s.CrouchShape));
            ulong digest = s.R.System.CapsuleDigest();
            Assert.NotEqual(0UL, digest);
            s.R.System.Dispose();
            s.R.System = CharacterSystem.Create(1);
            s.R.System.Attach(actors[0], Pose.Identity, new CharacterCollider { Shape = s.CrouchShape, Filter = Filter.Default }, CharacterProperties.Default);
            s.R.World.Restore(world.Ptr);
            Assert.True(saved.TryRestore(s.R.World, ref s.R.System, ref s.P, ref s.Anchors, ref attached));
            Assert.Equal(count, s.R.System.Colliders.Length);
            Assert.True(s.R.System.Colliders.Capacity >= count);
            Assert.Equal(actors, s.R.System.Bodies.AsSpan().ToArray());
            for (int i = 0; i < count; i++)
            {
                Assert.Equal(expected[i], s.R.System.Colliders[i]);
                Assert.Equal(s.R.Capsule, s.R.System.StandShapeOf(i));
                Assert.Equal(i, s.R.System.CharacterOf(actors[i]));
            }
            Assert.True(s.R.System.TrySetCapsule(ref s.R.World, actors[0], s.CrouchShape));
            Assert.Equal(digest, s.R.System.CapsuleDigest());
        }
        finally
        {
            saved.Dispose();
            attached.Dispose();
            world.Dispose();
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(8)]
    public void RewindCanGrowAndShrinkAllRowsAndForgetDiscardedIds(int capacity)
    {
        using var s = new PlatformerScene();
        s.R.System.Dispose();
        s.R.System = CharacterSystem.Create(1, capacity);
        var attached = new Buf<RopeAnchor>();
        var empty = new PlatformerSnapshot();
        var full = new PlatformerSnapshot();
        var before = new AlignedBuf<byte>();
        var after = new AlignedBuf<byte>();
        try
        {
            before.Resize(s.R.World.SnapshotSize);
            s.R.World.Capture(before.Ptr);
            Assert.True(empty.TrySave(s.R.World, ref s.R.System, s.P, s.Anchors, attached));
            const int n = 40;
            for (int i = 0; i < n; i++)
            {
                int actor = s.Add(V3.Right * (3f * i));
                int deck = s.R.World.AddKinematic(s.CrouchShape, new Pose(Q.Identity, V3.Up * (i + 2)), Filter.Default);
                s.R.System.AddPlatform(s.R.World, deck);
                attached.Add(new RopeAnchor { Body = deck, Point = V3.Forward * i });
                s.Anchors.Add(V3.Up * i);
                s.S(actor).RelativeVelocity = V3.Right * i;
                s.In(actor).Look = V3.Forward;
                s.R.System.StatefulCounts[actor] = capacity;
                for (int j = 0; j < capacity; j++)
                    s.R.System.StatefulAt(actor, j).Hit.Hit = new BasicHit { Body = deck, SubKey = j };
            }
            after.Resize(s.R.World.SnapshotSize);
            s.R.World.Capture(after.Ptr);
            Assert.True(full.TrySave(s.R.World, ref s.R.System, s.P, s.Anchors, attached));
            for (int pass = 0; pass < 3; pass++)
            {
                s.R.World.Restore(before.Ptr);
                Assert.True(empty.TryRestore(s.R.World, ref s.R.System, ref s.P, ref s.Anchors, ref attached));
                Assert.Equal(0, s.R.System.Count);
                Assert.Equal(0, s.R.System.PlatformBodies.Length);
                Assert.Equal(0, s.P.Count);
                Assert.Equal(0, s.Anchors.Length);
                Assert.Equal(0, attached.Length);
                for (int id = 0; id < 2 * n; id++)
                {
                    Assert.Equal(-1, s.R.System.CharacterOf(id));
                    Assert.Equal(-1, s.R.System.PlatformOf(id));
                }
                if (pass == 0)
                {
                    s.R.System.Dispose();
                    s.R.System = CharacterSystem.Create(1, capacity);
                    s.P.Dispose();
                    s.P = PlatformerSystem.Create(1);
                    s.Anchors.Dispose();
                    attached.Dispose();
                }
                s.R.World.Restore(after.Ptr);
                Assert.True(full.TryRestore(s.R.World, ref s.R.System, ref s.P, ref s.Anchors, ref attached));
                ref var system = ref s.R.System;
                Assert.Equal(n, system.Count);
                Assert.Equal(n, system.Colliders.Length);
                Assert.Equal(n, system.DeferredRanges.Length);
                Assert.Equal(n, system.Stored.Length);
                Assert.Equal(n, system.StaticRegions.Length);
                Assert.Equal(n * CharacterSystem.StaticRegionCapacity, system.StaticRegionIds.Length);
                Assert.Equal(n * capacity, system.Stateful.Length);
                Assert.Equal(n, s.P.Inputs.Length);
                Assert.Equal(n, s.P.Count);
                Assert.Equal(n, s.Anchors.Length);
                Assert.Equal(n, attached.Length);
                for (int i = 0; i < n; i++)
                {
                    int deck = 2 * i + 1;
                    Assert.Equal(i, system.CharacterOf(2 * i));
                    Assert.Equal(i, system.PlatformOf(deck));
                    Assert.Equal(deck, attached[i].Body);
                    Assert.Equal(V3.Up * i, s.Anchors[i]);
                    Assert.Equal(V3.Forward, s.In(i).Look);
                    Assert.Equal(V3.Right * i, system.Stored[i].RelativeVelocity);
                    Assert.Equal(0, system.DeferredRanges[i].Count);
                    Assert.Equal(0, system.StaticRegions[i].Count);
                    Assert.Equal(capacity, system.StatefulCount(i));
                    for (int j = 0; j < capacity; j++)
                    {
                        Assert.Equal(deck, system.StatefulAt(i, j).Hit.Hit.Body);
                        Assert.Equal(j, system.StatefulAt(i, j).Hit.Hit.SubKey);
                    }
                }
                system.BeginTick(s.R.World);
                Assert.True(system.Neighbors.IsCurrent(s.R.World));
                system.DeferredRanges[0].Count = 4;
                system.StaticRegions[0].Count = 3;
            }
        }
        finally
        {
            empty.Dispose();
            full.Dispose();
            attached.Dispose();
            before.Dispose();
            after.Dispose();
        }
    }

    [Fact]
    public void InvalidSaveKeepsTheLastGoodFrame()
    {
        using var s = new PlatformerScene();
        int deck = s.R.Box(default, Q.Identity, new V3(2f), Motion3.Kinematic, true);
        int actor = s.Add(V3.Up * 2f);
        int body = s.R.Body(actor);
        var attached = new Buf<RopeAnchor>();
        var snapshot = new PlatformerSnapshot();
        try
        {
            attached.Add(new RopeAnchor { Body = -1, Point = V3.Up * 4f });
            bool Save() => snapshot.TrySave(s.R.World, ref s.R.System, s.P, s.Anchors, attached);
            Assert.True(Save());
            s.In(actor).Move = V3.Forward;
            ref var system = ref s.R.System;
            system.Capsules.Length--;
            Assert.False(Save());
            system.Capsules.Length++;
            system.Bodies[actor] = deck;
            Assert.False(Save());
            system.Bodies[actor] = body;
            system.PlatformBodies[0] = body;
            Assert.False(Save());
            system.PlatformBodies[0] = deck;
            system.StatefulCounts[actor] = -1;
            Assert.False(Save());
            system.StatefulCounts[actor] = system.StatefulCapacity + 1;
            Assert.False(Save());
            system.StatefulCounts[actor] = 1;
            system.StatefulAt(actor, 0).Hit.Hit.Body = int.MaxValue;
            Assert.False(Save());
            system.StatefulCounts[actor] = 0;
            system.Stateful.Length--;
            Assert.False(Save());
            system.Stateful.Length++;
            system.DeferredRanges[actor].Count = 1;
            Assert.False(Save());
            system.DeferredRanges[actor] = default;
            s.P.Inputs.Length--;
            Assert.False(Save());
            s.P.Inputs.Length++;
            system.Colliders[actor].Shape = s.R.World.Shapes.Shapes.Length;
            Assert.False(Save());
            system.Colliders[actor].Shape = s.R.Capsule;
            s.St(actor).Flags = PlatformerFlags.Anchored;
            s.St(actor).AnchorBody = int.MaxValue;
            Assert.False(Save());
            s.St(actor).Flags = 0;
            attached[0].Body = s.R.World.Bodies.Length;
            Assert.False(Save());
            Assert.True(snapshot.TryRestore(s.R.World, ref system, ref s.P, ref s.Anchors, ref attached));
            Assert.Equal(-1, attached[0].Body);
            Assert.Equal(default, s.In(actor));
            Assert.Equal(0, system.StatefulCount(actor));
        }
        finally
        {
            snapshot.Dispose();
            attached.Dispose();
        }
    }

    [Fact]
    public void RestoreRejectsWrongWorldOrCapacityWithoutPartialMutation()
    {
        using var s = new PlatformerScene();
        int actor = s.Add(V3.Up);
        int body = s.R.Body(actor);
        var snapshot = new PlatformerSnapshot();
        var attached = new Buf<RopeAnchor>();
        var other = CharacterSystem.Create(1, 2);
        var world = new AlignedBuf<byte>();
        try
        {
            bool Restore() => snapshot.TryRestore(s.R.World, ref s.R.System, ref s.P, ref s.Anchors, ref attached);
            Assert.False(Restore());
            world.Resize(s.R.World.SnapshotSize);
            s.R.World.Capture(world.Ptr);
            Assert.True(snapshot.TrySave(s.R.World, ref s.R.System, s.P, s.Anchors, attached));
            s.Anchors.Add(V3.Up);
            attached.Add(new RopeAnchor { Body = body });
            s.In(actor).Move = V3.Forward;
            s.S(actor).Parent = body;
            Assert.False(snapshot.TryRestore(s.R.World, ref other, ref s.P, ref s.Anchors, ref attached));
            Assert.Equal(0, other.Count);
            s.R.BodyOf(body).Pose.pos.x += 1f;
            Assert.False(Restore());
            s.R.World.Restore(world.Ptr);
            s.R.BodyOf(body).Filter = Filter.Zero;
            Assert.False(Restore());
            s.R.World.Restore(world.Ptr);
            s.R.BodyOf(body).User++;
            Assert.False(Restore());
            s.R.World.Restore(world.Ptr);
            s.R.World.Remove(body);
            Assert.False(Restore());
            int reused = s.R.World.AddKinematic(s.R.Capsule, Pose.Identity, Filter.Default);
            Assert.Equal(body, reused);
            Assert.False(Restore());
            s.R.World.Restore(world.Ptr);
            s.R.World.Tick++;
            Assert.False(Restore());
            Assert.Equal(body, s.S(actor).Parent);
            Assert.Equal(V3.Forward, s.In(actor).Move);
            Assert.Equal(1, attached.Length);
            Assert.Equal(1, s.Anchors.Length);
            s.R.World.Restore(world.Ptr);
            s.R.World.Shapes.AddSphere(default, 0.25f);
            Assert.True(Restore());
            Assert.Equal(-1, s.S(actor).Parent);
            Assert.Equal(default, s.In(actor));
            Assert.Equal(0, attached.Length);
            Assert.Equal(0, s.Anchors.Length);
            snapshot.Dispose();
            Assert.False(Restore());
        }
        finally
        {
            snapshot.Dispose();
            attached.Dispose();
            other.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void RepeatedSavesAndRestoresAllocateNothingAfterWarmup()
    {
        using var s = new PlatformerScene();
        s.Floor();
        s.Add(V3.Up * 0.01f);
        s.Run(12);
        var snapshot = new PlatformerSnapshot();
        var attached = new Buf<RopeAnchor>();
        try
        {
            attached.Add(new RopeAnchor { Body = 0, Point = V3.Up * 6f });
            s.Anchors.Add(V3.Up * 9f);
            for (int pass = 0; pass < 2; pass++)
            {
                bool ok = true;
                long start = GC.GetAllocatedBytesForCurrentThread();
                for (int i = 0; i < 128; i++)
                {
                    s.In(0).Move = V3.Forward * i;
                    ok &= snapshot.TrySave(s.R.World, ref s.R.System, s.P, s.Anchors, attached);
                    s.R.System.Remove(0);
                    s.P.Remove(0);
                    attached.Clear();
                    s.Anchors.Clear();
                    ok &= snapshot.TryRestore(s.R.World, ref s.R.System, ref s.P, ref s.Anchors, ref attached);
                    if (!ok) break;
                }
                long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
                Assert.True(ok);
                if (pass > 0) Assert.Equal(0, bytes);
                Assert.Equal(V3.Forward * 127f, s.In(0).Move);
            }
        }
        finally
        {
            snapshot.Dispose();
            attached.Dispose();
        }
    }
}
