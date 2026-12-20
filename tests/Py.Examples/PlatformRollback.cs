using Py.Character;
using Xunit;

namespace Py.Examples;

public static unsafe class PlatformRollback
{
    public readonly record struct Sample(ulong World, ulong Controller, uint Seed, float DeckX, int Riders, int Exits);

    struct Checkpoint
    {
        public AlignedBuf<byte> Physics;
        public CharacterSnapshot Characters;
        public Buf<PlatformerState> Controller;
        public uint Seed;
    }

    public static Sample[] Run(int players, int delay, out int corrections)
    {
        const int ticks = 100, firstJump = 12, secondJump = 92;
        if (players is < 1 or > 8) throw new ArgumentOutOfRangeException(nameof(players));
        if (delay is < 0 or > ticks) throw new ArgumentOutOfRangeException(nameof(delay));
        var history = new Checkpoint[delay + 1];
        for (int i = 0; i < history.Length; i++) history[i].Characters = new CharacterSnapshot(packStatefulHits: true);
        var commands = new PlatformerInput[ticks * players];
        var samples = new Sample[ticks];
        uint seed = 0xC0FFEEu;
        var world = World.Create(16);
        var characters = CharacterSystem.Create(players);
        var controller = PlatformerSystem.Create(players);
        var context = CharacterContext.Create();
        try
        {
            world.FixedDelta = 1f / 60f;
            int slab = world.Shapes.AddBox(default, new V3(12, 0.5f, players * 2), Q.Identity);
            int deck = world.AddKinematic(slab, new Pose(Q.Identity, V3.Up * -0.5f), Filter.Default);
            characters.AddPlatform(world, deck);
            int capsule = world.Shapes.AddCapsule(V3.Up * 0.5f, V3.Up * 1.5f, 0.5f);
            for (int i = 0; i < players; i++)
            {
                var spawn = new V3(0, 0.01f, (2 * i + 1 - players) * 1.5f);
                characters.Add(ref world, capsule, new Pose(Q.Identity, spawn), Filter.Default, CharacterProperties.Default);
                controller.Add(V3.Up);
                for (int t = 0; t < ticks; t++)
                    commands[t * players + i].Move = V3.Right * (((t / 24 + i) & 1) == 0 ? 0.3f : -0.3f);
            }
            world.UpdateBroadphase();

            void Advance(int tick)
            {
                ref var before = ref history[tick % history.Length];
                before.Physics.Resize(world.SnapshotSize);
                world.Capture(before.Physics.Ptr);
                characters.Save(ref before.Characters);
                controller.Save(ref before.Controller);
                before.Seed = seed;

                commands.AsSpan(tick * players, players).CopyTo(controller.Inputs.AsSpan());
                float speed = 1f + (NetLink.Next(ref seed) >> 24) / 256f;
                world.MotionRef(deck).Linear = V3.Right * speed;
                world.Step();
                characters.UpdatePlatforms(world);
                controller.Tick(ref world, ref characters, ref context, default, world.FixedDelta);

                int riders = 0, exits = 0;
                for (int i = 0; i < players; i++)
                {
                    if (characters.States[i].Parent == deck) riders |= 1 << i;
                    for (int j = 0; j < characters.StatefulCount(i); j++)
                        if (characters.StatefulAt(i, j).State == HitState.Exit) exits |= 1 << i;
                }
                samples[tick] = new Sample(world.Digest(), controller.Digest(), seed, world.Bodies[deck].Pose.pos.x, riders, exits);
            }

            corrections = 0;
            for (int now = 0; now < ticks + delay; now++)
            {
                int late = now - delay;
                int sender = late - (late < secondJump ? firstJump : secondJump);
                if (sender >= 0 && sender < players)
                {
                    commands[late * players + sender].Buttons = PlatformerButtons.Jump;
                    if (late < now)
                    {
                        var predicted = samples[late];
                        ref var before = ref history[late % history.Length];
                        world.Restore(before.Physics.Ptr);
                        characters.Restore(before.Characters);
                        if (!controller.Restore(before.Controller)) throw new InvalidOperationException("The player roster changed");
                        seed = before.Seed;
                        for (int t = late; t < Math.Min(now, ticks); t++) Advance(t);
                        if (samples[late] != predicted) corrections++;
                    }
                }
                if (now < ticks) Advance(now);
            }
            return samples;
        }
        finally
        {
            foreach (ref var frame in history.AsSpan())
            {
                frame.Controller.Dispose();
                frame.Characters.Dispose();
                frame.Physics.Dispose();
            }
            context.Dispose();
            controller.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }
}

public class PlatformRollbackTests
{
    [Theory]
    [InlineData(1, 1)]
    [InlineData(4, 6)]
    [InlineData(8, 17)]
    [InlineData(2, 100)]
    public void LateJumpsMatchEveryOnTimeTick(int players, int delay)
    {
        var straight = PlatformRollback.Run(players, 0, out int none);
        var replay = PlatformRollback.Run(players, delay, out int corrections);
        Assert.Equal(0, none);
        Assert.Equal(players * 2, corrections);
        Assert.Equal(straight, replay);
        Assert.True(replay[^1].DeckX > 2f);
        int riders = (1 << players) - 1;
        Assert.Equal(riders, replay[80].Riders);
        for (int i = 0; i < players; i++)
        {
            riders &= ~(1 << i);
            Assert.Equal(riders, replay[12 + i].Riders);
            Assert.Equal(riders, replay[92 + i].Riders);
            Assert.Contains(replay, frame => (frame.Exits & (1 << i)) != 0);
        }
    }
}
