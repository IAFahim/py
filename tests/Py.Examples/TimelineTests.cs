using System.Runtime.InteropServices;
using Py.Character;
using Xunit;

namespace Py.Examples;

public unsafe class TimelineTests
{
    [Fact]
    public void AHalfSecondGhostPassesTheWallAndNoGhostDoesNot()
    {
        Assert.True(TimelineBlocks.GhostThroughAWall(30) > 3.5f);
        Assert.True(TimelineBlocks.GhostThroughAWall(0) < 2.8f);
    }

    [Fact]
    public void ScopesStackRestoreAndRewind()
    {
        var world = World.Create();
        var scopes = Scopes.Create();
        var saved = Scopes.Create();
        byte* bytes = null;
        try
        {
            int player = TimelineBlocks.AddPlayer(ref world, new V3(0f, 5f, 0f));
            float gravity = world.Motions[player].GravityFactor;
            TimelineBlocks.HalfGravity(ref scopes, 1, player);
            TimelineBlocks.Frozen(ref scopes, 2, player);
            TimelineBlocks.Tick(ref world, ref scopes, player, 0f);
            Assert.Equal(gravity * 0.5f, world.Motions[player].GravityFactor);
            Assert.Equal(Modes.Frozen, world.Bodies[player].Mode);
            bytes = (byte*)NativeMemory.Alloc((nuint)world.SnapshotSize);
            TimelineBlocks.Save(world, scopes, bytes, ref saved);
            scopes.End(2);
            TimelineBlocks.Wind(ref world, player, new V3(1f, 0f, 0f));
            TimelineBlocks.Tick(ref world, ref scopes, player, 5f);
            Assert.Equal(0u, world.Bodies[player].Mode);
            Assert.True(world.Motions[player].Linear.y > 4f);
            ulong after = world.Digest();
            TimelineBlocks.Load(ref world, ref scopes, bytes, saved);
            Assert.Equal(Modes.Frozen, world.Bodies[player].Mode);
            scopes.End(2);
            TimelineBlocks.Wind(ref world, player, new V3(1f, 0f, 0f));
            TimelineBlocks.Tick(ref world, ref scopes, player, 5f);
            Assert.True(world.Motions[player].Linear.y > 4f);
            Assert.Equal(after, world.Digest());
            scopes.End(1);
            TimelineBlocks.Tick(ref world, ref scopes, player, 0f);
            Assert.Equal(gravity, world.Motions[player].GravityFactor);
        }
        finally
        {
            if (bytes != null) NativeMemory.Free(bytes);
            saved.Dispose();
            scopes.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void CharactersJumpGetHeavyAndSlowDown()
    {
        var characters = CharacterSystem.Create(2);
        var scopes = Scopes.Create();
        try
        {
            characters.States.Add(new CharacterState { GroundingUp = new V3(0f, 1f, 0f), RelativeVelocity = new V3(2f, -1f, 0f) });
            characters.Props.Add(new CharacterProperties { Mass = 70f });
            TimelineBlocks.CharacterJump(ref characters, 0, 8f);
            Assert.Equal(new V3(2f, 8f, 0f), characters.States[0].RelativeVelocity);
            TimelineBlocks.Heavy(ref characters, ref scopes, 9, 0, 0);
            Assert.Equal(210f, characters.Props[0].Mass);
            scopes.BeginFloat(9, 0, ScopeSlots.User, ScopeOp.MulFloat, 0.5f);
            scopes.Settle(0);
            Assert.Equal(3f, TimelineBlocks.RunSpeed(scopes, 0, 6f));
            scopes.End(9);
            characters.ResolveScopes(ref scopes, 1);
            Assert.Equal(70f, characters.Props[0].Mass);
            Assert.Equal(6f, TimelineBlocks.RunSpeed(scopes, 0, 6f));
        }
        finally
        {
            scopes.Dispose();
            characters.Dispose();
        }
    }
}
