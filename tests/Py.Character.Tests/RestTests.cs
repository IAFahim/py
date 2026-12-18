using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class RestTests
{
    static readonly V3 Floor = new V3(0f, -0.5f, 0f);
    static readonly V3 Big = new V3(200f, 1f, 200f);

    sealed class Scene : IDisposable
    {
        public Rig R = new Rig();
        public Buf<BasicInput> Inputs = new Buf<BasicInput>(8);
        public BasicRules Rules;

        public Scene(bool rest)
        {
            Rules = BasicRules.Create(Inputs);
            R.System.Rest.Enabled = rest;
            R.Box(Floor, Q.Identity, Big, Motion3.Static);
        }

        public int Add(V3 pos)
        {
            int c = R.Character(pos, Q.Identity);
            Inputs.Add(default);
            Rules.Inputs = Inputs;
            return c;
        }

        public long Rests => R.Context.Rests;

        public void Run(int ticks)
        {
            for (int i = 0; i < ticks; i++) R.Tick(ref Rules);
        }

        public void Dispose()
        {
            Inputs.Dispose();
            R.Dispose();
        }
    }

    [Fact]
    public void RestIsOffByDefault()
    {
        Assert.False(CharacterRest.Default.Enabled);
        using var s = new Scene(false);
        Assert.False(s.R.System.Rest.Enabled);
        s.Add(default);
        s.Run(40);
        Assert.Equal(0, s.Rests);
    }

    [Fact]
    public void IdleCharacterRestsGroundedWithStayContact()
    {
        using var s = new Scene(true);
        int c = s.Add(default);
        s.Run(10);
        long before = s.Rests;
        s.Run(20);
        Assert.Equal(20, s.Rests - before);
        ref var b = ref s.R.S(c);
        Assert.True(b.IsGrounded);
        Assert.Equal(default, b.RelativeVelocity);
        Near.Eq(b.Pose.pos.y, CharacterConstants.CollisionOffset, 0.002f);
        Assert.Equal(1, s.R.System.StatefulCount(c));
        Assert.Equal(HitState.Stay, s.R.System.StatefulAt(c, 0).State);
    }

    [Fact]
    public void RestingCharacterWakesOnInputAndMatchesNormalSpeed()
    {
        using var rest = new Scene(true);
        using var plain = new Scene(false);
        int a = rest.Add(default), b = plain.Add(default);
        rest.Run(20);
        plain.Run(20);
        Assert.True(rest.Rests > 0);
        rest.Inputs.Ptr[a].Move = V3.Forward;
        plain.Inputs.Ptr[b].Move = V3.Forward;
        long before = rest.Rests;
        rest.Run(60);
        plain.Run(60);
        Assert.Equal(before, rest.Rests);
        Near.Eq(rest.R.S(a).RelativeVelocity, plain.R.S(b).RelativeVelocity, 0.01f);
        Near.Eq(rest.R.S(a).Pose.pos, plain.R.S(b).Pose.pos, 0.02f);
    }

    [Fact]
    public void TeleportedCharacterWakesAndFalls()
    {
        using var s = new Scene(true);
        int c = s.Add(default);
        s.Run(20);
        Assert.True(s.Rests > 0);
        s.R.S(c).Pose.pos = new V3(0f, 3f, 0f);
        long before = s.Rests;
        s.Run(1);
        Assert.Equal(before, s.Rests);
        Assert.False(s.R.S(c).IsGrounded);
        Assert.True(s.R.S(c).Pose.pos.y < 3f);
    }

    [Fact]
    public void JumpWakesRestingCharacter()
    {
        using var s = new Scene(true);
        int c = s.Add(default);
        s.Run(20);
        s.Inputs.Ptr[c].Jump = true;
        s.Run(1);
        s.Inputs.Ptr[c].Jump = false;
        s.Run(5);
        Assert.False(s.R.S(c).IsGrounded);
        Assert.True(s.R.S(c).Pose.pos.y > 0.2f);
    }

    [Fact]
    public void MovingBodyNearbyKeepsCharacterAwake()
    {
        using var s = new Scene(true);
        int c = s.Add(default);
        int box = s.R.Box(new V3(0.95f, 0.6f, 0f), Q.Identity, new V3(0.5f, 0.5f, 0.5f), Motion3.Kinematic);
        s.Run(20);
        Assert.True(s.Rests > 0);
        s.R.Mot(box).Linear = new V3(0.5f, 0f, 0f);
        long before = s.Rests;
        s.Run(5);
        Assert.Equal(before, s.Rests);
        s.R.Mot(box).Linear = default;
        s.Run(10);
        Assert.True(s.Rests > before);
    }

    [Fact]
    public void StaticChangeWakesRestingCharacter()
    {
        using var s = new Scene(true);
        s.Add(default);
        s.Run(20);
        s.R.Box(new V3(30f, 0.5f, 30f), Q.Identity, V3.One, Motion3.Static);
        long before = s.Rests;
        s.Run(1);
        Assert.Equal(before, s.Rests);
    }

    [Fact]
    public void CharacterOnKinematicGroundNeverRests()
    {
        using var s = new Scene(true);
        s.R.Box(new V3(20f, 0.25f, 0f), Q.Identity, new V3(4f, 0.5f, 4f), Motion3.Kinematic, true);
        s.Add(new V3(20f, 0.5f, 0f));
        s.Run(40);
        Assert.Equal(0, s.Rests);
    }

    [Fact]
    public void RestIsDeterministicAcrossSnapshot()
    {
        using var s = new Scene(true);
        int c = s.Add(default);
        s.Run(8);
        var snap = default(CharacterSnapshot);
        s.R.System.Save(ref snap);
        s.Run(12);
        var first = s.R.S(c);
        int firstFrames = s.R.System.RestStates.Ptr[c].Frames;
        s.R.System.Restore(snap);
        s.R.Sync();
        s.Run(12);
        var second = s.R.S(c);
        int secondFrames = s.R.System.RestStates.Ptr[c].Frames;
        Assert.Equal(first.Pose.pos, second.Pose.pos);
        Assert.Equal(firstFrames, secondFrames);
        snap.Dispose();
    }

    [Fact]
    public void RemoveKeepsRestStateWithItsCharacter()
    {
        using var s = new Scene(true);
        int a = s.Add(default);
        int b = s.Add(new V3(5f, 0f, 0f));
        s.Run(20);
        var moved = s.R.System.RestStates.Ptr[b];
        s.R.System.Remove(a);
        Assert.Equal(1, s.R.System.RestStates.Length);
        Assert.Equal(moved.Frames, s.R.System.RestStates.Ptr[0].Frames);
        Assert.Equal(moved.Pose.pos, s.R.System.RestStates.Ptr[0].Pose.pos);
    }
}
