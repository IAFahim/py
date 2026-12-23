using System;
using Py.Character;

namespace Py.Tour;

public sealed unsafe class PlatformerScene : IDisposable
{
    public World World;
    public CharacterSystem Characters;
    public CharacterContext Context;
    public PlatformerSystem Moves;
    public VolumeSet Volumes;
    public Buf<JumpPad> Pads;
    public Buf<V3> Anchors;
    readonly int capsule;

    public PlatformerScene(float floor = 0f)
    {
        World = World.Create(32);
        World.FixedDelta = Scenes.Dt;
        Characters = CharacterSystem.Create();
        Context = CharacterContext.Create();
        Moves = PlatformerSystem.Create();
        Volumes = VolumeSet.Create();
        Pads = new Buf<JumpPad>(4);
        Anchors = new Buf<V3>(4);
        capsule = World.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        Block(new V3(0f, floor - 0.5f, 0f), new V3(200f, 1f, 200f));
    }

    public void Block(V3 center, V3 size)
    {
        int shape = World.Shapes.AddBox(V3.Zero, size * 0.5f, Q.Identity);
        World.AddStatic(shape, new Pose(Q.Identity, center), Filter.Default);
        World.UpdateBroadphase();
    }

    public int Hero(V3 at)
    {
        int c = Characters.Add(ref World, capsule, new Pose(Q.Identity, at), Filter.Default, CharacterProperties.Default);
        Moves.Add(V3.Up);
        World.UpdateBroadphase();
        return c;
    }

    public ref PlatformerInput In(int c) => ref Moves.Inputs.Ptr[c];

    public PlatformerMode Mode(int c) => Moves.States.Ptr[c].Mode;

    public ref CharacterState S(int c) => ref Characters.States.Ptr[c];

    public void Step()
    {
        Moves.Tick(ref World, ref Characters, ref Context, PlatformerEnv.From(Volumes, Pads, Anchors), Scenes.Dt);
        World.Step();
    }

    public void Run(int ticks)
    {
        for (int i = 0; i < ticks; i++) Step();
    }

    public void Press(int c, PlatformerButtons b)
    {
        In(c).Buttons |= b;
        Step();
        In(c).Buttons &= ~b;
    }

    public void Dispose()
    {
        Anchors.Dispose();
        Pads.Dispose();
        Volumes.Dispose();
        Moves.Dispose();
        Context.Dispose();
        Characters.Dispose();
        World.Dispose();
    }
}

public static class Platformer
{
    public static void Run(Stop stop)
    {
        Jumps(stop);
        Dash(stop);
        WallRun(stop);
        Ledge(stop);
        JumpPad(stop);
        Rope(stop);
    }

    static float Peak(int airJumps, int hold)
    {
        using var s = new PlatformerScene();
        int c = s.Hero(V3.Zero);
        s.Run(5);
        float peak = 0f;
        s.In(c).Buttons = PlatformerButtons.Jump;
        for (int i = 0; i < 150; i++)
        {
            if (i == hold) s.In(c).Buttons = PlatformerButtons.None;
            if (airJumps > 0 && i == 30) s.In(c).Buttons = PlatformerButtons.Jump;
            if (airJumps > 0 && i == 31) s.In(c).Buttons = PlatformerButtons.None;
            s.Step();
            peak = MathF.Max(peak, s.S(c).Pose.pos.y);
        }

        return peak;
    }

    static void Jumps(Stop stop)
    {
        float tap = Peak(0, 1), held = Peak(0, 30), twice = Peak(1, 1);
        stop.Line($"jumps: a tap rises {tap:0.00} m, holding the button {held:0.00} m, a second jump in the air {twice:0.00} m");
        stop.Check(held > tap + 0.5f && twice > tap + 1f, "holding jump goes higher than a tap, and the air jump adds height");
    }

    static void Dash(Stop stop)
    {
        using var s = new PlatformerScene();
        int c = s.Hero(V3.Zero);
        s.Run(5);
        float z0 = s.S(c).Pose.pos.z;
        s.Press(c, PlatformerButtons.Dash);
        bool dashing = s.Mode(c) == PlatformerMode.Dash;
        int ticks = 1;
        while (s.Mode(c) == PlatformerMode.Dash && ticks < 120)
        {
            s.Step();
            ticks++;
        }

        float covered = s.S(c).Pose.pos.z - z0;
        var p = s.Moves.Params;
        stop.Line($"dash: {covered:0.00} m in {ticks} ticks from a standstill (set to {p.DashSpeed:0} m/s for {p.DashDuration:0.00} s), then back to {M.Length(s.S(c).RelativeVelocity):0.0} m/s");
        stop.Check(dashing && MathF.Abs(covered - p.DashSpeed * p.DashDuration) < 0.3f, "the dash covers its set distance in a straight line");
    }

    static void WallRun(Stop stop)
    {
        using var s = new PlatformerScene();
        s.Block(new V3(1.5f, 5f, 0f), new V3(1f, 10f, 60f));
        int c = s.Hero(new V3(0.2f, 0f, -25f));
        s.In(c).Move = V3.Forward;
        s.Run(40);
        s.Press(c, PlatformerButtons.Jump);
        int running = 0;
        float high = 0f;
        for (int i = 0; i < 35; i++)
        {
            s.Step();
            if (s.Mode(c) == PlatformerMode.WallRun) running++;
            high = MathF.Max(high, s.S(c).Pose.pos.y);
        }

        float x = s.S(c).Pose.pos.x;
        s.Press(c, PlatformerButtons.Jump);
        bool off = s.Mode(c) == PlatformerMode.Air;
        s.Run(15);
        float away = x - s.S(c).Pose.pos.x;
        stop.Line($"wall run: ran along a wall for {running} ticks at up to {high:0.0} m, then a wall jump threw the character {away:0.0} m away from it");
        stop.Check(running >= 25 && off && away > 1f, "the character runs along the wall and jumps off it");
    }

    static void Ledge(Stop stop)
    {
        using var s = new PlatformerScene();
        s.Block(new V3(0f, 1.5f, 3f), new V3(6f, 3f, 2f));
        int c = s.Hero(new V3(0f, 0f, 0.5f));
        s.Run(3);
        s.In(c).Move = V3.Forward;
        s.Press(c, PlatformerButtons.Jump);
        int t = 0;
        for (; t < 60 && s.Mode(c) != PlatformerMode.LedgeHang; t++) s.Step();
        bool hung = s.Mode(c) == PlatformerMode.LedgeHang;
        s.In(c).Move = default;
        s.Run(20);
        float hangY = s.S(c).Pose.pos.y;
        s.Press(c, PlatformerButtons.Jump);
        for (int i = 0; i < 120 && s.Mode(c) == PlatformerMode.LedgeClimb; i++) s.Step();
        s.Run(5);
        var end = s.S(c).Pose.pos;
        stop.Line($"ledge: jumped at a 3 m wall, caught its edge after {t} ticks, hung with feet at {hangY:0.00} m, then climbed onto the top ({end.y:0.00} m)");
        stop.Check(hung && s.S(c).IsGrounded && end.y > 2.95f && end.z > 2.4f, "the character grabs the ledge, hangs still and climbs up onto it");
    }

    static void JumpPad(Stop stop)
    {
        using var s = new PlatformerScene();
        s.Pads.Add(new JumpPad { Region = new Aabb(new V3(-1f, -0.1f, -1f), new V3(1f, 0.5f, 1f)), Velocity = new V3(0f, 15f, 5f) });
        int c = s.Hero(V3.Zero);
        float peak = 0f;
        for (int i = 0; i < 90; i++)
        {
            s.Step();
            peak = MathF.Max(peak, s.S(c).Pose.pos.y);
        }

        float expected = 15f * 15f / (2f * 30f);
        stop.Line($"jump pad launching at 15 m/s up and 5 m/s forward: peak {peak:0.00} m ({expected:0.00} m is the ballistic height under the characters' 30 m/s² game gravity), landed {s.S(c).Pose.pos.z:0.0} m ahead");
        stop.Check(MathF.Abs(peak - expected) < 0.4f && s.S(c).Pose.pos.z > 4f, "the pad launches along its velocity to the height physics predicts");
    }

    static void Rope(Stop stop)
    {
        using var s = new PlatformerScene(-50f);
        var anchor = new V3(0f, 10f, 0f);
        s.Anchors.Add(anchor);
        int c = s.Hero(new V3(-6f, 6f, 0f));
        s.Press(c, PlatformerButtons.Interact);
        bool grabbed = s.Mode(c) == PlatformerMode.Rope;
        float far = -10f;
        for (int i = 0; i < 80; i++)
        {
            s.Step();
            far = MathF.Max(far, s.S(c).Pose.pos.x);
        }

        int guard = 0;
        while (!(s.S(c).Pose.pos.x > -0.5f && s.S(c).RelativeVelocity.x > 0f) && guard++ < 600) s.Step();
        float speed = s.S(c).RelativeVelocity.x;
        s.Press(c, PlatformerButtons.Interact);
        bool let = s.Mode(c) == PlatformerMode.Air;
        float after = s.S(c).RelativeVelocity.x;
        float x = s.S(c).Pose.pos.x;
        s.Run(30);
        stop.Line($"rope: grabbed an anchor 10 m up, swung out to x = {far:0.0} m, let go at {speed:0.00} m/s and left the rope at {after:0.00} m/s, flying {s.S(c).Pose.pos.x - x:0.0} m in half a second");
        stop.Check(grabbed && far > 4f && let && speed > 2f && MathF.Abs(after - speed) < 0.01f, "the swing keeps its momentum when the character lets go");
    }
}
