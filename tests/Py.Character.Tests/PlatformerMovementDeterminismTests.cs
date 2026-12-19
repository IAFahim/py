using System.Runtime.InteropServices;
using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe sealed class MovementCourse : IDisposable
{
    public PlatformerScene S = new PlatformerScene();
    public Buf<RopeAnchor> BodyAnchors = new Buf<RopeAnchor>(4);
    public CharacterContext* Contexts;
    public int Workers;
    public int Count;
    public int TickIndex;
    public int Platform;
    public int Ship;
    public int Crate;
    public int[] ModesSeen = new int[16];
    public int AnchoredTicks;

    public MovementCourse(int count, int workers)
    {
        Count = count;
        Workers = workers;
        Contexts = (CharacterContext*)NativeMemory.AllocZeroed((nuint)(sizeof(CharacterContext) * workers));
        for (int i = 0; i < workers; i++) Contexts[i] = CharacterContext.Create(32, i);
        S.Floor();
        Platform = S.R.Box(new V3(0f, 1.5f, 6f), Q.Identity, new V3(8f, 3f, 2f), Motion3.Kinematic, true);
        Ship = S.R.Box(new V3(-8f, 10f, 0f), Q.Identity, new V3(4f, 1f, 2f), Motion3.Kinematic);
        Crate = S.R.Box(new V3(4f, 9f, -6f), Q.Identity, new V3(1f, 1f, 1f), Motion3.Dynamic, false, 3f);
        var rot = M.AxisAngle(V3.Right, 20f * M.DegToRad);
        int ramp = S.R.World.Shapes.AddBox(default, new V3(3f, 0.5f, 8f), Q.Identity);
        S.R.World.AddStatic(ramp, new Pose(rot, new V3(10f, 1.5f, 0f)), Filter.Default);
        S.Static(new V3(0f, 2f, -12f), new V3(10f, 1f, 3f));
        S.R.Sync();
        BodyAnchors.Add(new RopeAnchor { Body = Ship, Point = new V3(0f, -0.5f, 0f) });
        BodyAnchors.Add(new RopeAnchor { Body = Crate, Point = new V3(0f, -0.5f, 0f) });
        BodyAnchors.Add(new RopeAnchor { Body = -1, Point = new V3(8f, 9f, 8f) });
        ref var p = ref S.P.Params;
        p.StandShape = S.R.Capsule;
        p.CrouchShape = S.CrouchShape;
        int side = (int)MathF.Ceiling(MathF.Sqrt(count));
        for (int i = 0; i < count; i++)
        {
            int c = S.Add(new V3((i % side - side * 0.5f) * 2.2f, (i % 4 == 1) ? 10f + (i % 3) : 0.1f, (i / side - side * 0.5f) * 2.2f + 2f));
            S.R.P(c).Mass = 60f;
        }
    }

    public PlatformerEnv Env => PlatformerEnv.From(S.Volumes, S.Pads, S.Anchors, BodyAnchors);

    public void SetInputs()
    {
        int t = TickIndex;
        ref var pm = ref S.R.Mot(Platform);
        pm.Linear = new V3(2f * M.Sin(t * 0.03f), 0.5f * M.Sin(t * 0.05f), 0f);
        pm.Angular = new V3(0f, 0.2f * M.Sin(t * 0.02f), 0f);
        S.R.Mot(Ship).Linear = new V3(1.5f * M.Cos(t * 0.01f), 0f, 0.5f * M.Sin(t * 0.013f));
        for (int i = 0; i < Count; i++)
        {
            float a = i * 0.7f + t * 0.017f;
            ref var input = ref S.In(i);
            var move = new V3(M.Sin(a), 0f, M.Cos(a));
            if (i % 4 == 0)
            {
                var to = S.R.BodyOf(Platform).Pose.Apply(new V3(0.8f * M.Sin(t * 0.04f + i) * 3f, 0f, -1.5f)) - S.S(i).Pose.pos;
                move = M.NormalizeSafe(new V3(to.x, 0f, to.z), V3.Forward);
                if (S.St(i).Mode == PlatformerMode.LedgeHang) move = new V3(M.Sin(t * 0.05f + i), 0f, 0f);
            }
            input.Move = M.ClampLength(move, 1f);
            var b = PlatformerButtons.None;
            if ((t + i * 7) % 50 < (i % 4 == 1 ? 40 : 3)) b |= PlatformerButtons.Jump;
            if ((t + i * 13) % 47 == 0) b |= PlatformerButtons.Roll;
            if ((t + i) % 61 == 0) b |= PlatformerButtons.Interact;
            if ((t + i * 3) % 97 < 4) b |= PlatformerButtons.Crouch;
            input.Buttons = b;
        }
    }

    public void Step()
    {
        SetInputs();
        S.R.PhysicsStep();
        S.P.Tick(ref S.R.World, ref S.R.System, ref S.R.Context, Env, Rig.Dt);
        S.R.World.UpdateBroadphase();
        TickIndex++;
        Count0();
    }

    public void StepThreaded()
    {
        SetInputs();
        S.R.PhysicsStep();
        ref var sys = ref S.R.System;
        sys.BeginTick(S.R.World);
        var env = Env;
        int per = (Count + Workers - 1) / Workers;
        var self = this;
        Parallel.For(0, Workers, c =>
        {
            int s0 = Math.Min(self.Count, c * per), s1 = Math.Min(self.Count, s0 + per);
            self.S.P.UpdateRange(ref self.S.R.World, ref self.S.R.System, ref self.Contexts[c], env, s0, s1, Rig.Dt);
        });
        sys.ApplyDeferredOrdered(ref S.R.World, Contexts, Workers);
        Parallel.For(0, Workers, c =>
        {
            int s0 = Math.Min(self.Count, c * per), s1 = Math.Min(self.Count, s0 + per);
            self.S.P.ApplyShapes(ref self.S.R.World, self.S.R.System, s0, s1);
        });
        sys.WriteBack(ref S.R.World);
        S.R.World.UpdateBroadphase();
        TickIndex++;
        Count0();
    }

    void Count0()
    {
        for (int i = 0; i < Count; i++)
        {
            ModesSeen[(int)S.St(i).Mode]++;
            if (S.St(i).Anchored) AnchoredTicks++;
        }
    }

    public ulong Digest()
    {
        ulong h = S.P.Digest();
        ref var sys = ref S.R.System;
        for (int i = 0; i < sys.Count; i++)
        {
            ref var b = ref sys.States.Ptr[i];
            h = Mix(h, b.Pose.pos);
            h = Mix(h, b.RelativeVelocity);
            h = Mix(h, b.Pose.rot.x);
            h = Mix(h, b.Pose.rot.w);
            h = (h ^ (ulong)S.R.BodyOf(S.R.Body(i)).Shape) * 1099511628211UL;
        }
        ref var w = ref S.R.World;
        for (int k = 0; k < w.Bodies.Length; k++)
        {
            h = Mix(h, w.Bodies.Ptr[k].Pose.pos);
            h = Mix(h, w.Motions.Ptr[k].Linear);
            h = Mix(h, w.Motions.Ptr[k].Angular);
        }
        return h;
    }

    static ulong Mix(ulong h, float f) => (h ^ *(uint*)&f) * 1099511628211UL;

    static ulong Mix(ulong h, V3 v) => Mix(Mix(Mix(h, v.x), v.y), v.z);

    public void Dispose()
    {
        for (int i = 0; i < Workers; i++) Contexts[i].Dispose();
        NativeMemory.Free(Contexts);
        BodyAnchors.Dispose();
        S.Dispose();
    }
}

public unsafe class PlatformerMovementDeterminismTests
{
    const int Characters = 40;
    const int Ticks = 600;

    static ulong Run(out MovementCourseStats stats)
    {
        using var c = new MovementCourse(Characters, 1);
        for (int i = 0; i < Ticks; i++) c.Step();
        stats = new MovementCourseStats { Modes = c.ModesSeen, Anchored = c.AnchoredTicks, Crate = c.S.R.BodyOf(c.Crate).Pose.pos };
        for (int i = 0; i < Characters; i++)
        {
            var p = c.S.S(i).Pose.pos;
            Assert.True(float.IsFinite(p.x) && float.IsFinite(p.y) && float.IsFinite(p.z) && p.y > -1.5f && p.y < 40f && MathF.Abs(p.x) < 90f && MathF.Abs(p.z) < 90f, $"character {i} at ({p.x}, {p.y}, {p.z})");
        }
        return c.Digest();
    }

    public struct MovementCourseStats
    {
        public int[] Modes;
        public int Anchored;
        public V3 Crate;
    }

    [Fact]
    public void CourseTwiceIsBitIdenticalAndUsesTheNewMoves()
    {
        ulong a = Run(out var stats);
        ulong b = Run(out _);
        Assert.Equal(a, b);
        var seen = new System.Text.StringBuilder();
        for (int m = 0; m <= (int)PlatformerMode.Roll; m++) seen.Append($"{(PlatformerMode)m}={stats.Modes[m]} ");
        seen.Append($"anchored={stats.Anchored} crate=({stats.Crate.x}, {stats.Crate.y}, {stats.Crate.z})");
        foreach (var m in new[] { PlatformerMode.Glide, PlatformerMode.Roll, PlatformerMode.Rope, PlatformerMode.LedgeHang })
            Assert.True(stats.Modes[(int)m] > 0, seen.ToString());
        Assert.True(stats.Anchored > 0, seen.ToString());
    }

    [Fact]
    public void FourThreadsGiveTheSameResultAsOne()
    {
        ulong a = Run(out _);
        using var c = new MovementCourse(Characters, 4);
        for (int i = 0; i < Ticks; i++) c.StepThreaded();
        Assert.Equal(a, c.Digest());
    }

    [Fact]
    public void CaptureAndRestoreReplaysBitIdentically()
    {
        using var c = new MovementCourse(Characters, 1);
        for (int i = 0; i < 250; i++) c.Step();
        ref var w = ref c.S.R.World;
        byte* buf = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
        w.Capture(buf);
        var chars = new CharacterSnapshot { States = new Buf<CharacterState>(64), Props = new Buf<CharacterProperties>(64), Stateful = new Buf<StatefulHit>(512), StatefulCounts = new Buf<int>(64), Platforms = new Buf<TrackedTransform>(4), RestStates = new Buf<CharacterRestState>(64) };
        c.S.R.System.Save(ref chars);
        var states = new Buf<PlatformerState>(64);
        c.S.P.Save(ref states);
        int tick = c.TickIndex;
        for (int i = 0; i < 200; i++) c.Step();
        ulong a = c.Digest();
        w.Restore(buf);
        c.S.R.System.Restore(chars);
        Assert.True(c.S.P.Restore(states));
        c.TickIndex = tick;
        c.S.R.World.UpdateBroadphase();
        for (int i = 0; i < 200; i++) c.Step();
        Assert.Equal(a, c.Digest());
        states.Dispose();
        chars.Dispose();
        NativeMemory.AlignedFree(buf);
    }

    [Fact]
    public void WarmTicksAllocateNothing()
    {
        using var c = new MovementCourse(Characters, 1);
        for (int i = 0; i < 150; i++) c.Step();
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 150; i++) c.Step();
        long after = GC.GetAllocatedBytesForCurrentThread();
        Assert.Equal(0L, after - before);
    }
}
