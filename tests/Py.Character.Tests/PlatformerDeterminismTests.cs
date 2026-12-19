using System.Runtime.InteropServices;
using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe sealed class PlatformerCourse : IDisposable
{
    public PlatformerScene S = new PlatformerScene();
    public CharacterContext* Contexts;
    public int Workers;
    public int Count;
    public int TickIndex;

    public PlatformerCourse(int count, int workers)
    {
        Count = count;
        Workers = workers;
        Contexts = (CharacterContext*)NativeMemory.AllocZeroed((nuint)(sizeof(CharacterContext) * workers));
        for (int i = 0; i < workers; i++) Contexts[i] = CharacterContext.Create(32, i);
        S.Floor();
        S.Static(new V3(12f, 1.5f, 0f), new V3(2f, 3f, 16f));
        S.Static(new V3(-12f, 2f, 0f), new V3(2f, 4f, 16f), 1);
        S.Static(new V3(0f, 2f, 12f), new V3(16f, 1f, 3f));
        S.Static(new V3(0f, 5f, -14f), new V3(30f, 10f, 1f));
        S.Static(new V3(6f, -0.4f, 6f), new V3(2f, 1f, 2f), 2);
        S.Volumes.Water.Add(new WaterVolume { Region = new Aabb(new V3(-8f, -1f, -8f), new V3(-3f, 1.2f, -3f)), Up = V3.Up, Surface = 1.2f, Density = 1000f, Filter = Filter.Default });
        S.Volumes.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = new Aabb(new V3(3f, -1f, -9f), new V3(9f, 6f, -4f)), Gravity = new V3(0f, -10f, 0f), Filter = Filter.Default });
        S.Pads.Add(new JumpPad { Region = new Aabb(new V3(-6f, -0.1f, 5f), new V3(-4f, 0.5f, 7f)), Velocity = new V3(0f, 14f, 3f) });
        S.Anchors.Add(new V3(0f, 9f, -5f));
        S.Anchors.Add(new V3(-5f, 9f, 5f));
        ref var p = ref S.P.Params;
        p.ClimbTag = 1;
        p.JumpPadTag = 2;
        p.StandShape = S.R.Capsule;
        p.CrouchShape = S.CrouchShape;
        int side = (int)MathF.Ceiling(MathF.Sqrt(count));
        for (int i = 0; i < count; i++)
            S.Add(new V3((i % side - side * 0.5f) * 2.2f, 0.2f + (i % 3) * 0.7f, (i / side - side * 0.5f) * 2.2f));
    }

    public void SetInputs()
    {
        int t = TickIndex;
        for (int i = 0; i < Count; i++)
        {
            float a = i * 0.7f + t * 0.021f;
            ref var input = ref S.In(i);
            input.Move = new V3(M.Sin(a), 0f, M.Cos(a)) * (0.4f + 0.6f * ((i & 3) / 3f));
            input.Look = (i & 1) == 0 ? default : new V3(M.Cos(a), 0f, -M.Sin(a));
            var b = PlatformerButtons.None;
            if ((t + i * 7) % 37 < 3) b |= PlatformerButtons.Jump;
            if ((t + i * 3) % 89 < 12) b |= PlatformerButtons.Crouch;
            if ((t + i * 5) % 61 == 0) b |= PlatformerButtons.Dash;
            if ((t + i) % 71 == 0) b |= PlatformerButtons.Interact;
            int f = (t + i * 11) % 400;
            if (f == 150 || f == 210) b |= PlatformerButtons.Fly;
            input.Buttons = b;
        }
    }

    public void Step()
    {
        SetInputs();
        S.R.PhysicsStep();
        S.P.Tick(ref S.R.World, ref S.R.System, ref S.R.Context, S.Env, Rig.Dt);
        S.R.World.UpdateBroadphase();
        TickIndex++;
    }

    public void StepBackend()
    {
        SetInputs();
        S.R.IntegrateDynamics(Rig.Dt);
        S.R.IntegrateKinematics(Rig.Dt);
        var env = new QueriesCharacterWorld<WrappedWorldQueries>(new WrappedWorldQueries(S.R.W), S.R.Sys);
        var writer = new WorldBodyWriter(S.R.W);
        S.R.System.UpdatePlatforms(ref env);
        S.P.Tick(ref env, ref writer, ref S.R.System, ref S.R.Context, S.Env, S.R.World.Materials, Rig.Dt);
        S.R.World.UpdateBroadphase();
        TickIndex++;
    }

    public void StepThreaded()
    {
        SetInputs();
        S.R.PhysicsStep();
        ref var sys = ref S.R.System;
        sys.BeginTick(S.R.World);
        var env = S.Env;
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
    }

    public ulong Digest()
    {
        ulong h = S.P.Digest();
        ref var sys = ref S.R.System;
        for (int i = 0; i < sys.Count; i++)
        {
            ref var b = ref sys.States.Ptr[i];
            h = Mix(h, b.Pose.pos.x);
            h = Mix(h, b.Pose.pos.y);
            h = Mix(h, b.Pose.pos.z);
            h = Mix(h, b.Pose.rot.x);
            h = Mix(h, b.Pose.rot.y);
            h = Mix(h, b.Pose.rot.z);
            h = Mix(h, b.Pose.rot.w);
            h = Mix(h, b.RelativeVelocity.x);
            h = Mix(h, b.RelativeVelocity.y);
            h = Mix(h, b.RelativeVelocity.z);
            h = (h ^ (ulong)(b.IsGrounded ? 1 : 0)) * 1099511628211UL;
            h = (h ^ (ulong)S.R.BodyOf(S.R.Body(i)).Shape) * 1099511628211UL;
        }
        return h;
    }

    static ulong Mix(ulong h, float f) => (h ^ *(uint*)&f) * 1099511628211UL;

    public int[] ModesSeen = new int[13];

    public void CountModes()
    {
        for (int i = 0; i < Count; i++) ModesSeen[(int)S.St(i).Mode]++;
    }

    public void Dispose()
    {
        for (int i = 0; i < Workers; i++) Contexts[i].Dispose();
        NativeMemory.Free(Contexts);
        S.Dispose();
    }
}

public unsafe class PlatformerDeterminismTests
{
    const int Characters = 48;
    const int Ticks = 600;

    static ulong Run(out int[] modes)
    {
        using var c = new PlatformerCourse(Characters, 1);
        for (int i = 0; i < Ticks; i++)
        {
            c.Step();
            c.CountModes();
        }
        modes = c.ModesSeen;
        for (int i = 0; i < Characters; i++)
        {
            var p = c.S.S(i).Pose.pos;
            Assert.True(p.y > -1.5f && p.y < 20f && MathF.Abs(p.x) < 60f && MathF.Abs(p.z) < 60f, $"character {i} at ({p.x}, {p.y}, {p.z})");
        }
        return c.Digest();
    }

    [Fact]
    public void CourseTwiceIsBitIdenticalAndVisitsEveryMode()
    {
        ulong a = Run(out var modes);
        ulong b = Run(out _);
        Assert.Equal(a, b);
        var seen = new System.Text.StringBuilder();
        for (int m = 0; m < modes.Length; m++) seen.Append($"{(PlatformerMode)m}={modes[m]} ");
        foreach (var m in new[] { PlatformerMode.Ground, PlatformerMode.Air, PlatformerMode.Crouch, PlatformerMode.Dash, PlatformerMode.Swim, PlatformerMode.Fly, PlatformerMode.Rope, PlatformerMode.Climb })
            Assert.True(modes[(int)m] > 0, seen.ToString());
    }

    [Fact]
    public void FourThreadsGiveTheSameResultAsOne()
    {
        ulong a = Run(out _);
        using var c = new PlatformerCourse(Characters, 4);
        for (int i = 0; i < Ticks; i++) c.StepThreaded();
        Assert.Equal(a, c.Digest());
    }

    [Fact]
    public void CaptureAndRestoreReplaysBitIdentically()
    {
        using var c = new PlatformerCourse(Characters, 1);
        for (int i = 0; i < 200; i++) c.Step();
        ref var w = ref c.S.R.World;
        byte* buf = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
        w.Capture(buf);
        var chars = new CharacterSnapshot { States = new Buf<CharacterState>(64), Props = new Buf<CharacterProperties>(64), Stateful = new Buf<StatefulHit>(512), StatefulCounts = new Buf<int>(64), Platforms = new Buf<TrackedTransform>(4), RestStates = new Buf<CharacterRestState>(64) };
        c.S.R.System.Save(ref chars);
        var states = new Buf<PlatformerState>(64);
        c.S.P.Save(ref states);
        int tick = c.TickIndex;
        for (int i = 0; i < 150; i++) c.Step();
        ulong a = c.Digest();
        w.Restore(buf);
        c.S.R.System.Restore(chars);
        c.S.P.Restore(states);
        c.TickIndex = tick;
        c.S.R.World.UpdateBroadphase();
        for (int i = 0; i < 150; i++) c.Step();
        Assert.Equal(a, c.Digest());
        states.Dispose();
        chars.Dispose();
        NativeMemory.AlignedFree(buf);
    }

    [Fact]
    public void WarmTicksAllocateNothing()
    {
        using var c = new PlatformerCourse(Characters, 1);
        for (int i = 0; i < 120; i++) c.Step();
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 120; i++) c.Step();
        long after = GC.GetAllocatedBytesForCurrentThread();
        Assert.Equal(0L, after - before);
    }
}
