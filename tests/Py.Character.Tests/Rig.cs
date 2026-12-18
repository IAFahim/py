using System.Runtime.InteropServices;
using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public enum Motion3 { Static, Kinematic, Dynamic }

public unsafe sealed class Rig : IDisposable
{
    public const float Dt = 0.02f;
    public World* W;
    public CharacterSystem* Sys;
    public CharacterContext* Ctx;
    public DefaultRules Rules = DefaultRules.Create();
    public PyCharacterWorld Env;
    public int Capsule;

    public Rig()
    {
        W = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
        Sys = (CharacterSystem*)NativeMemory.AllocZeroed((nuint)sizeof(CharacterSystem));
        Ctx = (CharacterContext*)NativeMemory.AllocZeroed((nuint)sizeof(CharacterContext));
        *W = World.Create();
        *Sys = CharacterSystem.Create();
        *Ctx = CharacterContext.Create();
        Env = new PyCharacterWorld(W, Sys);
        Capsule = W->Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
    }

    public ref World World => ref *W;
    public ref CharacterSystem System => ref *Sys;
    public ref CharacterContext Context => ref *Ctx;

    public static Q Euler(float xDeg, float yDeg, float zDeg) => M.Normalize(M.EulerXyz(new V3(xDeg, yDeg, zDeg) * M.DegToRad));

    public int Box(V3 pos, Q rot, V3 size, Motion3 motion, bool tracked = false, float mass = 1f)
    {
        int shape = W->Shapes.AddBox(default, size * 0.5f, Q.Identity);
        var pose = new Pose(rot, pos);
        int body = motion switch
        {
            Motion3.Static => W->AddStatic(shape, pose, Filter.Default),
            Motion3.Kinematic => W->AddKinematic(shape, pose, Filter.Default),
            _ => W->AddDynamic(shape, pose, mass, Filter.Default)
        };
        if (tracked) Sys->AddPlatform(*W, body);
        Sync();
        return body;
    }

    public int Character(V3 pos, Q rot) => Character(pos, rot, CharacterProperties.Default);

    public int Character(V3 pos, Q rot, CharacterProperties props)
    {
        int i = Sys->Add(ref *W, Capsule, new Pose(rot, pos), Filter.Default, props);
        Sync();
        return i;
    }

    public void Sync()
    {
        Sys->EnsureMaps(*W);
        Sys->WriteBack(ref *W);
        W->UpdateBroadphase();
    }

    public CharacterStep Step(int i) => Sys->StepFor(W, Sys, Ctx, i, Dt);

    public ref CharacterState S(int i) => ref Sys->States.Ptr[i];

    public ref CharacterProperties P(int i) => ref Sys->Props.Ptr[i];

    public int Body(int i) => Sys->Bodies.Ptr[i];

    public ref Py.Motion Mot(int body) => ref W->Motions.Ptr[body];

    public ref Py.Body BodyOf(int body) => ref W->Bodies.Ptr[body];

    public void BeginFrame()
    {
        Sys->BeginTick(*W);
    }

    public void Init(int i)
    {
        var s = Step(i);
        CharacterUpdate.Initialize(ref Rules, ref Env, ref s, Dt);
    }

    public void Ground(int i)
    {
        var s = Step(i);
        CharacterUpdate.Grounding(ref Rules, ref Env, ref s);
    }

    public void Move(int i)
    {
        var s = Step(i);
        CharacterUpdate.MovementAndDecollisions(ref Rules, ref Env, ref s);
    }

    public void Full(int i)
    {
        var s = Step(i);
        CharacterUpdate.UpdateCharacter(ref Rules, ref Env, ref s);
    }

    public void ApplyDeferred() => Sys->ApplyDeferred(ref *W, ref *Ctx);

    public void MoveToClosestInDirection(int i, V3 dir)
    {
        ref var st = ref S(i);
        var input = new CastInput(Capsule, st.Pose, dir * 1000f, Filter.Default, Body(i));
        Assert.True(W->CastShape(input, out var hit));
        st.Pose.pos += dir * (1000f * hit.Fraction - CharacterConstants.CollisionOffset);
        Sync();
    }

    public void IntegrateKinematics(float dt)
    {
        for (int b = 0; b < W->Bodies.Length; b++)
        {
            ref var body = ref W->Bodies.Ptr[b];
            if (!body.IsAlive || (body.Flags & BodyFlags.Kinematic) == 0 || (body.Flags & BodyFlags.Character) != 0) continue;
            ref var m = ref W->Motions.Ptr[b];
            body.Pose.pos += m.Linear * dt;
            Rotate(ref body.Pose, m, dt);
        }
        Sync();
    }

    static void Rotate(ref Pose pose, in Motion m, float dt)
    {
        var omega = (pose.rot * m.CenterOfMass.rot) * m.Angular;
        float w = M.Length(omega);
        if (w <= 0f) return;
        var com = pose.Apply(m.CenterOfMass.pos);
        var dq = M.AxisAngle(omega / w, w * dt);
        pose.rot = M.Normalize(dq * pose.rot);
        pose.pos = com - pose.rot * m.CenterOfMass.pos;
    }

    public void IntegrateDynamics(float dt)
    {
        for (int b = 0; b < W->Bodies.Length; b++)
        {
            ref var body = ref W->Bodies.Ptr[b];
            if (!body.IsAlive || (body.Flags & (BodyFlags.Kinematic | BodyFlags.Character)) != 0 || !body.IsDynamic) continue;
            ref var m = ref W->Motions.Ptr[b];
            m.Linear = new V3(m.Linear.x, 0f, m.Linear.z) * 0.98f;
            m.Angular *= 0.95f;
            body.Pose.pos += m.Linear * dt;
            Rotate(ref body.Pose, m, dt);
        }
    }

    public void PhysicsStep()
    {
        IntegrateDynamics(Dt);
        IntegrateKinematics(Dt);
        Sys->UpdatePlatforms(*W);
    }

    public void Tick<R>(ref R rules) where R : struct, ICharacterRules
    {
        PhysicsStep();
        Sys->Tick(ref *W, ref rules, ref *Ctx, Dt);
        W->UpdateBroadphase();
    }

    public void Dispose()
    {
        Ctx->Dispose();
        Sys->Dispose();
        W->Dispose();
        NativeMemory.Free(Ctx);
        NativeMemory.Free(Sys);
        NativeMemory.Free(W);
    }
}

public static class Near
{
    public static void Eq(float a, float b, float tol = 0.005f) => Assert.True(MathF.Abs(a - b) < tol, $"{a} != {b} (tol {tol})");

    public static void Eq(V3 a, V3 b, float tol = 0.005f) => Assert.True(MathF.Abs(a.x - b.x) < tol && MathF.Abs(a.y - b.y) < tol && MathF.Abs(a.z - b.z) < tol, $"({a.x}, {a.y}, {a.z}) != ({b.x}, {b.y}, {b.z}) (tol {tol})");

    public static void Eq(Q a, Q b, float tol = 0.005f)
    {
        float d = MathF.Abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
        Assert.True(d > 1f - tol, $"quaternion mismatch {d}");
    }
}
