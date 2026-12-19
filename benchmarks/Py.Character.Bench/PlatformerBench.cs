using System.Diagnostics;
using System.Runtime.InteropServices;
using Py;
using Py.Character;

namespace Py.Character.Bench;

public static unsafe class PlatformerBench
{
    const float Dt = 1f / 60f;
    const int N = Methods.N;

    static World* W;
    static CharacterSystem* Sys;
    static CharacterContext* Ctx;
    static PlatformerSystem* P;
    static VolumeSet volumes;
    static Buf<JumpPad> pads;
    static Buf<V3> anchors;
    static Buf<RopeAnchor> bodyAnchors;
    static int mover;
    static int crate;
    static PlatformerEnv Env;
    static PlatformerRules Rules;
    static PyCharacterWorld CEnv;
    static QueriesCharacterWorld<WorldBodyQueries> QEnv;
    static WorldBodyWriter Writer;
    static Buf<PlatformerState> saved;
    static Buf<PlatformerState> snapshot;
    static CharacterState savedBody;
    static PlatformerState savedState;
    static CharacterProperties savedProps;
    static int count;
    static int crouch;
    static long tick;
    static readonly BasicHit[] Ground = new BasicHit[N];
    static readonly V3[] Points = new V3[N];
    static PlatformerSystem life;

    static void Build(int n)
    {
        count = n;
        W = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
        Sys = (CharacterSystem*)NativeMemory.AllocZeroed((nuint)sizeof(CharacterSystem));
        Ctx = (CharacterContext*)NativeMemory.AllocZeroed((nuint)(sizeof(CharacterContext) * 4));
        P = (PlatformerSystem*)NativeMemory.AllocZeroed((nuint)sizeof(PlatformerSystem));
        *W = World.Create(n + 4096);
        *Sys = CharacterSystem.Create(n);
        for (int i = 0; i < 4; i++) Ctx[i] = CharacterContext.Create(32, i);
        *P = PlatformerSystem.Create(n);
        int side = (int)MathF.Ceiling(MathF.Sqrt(n));
        float spacing = 3f;
        float span = side * spacing;
        int floor = W->Shapes.AddBox(default, new V3(span * 0.5f + 20f, 0.5f, span * 0.5f + 20f), Q.Identity);
        W->AddStatic(floor, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
        var climb = Material.Default;
        climb.CustomTags = 1;
        ushort climbMat = W->AddMaterial(climb);
        var pad = Material.Default;
        pad.CustomTags = 2;
        ushort padMat = W->AddMaterial(pad);
        int wall = W->Shapes.AddBox(default, new V3(1f, 1.5f, 0.3f), Q.Identity);
        int block = W->Shapes.AddBox(default, new V3(0.6f, 0.6f, 0.6f), Q.Identity);
        int roof = W->Shapes.AddBox(default, new V3(1f, 0.2f, 1f), Q.Identity);
        int cells = side / 2;
        for (int gx = 0; gx < cells; gx++)
            for (int gz = 0; gz < cells; gz++)
            {
                var c = new V3(-span * 0.5f + (gx + 0.5f) * spacing * 2f + 1.5f, 0f, -span * 0.5f + (gz + 0.5f) * spacing * 2f + 1.5f);
                switch ((gx * 7 + gz * 3) % 6)
                {
                    case 0: W->AddStatic(wall, new Pose(Q.Identity, c + new V3(0f, 1.5f, 0f)), Filter.Default); break;
                    case 1: W->AddStatic(wall, new Pose(Q.Identity, c + new V3(0f, 1.5f, 0f)), Filter.Default, climbMat); break;
                    case 2: W->AddStatic(block, new Pose(Q.Identity, c + new V3(0f, -0.45f, 0f)), Filter.Default, padMat); break;
                    case 3: W->AddStatic(roof, new Pose(Q.Identity, c + new V3(0f, 1.5f, 0f)), Filter.Default); break;
                    case 4: W->AddStatic(block, new Pose(Q.Identity, c + new V3(0f, 0.6f, 0f)), Filter.Default); break;
                }
            }
        volumes = VolumeSet.Create();
        volumes.Water.Add(new WaterVolume { Region = new Aabb(new V3(-span * 0.25f, -1f, -span * 0.25f), new V3(0f, 1.3f, 0f)), Up = V3.Up, Surface = 1.3f, Density = 1000f, Filter = Filter.Default });
        volumes.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = new Aabb(new V3(0f, -1f, 0f), new V3(span * 0.25f, 10f, span * 0.25f)), Gravity = new V3(0f, -12f, 0f), Filter = Filter.Default });
        pads = new Buf<JumpPad>(4);
        pads.Add(new JumpPad { Region = new Aabb(new V3(-2f, -0.1f, -2f), new V3(2f, 0.5f, 2f)), Velocity = new V3(0f, 14f, 0f) });
        anchors = new Buf<V3>(64);
        for (int k = 0; k < 64; k++) anchors.Add(new V3((k % 8 - 4) * span / 8f, 8f, (k / 8 - 4) * span / 8f));
        Env = PlatformerEnv.From(volumes, pads, anchors);
        int box = W->Shapes.AddBox(default, new V3(1f, 1f, 1f), Q.Identity);
        mover = W->AddKinematic(box, new Pose(Q.Identity, new V3(0f, -60f, 0f)), Filter.Default);
        crate = W->AddDynamic(box, new Pose(Q.Identity, new V3(5f, -60f, 0f)), 3f, Filter.Default);
        bodyAnchors = new Buf<RopeAnchor>(4);
        bodyAnchors.Add(new RopeAnchor { Body = mover, Point = new V3(0f, -1f, 0f) });
        int capsule = W->Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        crouch = W->Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 0.7f, 0f), 0.5f);
        P->Params.ClimbTag = 1;
        P->Params.JumpPadTag = 2;
        P->Params.StandShape = capsule;
        P->Params.CrouchShape = crouch;
        for (int i = 0; i < n; i++)
        {
            int x = i % side, z = i / side;
            var pos = new V3(-span * 0.5f + x * spacing + 0.2f, 0.01f, -span * 0.5f + z * spacing + 0.2f);
            Sys->Add(ref *W, capsule, new Pose(M.AxisAngle(V3.Up, i * 0.37f), pos), Filter.Default, CharacterProperties.Default);
            P->Add(V3.Up);
        }
        W->UpdateBroadphase();
        Sys->EnsureMaps(*W);
        CEnv = new PyCharacterWorld(W, Sys);
        saved = new Buf<PlatformerState>(n);
        snapshot = new Buf<PlatformerState>(n);
        life = PlatformerSystem.Create(64);
        for (int i = 0; i < 32; i++) life.Add(V3.Up);
    }

    static void Free()
    {
        life.Dispose();
        saved.Dispose();
        snapshot.Dispose();
        pads.Dispose();
        anchors.Dispose();
        bodyAnchors.Dispose();
        volumes.Dispose();
        P->Dispose();
        for (int i = 0; i < 4; i++) Ctx[i].Dispose();
        Sys->Dispose();
        W->Dispose();
        NativeMemory.Free(P);
        NativeMemory.Free(Ctx);
        NativeMemory.Free(Sys);
        NativeMemory.Free(W);
    }

    static void SetInputs()
    {
        int t = (int)tick;
        for (int i = 0; i < count; i++)
        {
            float a = i * 0.7f + t * 0.021f;
            ref var input = ref P->Inputs.Ptr[i];
            input.Move = new V3(M.Sin(a), 0f, M.Cos(a)) * (0.4f + 0.6f * ((i & 3) / 3f));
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

    static void Step()
    {
        SetInputs();
        P->Tick(ref *W, ref *Sys, ref *Ctx, Env, Dt);
        W->UpdateBroadphase();
        tick++;
    }

    static CharacterStep Begin(int i)
    {
        var s = Sys->StepFor(W, Sys, Ctx, i, Dt);
        savedBody = *s.State;
        savedState = P->States.Ptr[i];
        savedProps = *s.Props;
        Ctx->Hits.Clear();
        Ctx->ProjectionHits.Clear();
        Ctx->HasRegion = false;
        return s;
    }

    static void End(ref CharacterStep s)
    {
        *s.State = savedBody;
        P->States.Ptr[s.Index] = savedState;
        *s.Props = savedProps;
        Ctx->Deferred.Clear();
        Ctx->DeferredStart = 0;
    }

    static int ModeCount(PlatformerMode m)
    {
        int c = 0;
        for (int i = 0; i < count; i++) if (P->States.Ptr[i].Mode == m) c++;
        return c;
    }

    struct Update : IOp { public float Run(int i) { var s = Begin(i); Platformer.Update(ref Rules, ref CEnv, ref s, ref P->States.Ptr[i], P->Inputs.Ptr[i], Rules.Params, Env); float x = s.State->RelativeVelocity.x; End(ref s); return x; } }
    struct Prepare : IOp { public float Run(int i) { var s = Begin(i); Platformer.Prepare(ref s, ref P->States.Ptr[i], Rules.Params, Env, Rules.Base.GravityVector); float y = s.State->GroundingUp.y; End(ref s); return y; } }
    struct GravityAt : IOp { public float Run(int i) => Platformer.GravityAt(Env, Points[i], Filter.Default, new V3(0f, -30f, 0f)).y; }
    struct WaterDepth : IOp { public float Run(int i) { Platformer.WaterDepth(Env, Points[i], Filter.Default, out float d); return d; } }
    struct ApplyShapesKernel : IOp { public float Run(int i) { Platformer.ApplyShapes(W->Bodies.Ptr, Sys->Bodies.Ptr, P->States.Ptr, P->Params.StandShape, P->Params.CrouchShape, 0, count); return W->Bodies.Ptr[Sys->Bodies.Ptr[i]].Shape; } }
    struct DigestKernel : IOp { public float Run(int i) => Platformer.Digest(P->States.Ptr, 0, count) & 0xff; }
    struct EnvFrom : IOp { public float Run(int i) => PlatformerEnv.From(volumes, pads, anchors).AnchorCount; }
    struct EnvFromBodies : IOp { public float Run(int i) => PlatformerEnv.From(volumes, pads, anchors, bodyAnchors).BodyAnchorCount; }
    struct DetectLedge : IOp { public float Run(int i) { var s = Begin(i); bool f = Platformer.DetectLedge(ref Rules, ref CEnv, ref s, s.Position, s.Rotation * V3.Forward, V3.Up, Rules.Params, out var top, out _, out _); End(ref s); return f ? top.y : 0f; } }
    struct SetAnchor : IOp { public float Run(int i) { ref var st = ref P->States.Ptr[i]; var keep = st; Platformer.SetAnchor(ref CEnv, ref st, Points[i], V3.Back, (i & 1) == 0 ? mover : Ground[i].Body); float x = st.LocalAnchor.x; st = keep; return x; } }
    struct FollowAnchor : IOp { public float Run(int i) { ref var st = ref P->States.Ptr[i]; var keep = st; Platformer.SetAnchor(ref CEnv, ref st, Points[i], V3.Back, mover); st.Mode = PlatformerMode.LedgeHang; Platformer.FollowAnchor(ref CEnv, ref st, Dt, out var v); float x = st.Anchor.x + v.x; st = keep; return x; } }
    struct RopeReaction : IOp { public float Run(int i) { var s = Begin(i); float share = Platformer.RopeReaction(ref CEnv, ref s, crate, new V3(5f, -60.5f, 0f), V3.Down, 1f + (i & 7)); End(ref s); return share; } }
    struct StateAt : IOp { public float Run(int i) => PlatformerState.At(Points[i]).Up.x; }
    struct RulesGroundingUp : IOp { public float Run(int i) { var s = Begin(i); Rules.UpdateGroundingUp(ref s); float y = s.State->GroundingUp.y; End(ref s); return y; } }
    struct RulesCanCollide : IOp { public float Run(int i) { var s = Begin(i); bool c = Rules.CanCollideWithHit(ref s, Ground[i]); End(ref s); return c ? 1f : 0f; } }
    struct RulesGroundedOnHit : IOp { public float Run(int i) { var s = Begin(i); bool g = Rules.IsGroundedOnHit(ref CEnv, ref s, Ground[i], GroundingEvaluation.GroundProbing); End(ref s); return g ? 1f : 0f; } }
    struct RulesMovementHit : IOp { public float Run(int i) { var s = Begin(i); var h = CharacterHit.Create(Ground[i], true, true, V3.Forward * 5f); var dir = V3.Forward; float rem = 0.1f; Rules.OnMovementHit(ref CEnv, ref s, ref h, ref dir, ref rem, V3.Forward, 0.05f); End(ref s); return rem + dir.x; } }
    struct RulesMasses : IOp { public float Run(int i) { var s = Begin(i); var a = Methods.MA[i]; var b = Methods.MB[i]; Rules.OverrideDynamicHitMasses(ref s, ref a, ref b, Ground[i]); End(ref s); return a.InvMass; } }
    struct RulesProjectVelocity : IOp { public float Run(int i) { var s = Begin(i); Ctx->ProjectionHits.Add(ProjectionHit.Create(Ground[i], true)); var v = V3.Forward * 6f; bool g = true; var gh = Ground[i]; Rules.ProjectVelocityOnHits(ref s, ref v, ref g, ref gh, V3.Forward); End(ref s); return v.x; } }
    struct RulesGravity : IOp { public float Run(int i) { var s = Begin(i); float y = Rules.Gravity(ref s).y; End(ref s); return y; } }
    struct RulesControl : IOp { public float Run(int i) { var s = Begin(i); Rules.ControlVelocity(ref CEnv, ref s); float x = s.State->RelativeVelocity.x; End(ref s); return x; } }
    struct SystemRules : IOp { public float Run(int i) => P->Rules(Env).Count; }
    struct SystemCreate : IOp { public float Run(int i) { var s = PlatformerSystem.Create(64); int c = s.States.Capacity; s.Dispose(); return c; } }
    struct SystemAddRemove : IOp { public float Run(int i) { int k = life.Add(V3.Up); life.Remove(i & 31); return k; } }
    struct SystemApplyShapes : IOp { public float Run(int i) { P->ApplyShapes(ref *W, *Sys, 0, count); return W->Bodies.Ptr[Sys->Bodies.Ptr[i]].Shape; } }
    struct ApplyShapesBackendKernel : IOp { public float Run(int i) { Platformer.ApplyShapes(ref Writer, Sys->Colliders.Ptr, Sys->Bodies.Ptr, P->States.Ptr, P->Params.StandShape, P->Params.CrouchShape, 0, count); return Sys->Colliders.Ptr[i].Shape; } }
    struct SystemApplyShapesBackend : IOp { public float Run(int i) { P->ApplyShapes(ref Writer, ref *Sys, 0, count); return Sys->Colliders.Ptr[i].Shape; } }
    struct SystemDigest : IOp { public float Run(int i) => P->Digest() & 0xff; }
    struct SystemSave : IOp { public float Run(int i) { P->Save(ref snapshot); return snapshot.Length; } }
    struct SystemRestore : IOp { public float Run(int i) { P->Restore(snapshot); return P->States.Length; } }

    struct SystemUpdateRange : IOp
    {
        public float Run(int i)
        {
            P->Save(ref saved);
            Sys->Save(ref charSnap);
            Sys->BeginRange(0, count);
            P->UpdateRange(ref *W, ref *Sys, ref *Ctx, Env, 0, count, Dt);
            Ctx->ClearDeferred();
            float x = Sys->States.Ptr[0].Pose.pos.x;
            Sys->Restore(charSnap);
            P->Restore(saved);
            return x;
        }
    }

    struct SystemUpdateRangeBackend : IOp
    {
        public float Run(int i)
        {
            P->Save(ref saved);
            Sys->Save(ref charSnap);
            Sys->BeginRange(0, count);
            P->UpdateRange(ref QEnv, ref *Sys, ref *Ctx, Env, W->Materials, 0, count, Dt);
            Ctx->ClearDeferred();
            float x = Sys->States.Ptr[0].Pose.pos.x;
            Sys->Restore(charSnap);
            P->Restore(saved);
            return x;
        }
    }

    struct SystemTickBackend : IOp
    {
        public float Run(int i)
        {
            P->Save(ref saved);
            Sys->Save(ref charSnap);
            P->Tick(ref QEnv, ref Writer, ref *Sys, ref *Ctx, Env, W->Materials, Dt);
            float x = Sys->States.Ptr[0].Pose.pos.x;
            Sys->Restore(charSnap);
            P->Restore(saved);
            Sys->WriteBack(ref *W);
            return x;
        }
    }

    struct SystemTick : IOp
    {
        public float Run(int i)
        {
            P->Save(ref saved);
            Sys->Save(ref charSnap);
            P->Tick(ref *W, ref *Sys, ref *Ctx, Env, Dt);
            float x = Sys->States.Ptr[0].Pose.pos.x;
            Sys->Restore(charSnap);
            P->Restore(saved);
            Sys->WriteBack(ref *W);
            return x;
        }
    }

    static CharacterSnapshot charSnap;

    static double TimeTicks(int workers, int frames)
    {
        long total = 0;
        int per = (count + workers - 1) / workers;
        for (int f = 0; f < frames; f++)
        {
            SetInputs();
            Sys->BeginTick(*W);
            var env = Env;
            long t0 = Stopwatch.GetTimestamp();
            if (workers == 1) P->UpdateRange(ref *W, ref *Sys, ref *Ctx, env, 0, count, Dt);
            else Parallel4(workers, per, env);
            total += Stopwatch.GetTimestamp() - t0;
            Sys->ApplyDeferredOrdered(ref *W, Ctx, workers);
            P->ApplyShapes(ref *W, *Sys, 0, count);
            Sys->WriteBack(ref *W);
            W->UpdateBroadphase();
            tick++;
        }
        return total * 1000.0 / Stopwatch.Frequency / frames;
    }

    static void Parallel4(int workers, int per, PlatformerEnv env)
    {
        Parallel.For(0, workers, c =>
        {
            int s0 = Math.Min(count, c * per), s1 = Math.Min(count, s0 + per);
            P->UpdateRange(ref *W, ref *Sys, ref Ctx[c], env, s0, s1, Dt);
        });
    }

    public static int Run(int n, int frames)
    {
        Console.WriteLine($"py platformer: {n} characters, {frames} frames, {Environment.ProcessorCount} cores, {RuntimeInformation.FrameworkDescription}, {RuntimeInformation.ProcessArchitecture}");
        Build(n);
        for (int i = 0; i < 120; i++) Step();
        var modes = new System.Text.StringBuilder();
        for (int m = 0; m <= (int)PlatformerMode.Roll; m++) modes.Append($"{(PlatformerMode)m} {ModeCount((PlatformerMode)m)}, ");
        Console.WriteLine($"  modes after 120 ticks: {modes}");
        long alloc0 = GC.GetAllocatedBytesForCurrentThread();
        double one = TimeTicks(1, frames);
        long alloc = GC.GetAllocatedBytesForCurrentThread() - alloc0;
        double four = TimeTicks(4, frames);
        long sw0 = Stopwatch.GetTimestamp();
        for (int i = 0; i < frames; i++) Step();
        double whole = (Stopwatch.GetTimestamp() - sw0) * 1000.0 / Stopwatch.Frequency / frames;
        Console.WriteLine($"  Platformer UpdateRange (Platformer.Update + character update): 1 worker {one:F2} ms/tick ({n / one * 1000.0 / 1e6:F2} M updates/s), 4 workers {four:F2} ms/tick; main-thread alloc {alloc} B over {frames} ticks");
        Console.WriteLine($"  PlatformerSystem.Tick + broadphase, 1 worker: {whole:F2} ms/tick");
        charSnap = new CharacterSnapshot { States = new Buf<CharacterState>(n), Props = new Buf<CharacterProperties>(n), Stateful = new Buf<StatefulHit>(n * Sys->StatefulCapacity), StatefulCounts = new Buf<int>(n), Platforms = new Buf<TrackedTransform>(4), RestStates = new Buf<CharacterRestState>(n) };
        Rules = P->Rules(Env);
        QEnv = new QueriesCharacterWorld<WorldBodyQueries>(new WorldBodyQueries(W), Sys);
        Writer = new WorldBodyWriter(W);
        for (int i = 0; i < N; i++)
        {
            var s = Begin(i);
            CharacterUpdate.GroundDetection(ref Rules, ref CEnv, ref s, 0.1f, out var g, out _);
            Ground[i] = g.IsValid ? g : new BasicHit { Body = 0, Position = s.Position, Normal = V3.Up };
            Points[i] = s.Position + V3.Up;
            End(ref s);
        }
        Console.WriteLine($"  {"method",-44} {"ns/op",8} {"ops/s",16} {"alloc",8}");
        long total = 0;
        total += Methods.Measure<Update>("Platformer.Update");
        total += Methods.Measure<Prepare>("Platformer.Prepare");
        total += Methods.Measure<GravityAt>("Platformer.GravityAt");
        total += Methods.Measure<WaterDepth>("Platformer.WaterDepth");
        total += Methods.Measure<ApplyShapesKernel>($"Platformer.ApplyShapes ({n} chars)", 16, 4);
        total += Methods.Measure<DigestKernel>($"Platformer.Digest ({n} states)", 16, 4);
        total += Methods.Measure<EnvFrom>("PlatformerEnv.From");
        total += Methods.Measure<EnvFromBodies>("PlatformerEnv.From (body anchors)");
        total += Methods.Measure<DetectLedge>("Platformer.DetectLedge");
        total += Methods.Measure<SetAnchor>("Platformer.SetAnchor");
        total += Methods.Measure<FollowAnchor>("Platformer.SetAnchor+FollowAnchor");
        total += Methods.Measure<RopeReaction>("Platformer.RopeReaction");
        total += Methods.Measure<StateAt>("PlatformerState.At");
        total += Methods.Measure<RulesGroundingUp>("PlatformerRules.UpdateGroundingUp");
        total += Methods.Measure<RulesCanCollide>("PlatformerRules.CanCollideWithHit");
        total += Methods.Measure<RulesGroundedOnHit>("PlatformerRules.IsGroundedOnHit");
        total += Methods.Measure<RulesMovementHit>("PlatformerRules.OnMovementHit");
        total += Methods.Measure<RulesMasses>("PlatformerRules.OverrideDynamicHitMasses");
        total += Methods.Measure<RulesProjectVelocity>("PlatformerRules.ProjectVelocityOnHits");
        total += Methods.Measure<RulesGravity>("PlatformerRules.Gravity");
        total += Methods.Measure<RulesControl>("PlatformerRules.ControlVelocity");
        total += Methods.Measure<SystemRules>("PlatformerSystem.Rules");
        total += Methods.Measure<SystemCreate>("PlatformerSystem.Create+Dispose", 64, 4);
        total += Methods.Measure<SystemAddRemove>("PlatformerSystem.Add+Remove");
        total += Methods.Measure<SystemApplyShapes>($"PlatformerSystem.ApplyShapes ({n} chars)", 16, 4);
        total += Methods.Measure<ApplyShapesBackendKernel>($"Platformer.ApplyShapes<WorldBodyWriter> ({n} chars)", 16, 4);
        total += Methods.Measure<SystemApplyShapesBackend>($"PlatformerSystem.ApplyShapes<WorldBodyWriter> ({n} chars)", 16, 4);
        total += Methods.Measure<SystemDigest>($"PlatformerSystem.Digest ({n} states)", 16, 4);
        total += Methods.Measure<SystemSave>($"PlatformerSystem.Save ({n} states)", 16, 4);
        total += Methods.Measure<SystemRestore>($"PlatformerSystem.Restore ({n} states)", 16, 4);
        total += Methods.Measure<SystemUpdateRange>($"PlatformerSystem.UpdateRange ({n} chars, +save/restore)", 1, 3);
        total += Methods.Measure<SystemTick>($"PlatformerSystem.Tick ({n} chars, +save/restore)", 1, 3);
        total += Methods.Measure<SystemUpdateRangeBackend>($"PlatformerSystem.UpdateRange<QueriesCharacterWorld> ({n} chars, +save/restore)", 1, 3);
        total += Methods.Measure<SystemTickBackend>($"PlatformerSystem.Tick<QueriesCharacterWorld, WorldBodyWriter> ({n} chars, +save/restore)", 1, 3);
        charSnap.Dispose();
        Free();
        Console.WriteLine($"  allocated during timed method rounds: {total} B (Create+Dispose allocates native memory only)");
        return 0;
    }
}
