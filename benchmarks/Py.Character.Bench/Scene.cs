using Py;
using Py.Character;

namespace Py.Character.Bench;

public static unsafe class Scene
{
    const int N = Methods.N;
    const float Dt = 1f / 60f;

    static Program.Bench bench = null!;
    static World* W;
    static CharacterSystem* Sys;
    static CharacterContext* Ctx;
    static BasicRules Rules;
    static PyCharacterWorld Env;
    static QueriesCharacterWorld<WorldBodyQueries> GEnv;
    static WorldBodyQueries BQ;
    static QueriesCharacterWorld<WorldBodyQueries> BEnv;
    static WorldBodyWriter BW;
    static Buf<int> characterOfBody;
    static Buf<int> overlapBodies;
    static DefaultRules Defaults;
    static StepParams Steps;
    static CharacterState saved;
    static int failures;

    static readonly BasicHit[] Ground = new BasicHit[N];
    static readonly CharacterHit[] Wall = new CharacterHit[N];
    static readonly float[] WallDistance = new float[N];
    static readonly V3[] Forward = new V3[N];
    static readonly int[] Body = new int[N];
    static readonly DeferredImpulse[] Impulses = new DeferredImpulse[64];
    static int crate;

    static World life;
    static CharacterSystem lifeSys;
    static int lifeShape;
    static CharacterSnapshot snapshot;

    static CharacterStep Begin(int i)
    {
        var s = Sys->StepFor(W, Sys, Ctx, i, Dt);
        saved = *s.State;
        Ctx->Hits.Clear();
        Ctx->ProjectionHits.Clear();
        Ctx->HasRegion = false;
        return s;
    }

    static void End(ref CharacterStep s)
    {
        *s.State = saved;
        Ctx->Deferred.Clear();
        Ctx->DeferredStart = 0;
    }

    static void Expect(string name, bool ok)
    {
        if (ok) return;
        failures++;
        Console.WriteLine($"  verification failed: {name}");
    }

    static ulong Digest()
    {
        ulong h = 1469598103934665603ul;
        for (int i = 0; i < Sys->Count; i++)
        {
            var b = Sys->States.Ptr[i];
            var bytes = new ReadOnlySpan<byte>(&b, sizeof(CharacterState));
            for (int k = 0; k < bytes.Length; k++) h = (h ^ bytes[k]) * 1099511628211ul;
        }
        return h;
    }

    static void Setup()
    {
        bench = new Program.Bench(N, 1);
        for (int i = 0; i < 60; i++) bench.Step();
        W = bench.W;
        Sys = bench.Sys;
        Ctx = bench.Contexts;
        Rules = bench.Rules;
        Env = new PyCharacterWorld(W, Sys);
        BQ = new WorldBodyQueries(W);
        characterOfBody = new Buf<int>(W->Bodies.Length);
        characterOfBody.Resize(W->Bodies.Length);
        for (int b = 0; b < W->Bodies.Length; b++) characterOfBody.Ptr[b] = Sys->CharacterOf(b);
        overlapBodies = new Buf<int>(256);
        GEnv = new QueriesCharacterWorld<WorldBodyQueries>(BQ) { BodyOfCharacter = Sys->Bodies.Ptr, CharacterOfBody = characterOfBody.Ptr, CharacterOfBodyCount = characterOfBody.Length };
        BEnv = new QueriesCharacterWorld<WorldBodyQueries>(BQ, Sys);
        BW = new WorldBodyWriter(W);
        Defaults = Rules.Base;
        Steps = Rules.Steps;
        for (int b = 0; b < W->Bodies.Length; b++)
            if (W->Bodies.Ptr[b].IsAlive && W->Bodies.Ptr[b].IsDynamic && (W->Bodies.Ptr[b].Flags & (BodyFlags.Kinematic | BodyFlags.Character)) == 0) { crate = b; break; }
        Sys->AddPlatform(*W, crate);
        int grounded = 0, walls = 0;
        for (int i = 0; i < N; i++)
        {
            var s = Begin(i);
            Body[i] = s.Self;
            if (CharacterUpdate.GroundDetection(ref Rules, ref Env, ref s, 0.1f, out var g, out _)) grounded++;
            Ground[i] = g.IsValid ? g : new BasicHit { Body = 0, Position = s.Position, Normal = V3.Up };
            M.SinCos(i * 2.399963f, out float sn, out float cs);
            Forward[i] = new V3(sn, 0f, cs);
            var from = s.State->Pose;
            if (CharacterQueries.CastClosestObstruction(ref Rules, ref Env, ref s, from, Forward[i], 3f, -1, out var w, out float d))
            {
                walls++;
                Wall[i] = CharacterHit.Create(BasicHit.From(w), true, false, Forward[i] * 5f);
                WallDistance[i] = d;
            }
            else
            {
                Wall[i] = CharacterHit.Create(Ground[i], true, true, Forward[i] * 5f);
                WallDistance[i] = 0.5f;
            }
            End(ref s);
        }
        Expect("ground found under most characters", grounded > N / 2);
        Expect("some characters face an obstruction", walls > N / 50);
        for (int k = 0; k < Impulses.Length; k++)
            Impulses[k] = new DeferredImpulse { Body = crate, LinearVelocityChange = Forward[k] * 1e-4f, AngularVelocityChange = Forward[k + 1] * 1e-4f };
        life = World.Create(256);
        lifeSys = CharacterSystem.Create(256);
        lifeShape = life.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        for (int i = 0; i < 64; i++) lifeSys.Add(ref life, lifeShape, new Pose(Q.Identity, new V3(i * 2f, 0f, 0f)), Filter.Default, CharacterProperties.Default);
        snapshot = new CharacterSnapshot
        {
            States = new Buf<CharacterState>(N),
            Props = new Buf<CharacterProperties>(N),
            Stateful = new Buf<StatefulHit>(N * Sys->StatefulCapacity),
            StatefulCounts = new Buf<int>(N),
            Platforms = new Buf<TrackedTransform>(16)
        };
    }

    struct Baseline : IOp { public float Run(int i) { var s = Begin(i); End(ref s); return s.Self; } }

    struct GroundDetection : IOp { public float Run(int i) { var s = Begin(i); CharacterUpdate.GroundDetection(ref Rules, ref Env, ref s, 0.1f, out _, out float d); End(ref s); return d; } }
    struct MoveWithCollisions : IOp { public float Run(int i) { var s = Begin(i); s.State->RelativeVelocity = Forward[i] * 6f; CharacterUpdate.MoveWithCollisions(ref Rules, ref Env, ref s, Forward[i]); float x = s.State->Pose.pos.x; End(ref s); return x; } }
    struct SolveOverlaps : IOp { public float Run(int i) { var s = Begin(i); CharacterUpdate.SolveOverlaps(ref Rules, ref Env, ref s, Forward[i]); float x = s.State->Pose.pos.x; End(ref s); return x; } }
    struct DecollideFromHit : IOp { public float Run(int i) { var s = Begin(i); CharacterUpdate.DecollideFromHit(ref Rules, ref Env, ref s, Ground[i], 0.01f, Forward[i], true, true, true, false); float y = s.State->Pose.pos.y; End(ref s); return y; } }
    struct HitDynamics : IOp { public float Run(int i) { var s = Begin(i); Ctx->Hits.Add(Wall[i]); CharacterUpdate.ProcessCharacterHitDynamics(ref Rules, ref Env, ref s, Forward[i]); float x = s.State->RelativeVelocity.x; End(ref s); return x; } }
    struct FutureSlope : IOp { public float Run(int i) { var s = Begin(i); s.State->RelativeVelocity = Forward[i] * 6f; s.State->IsGrounded = true; s.State->GroundHit = Ground[i]; CharacterUpdate.DetectFutureSlopeChange(ref Rules, ref Env, ref s, Steps, 0.05f, 0.05f, 0.25f, out bool t, out bool f, out float a); End(ref s); return a + (t ? 1f : 0f) + (f ? 2f : 0f); } }

    struct CastAll : IOp { public float Run(int i) { var s = Begin(i); int n = CharacterQueries.CastAll(ref Env, ref s, s.State->Pose, Forward[i], 3f); End(ref s); return n; } }
    struct DistanceAll : IOp { public float Run(int i) { var s = Begin(i); int n = CharacterQueries.DistanceAll(ref Env, ref s, s.State->Pose, 0.05f); End(ref s); return n; } }
    struct Raycast : IOp { public float Run(int i) { var s = Begin(i); CharacterQueries.RaycastClosest(ref Rules, ref Env, ref s, s.Position + V3.Up, -V3.Up, 1.5f, out _, out float d); End(ref s); return d; } }
    struct FilterForMove : IOp { public float Run(int i) { var s = Begin(i); CharacterQueries.CastAll(ref Env, ref s, s.State->Pose, Forward[i], 3f); CharacterQueries.FilterForMove(ref Rules, ref Env, ref s, Forward[i], -1, true, out var h, out bool o); End(ref s); return h.Fraction + (o ? 1f : 0f); } }
    struct SortCastHits : IOp { public float Run(int i) { var s = Begin(i); CharacterQueries.CastAll(ref Env, ref s, s.State->Pose, Forward[i], 3f); CharacterQueries.SortCastHits(ref Ctx->CastHits); End(ref s); return Ctx->CastHits.Length; } }
    struct CastObstruction : IOp { public float Run(int i) { var s = Begin(i); CharacterQueries.CastClosestObstruction(ref Rules, ref Env, ref s, s.State->Pose, Forward[i], 3f, -1, out _, out float d); End(ref s); return d; } }
    struct WouldHit : IOp { public float Run(int i) { var s = Begin(i); bool h = CharacterControl.MovementWouldHitNonGroundedObstruction(ref Rules, ref Env, ref s, Forward[i] * 0.2f, out _); End(ref s); return h ? 1f : 0f; } }

    struct DefaultsGroundingUp : IOp { public float Run(int i) { var s = Begin(i); CharacterDefaults.UpdateGroundingUp(ref s); float y = s.State->GroundingUp.y; End(ref s); return y; } }
    struct DefaultsCanCollide : IOp { public float Run(int i) { var s = Begin(i); bool c = CharacterDefaults.CanCollideWithHit(ref s, Wall[i].Hit); End(ref s); return c ? 1f : 0f; } }
    struct DefaultsSlopeNormal : IOp { public float Run(int i) { var s = Begin(i); bool g = CharacterDefaults.IsGroundedOnSlopeNormal(ref s, Wall[i].Hit.Normal); End(ref s); return g ? 1f : 0f; } }
    struct DefaultsPreventGrounding : IOp { public float Run(int i) { var s = Begin(i); s.State->RelativeVelocity = Forward[i] * 6f; bool g = CharacterDefaults.ShouldPreventGroundingBasedOnVelocity(ref Env, ref s, Ground[i]); End(ref s); return g ? 1f : 0f; } }
    struct DefaultsGroundedOnHit : IOp { public float Run(int i) { var s = Begin(i); bool g = CharacterDefaults.IsGroundedOnHit(ref Rules, ref Env, ref s, Wall[i].Hit, GroundingEvaluation.MovementHit, Steps); End(ref s); return g ? 1f : 0f; } }
    struct DefaultsGroundedOnSteps : IOp { public float Run(int i) { var s = Begin(i); bool g = CharacterDefaults.IsGroundedOnSteps(ref Rules, ref Env, ref s, Wall[i].Hit, Steps); End(ref s); return g ? 1f : 0f; } }
    struct DefaultsProjectVelocity : IOp { public float Run(int i) { var s = Begin(i); Ctx->ProjectionHits.Add(ProjectionHit.Create(Ground[i], true)); Ctx->ProjectionHits.Add(ProjectionHit.Create(Wall[i].Hit, false)); var v = Forward[i] * 6f; bool g = true; var gh = Ground[i]; CharacterDefaults.ProjectVelocityOnHits(ref s, ref v, ref g, ref gh, Forward[i], Steps); End(ref s); return v.x; } }
    struct DefaultsMovementHit : IOp { public float Run(int i) { var s = Begin(i); s.State->IsGrounded = true; s.State->GroundHit = Ground[i]; var h = Wall[i]; var dir = Forward[i]; float rem = 0.1f; CharacterDefaults.OnMovementHit(ref Rules, ref Env, ref s, ref h, ref dir, ref rem, Forward[i], WallDistance[i], Steps); End(ref s); return rem + dir.x; } }
    struct DefaultsSteppingUp : IOp { public float Run(int i) { var s = Begin(i); s.State->IsGrounded = true; s.State->GroundHit = Ground[i]; var h = Wall[i]; var dir = Forward[i]; float rem = 0.1f; bool up = CharacterDefaults.CheckForSteppingUpHit(ref Rules, ref Env, ref s, ref h, ref dir, ref rem, WallDistance[i], Steps); End(ref s); return rem + (up ? 1f : 0f); } }

    struct BasicGroundingUp : IOp { public float Run(int i) { var s = Begin(i); Rules.UpdateGroundingUp(ref s); float y = s.State->GroundingUp.y; End(ref s); return y; } }
    struct BasicCanCollide : IOp { public float Run(int i) { var s = Begin(i); bool c = Rules.CanCollideWithHit(ref s, Wall[i].Hit); End(ref s); return c ? 1f : 0f; } }
    struct BasicGroundedOnHit : IOp { public float Run(int i) { var s = Begin(i); bool g = Rules.IsGroundedOnHit(ref Env, ref s, Wall[i].Hit, GroundingEvaluation.MovementHit); End(ref s); return g ? 1f : 0f; } }
    struct BasicMovementHit : IOp { public float Run(int i) { var s = Begin(i); s.State->IsGrounded = true; s.State->GroundHit = Ground[i]; var h = Wall[i]; var dir = Forward[i]; float rem = 0.1f; Rules.OnMovementHit(ref Env, ref s, ref h, ref dir, ref rem, Forward[i], WallDistance[i]); End(ref s); return rem + dir.x; } }
    struct BasicMasses : IOp { public float Run(int i) { var s = Begin(i); var a = Methods.MA[i]; var b = Methods.MB[i]; Rules.OverrideDynamicHitMasses(ref s, ref a, ref b, Wall[i].Hit); End(ref s); return a.InvMass; } }
    struct BasicProjectVelocity : IOp { public float Run(int i) { var s = Begin(i); Ctx->ProjectionHits.Add(ProjectionHit.Create(Ground[i], true)); Ctx->ProjectionHits.Add(ProjectionHit.Create(Wall[i].Hit, false)); var v = Forward[i] * 6f; bool g = true; var gh = Ground[i]; Rules.ProjectVelocityOnHits(ref s, ref v, ref g, ref gh, Forward[i]); End(ref s); return v.x; } }
    struct BasicGravity : IOp { public float Run(int i) { var s = Begin(i); float y = Rules.Gravity(ref s).y; End(ref s); return y; } }
    struct BasicControl : IOp { public float Run(int i) { var s = Begin(i); Rules.ControlVelocity(ref Env, ref s); float x = s.State->RelativeVelocity.x; End(ref s); return x; } }

    struct DefaultGroundingUp : IOp { public float Run(int i) { var s = Begin(i); Defaults.UpdateGroundingUp(ref s); float y = s.State->GroundingUp.y; End(ref s); return y; } }
    struct DefaultCanCollide : IOp { public float Run(int i) { var s = Begin(i); bool c = Defaults.CanCollideWithHit(ref s, Wall[i].Hit); End(ref s); return c ? 1f : 0f; } }
    struct DefaultGroundedOnHit : IOp { public float Run(int i) { var s = Begin(i); bool g = Defaults.IsGroundedOnHit(ref Env, ref s, Wall[i].Hit, GroundingEvaluation.MovementHit); End(ref s); return g ? 1f : 0f; } }
    struct DefaultMovementHit : IOp { public float Run(int i) { var s = Begin(i); s.State->IsGrounded = true; s.State->GroundHit = Ground[i]; var h = Wall[i]; var dir = Forward[i]; float rem = 0.1f; Defaults.OnMovementHit(ref Env, ref s, ref h, ref dir, ref rem, Forward[i], WallDistance[i]); End(ref s); return rem + dir.x; } }
    struct DefaultMasses : IOp { public float Run(int i) { var s = Begin(i); var a = Methods.MA[i]; var b = Methods.MB[i]; Defaults.OverrideDynamicHitMasses(ref s, ref a, ref b, Wall[i].Hit); End(ref s); return a.InvMass; } }
    struct DefaultProjectVelocity : IOp { public float Run(int i) { var s = Begin(i); Ctx->ProjectionHits.Add(ProjectionHit.Create(Ground[i], true)); Ctx->ProjectionHits.Add(ProjectionHit.Create(Wall[i].Hit, false)); var v = Forward[i] * 6f; bool g = true; var gh = Ground[i]; Defaults.ProjectVelocityOnHits(ref s, ref v, ref g, ref gh, Forward[i]); End(ref s); return v.x; } }
    struct DefaultControl : IOp { public float Run(int i) { var s = Begin(i); Defaults.ControlVelocity(ref Env, ref s); float x = s.State->RelativeVelocity.x; End(ref s); return x; } }
    struct DefaultGravity : IOp { public float Run(int i) { var s = Begin(i); float y = Defaults.Gravity(ref s).y; End(ref s); return y; } }

    static CastInput CastFor(ref CharacterStep s, int i) { ref var b = ref s.SelfBody; return new CastInput(b.Shape, s.State->Pose, Forward[i] * 3f, b.Filter, s.Self); }
    static DistanceInput DistanceFor(ref CharacterStep s) { ref var b = ref s.SelfBody; return new DistanceInput(b.Shape, s.State->Pose, 0.05f, b.Filter, s.Self); }
    static RayInput RayFor(ref CharacterStep s) { ref var b = ref s.SelfBody; return new RayInput(s.Position + V3.Up, s.Position - V3.Up * 0.5f, b.Filter, s.Self); }
    static int BodyAt(int i) => (Body[i] + i) % W->Bodies.Length;

    struct WorldCastAll : IOp { public float Run(int i) { var s = Begin(i); var c = new AllCollector<CastHit>(1f, Ctx->CastHits); Env.CastAll(ref s, CastFor(ref s, i), ref c); Ctx->CastHits = c.Hits; End(ref s); return c.Hits.Length; } }
    struct WorldDistanceAll : IOp { public float Run(int i) { var s = Begin(i); var c = new AllCollector<DistanceHit>(0.05f, Ctx->DistanceHits); Env.DistanceAll(ref s, DistanceFor(ref s), ref c); Ctx->DistanceHits = c.Hits; End(ref s); return c.Hits.Length; } }
    struct WorldRayAll : IOp { public float Run(int i) { var s = Begin(i); var c = new AllCollector<RayHit>(1f, Ctx->RayHits); Env.RayAll(ref s, RayFor(ref s), ref c); Ctx->RayHits = c.Hits; End(ref s); return c.Hits.Length; } }
    struct WorldBodyDistance : IOp { public float Run(int i) { var s = Begin(i); Env.BodyDistance(ref s, Ground[i].Body, out float d, out var n); End(ref s); return d + n.y; } }
    struct WorldBodyComponents : IOp { public float Run(int i) { Env.BodyComponents(BodyAt(i), out var p, out var v, out var m); return p.pos.x + v.Linear.x + m.InvMass; } }
    struct WorldIsDynamic : IOp { public float Run(int i) => Env.IsDynamic(BodyAt(i)) ? 1f : 0f; }
    struct WorldBodyPose : IOp { public float Run(int i) { Env.BodyPose(BodyAt(i), out var p); return p.pos.x; } }
    struct WorldCharacterOf : IOp { public float Run(int i) => Env.CharacterOf(BodyAt(i)); }

    struct GenericSelfBody : IOp { public float Run(int i) { var s = Begin(i); int b = GEnv.SelfBody(s); End(ref s); return b; } }
    struct GenericCastAll : IOp { public float Run(int i) { var s = Begin(i); var c = new AllCollector<CastHit>(1f, Ctx->CastHits); GEnv.CastAll(ref s, CastFor(ref s, i), ref c); Ctx->CastHits = c.Hits; End(ref s); return c.Hits.Length; } }
    struct GenericDistanceAll : IOp { public float Run(int i) { var s = Begin(i); var c = new AllCollector<DistanceHit>(0.05f, Ctx->DistanceHits); GEnv.DistanceAll(ref s, DistanceFor(ref s), ref c); Ctx->DistanceHits = c.Hits; End(ref s); return c.Hits.Length; } }
    struct GenericRayAll : IOp { public float Run(int i) { var s = Begin(i); var c = new AllCollector<RayHit>(1f, Ctx->RayHits); GEnv.RayAll(ref s, RayFor(ref s), ref c); Ctx->RayHits = c.Hits; End(ref s); return c.Hits.Length; } }
    struct GenericBodyDistance : IOp { public float Run(int i) { var s = Begin(i); GEnv.BodyDistance(ref s, Ground[i].Body, out float d, out var n); End(ref s); return d + n.y; } }
    struct GenericBodyComponents : IOp { public float Run(int i) { GEnv.BodyComponents(BodyAt(i), out var p, out var v, out var m); return p.pos.x + v.Linear.x + m.InvMass; } }
    struct GenericIsDynamic : IOp { public float Run(int i) => GEnv.IsDynamic(BodyAt(i)) ? 1f : 0f; }
    struct GenericBodyPose : IOp { public float Run(int i) { GEnv.BodyPose(BodyAt(i), out var p); return p.pos.x; } }
    struct GenericCharacterOf : IOp { public float Run(int i) => GEnv.CharacterOf(BodyAt(i)); }
    struct GenericUpdate : IOp { public float Run(int i) { var s = Begin(i); CharacterUpdate.UpdateCharacter(ref Rules, ref GEnv, ref s); float x = s.State->Pose.pos.x; End(ref s); return x; } }

    struct QueriesCastRay : IOp { public float Run(int i) { var s = Begin(i); var c = new ClosestCollector<RayHit>(1f); BQ.CastRay(RayFor(ref s), ref c); End(ref s); return c.Hit.Fraction; } }
    struct QueriesCastShape : IOp { public float Run(int i) { var s = Begin(i); var c = new ClosestCollector<CastHit>(1f); BQ.CastShape(CastFor(ref s, i), ref c); End(ref s); return c.Hit.Fraction; } }
    struct QueriesDistance : IOp { public float Run(int i) { var s = Begin(i); var c = new ClosestCollector<DistanceHit>(0.05f); BQ.Distance(DistanceFor(ref s), ref c); End(ref s); return c.Hit.Distance; } }
    static Aabb GridBox(int i) { var p = Ground[i].Position; return new Aabb(p - new V3(1.5f, 1f, 1.5f), p + new V3(1.5f, 2.5f, 1.5f)); }
    struct GridCreate : IOp { public float Run(int i) { var g = DynamicGrid.Create(64); int n = g.Ids.Capacity; g.Dispose(); return n; } }
    struct GridIsCurrent : IOp { public float Run(int i) => Sys->Neighbors.IsCurrent(*W) ? 1f : 0f; }
    struct GridPhases : IOp { public float Run(int i) { Sys->Neighbors.BeginBuild(*W); Sys->Neighbors.FinishBuild(*W); return Sys->Neighbors.Ids.Length; } }
    struct EnsureMaps : IOp { public float Run(int i) { Sys->EnsureMaps(*W); return Sys->Neighbors.Ids.Length; } }
    struct GridBuild : IOp { public float Run(int i) { Sys->Neighbors.Build(*W); return Sys->Neighbors.Ids.Length; } }
    struct GridGather : IOp { public float Run(int i) { overlapBodies.Clear(); Sys->Neighbors.Gather(*W, GridBox(i), Filter.Default, ref overlapBodies); return overlapBodies.Length; } }

    static bool GridMatchesWorld()
    {
        var mine = new Buf<int>(256);
        for (int i = 0; i < N; i++)
        {
            var box = GridBox(i);
            mine.Clear();
            if (!Sys->Neighbors.Gather(*W, box, Filter.Default, ref mine)) return false;
            var c = new BodyListCollector(overlapBodies);
            c.Bodies.Clear();
            W->DynamicTree.Overlap(box, ref c);
            overlapBodies = c.Bodies;
            int expected = 0;
            for (int k = 0; k < overlapBodies.Length; k++)
            {
                int b = overlapBodies[k];
                if (!W->Bounds[b].Overlaps(box) || !W->Bodies[b].IsAlive || (W->Bodies[b].Mode & Modes.NoQuery) != 0) continue;
                expected++;
                bool found = false;
                for (int j = 0; j < mine.Length; j++) found |= mine[j] == b;
                if (!found) { mine.Dispose(); return false; }
            }
            if (expected != mine.Length) { mine.Dispose(); return false; }
        }
        mine.Dispose();
        return true;
    }

    struct QueriesOverlapAabb : IOp { public float Run(int i) { var p = Ground[i].Position; var c = new BodyListCollector(overlapBodies); BQ.OverlapAabb(new Aabb(p - new V3(1f, 1f, 1f), p + new V3(1f, 2f, 1f)), Filter.Default, ref c); overlapBodies = c.Bodies; return c.Bodies.Length; } }
    struct QueriesBodyComponents : IOp { public float Run(int i) { BQ.BodyComponents(BodyAt(i), out var p, out var v, out var m); return p.pos.x + v.Linear.x + m.InvMass; } }
    struct QueriesIsDynamic : IOp { public float Run(int i) => BQ.IsDynamic(BodyAt(i)) ? 1f : 0f; }
    struct QueriesBodyDistance : IOp { public float Run(int i) { var s = Begin(i); BQ.BodyDistance(s.SelfBody.Shape, s.State->Pose, Ground[i].Body, 1f, out float d, out var n); End(ref s); return d + n.y; } }
    struct QueriesBodyPose : IOp { public float Run(int i) { BQ.BodyPose(BodyAt(i), out var p); return p.pos.x; } }

    struct UpdateRangeWorld : IOp { public float Run(int i) { Sys->BeginRange(0, Sys->Count); Sys->UpdateRange(ref *W, ref Rules, ref Env, ref *Ctx, 0, Sys->Count, Dt); Ctx->ClearDeferred(); return Sys->States.Ptr[0].Pose.pos.x; } }
    struct UpdateRangeGeneric : IOp { public float Run(int i) { Sys->BeginRange(0, Sys->Count); Sys->UpdateRange(ref *W, ref Rules, ref GEnv, ref *Ctx, 0, Sys->Count, Dt); Ctx->ClearDeferred(); return Sys->States.Ptr[0].Pose.pos.x; } }

    struct BackendStepFor : IOp { public float Run(int i) { var s = Sys->StepFor(Sys, Ctx, W->Materials, i, Dt); return s.SelfShape + s.MaterialCount; } }
    struct BackendCharacterOf : IOp { public float Run(int i) => BEnv.CharacterOf(BodyAt(i)); }
    struct BackendUpdate : IOp { public float Run(int i) { var s = Sys->StepFor(Sys, Ctx, W->Materials, i, Dt); saved = *s.State; Ctx->Hits.Clear(); Ctx->ProjectionHits.Clear(); CharacterUpdate.UpdateCharacter(ref Rules, ref BEnv, ref s); float x = s.State->Pose.pos.x; End(ref s); return x; } }
    struct WriterApplyImpulse : IOp { public float Run(int i) { BW.ApplyImpulse(Impulses[i & 63]); return W->Motions.Ptr[crate].Linear.x; } }
    struct WriterSetPose : IOp { public float Run(int i) { int b = Body[i]; BW.SetPose(b, W->Bodies.Ptr[b].Pose); return W->Bodies.Ptr[b].Pose.pos.x; } }
    struct WriterSetShape : IOp { public float Run(int i) { int b = Body[i]; BW.SetShape(b, W->Bodies.Ptr[b].Shape); return W->Bodies.Ptr[b].Shape; } }
    struct UpdateRangeBackend : IOp { public float Run(int i) { Sys->BeginTick(); Sys->UpdateRange(ref Rules, ref BEnv, ref *Ctx, W->Materials, 0, Sys->Count, Dt); Ctx->ClearDeferred(); return Sys->States.Ptr[0].Pose.pos.x; } }
    struct TickBackend : IOp { public float Run(int i) { Sys->Tick(ref Rules, ref BEnv, ref BW, ref *Ctx, W->Materials, Dt); return Sys->States.Ptr[0].Pose.pos.x; } }
    struct ApplyOrderedBackend : IOp { public float Run(int i) { for (int k = 0; k < Impulses.Length; k++) Ctx->Deferred.Add(Impulses[k]); Sys->DeferredRanges.Ptr[0] = new DeferredRange { Context = Ctx->Id, Start = 0, Count = Impulses.Length }; Sys->ApplyDeferredOrdered(ref BW, Ctx, Ctx->Id + 1); return Ctx->Deferred.Length; } }
    struct WriteBackBackend : IOp { public float Run(int i) { Sys->WriteBack(ref BW, 0, Sys->Count); return W->Bodies.Ptr[Body[0]].Pose.pos.x; } }
    struct UpdatePlatformsBackend : IOp { public float Run(int i) { Sys->UpdatePlatforms(ref BEnv); return Sys->Platforms.Ptr[0].Current.pos.x; } }
    struct BeginTickBackend : IOp { public float Run(int i) { Sys->BeginTick(); return Sys->Stored.Ptr[0].Mass; } }

    struct AttachRebindRemove : IOp
    {
        public float Run(int i)
        {
            var collider = new CharacterCollider { Shape = lifeShape, Filter = Filter.Default };
            int c = lifeSys.Attach(1000 + (i & 63), new Pose(Q.Identity, new V3(i & 63, 0f, 3f)), collider, CharacterProperties.Default);
            lifeSys.Rebind(c, 1100 + (i & 63));
            lifeSys.Remove(c);
            return c;
        }
    }

    struct PlatformPoseAddRemove : IOp
    {
        public float Run(int i)
        {
            int body = 1200 + (i & 63);
            lifeSys.AddPlatform(body, Pose.Identity);
            lifeSys.RemovePlatform(body);
            return body;
        }
    }

    struct HasVelocityAndMass : IOp { public float Run(int i) => BodyMath.HasVelocityAndMass(*W, (Body[i] + i) % W->Bodies.Length) ? 1f : 0f; }
    struct IsDynamic : IOp { public float Run(int i) => BodyMath.IsDynamic(*W, (Body[i] + i) % W->Bodies.Length) ? 1f : 0f; }
    struct BodyComponents : IOp { public float Run(int i) { BodyMath.GetBodyComponents(*W, (Body[i] + i) % W->Bodies.Length, out var p, out var v, out var m); return p.pos.x + v.Linear.x + m.InvMass; } }
    struct BodyPointVelocity : IOp { public float Run(int i) => BodyMath.BodyPointVelocity(*W, (Body[i] + i) % W->Bodies.Length, Ground[i].Position).x; }

    struct CharacterOf : IOp { public float Run(int i) => Sys->CharacterOf((Body[i] + i) % W->Bodies.Length); }
    struct PlatformOf : IOp { public float Run(int i) => Sys->PlatformOf((Body[i] + i) % W->Bodies.Length); }
    struct HasTracked : IOp { public float Run(int i) => Sys->HasTrackedTransform(*W, (i & 1) == 0 ? crate : Body[i]) ? 1f : 0f; }
    struct Tracked : IOp { public float Run(int i) => Sys->Tracked(crate).PointDisplacement(Ground[i].Position).x; }
    struct StatefulCount : IOp { public float Run(int i) => Sys->StatefulCount(i); }
    struct StatefulAt : IOp { public float Run(int i) => Sys->StatefulAt(i, i & 7).Hit.Hit.Normal.y; }
    struct SetUpdateEvery : IOp { public float Run(int i) { Sys->SetUpdateEvery(i, 1); return Sys->Lods.Length; } }
    struct UpdateEvery : IOp { public float Run(int i) => Sys->UpdateEvery(i); }
    struct ClearDeferred : IOp { public float Run(int i) { Ctx->Deferred.Add(Impulses[i & 63]); Ctx->ClearDeferred(); return Ctx->Deferred.Length; } }

    struct AddRemove : IOp
    {
        public float Run(int i)
        {
            int c = lifeSys.Add(ref life, lifeShape, new Pose(Q.Identity, new V3(i & 63, 0f, 3f)), Filter.Default, CharacterProperties.Default);
            int body = lifeSys.Bodies.Ptr[c];
            lifeSys.Remove(c);
            life.Remove(body);
            return body;
        }
    }

    struct AttachRemove : IOp
    {
        public float Run(int i)
        {
            int body = life.AddKinematic(lifeShape, new Pose(Q.Identity, new V3(i & 63, 0f, 3f)), Filter.Default);
            int c = lifeSys.Attach(life, body, CharacterProperties.Default);
            lifeSys.Remove(c);
            life.Remove(body);
            return c;
        }
    }

    struct PlatformAddRemove : IOp
    {
        public float Run(int i)
        {
            int body = lifeSys.Bodies.Ptr[i & 63];
            lifeSys.AddPlatform(life, body);
            lifeSys.RemovePlatform(body);
            return body;
        }
    }

    struct SystemCreate : IOp { public float Run(int i) { var s = CharacterSystem.Create(64, 8); int c = s.States.Capacity; s.Dispose(); return c; } }
    struct ContextCreate : IOp { public float Run(int i) { var c = CharacterContext.Create(32, i); int n = c.Hits.Capacity; c.Dispose(); return n; } }
    struct SnapshotDispose : IOp { public float Run(int i) { var s = new CharacterSnapshot { States = new Buf<CharacterState>(64), Props = new Buf<CharacterProperties>(64), Stateful = new Buf<StatefulHit>(512), StatefulCounts = new Buf<int>(64), Platforms = new Buf<TrackedTransform>(4) }; int n = s.States.Capacity; s.Dispose(); return n; } }

    struct Tick : IOp { public float Run(int i) { Sys->Tick(ref *W, ref Rules, ref *Ctx, Dt); return Sys->States.Ptr[0].Pose.pos.x; } }
    struct UpdateRange : IOp { public float Run(int i) { Sys->BeginRange(0, Sys->Count); Sys->UpdateRange(ref *W, ref Rules, ref *Ctx, 0, Sys->Count, Dt); Ctx->ClearDeferred(); return Sys->States.Ptr[0].Pose.pos.x; } }
    struct ApplyDeferred : IOp { public float Run(int i) { for (int k = 0; k < Impulses.Length; k++) Ctx->Deferred.Add(Impulses[k]); Sys->ApplyDeferred(ref *W, ref *Ctx); return Ctx->Deferred.Length; } }
    struct ApplyOrdered : IOp { public float Run(int i) { for (int k = 0; k < Impulses.Length; k++) Ctx->Deferred.Add(Impulses[k]); Sys->DeferredRanges.Ptr[0] = new DeferredRange { Context = Ctx->Id, Start = 0, Count = Impulses.Length }; Sys->ApplyDeferredOrdered(ref *W, Ctx, Ctx->Id + 1); return Ctx->Deferred.Length; } }
    struct ApplyRange : IOp { public float Run(int i) { for (int k = 0; k < Impulses.Length; k++) Ctx->Deferred.Add(Impulses[k]); Sys->DeferredRanges.Ptr[0] = new DeferredRange { Context = Ctx->Id, Start = 0, Count = Impulses.Length }; Sys->ApplyDeferredRange(ref *W, Ctx, Ctx->Id + 1, 0, Sys->Count, true); Sys->FinishDeferred(Ctx, Ctx->Id + 1); return Ctx->Deferred.Length; } }
    struct WriteBack : IOp { public float Run(int i) { Sys->WriteBack(ref *W); return W->Bodies.Ptr[Body[0]].Pose.pos.x; } }
    struct BeginTick : IOp { public float Run(int i) { Sys->BeginTick(*W); return Sys->Stored.Ptr[0].Mass; } }
    struct StoreAll : IOp { public float Run(int i) { Sys->StoreCharacterData(); return Sys->Stored.Ptr[0].Mass; } }
    struct UpdatePlatforms : IOp { public float Run(int i) { Sys->UpdatePlatforms(*W); return Sys->Platforms.Ptr[0].Current.pos.x; } }
    struct Save : IOp { public float Run(int i) { Sys->Save(ref snapshot); return snapshot.States.Length; } }
    struct Restore : IOp { public float Run(int i) { Sys->Restore(snapshot); return Sys->States.Length; } }

    static long allocated;

    static void Measure<T>(string name, int n = N, int warm = 50) where T : struct, IOp => allocated += Methods.Measure<T>(name, n, warm);

    struct StoreRange : IOp { public float Run(int i) { Sys->StoreCharacterData(0, Sys->Count); return Sys->Stored.Ptr[0].Mass; } }

    public static int Run()
    {
        Setup();
        Console.WriteLine($"  scene: {N} characters on the bench course after 60 ticks; each character op below includes Begin/End (step, state save and restore, region reset), shown as its own row");
        ulong before = Digest();
        Measure<Baseline>("scene Begin/End baseline");
        Measure<GroundDetection>("CharacterUpdate.GroundDetection");
        Measure<MoveWithCollisions>("CharacterUpdate.MoveWithCollisions");
        Measure<SolveOverlaps>("CharacterUpdate.SolveOverlaps");
        Measure<DecollideFromHit>("CharacterUpdate.DecollideFromHit");
        Measure<HitDynamics>("CharacterUpdate.ProcessCharacterHitDynamics");
        Measure<FutureSlope>("CharacterUpdate.DetectFutureSlopeChange");
        Measure<CastAll>("CharacterQueries.CastAll");
        Measure<DistanceAll>("CharacterQueries.DistanceAll");
        Measure<Raycast>("CharacterQueries.RaycastClosest");
        Measure<FilterForMove>("CharacterQueries.CastAll+FilterForMove");
        Measure<SortCastHits>("CharacterQueries.CastAll+SortCastHits");
        Measure<CastObstruction>("CharacterQueries.CastClosestObstruction");
        Measure<WouldHit>("CharacterControl.MovementWouldHitNonGrounded");
        Measure<DefaultsGroundingUp>("CharacterDefaults.UpdateGroundingUp");
        Measure<DefaultsCanCollide>("CharacterDefaults.CanCollideWithHit");
        Measure<DefaultsSlopeNormal>("CharacterDefaults.IsGroundedOnSlopeNormal");
        Measure<DefaultsPreventGrounding>("CharacterDefaults.ShouldPreventGrounding");
        Measure<DefaultsGroundedOnHit>("CharacterDefaults.IsGroundedOnHit");
        Measure<DefaultsGroundedOnSteps>("CharacterDefaults.IsGroundedOnSteps");
        Measure<DefaultsProjectVelocity>("CharacterDefaults.ProjectVelocityOnHits");
        Measure<DefaultsMovementHit>("CharacterDefaults.OnMovementHit");
        Measure<DefaultsSteppingUp>("CharacterDefaults.CheckForSteppingUpHit");
        Measure<BasicGroundingUp>("BasicRules.UpdateGroundingUp");
        Measure<BasicCanCollide>("BasicRules.CanCollideWithHit");
        Measure<BasicGroundedOnHit>("BasicRules.IsGroundedOnHit");
        Measure<BasicMovementHit>("BasicRules.OnMovementHit");
        Measure<BasicMasses>("BasicRules.OverrideDynamicHitMasses");
        Measure<BasicProjectVelocity>("BasicRules.ProjectVelocityOnHits");
        Measure<BasicGravity>("BasicRules.Gravity");
        Measure<BasicControl>("BasicRules.ControlVelocity");
        Measure<DefaultGroundingUp>("DefaultRules.UpdateGroundingUp");
        Measure<DefaultCanCollide>("DefaultRules.CanCollideWithHit");
        Measure<DefaultGroundedOnHit>("DefaultRules.IsGroundedOnHit");
        Measure<DefaultMovementHit>("DefaultRules.OnMovementHit");
        Measure<DefaultMasses>("DefaultRules.OverrideDynamicHitMasses");
        Measure<DefaultProjectVelocity>("DefaultRules.ProjectVelocityOnHits");
        Measure<DefaultControl>("DefaultRules.ControlVelocity");
        Measure<DefaultGravity>("DefaultRules.Gravity");
        Measure<WorldCastAll>("PyCharacterWorld.CastAll");
        Measure<WorldDistanceAll>("PyCharacterWorld.DistanceAll");
        Measure<WorldRayAll>("PyCharacterWorld.RayAll");
        Measure<WorldBodyDistance>("PyCharacterWorld.BodyDistance");
        Measure<GenericSelfBody>("QueriesCharacterWorld<WorldBodyQueries>.SelfBody");
        Measure<GenericCastAll>("QueriesCharacterWorld<WorldBodyQueries>.CastAll");
        Measure<GenericDistanceAll>("QueriesCharacterWorld<WorldBodyQueries>.DistanceAll");
        Measure<GenericRayAll>("QueriesCharacterWorld<WorldBodyQueries>.RayAll");
        Measure<GenericBodyDistance>("QueriesCharacterWorld<WorldBodyQueries>.BodyDistance");
        Measure<GenericUpdate>("CharacterUpdate.UpdateCharacter (QueriesCharacterWorld<WorldBodyQueries>)");
        Measure<QueriesCastRay>("WorldBodyQueries.CastRay");
        Measure<QueriesCastShape>("WorldBodyQueries.CastShape");
        Measure<QueriesDistance>("WorldBodyQueries.Distance");
        Measure<QueriesBodyDistance>("WorldBodyQueries.BodyDistance");
        Measure<BackendStepFor>("CharacterSystem.StepFor (backend, no World)");
        Measure<BackendUpdate>("CharacterUpdate.UpdateCharacter (backend step, QueriesCharacterWorld<WorldBodyQueries>)");
        Measure<BackendCharacterOf>("QueriesCharacterWorld<WorldBodyQueries>.CharacterOf (system map)");
        Expect("character ops leave every character state unchanged", Digest() == before);
        Expect("the neighbour grid is current after the tick", Sys->Neighbors.IsCurrent(*W));
        Expect("the neighbour grid gathers exactly the moving bodies the dynamic tree finds", GridMatchesWorld());
        Measure<GridCreate>("DynamicGrid.Create+Dispose", 64);
        Measure<GridIsCurrent>("DynamicGrid.IsCurrent");
        Measure<GridBuild>("DynamicGrid.Build", 1, 5);
        Measure<GridPhases>("DynamicGrid.BeginBuild+FinishBuild", 1, 5);
        Measure<EnsureMaps>("CharacterSystem.EnsureMaps (grid current)");
        Measure<GridGather>("DynamicGrid.Gather");
        Measure<HasVelocityAndMass>("BodyMath.HasVelocityAndMass");
        Measure<IsDynamic>("BodyMath.IsDynamic");
        Measure<BodyComponents>("BodyMath.GetBodyComponents");
        Measure<BodyPointVelocity>("BodyMath.BodyPointVelocity");
        Measure<CharacterOf>("CharacterSystem.CharacterOf");
        Measure<WorldBodyComponents>("PyCharacterWorld.BodyComponents");
        Measure<WorldIsDynamic>("PyCharacterWorld.IsDynamic");
        Measure<WorldBodyPose>("PyCharacterWorld.BodyPose");
        Measure<WorldCharacterOf>("PyCharacterWorld.CharacterOf");
        Measure<GenericBodyComponents>("QueriesCharacterWorld<WorldBodyQueries>.BodyComponents");
        Measure<GenericIsDynamic>("QueriesCharacterWorld<WorldBodyQueries>.IsDynamic");
        Measure<GenericBodyPose>("QueriesCharacterWorld<WorldBodyQueries>.BodyPose");
        Measure<GenericCharacterOf>("QueriesCharacterWorld<WorldBodyQueries>.CharacterOf");
        Measure<QueriesOverlapAabb>("WorldBodyQueries.OverlapAabb");
        Measure<QueriesBodyComponents>("WorldBodyQueries.BodyComponents");
        Measure<QueriesIsDynamic>("WorldBodyQueries.IsDynamic");
        Measure<QueriesBodyPose>("WorldBodyQueries.BodyPose");
        Measure<PlatformOf>("CharacterSystem.PlatformOf");
        Measure<HasTracked>("CharacterSystem.HasTrackedTransform");
        Measure<Tracked>("CharacterSystem.Tracked+PointDisplacement");
        Measure<StatefulCount>("CharacterSystem.StatefulCount");
        Measure<SetUpdateEvery>("CharacterSystem.SetUpdateEvery (off, interval 1)");
        Measure<UpdateEvery>("CharacterSystem.UpdateEvery");
        Measure<StatefulAt>("CharacterSystem.StatefulAt");
        Measure<ClearDeferred>("CharacterContext.ClearDeferred");
        int lifeCount = lifeSys.Count, lifeBodies = life.Bodies.Length;
        Measure<AddRemove>("CharacterSystem.Add+Remove+World.Remove", 64);
        Measure<AttachRemove>("CharacterSystem.Attach+Remove+World.Remove", 64);
        Measure<PlatformAddRemove>("CharacterSystem.AddPlatform+RemovePlatform", 64);
        Measure<AttachRebindRemove>("CharacterSystem.Attach(body, pose, collider)+Rebind+Remove", 64);
        Measure<PlatformPoseAddRemove>("CharacterSystem.AddPlatform(body, pose)+RemovePlatform", 64);
        Expect("add and remove leave the system and world as they were", lifeSys.Count == lifeCount && life.Bodies.Length <= lifeBodies + 1);
        Measure<SystemCreate>("CharacterSystem.Create+Dispose", 64);
        Measure<ContextCreate>("CharacterContext.Create+Dispose", 64);
        Measure<SnapshotDispose>("CharacterSnapshot.Dispose (with its buffers)", 64);
        Console.WriteLine($"  whole-system calls on {N} characters, ns per call:");
        Measure<StoreAll>("CharacterSystem.StoreCharacterData", 1, 20);
        Measure<StoreRange>("CharacterSystem.StoreCharacterData(range)", 1, 20);
        Measure<BeginTick>("CharacterSystem.BeginTick", 1, 20);
        Measure<WriteBack>("CharacterSystem.WriteBack", 1, 20);
        Measure<UpdatePlatforms>("CharacterSystem.UpdatePlatforms", 1, 20);
        Measure<ApplyDeferred>("CharacterSystem.ApplyDeferred (64 impulses)", 1, 20);
        Measure<ApplyOrdered>("CharacterSystem.ApplyDeferredOrdered (64 impulses)", 1, 20);
        Measure<ApplyRange>("CharacterSystem.ApplyDeferredRange+FinishDeferred (64 impulses)", 1, 20);
        Measure<Save>("CharacterSystem.Save", 1, 20);
        Measure<Restore>("CharacterSystem.Restore", 1, 20);
        Measure<UpdateRange>("CharacterSystem.UpdateRange", 1, 5);
        Measure<UpdateRangeWorld>("CharacterSystem.UpdateRange<R, PyCharacterWorld>", 1, 5);
        Measure<UpdateRangeGeneric>("CharacterSystem.UpdateRange<R, QueriesCharacterWorld<WorldBodyQueries>>", 1, 5);
        Measure<UpdateRangeBackend>("CharacterSystem.BeginTick()+UpdateRange<R, W>(materials) backend", 1, 5);
        Measure<BeginTickBackend>("CharacterSystem.BeginTick() backend", 1, 20);
        Measure<WriteBackBackend>("CharacterSystem.WriteBack<WorldBodyWriter>", 1, 20);
        Measure<UpdatePlatformsBackend>("CharacterSystem.UpdatePlatforms<QueriesCharacterWorld>", 1, 20);
        Measure<ApplyOrderedBackend>("CharacterSystem.ApplyDeferredOrdered<WorldBodyWriter> (64 impulses)", 1, 20);
        Measure<WriterApplyImpulse>("WorldBodyWriter.ApplyImpulse");
        Measure<WriterSetPose>("WorldBodyWriter.SetPose");
        Measure<WriterSetShape>("WorldBodyWriter.SetShape");
        Measure<Tick>("CharacterSystem.Tick", 1, 5);
        Measure<TickBackend>("CharacterSystem.Tick<R, QueriesCharacterWorld, WorldBodyWriter>", 1, 5);
        long a0 = GC.GetAllocatedBytesForCurrentThread();
        Sys->Tick(ref *W, ref Rules, ref *Ctx, Dt);
        Expect("a warm whole-system tick allocates nothing", GC.GetAllocatedBytesForCurrentThread() == a0);
        Expect("no scene op allocated", allocated == 0);
        snapshot.Dispose();
        characterOfBody.Dispose();
        overlapBodies.Dispose();
        lifeSys.Dispose();
        life.Dispose();
        bench.Dispose();
        return failures > 0 ? 1 : 0;
    }
}
