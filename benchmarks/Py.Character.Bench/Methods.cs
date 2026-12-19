using System.Diagnostics;
using System.Runtime.CompilerServices;
using Py;
using Py.Character;

namespace Py.Character.Bench;

public interface IOp
{
    float Run(int i);
}

public static class Methods
{
    public const int N = 4096;
    public static readonly V3[] A = new V3[N];
    public static readonly V3[] B = new V3[N];
    public static readonly V3[] C = new V3[N];
    public static readonly V3[] U = new V3[N];
    public static readonly V3[] Nn = new V3[N];
    public static readonly float[] F = new float[N];
    public static readonly Q[] R = new Q[N];
    public static readonly Pose[] P0 = new Pose[N];
    public static readonly Pose[] P1 = new Pose[N];
    public static readonly BodyVelocity[] VA = new BodyVelocity[N];
    public static readonly BodyVelocity[] VB = new BodyVelocity[N];
    public static readonly BodyMass[] MA = new BodyMass[N];
    public static readonly BodyMass[] MB = new BodyMass[N];
    internal static readonly Shape[] Caps = new Shape[N];
    internal static readonly RoundSegment[] S0 = new RoundSegment[N];
    internal static readonly RoundSegment[] S1 = new RoundSegment[N];
    static float sink;
    static int failures;

    static uint state = 0x2545f491u;

    static float Rand()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (state >> 8) * (1f / 16777216f);
    }

    static float Sym(float s) => (Rand() * 2f - 1f) * s;

    static V3 RandV(float s) => new V3(Sym(s), Sym(s), Sym(s));

    static V3 RandUnit()
    {
        while (true)
        {
            var v = RandV(1f);
            float l = M.LengthSq(v);
            if (l > 0.01f && l <= 1f) return v * (1f / MathF.Sqrt(l));
        }
    }

    static Q RandQ() => M.AxisAngle(RandUnit(), Sym(M.Pi));

    static void Fill()
    {
        for (int i = 0; i < N; i++)
        {
            A[i] = RandV(10f);
            B[i] = RandV(10f);
            C[i] = RandV(10f);
            U[i] = RandUnit();
            Nn[i] = M.Normalize(new V3(Sym(0.6f), 1f, Sym(0.6f)));
            F[i] = Sym(20f);
            R[i] = RandQ();
            P0[i] = new Pose(RandQ(), RandV(5f));
            P1[i] = new Pose(RandQ(), RandV(5f));
            VA[i] = new BodyVelocity { Linear = RandV(4f), Angular = RandV(2f) };
            VB[i] = new BodyVelocity { Linear = RandV(4f), Angular = RandV(2f) };
            MA[i] = new BodyMass { Frame = new Pose(RandQ(), RandV(0.3f)), InvMass = 0.5f + Rand(), InvInertia = new V3(0.5f + Rand(), 0.5f + Rand(), 0.5f + Rand()) };
            bool sphere = Rand() < 0.2f;
            Caps[i] = new Shape { Type = sphere ? ShapeType.Sphere : ShapeType.Capsule, A = sphere ? default : new V3(0f, -0.5f, 0f), B = sphere ? default : new V3(0f, 0.5f, 0f), Radius = 0.2f + Rand() * 0.4f };
            S0[i] = SweepFilter.From(Caps[i], P0[i]);
            S1[i] = SweepFilter.From(Caps[i], P1[i]);
            MB[i] = new BodyMass { Frame = new Pose(RandQ(), RandV(0.3f)), InvMass = 0.5f + Rand(), InvInertia = new V3(0.5f + Rand(), 0.5f + Rand(), 0.5f + Rand()) };
        }
    }

    static void Expect(string name, bool ok, int i)
    {
        if (ok) return;
        failures++;
        if (failures < 20) Console.WriteLine($"  verification failed: {name} at input {i}");
    }

    static bool Near(float a, float b, float tol) => MathF.Abs(a - b) <= tol * (1f + MathF.Abs(b));

    static bool NearV(V3 a, V3 b, float tol) => Near(a.x, b.x, tol) && Near(a.y, b.y, tol) && Near(a.z, b.z, tol);

    static void Verify()
    {
        for (int i = 0; i < N; i++)
        {
            V3 a = A[i], b = B[i], u = U[i], n = Nn[i];
            var bh = BasicHit.From(CastHits[i]);
            Expect("BasicHit.From", bh.Body == i && bh.Normal.Equals(Nn[i]) && BasicHit.From(DistanceHits[i]).Position.Equals(B[i]) && BasicHit.From(RayHits[i]).Position.Equals(C[i]), i);
            var tt = Tracked[i];
            Expect("TrackedTransform.PointDisplacement", NearV(tt.Current.InverseApply(c(i) + tt.PointDisplacement(c(i))), tt.Previous.InverseApply(c(i)), 1e-3f) && NearV(tt.PointVelocity(c(i), 0.5f), tt.PointDisplacement(c(i)) * 2f, 1e-5f), i);
            Expect("BodyMath.WorldCenterOfMass", NearV(BodyMath.WorldCenterOfMass(P0[i], MA[i]), P0[i].Apply(MA[i].Frame.pos), 1e-6f), i);
            Expect("CharacterProperties.SlopeDot", Near(CharacterProperties.SlopeDot(60f), 0.5f, 1e-5f), i);
            Expect("SweepFilter.From", NearV(S0[i].Center, P0[i].pos, 1e-5f) && S0[i].Radius == Caps[i].Radius, i);
            Expect("SweepFilter.MayHit", SweepFilter.MayHit(S0[i], default, S0[i]), i);
            var p = CharacterMath.ProjectOnVector(a, b);
            Expect("ProjectOnVector", M.Length(M.Cross(p, b)) <= 1e-3f * (1f + M.Length(a)) && MathF.Abs(M.Dot(a - p, b)) <= 1e-3f * (1f + M.Length(a) * M.Length(b)), i);
            var ro = CharacterMath.ReorientVectorOnPlaneAlongDirection(a, n, V3.Up);
            Expect("ReorientVectorOnPlaneAlongDirection", Near(M.Length(ro), M.Length(a), 1e-4f) && MathF.Abs(M.Dot(ro, n)) <= 1e-3f * (1f + M.Length(a)), i);
            var rp = CharacterMath.ReverseProjectOnVector(a, u, 7f);
            Expect("ReverseProjectOnVector", M.Length(rp) <= 7f + 1e-4f || rp.Equals(a), i);
            double refAngle = Math.Acos(Math.Clamp((a.x * (double)b.x + a.y * (double)b.y + a.z * (double)b.z) / Math.Sqrt((a.x * (double)a.x + a.y * (double)a.y + a.z * (double)a.z) * (b.x * (double)b.x + b.y * (double)b.y + b.z * (double)b.z)), -1, 1));
            Expect("AngleRadians", Math.Abs(CharacterMath.AngleRadians(a, b) - refAngle) <= 2e-4, i);
            float x = F[i] * 4f;
            Expect("Exp", Math.Abs(CharacterMath.Exp(x) / Math.Exp(x) - 1.0) <= 2e-6, i);
            Expect("ClampToMaxLength", M.Length(CharacterMath.ClampToMaxLength(a, 3f)) <= 3f + 1e-4f, i);
            float sh = MathF.Abs(F[i]);
            Expect("GetSharpnessInterpolant", Math.Abs(CharacterMath.GetSharpnessInterpolant(sh, 1f / 60f) - (1.0 - Math.Exp(-sh / 60.0))) <= 1e-6, i);
            var g = a;
            CharacterMath.ProjectVelocityOnGrounding(ref g, n, V3.Up);
            Expect("ProjectVelocityOnGrounding", MathF.Abs(M.Dot(g, n)) <= 1e-3f * (1f + M.Length(a)), i);
            var lr = CharacterMath.LookRotationSafe(u, V3.Up);
            Expect("LookRotationSafe", MathF.Abs(u.y) > 0.999f || NearV(lr * V3.Forward, u, 1e-4f), i);
            var cr = CharacterMath.CreateRotationWithUpPriority(n, u);
            Expect("CreateRotationWithUpPriority", NearV(cr * V3.Up, n, 1e-4f), i);
            Q rot = R[i];
            V3 pos = a;
            CharacterMath.SetRotationAroundPoint(ref rot, ref pos, b, R[(i + 1) & (N - 1)]);
            Expect("SetRotationAroundPoint", Near(M.Length(pos - b), M.Length(a - b), 1e-4f), i);
            var d = CharacterMath.CalculatePointDisplacement(P0[i], P1[i], c(i));
            Expect("CalculatePointDisplacement", NearV(P1[i].InverseApply(c(i) + d), P0[i].InverseApply(c(i)), 1e-3f), i);
            CharacterMath.GetAxisSystemFromForward(u, out var right, out var up);
            Expect("GetAxisSystemFromForward", MathF.Abs(M.Dot(right, u)) < 1e-4f && MathF.Abs(M.Dot(up, u)) < 1e-4f && Near(M.Length(up), 1f, 1e-4f), i);
            var gv = a;
            CharacterControl.StandardGroundMoveInterpolated(ref gv, b, 10f, 1f / 60f, V3.Up, n);
            Expect("StandardGroundMoveInterpolated", MathF.Abs(M.Dot(gv, n)) <= 1e-3f * (1f + M.Length(a) + M.Length(b)), i);
            var av = new V3(a.x, 0f, a.z) * 0.1f;
            CharacterControl.StandardAirMove(ref av, b * 60f, 2f, V3.Up, 1f / 60f, true);
            Expect("StandardAirMove", M.Length(new V3(av.x, 0f, av.z)) <= 2f + 1e-4f, i);
            var add = b;
            CharacterControl.ClampAdditiveVelocityToMaxSpeedOnPlane(ref add, new V3(a.x, 0f, a.z) * 0.1f, 2f, V3.Up, false);
            var tot = new V3(a.x, 0f, a.z) * 0.1f + add;
            Expect("ClampAdditiveVelocityToMaxSpeedOnPlane", M.Length(new V3(tot.x, 0f, tot.z)) <= MathF.Max(2f, M.Length(new V3(a.x, 0f, a.z) * 0.1f)) * 1.415f + 1e-3f, i);
            var dv = a;
            CharacterControl.ApplyDragToVelocity(ref dv, 1f / 60f, 3f);
            Expect("ApplyDragToVelocity", NearV(dv, a / (1f + 3f / 60f), 1e-5f), i);
            var sr = R[i];
            CharacterControl.SlerpRotationTowardsDirection(ref sr, 1f / 60f, u, 8f);
            Expect("SlerpRotationTowardsDirection", Near(M.Length(new V3(sr.x, sr.y, sr.z)) * M.Length(new V3(sr.x, sr.y, sr.z)) + sr.w * sr.w, 1f, 1e-4f), i);
            var pv = BodyMath.PointVelocity(VA[i], MA[i], P0[i], c(i));
            var com = P0[i].Apply(MA[i].Frame.pos);
            var w = (P0[i].rot * MA[i].Frame.rot) * VA[i].Angular;
            Expect("PointVelocity", NearV(pv, VA[i].Linear + M.Cross(w, c(i) - com), 1e-5f), i);
            BodyMath.SolveCollisionImpulses(VA[i], VB[i], MA[i], MB[i], P0[i], P1[i], c(i), u, out var ia, out var ib);
            var va = VA[i];
            var vb = VB[i];
            BodyMath.ApplyImpulse(ref va, MA[i], P0[i], ia, c(i));
            BodyMath.ApplyImpulse(ref vb, MB[i], P1[i], ib, c(i));
            float before = M.Dot(BodyMath.PointVelocity(VB[i], MB[i], P1[i], c(i)) - BodyMath.PointVelocity(VA[i], MA[i], P0[i], c(i)), u);
            float after = M.Dot(BodyMath.PointVelocity(vb, MB[i], P1[i], c(i)) - BodyMath.PointVelocity(va, MA[i], P0[i], c(i)), u);
            Expect("SolveCollisionImpulses", before <= 0f ? ia.Equals(default(V3)) : MathF.Abs(after) <= 1e-3f * (1f + before), i);
        }
    }

    static V3 c(int i) => C[i] * 0.2f;

    struct ProjectOnVector : IOp { public float Run(int i) => CharacterMath.ProjectOnVector(A[i], B[i]).x; }
    struct Reorient : IOp { public float Run(int i) => CharacterMath.ReorientVectorOnPlaneAlongDirection(A[i], Nn[i], V3.Up).x; }
    struct ReverseProject : IOp { public float Run(int i) => CharacterMath.ReverseProjectOnVector(A[i], U[i], 7f).x; }
    struct AngleRadians : IOp { public float Run(int i) => CharacterMath.AngleRadians(A[i], B[i]); }
    struct Exp : IOp { public float Run(int i) => CharacterMath.Exp(F[i]); }
    struct ClampToMaxLength : IOp { public float Run(int i) => CharacterMath.ClampToMaxLength(A[i], 3f).x; }
    struct Sharpness : IOp { public float Run(int i) => CharacterMath.GetSharpnessInterpolant(F[i], 1f / 60f); }
    struct ProjectVelocityOnGrounding : IOp { public float Run(int i) { var v = A[i]; CharacterMath.ProjectVelocityOnGrounding(ref v, Nn[i], V3.Up); return v.x; } }
    struct LookRotationSafe : IOp { public float Run(int i) => CharacterMath.LookRotationSafe(U[i], V3.Up).x; }
    struct UpPriority : IOp { public float Run(int i) => CharacterMath.CreateRotationWithUpPriority(Nn[i], U[i]).x; }
    struct RotateAroundPoint : IOp { public float Run(int i) { var q = R[i]; var p = A[i]; CharacterMath.SetRotationAroundPoint(ref q, ref p, B[i], R[(i + 1) & (N - 1)]); return p.x; } }
    struct PointDisplacement : IOp { public float Run(int i) => CharacterMath.CalculatePointDisplacement(P0[i], P1[i], C[i]).x; }
    struct PointDisplacementFromVelocity : IOp { public float Run(int i) => CharacterMath.CalculatePointDisplacementFromVelocity(1f / 60f, P0[i], A[i], U[i], C[i]).x; }
    struct AxisSystem : IOp { public float Run(int i) { CharacterMath.GetAxisSystemFromForward(U[i], out var r, out var u); return r.x + u.y; } }
    struct HitAngle : IOp { public float Run(int i) => CharacterMath.CalculateAngleOfHitWithGroundUp(Nn[i], U[i], U[(i + 1) & (N - 1)], V3.Up); }
    struct VariableRateRotation : IOp { public float Run(int i) => CharacterMath.AddVariableRateRotationFromFixedRateRotation(R[i], R[(i + 1) & (N - 1)], 1f / 144f, 1f / 60f).x; }
    struct SlopeAngle : IOp { public float Run(int i) => CharacterControl.GetSlopeAngleTowardsDirection(false, U[i], Nn[i], V3.Up); }
    struct GroundMoveInterpolated : IOp { public float Run(int i) { var v = A[i]; CharacterControl.StandardGroundMoveInterpolated(ref v, B[i], 10f, 1f / 60f, V3.Up, Nn[i]); return v.x; } }
    struct GroundMoveAccelerated : IOp { public float Run(int i) { var v = A[i] * 0.1f; CharacterControl.StandardGroundMoveAccelerated(ref v, B[i] * 10f, 6f, 1f / 60f, V3.Up, Nn[i], false); return v.x; } }
    struct AirMove : IOp { public float Run(int i) { var v = A[i] * 0.1f; CharacterControl.StandardAirMove(ref v, B[i] * 10f, 6f, V3.Up, 1f / 60f, false); return v.x; } }
    struct ClampAdditive : IOp { public float Run(int i) { var v = B[i]; CharacterControl.ClampAdditiveVelocityToMaxSpeedOnPlane(ref v, A[i] * 0.1f, 2f, V3.Up, false); return v.x; } }
    struct Interpolate : IOp { public float Run(int i) { var v = A[i]; CharacterControl.InterpolateVelocityTowardsTarget(ref v, B[i], 1f / 60f, 10f); return v.x; } }
    struct Drag : IOp { public float Run(int i) { var v = A[i]; CharacterControl.ApplyDragToVelocity(ref v, 1f / 60f, 3f); return v.x; } }
    struct Jump : IOp { public float Run(int i) { var s = CharacterState.At(P0[i]); s.RelativeVelocity = A[i]; CharacterControl.StandardJump(ref s, B[i], true, V3.Up); return s.RelativeVelocity.y; } }
    struct SlerpDirection : IOp { public float Run(int i) { var q = R[i]; CharacterControl.SlerpRotationTowardsDirection(ref q, 1f / 60f, U[i], 8f); return q.x; } }
    struct SlerpAroundUp : IOp { public float Run(int i) { var q = R[i]; CharacterControl.SlerpRotationTowardsDirectionAroundUp(ref q, 1f / 60f, U[i], V3.Up, 8f); return q.x; } }
    struct SlerpUp : IOp { public float Run(int i) { var q = R[i]; CharacterControl.SlerpCharacterUpTowardsDirection(ref q, 1f / 60f, U[i], 8f); return q.x; } }
    struct OrbitTurn : IOp { public float Run(int i) { var c = new OrbitCamera { Yaw = F[i], Distance = 5f }; OrbitCameras.Turn(ref c, OrbitSettings.Default, A[i].x, A[i].y, A[i].z); return c.Yaw + c.Pitch + c.Distance; } }
    struct OrbitRotation : IOp { public float Run(int i) => OrbitCameras.Rotation(Nn[i], U[i], F[i], A[i].y * 0.3f).x; }
    struct OrbitSmooth : IOp { public float Run(int i) => OrbitCameras.Smooth(F[i], F[(i + 1) & (N - 1)], 10f, 1f / 60f); }
    static World camWorld = CamWorld();
    static World CamWorld()
    {
        var w = World.Create(64);
        int box = w.Shapes.AddBox(V3.Zero, new V3(1f), Q.Identity);
        for (int k = 0; k < 32; k++) w.AddStatic(box, new Pose(Q.Identity, new V3((k % 8) * 3f - 12f, 1f, (k / 8) * 3f - 6f)), Filter.Default);
        w.Shapes.AddSphere(V3.Zero, 0.2f);
        w.UpdateBroadphase();
        return w;
    }
    struct OrbitObstruct : IOp { public float Run(int i) => OrbitCameras.Obstruct(camWorld, 1, new V3(0f, 1f, 0f), U[i], 8f, Filter.Default, -1); }
    struct OrbitUpdate : IOp { public float Run(int i) { var c = new OrbitCamera { Yaw = F[i] * 3f, Pitch = 0.3f, Distance = 8f, Free = 4f }; return OrbitCameras.Update(ref c, OrbitSettings.Default, camWorld, 1, new V3(0f, 1f, 0f), V3.Up, V3.Forward, Filter.Default, -1, 1f / 60f).pos.x; } }
    struct OrbitPlace : IOp { public float Run(int i) => OrbitCameras.Place(A[i], R[i], 4f).pos.x; }
    struct PointVelocity : IOp { public float Run(int i) => BodyMath.PointVelocity(VA[i], MA[i], P0[i], C[i]).x; }
    struct ApplyImpulse : IOp { public float Run(int i) { var v = VA[i]; BodyMath.ApplyImpulse(ref v, MA[i], P0[i], B[i], C[i]); return v.Angular.x; } }
    struct SolveImpulses : IOp { public float Run(int i) { BodyMath.SolveCollisionImpulses(VA[i], VB[i], MA[i], MB[i], P0[i], P1[i], C[i], U[i], out var a, out var b); return a.x + b.y; } }

    internal static readonly CastHit[] CastHits = new CastHit[N];
    internal static readonly DistanceHit[] DistanceHits = new DistanceHit[N];
    internal static readonly RayHit[] RayHits = new RayHit[N];
    internal static readonly BasicHit[] Basic = new BasicHit[N];
    internal static readonly TrackedTransform[] Tracked = new TrackedTransform[N];
    internal static readonly Material[] Materials = new Material[N];

    static void FillHits()
    {
        for (int i = 0; i < N; i++)
        {
            CastHits[i] = new CastHit { Fraction = Rand(), Position = A[i], Normal = Nn[i], Body = i, SubKey = i & 7, Material = (ushort)(i & 3) };
            DistanceHits[i] = new DistanceHit { Distance = F[i], Position = B[i], Normal = U[i], Body = i, SubKey = i & 7, Material = (ushort)(i & 3) };
            RayHits[i] = new RayHit { Fraction = Rand(), Position = C[i], Normal = Nn[i], Body = i, SubKey = i & 7, Material = (ushort)(i & 3) };
            Basic[i] = BasicHit.From(CastHits[i]);
            Tracked[i] = new TrackedTransform { Previous = P0[i], Current = P1[i] };
            Materials[i] = new Material { Friction = Rand(), Response = (CollisionResponse)(i % 4), CustomTags = (byte)i };
        }
    }

    struct HitFromCast : IOp { public float Run(int i) => BasicHit.From(CastHits[i]).Position.x; }
    struct HitFromDistance : IOp { public float Run(int i) => BasicHit.From(DistanceHits[i]).Position.x; }
    struct HitFromRay : IOp { public float Run(int i) => BasicHit.From(RayHits[i]).Position.x; }
    struct CharacterHitCreate : IOp { public float Run(int i) => CharacterHit.Create(Basic[i], (i & 1) != 0, (i & 2) != 0, A[i]).CharacterVelocityAfterHit.x; }
    struct ProjectionHitCreate : IOp { public float Run(int i) => ProjectionHit.Create(Basic[i], (i & 1) != 0).Hit.Normal.y; }
    struct CharacterMass : IOp { public float Run(int i) => BodyMass.Character((i & 1) != 0, 1f + Rand01(i)).InvMass; }
    struct CenterOfMass : IOp { public float Run(int i) => BodyMath.WorldCenterOfMass(P0[i], MA[i]).x; }
    struct InertiaRotation : IOp { public float Run(int i) => BodyMath.InertiaRotation(P0[i], MA[i]).x; }
    struct Collidable : IOp { public float Run(int i) => BodyMath.IsCollidable(Materials[i]) ? 1f : 0f; }
    struct PhysicsTag : IOp { public float Run(int i) => BodyMath.HasPhysicsTag(Materials[i].CustomTags, (byte)(1 << (i & 7))) ? 1f : 0f; }
    struct MovePositionVelocity : IOp { public float Run(int i) => CharacterControl.GetLinearVelocityForMovePosition(1f / 60f, A[i]).x; }
    struct SlopeDot : IOp { public float Run(int i) => CharacterProperties.SlopeDot(F[i] * 4f); }
    struct CollisionDetectionActive : IOp { public float Run(int i) { var p = CharacterProperties.Default; p.SetCollisionDetectionActive((i & 1) != 0); return p.DetectMovementCollisions ? 1f : 0f; } }
    struct TrackedAt : IOp { public float Run(int i) => TrackedTransform.At(P0[i]).Current.pos.x; }
    struct TrackedDisplacement : IOp { public float Run(int i) => Tracked[i].PointDisplacement(C[i]).x; }
    struct TrackedVelocity : IOp { public float Run(int i) => Tracked[i].PointVelocity(C[i], 1f / 60f).x; }
    struct RulesCreate : IOp { public float Run(int i) => BasicRules.Create(default).Control.GroundMaxSpeed; }
    struct DefaultRulesCreate : IOp { public float Run(int i) => DefaultRules.Create().GravityVector.y; }

    static float Rand01(int i) => F[i] * 0.05f + 1f;

    struct SweepFrom : IOp { public float Run(int i) => SweepFilter.From(Caps[i], P0[i]).Center.x; }
    struct SweepMayHit : IOp { public float Run(int i) => SweepFilter.MayHit(S0[i], B[i] * 0.3f, S1[i]) ? 1f : 0f; }

    [MethodImpl(MethodImplOptions.NoInlining)]
    static float Pass<T>(ref T op, int n) where T : struct, IOp
    {
        float acc = 0f;
        for (int i = 0; i < n; i++) acc += op.Run(i);
        return acc;
    }

    internal static long Measure<T>(string name, int n = N, int warm = 50) where T : struct, IOp
    {
        var op = default(T);
        for (int w = 0; w < warm; w++) sink += Pass(ref op, n);
        long t0 = Stopwatch.GetTimestamp();
        sink += Pass(ref op, n);
        double one = Math.Max(1, Stopwatch.GetTimestamp() - t0);
        int reps = (int)Math.Clamp(Stopwatch.Frequency * 0.01 / one, 4, 100_000);
        var rounds = new double[7];
        long alloc0 = GC.GetAllocatedBytesForCurrentThread();
        for (int r = 0; r < rounds.Length; r++)
        {
            long s = Stopwatch.GetTimestamp();
            for (int k = 0; k < reps; k++) sink += Pass(ref op, n);
            rounds[r] = (Stopwatch.GetTimestamp() - s) * 1e9 / Stopwatch.Frequency / ((double)reps * n);
        }
        long alloc = GC.GetAllocatedBytesForCurrentThread() - alloc0;
        Array.Sort(rounds);
        Report(name, rounds[rounds.Length / 2], alloc);
        return alloc;
    }

    static void Report(string name, double ns, long alloc) => Console.WriteLine($"  {name,-44} {ns,8:F2} {1e9 / ns,16:N0} {alloc,8}");

    public static int Run()
    {
        Console.WriteLine($"py character methods: {N} seeded inputs per method, 7-round median, {System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription}, {System.Runtime.InteropServices.RuntimeInformation.ProcessArchitecture}");
        Fill();
        FillHits();
        Verify();
        if (failures > 0)
        {
            Console.WriteLine($"  {failures} verification failures, not timing");
            return 1;
        }
        Console.WriteLine($"  all outputs verified; {"method",-44} {"ns/op",8} {"ops/s",16} {"alloc",8}");
        Measure<ProjectOnVector>("CharacterMath.ProjectOnVector");
        Measure<OrbitTurn>("OrbitCameras.Turn");
        Measure<OrbitRotation>("OrbitCameras.Rotation");
        Measure<OrbitSmooth>("OrbitCameras.Smooth");
        Measure<OrbitPlace>("OrbitCameras.Place");
        Measure<OrbitObstruct>("OrbitCameras.Obstruct");
        Measure<OrbitUpdate>("OrbitCameras.Update");
        Measure<Reorient>("CharacterMath.ReorientVectorOnPlaneAlongDirection");
        Measure<ReverseProject>("CharacterMath.ReverseProjectOnVector");
        Measure<AngleRadians>("CharacterMath.AngleRadians");
        Measure<Exp>("CharacterMath.Exp");
        Measure<ClampToMaxLength>("CharacterMath.ClampToMaxLength");
        Measure<Sharpness>("CharacterMath.GetSharpnessInterpolant");
        Measure<ProjectVelocityOnGrounding>("CharacterMath.ProjectVelocityOnGrounding");
        Measure<LookRotationSafe>("CharacterMath.LookRotationSafe");
        Measure<UpPriority>("CharacterMath.CreateRotationWithUpPriority");
        Measure<RotateAroundPoint>("CharacterMath.SetRotationAroundPoint");
        Measure<PointDisplacement>("CharacterMath.CalculatePointDisplacement");
        Measure<PointDisplacementFromVelocity>("CharacterMath.PointDisplacementFromVelocity");
        Measure<AxisSystem>("CharacterMath.GetAxisSystemFromForward");
        Measure<HitAngle>("CharacterMath.CalculateAngleOfHitWithGroundUp");
        Measure<VariableRateRotation>("CharacterMath.AddVariableRateRotation");
        Measure<SlopeAngle>("CharacterControl.GetSlopeAngleTowardsDirection");
        Measure<GroundMoveInterpolated>("CharacterControl.StandardGroundMoveInterpolated");
        Measure<GroundMoveAccelerated>("CharacterControl.StandardGroundMoveAccelerated");
        Measure<AirMove>("CharacterControl.StandardAirMove");
        Measure<ClampAdditive>("CharacterControl.ClampAdditiveVelocityToMaxSpeed");
        Measure<Interpolate>("CharacterControl.InterpolateVelocityTowardsTarget");
        Measure<Drag>("CharacterControl.ApplyDragToVelocity");
        Measure<Jump>("CharacterControl.StandardJump");
        Measure<SlerpDirection>("CharacterControl.SlerpRotationTowardsDirection");
        Measure<SlerpAroundUp>("CharacterControl.SlerpRotationAroundUp");
        Measure<SlerpUp>("CharacterControl.SlerpCharacterUpTowardsDirection");
        Measure<PointVelocity>("BodyMath.PointVelocity");
        Measure<ApplyImpulse>("BodyMath.ApplyImpulse");
        Measure<SolveImpulses>("BodyMath.SolveCollisionImpulses");
        Measure<SweepFrom>("SweepFilter.From");
        Measure<SweepMayHit>("SweepFilter.MayHit");
        Measure<HitFromCast>("BasicHit.From(CastHit)");
        Measure<HitFromDistance>("BasicHit.From(DistanceHit)");
        Measure<HitFromRay>("BasicHit.From(RayHit)");
        Measure<CharacterHitCreate>("CharacterHit.Create");
        Measure<ProjectionHitCreate>("ProjectionHit.Create");
        Measure<CharacterMass>("BodyMass.Character");
        Measure<CenterOfMass>("BodyMath.WorldCenterOfMass");
        Measure<InertiaRotation>("BodyMath.InertiaRotation");
        Measure<Collidable>("BodyMath.IsCollidable");
        Measure<PhysicsTag>("BodyMath.HasPhysicsTag");
        Measure<MovePositionVelocity>("CharacterControl.GetLinearVelocityForMovePosition");
        Measure<SlopeDot>("CharacterProperties.SlopeDot");
        Measure<CollisionDetectionActive>("CharacterProperties.SetCollisionDetectionActive");
        Measure<TrackedAt>("TrackedTransform.At");
        Measure<TrackedDisplacement>("TrackedTransform.PointDisplacement");
        Measure<TrackedVelocity>("TrackedTransform.PointVelocity");
        Measure<RulesCreate>("BasicRules.Create");
        Measure<DefaultRulesCreate>("DefaultRules.Create");
        int scene = Scene.Run();
        Console.WriteLine($"  sink {sink:G3}");
        return scene;
    }
}
