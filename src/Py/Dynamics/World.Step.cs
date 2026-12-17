using System;
using System.Runtime.InteropServices;

namespace Py
{
    public unsafe partial struct World
    {
        public int AddJoint(in Joint joint) => Joints.Add(joint);

        public readonly int ManifoldCount => dyn.Manifolds.Length;

        public readonly Manifold GetManifold(int i) => dyn.Manifolds.Ptr[i];

        public readonly int ContactPointCount => dyn.PointCount;

        public const int MaxWorkers = 64;

        public void Step() => Step(1);

        public void Step(int workers)
        {
            workers = workers < 1 ? 1 : workers > MaxWorkers ? MaxWorkers : workers;
            var s = EnsureShared(workers);
            if (workers > 1) StepPool.Begin(s, workers);
            Advance();
            if (workers > 1) StepPool.End(s);
        }

        StepShared* EnsureShared(int workers)
        {
            if (dyn.Shared == null)
            {
                dyn.SharedRaw = Marshal.AllocHGlobal(sizeof(StepShared) + 64);
                dyn.Shared = (StepShared*)(((long)dyn.SharedRaw + 63) & ~63L);
                *dyn.Shared = default;
            }
            if (dyn.Workers.Length < workers)
            {
                dyn.Workers.Resize(workers);
            }
            var s = dyn.Shared;
            s->Workers = workers;
            s->Scratch = dyn.Workers.Ptr;
            return s;
        }

        void ParallelBroadphase()
        {
            UpdateStaticBroadphase();
            var s = dyn.Shared;
            s->Bodies = Bodies.Ptr;
            s->Shapes = Shapes.Shapes.Ptr;
            s->Bounds = Bounds.Ptr;
            s->Count = Bodies.Length;
            StepPool.Phase(s, StepPhase.Bounds);
            FinishBroadphase();
        }

        void Advance()
        {
            float dt = FixedDelta;
            int subs = (Substeps < 1 ? 1 : Substeps) * (SolverIterations < 1 ? 1 : SolverIterations);
            float h = dt / subs;
            RefreshMasses();
            Events.Clear();
            ApplySpans(Tick);
            WakeSpanEdges(Tick);
            ApplyExternal(dt);
            ParallelBroadphase();
            FindPairs(dt);
            GatherBodies();
            BuildManifolds(dt);
            float hz = M.Min(Solver.ContactHertzOr, 0.25f / h);
            var contactSoft = Soft.Make(hz, Solver.ContactDampingOr, h);
            var staticSoft = Soft.Make(2f * hz, Solver.ContactDampingOr, h);
            var jointSoft = Soft.Make(M.Min(Solver.JointHertzOr, 0.5f / h), Solver.JointDampingOr, h);
            PrepareContacts();
            PrepareJoints(h);
            var sp = SoftFor(contactSoft, staticSoft, h, Solver.PushoutOr);
            for (int s = 0; s < subs; s++)
            {
                IntegrateGravity(h);
                WarmStartJoints();
                WarmStartContacts();
                SolveJoints(h, jointSoft, true);
                SolveContacts(sp, true);
                IntegratePositions(h);
                SolveJoints(h, jointSoft, false);
                SolveContacts(sp, false);
                AccumulateJointTotals();
            }
            ApplyRestitution(Solver.RestitutionThresholdOr);
            StoreWarm();
            BreakJoints();
            WriteBack();
            BuildEvents();
            ParallelBroadphase();
            UpdateSleep(dt);
            Tick++;
        }

        void ApplyExternal(float dt)
        {
            int n = Bodies.Length;
            var bodies = Bodies.Ptr;
            var motions = Motions.Ptr;
            WakePushed();
            for (int i = 0; i < Pushes.Length; i++)
            {
                ref var p = ref Pushes.Ptr[i];
                if ((uint)p.Body >= (uint)n) continue;
                ref var b = ref bodies[p.Body];
                if (!b.IsAlive || !b.IsDynamic || (b.Flags & BodyFlags.Kinematic) != 0 || (b.Mode & Modes.Frozen) != 0) continue;
                ref var m = ref motions[p.Body];
                m.Linear += (p.Impulse + p.Force * dt) * m.InvMass + p.VelocityChange;
                var inertia = b.Pose.rot * m.CenterOfMass.rot;
                var local = M.Conjugate(inertia) * (p.AngularImpulse + p.Torque * dt);
                m.Angular += m.InvInertia * local;
            }
            Pushes.Clear();
            WakeForced();
            ApplyForces(dt);
            for (int i = 0; i < n; i++)
            {
                ref var b = ref bodies[i];
                if (!b.IsAlive || !b.IsDynamic || (b.Flags & (BodyFlags.Kinematic | BodyFlags.Sleeping)) != 0 || (b.Mode & Modes.Frozen) != 0) continue;
                ref var m = ref motions[i];
                m.Linear *= M.Clamp(1f - m.LinearDamping * dt, 0f, 1f);
                m.Angular *= M.Clamp(1f - m.AngularDamping * dt, 0f, 1f);
                if (m.MaxLinearSpeed > 0f) m.Linear = M.ClampLength(m.Linear, m.MaxLinearSpeed);
            }
        }

        void GatherBodies()
        {
            int n = Bodies.Length;
            dyn.SolverMap.Resize(n);
            dyn.SolverBodies.Clear();
            dyn.SolverBodies.Add(new SolverBody { Rot = Q.Identity, Rot0 = Q.Identity, Body = -1 });
            dyn.States.Resize(n + 1);
            var st = dyn.States.Ptr;
            st[0] = default;
            var bodies = Bodies.Ptr;
            var motions = Motions.Ptr;
            var map = dyn.SolverMap.Ptr;
            for (int i = 0; i < n; i++)
            {
                ref var b = ref bodies[i];
                map[i] = 0;
                if (!b.IsAlive || !b.IsDynamic || (b.Flags & BodyFlags.Sleeping) != 0) continue;
                ref var m = ref motions[i];
                bool kin = (b.Flags & BodyFlags.Kinematic) != 0;
                bool frozen = (b.Mode & Modes.Frozen) != 0;
                var inertia = b.Pose.rot * m.CenterOfMass.rot;
                var sb = new SolverBody
                {
                    Com = b.Pose.Apply(m.CenterOfMass.pos),
                    Rot = b.Pose.rot,
                    Rot0 = b.Pose.rot,
                    InertiaRot = m.CenterOfMass.rot,
                    Body = i,
                    Moves = (byte)(frozen || (kin && (b.Flags & BodyFlags.Character) != 0) ? 0 : 1)
                };
                var state = default(BodyState);
                if (!frozen)
                {
                    state.V = m.Linear;
                    state.W = inertia * m.Angular;
                }
                if (!kin && !frozen)
                {
                    if ((b.Mode & Modes.NoGravity) == 0) sb.Gravity = m.GravityFactor;
                    sb.InvMass = m.InvMass;
                    sb.InvLocal = m.InvInertia;
                    sb.InvI = Mat.WorldInverseInertia(inertia, m.InvInertia);
                }
                state.InvMass = sb.InvMass;
                int k = dyn.SolverBodies.Add(sb);
                st[k] = state;
                map[i] = k;
            }
        }

        void IntegrateGravity(float h)
        {
            var s = dyn.Shared;
            s->H = h;
            s->Count = dyn.SolverBodies.Length - 1;
            StepPool.Phase(s, StepPhase.Gravity);
        }

        void IntegratePositions(float h)
        {
            var s = dyn.Shared;
            s->H = h;
            s->Count = dyn.SolverBodies.Length - 1;
            StepPool.Phase(s, StepPhase.Integrate);
        }

        void WriteBack()
        {
            var s = dyn.Shared;
            s->Bodies = Bodies.Ptr;
            s->Motions = Motions.Ptr;
            s->Count = dyn.SolverBodies.Length - 1;
            StepPool.Phase(s, StepPhase.WriteBack);
        }

        void DisposeDynamics()
        {
            Joints.Dispose();
            Events.Dispose();
            WarmContacts.Dispose();
            Touching.Dispose();
            dyn.Dispose();
        }
    }
}
