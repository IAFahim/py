using System;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;

namespace Py
{
    public unsafe partial struct World
    {
        public int AddJoint(in Joint joint)
        {
            int index = Joints.Add(joint);
            ref var added = ref Joints.Ptr[index];
            if (servoSeams.Length != 0 || (added.Type == JointType.Hinge && added.EnableDrive != 0 && BoundedServo(added)))
            {
                if (servoSeams.Length > index) servoSeams.Length = index;
                servoSeams.Resize(Joints.Length);
            }
            if (added.Type == JointType.Grab && added.Enabled != 0 && added.Broken == 0)
            {
                Wake(added.BodyA);
                Wake(added.BodyB);
            }
            return index;
        }

        internal int AttachJoint(in Joint joint, in ServoSeam seam)
        {
            int slot = AddJoint(joint);
            if (joint.Arc == WrappedArc)
            {
                if (servoSeams.Length <= slot) servoSeams.Resize(slot + 1);
                servoSeams.Ptr[slot] = seam;
            }
            return slot;
        }

        internal void DetachJoint(int slot, out Joint joint, out ServoSeam seam)
        {
            joint = Joints.Ptr[slot];
            seam = joint.Arc == WrappedArc && slot < servoSeams.Length ? servoSeams.Ptr[slot] : default;
            if (servoSeams.Length > slot) servoSeams.Length = slot;
            Joints.Length = slot;
        }

        public readonly int ManifoldCount => dyn.Manifolds.Length;

        public readonly Manifold GetManifold(int i) => dyn.Manifolds.Ptr[i];

        public readonly int ContactPointCount => dyn.PointCount;

        public const int MaxWorkers = 64;

        const int BodiesPerWorker = 250;

        static int Clamp(int workers) => workers < 1 ? 1 : workers > MaxWorkers ? MaxWorkers : workers;

        public readonly int WorkersFor(int most) => Math.Min(Clamp(most), 1 + AwakeCount / BodiesPerWorker);

        public void Step()
        {
            EnsureShared(1);
            Advance();
        }

        public void Step(int workers)
        {
            workers = Clamp(workers);
            if (workers == 1)
            {
                Step();
                return;
            }
            var s = EnsureShared(workers);
            StepPool.Begin(s, workers);
            try
            {
                Advance();
            }
            finally
            {
                StepPool.End(s);
            }
        }

        public static void Open(World* world, int workers) => StepTeam.Open(world->EnsureShared(Clamp(workers)));

        public static void Join(World* world)
        {
            var s = world->dyn.Shared;
            int id = Interlocked.Increment(ref s->Team.Arrived) - 1;
            if (id > 0)
            {
                if (id < s->Workers) StepTeam.Follow(s, id);
                return;
            }
            try
            {
                world->Advance();
            }
            finally
            {
                StepTeam.Close(s);
            }
        }

        public static int Help(World* world)
        {
            var s = world->dyn.Shared;
            return s == null ? -1 : StepTeam.Help(s);
        }

        internal readonly int StepJoined => dyn.Shared == null ? 0 : Volatile.Read(ref dyn.Shared->Team.Arrived);

        internal readonly int StepWorkersOut => dyn.Shared == null ? -1 : Volatile.Read(ref dyn.Shared->Team.Away);

        static void ResizeScratch<T>(ref AlignedBuf<T> buffer, int length) where T : unmanaged
        {
            if (length > buffer.Capacity)
            {
                if (buffer.Capacity == 0 && length < 16)
                {
                    int size = 1;
                    while (size < length) size *= 2;
                    buffer = AlignedBuf<T>.Exact(size);
                }
                else buffer.Reserve(length);
            }
            buffer.Length = length;
        }

        StepShared* EnsureShared(int workers)
        {
            if (dyn.Shared == null)
            {
                var raw = PyMemory.Alloc(sizeof(StepShared) + 64, 64);
                var shared = (StepShared*)(((long)raw + 63) & ~63L);
                *shared = default;
                StepTeam.Init(shared);
                dyn.SharedRaw = (IntPtr)raw;
                Interlocked.MemoryBarrier();
                dyn.Shared = shared;
            }
            if (dyn.Workers.Length < workers)
            {
                ResizeScratch(ref dyn.Workers, workers);
            }
            var s = dyn.Shared;
            s->Workers = workers;
            s->Scratch = dyn.Workers.Ptr;
            return s;
        }

        void StartBroadphase(float dt)
        {
            UpdateStaticBroadphase();
            var s = dyn.Shared;
            s->Bodies = Bodies.Ptr;
            s->Motions = Motions.Ptr;
            s->Shapes = Shapes.Shapes.Ptr;
            s->Bounds = Bounds.Ptr;
            s->H = dt;
            s->Count = Bodies.Length;
            StepTeam.Phase(s, StepPhase.DampMovedBounds);
            bool moved = !dyn.Fresh || dyn.FreshTick != Tick || builtDynamicVersion != dynamicVersion;
            for (int k = 0; k < s->Workers; k++) moved |= s->Scratch[k].Moved;
            if (moved) FinishBroadphase();
            else RefreshLayers();
        }

        void ParallelBroadphase()
        {
            UpdateStaticBroadphase();
            var s = dyn.Shared;
            s->Bodies = Bodies.Ptr;
            s->Shapes = Shapes.Shapes.Ptr;
            s->Bounds = Bounds.Ptr;
            s->Count = Bodies.Length;
            StepTeam.Phase(s, StepPhase.Bounds);
            int pieces = s->Workers > 1 ? PlanRefit(4 * s->Workers) : 0;
            if (pieces > 0)
            {
                fixed (World* self = &this)
                {
                    s->Owner = self;
                    s->Count = pieces;
                    s->TaskNext.Value = 0;
                    StepTeam.Phase(s, StepPhase.RefitTree);
                    s->Owner = null;
                }
            }
            if (!RefitBroadphase(pieces)) return;
            int builds = s->Workers > 1 ? PlanRebuild(4 * s->Workers) : 0;
            if (builds > 0)
            {
                fixed (World* self = &this)
                {
                    s->Owner = self;
                    for (; builds > 0; builds = ContinueRebuild())
                    {
                        s->Count = builds;
                        s->TaskNext.Value = 0;
                        StepTeam.Phase(s, StepPhase.RebuildTree);
                    }
                    s->Owner = null;
                }
            }
            FinishRebuild();
        }

        void Advance()
        {
            Lap(-1);
            float dt = FixedDelta;
            int subs = (Substeps < 1 ? 1 : Substeps) * (SolverIterations < 1 ? 1 : SolverIterations);
            float h = dt / subs;
            RefreshMasses();
            Events.Clear();
            Transitions.Clear();
            ApplySpans(Tick);
            WakeSpanEdges(Tick);
            ApplyExternal(dt);
            Lap(0);
            StartBroadphase(dt);
            Lap(1);
            FindPairs(dt);
            GatherBodies();
            Lap(5);
            BuildManifolds(dt);
            float hz = M.Min(Solver.ContactHertz > 0f ? Solver.ContactHertz : M.Max(Solver.ContactHertzOr, 0.125f / h), 0.25f / h);
            var contactSoft = Soft.Make(hz, Solver.ContactDampingOr, h);
            var staticSoft = Soft.Make(2f * hz, Solver.ContactDampingOr, h);
            var jointSoft = Soft.Make(M.Min(Solver.JointHertzOr, 0.25f / h), Solver.JointDampingOr, h);
            PrepareContacts();
            PrepareJoints(h);
            Lap(9);
            var sp = SoftFor(contactSoft, staticSoft, h, Solver.PushoutOr);
            for (int s = 0; s < subs; s++)
            {
                IntegrateGravity(h);
                WarmStartJoints(h, jointSoft);
                WarmStartContacts();
                SolveJoints(h, jointSoft, true);
                SolveContacts(sp, true);
                Lap(10);
                IntegratePositions(h);
                Lap(11);
                SolveJoints(h, jointSoft, false, s == subs - 1);
                SolveContacts(sp, false);
                Lap(10);
            }
            ApplyRestitution(Solver.RestitutionThresholdOr);
            Lap(12);
            StoreWarm();
            BreakJoints();
            Lap(13);
            WriteBack();
            if (bulletCount > 0) SweepBullets();
            Lap(14);
            BuildEvents();
            Lap(15);
            ParallelBroadphase();
            dyn.Fresh = true;
            dyn.FreshTick = Tick + 1;
            Lap(16);
            UpdateSleep(dt);
            Lap(17);
            Tick++;
        }

        internal void RepeatSolve()
        {
            var s = EnsureShared(1);
            StepShared.Colors(s, StepPhase.WarmStart);
            StepShared.Colors(s, StepPhase.Solve);
            StepShared.Colors(s, StepPhase.Relax);
        }

        internal void RepeatNarrow()
        {
            var s = EnsureShared(1);
            s->Count = dyn.PairKeys.Length;
            StepTeam.Phase(s, StepPhase.Narrow);
        }

        internal void RepeatPairs()
        {
            EnsureShared(1);
            TreePairsPhase(0);
        }

        internal void RepeatPrepare()
        {
            var s = EnsureShared(1);
            s->Count = dyn.PairInfos.Length;
            StepTeam.Phase(s, StepPhase.Prepare);
        }

        internal readonly StepShared* Jobs(out int pairs, out int infos, out int solverBodies, out int points)
        {
            pairs = dyn.PairKeys.Length;
            infos = dyn.PairInfos.Length;
            solverBodies = dyn.SolverBodies.Length;
            points = dyn.PointCount;
            return dyn.Shared;
        }

        internal readonly int BlockCount => dyn.Blocks.Length;

        internal const int Laps = 18;

        internal readonly long LapTicks(int lap) => dyn.LapTicks[lap];

        internal void ClearLaps()
        {
            for (int i = 0; i < Laps; i++) dyn.LapTicks[i] = 0;
        }

        [Conditional("PY_PHASES")]
        void Lap(int lap)
        {
            long now = Stopwatch.GetTimestamp();
            if (lap >= 0) dyn.LapTicks[lap] += now - dyn.LapStart;
            dyn.LapStart = now;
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
        }

        void GatherBodies()
        {
            int n = Bodies.Length;
            dyn.SolverMap.Reserve(n);
            dyn.SolverMap.Length = n;
            var s = dyn.Shared;
            s->Gather = new GatherJob
            {
                Bodies = Bodies.Ptr,
                Motions = Motions.Ptr,
                Map = dyn.SolverMap.Ptr
            };
            s->Count = n;
            StepTeam.Phase(s, StepPhase.GatherCount);
            int total = 1;
            for (int k = 0; k < s->Workers; k++) total += s->Scratch[k].Count;
            dyn.SolverBodies.Reserve(total);
            dyn.SolverBodies.Length = total;
            dyn.States.Resize(total);
            dyn.SolverBodies.Ptr[0] = new SolverBody { Rot = Q.Identity, Rot0 = Q.Identity, Body = -1 };
            dyn.States.Ptr[0] = default;
            s->Gather.SolverBodies = dyn.SolverBodies.Ptr;
            s->Gather.States = dyn.States.Ptr;
            StepTeam.Phase(s, StepPhase.GatherFill);
        }

        void IntegrateGravity(float h)
        {
            var s = dyn.Shared;
            s->H = h;
            s->Count = dyn.SolverBodies.Length - 1;
            StepTeam.Phase(s, StepPhase.Gravity);
        }

        void IntegratePositions(float h)
        {
            var s = dyn.Shared;
            s->H = h;
            s->Inertia = Joints.Length > 0;
            s->Count = dyn.SolverBodies.Length - 1;
            StepTeam.Phase(s, StepPhase.Integrate);
        }

        void WriteBack()
        {
            var s = dyn.Shared;
            s->Bodies = Bodies.Ptr;
            s->Motions = Motions.Ptr;
            s->Count = dyn.SolverBodies.Length - 1;
            StepTeam.Phase(s, StepPhase.WriteBack);
        }

        void DisposeDynamics()
        {
            Joints.Dispose();
            servoSeams.Dispose();
            Events.Dispose();
            Transitions.Dispose();
            WarmContacts.Dispose();
            Touching.Dispose();
            ContactCache.Dispose();
            GapCache.Dispose();
            dyn.Dispose();
        }
    }
}
