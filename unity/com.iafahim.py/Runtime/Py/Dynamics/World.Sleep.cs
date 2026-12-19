using System;

namespace Py
{
    public unsafe partial struct World
    {
        public readonly bool IsSleeping(int body) => (Bodies.Ptr[body].Flags & BodyFlags.Sleeping) != 0;

        public void Wake(int body)
        {
            if ((uint)body >= (uint)Bodies.Length || (Bodies.Ptr[body].Flags & BodyFlags.Sleeping) == 0) return;
            dyn.WakeMarks.Resize(Bodies.Length);
            MarkWake(body);
            WakeMarked();
        }

        public void WakeAll()
        {
            int n = Bodies.Length;
            var bodies = Bodies.Ptr;
            for (int i = 0; i < n; i++)
            {
                if ((bodies[i].Flags & BodyFlags.Sleeping) == 0) continue;
                bodies[i].Flags &= ~BodyFlags.Sleeping;
                Motions.Ptr[i].SleepTicks = 0;
            }
        }

        public readonly int AwakeCount
        {
            get
            {
                int c = 0;
                for (int i = 0; i < Bodies.Length; i++)
                {
                    var f = Bodies.Ptr[i].Flags;
                    if ((f & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Sleeping)) == (BodyFlags.Alive | BodyFlags.Dynamic)) c++;
                }
                return c;
            }
        }

        void MarkWake(int body)
        {
            int island = Motions.Ptr[body].SleepIsland;
            if ((uint)island >= (uint)dyn.WakeMarks.Length) island = body;
            dyn.WakeMarks.Ptr[island] = 1;
            dyn.AnyWake = true;
        }

        void WakeMarked()
        {
            dyn.Woken.Clear();
            int n = Bodies.Length;
            var bodies = Bodies.Ptr;
            var motions = Motions.Ptr;
            var marks = dyn.WakeMarks.Ptr;
            for (int i = 0; i < n; i++)
            {
                if ((bodies[i].Flags & BodyFlags.Sleeping) == 0) continue;
                int island = motions[i].SleepIsland;
                if ((uint)island >= (uint)n || marks[island] == 0) continue;
                bodies[i].Flags &= ~BodyFlags.Sleeping;
                motions[i].SleepTicks = 0;
                dyn.Woken.Add(i);
            }
            for (int i = 0; i < n; i++) marks[i] = 0;
            dyn.AnyWake = false;
        }

        void WakeOverlapping(in Aabb box)
        {
            dyn.Candidates.Clear();
            var q = box.Expanded(CollisionTolerance);
            fixed (Buf<int>* ids = &dyn.Candidates)
            {
                var c = new CandidateCollector { Ids = ids };
                DynamicTree.Overlap(q, ref c);
            }
            dyn.WakeMarks.Resize(Bodies.Length);
            for (int k = 0; k < dyn.Candidates.Length; k++)
            {
                int j = dyn.Candidates.Ptr[k];
                if ((Bodies.Ptr[j].Flags & BodyFlags.Sleeping) != 0 && Bounds.Ptr[j].Overlaps(q)) MarkWake(j);
            }
            if (dyn.AnyWake) WakeMarked();
        }

        void WakePushed()
        {
            int n = Bodies.Length;
            bool any = false;
            for (int i = 0; i < Pushes.Length; i++)
            {
                int body = Pushes.Ptr[i].Body;
                if ((uint)body >= (uint)n || (Bodies.Ptr[body].Flags & BodyFlags.Sleeping) == 0) continue;
                if (!any) dyn.WakeMarks.Resize(n);
                any = true;
                MarkWake(body);
            }
            if (any) WakeMarked();
        }

        void WakeForced()
        {
            int n = Bodies.Length;
            bool any = false;
            var bodies = Bodies.Ptr;
            float* fx = ForceX.Ptr, fy = ForceY.Ptr, fz = ForceZ.Ptr, tx = TorqueX.Ptr, ty = TorqueY.Ptr, tz = TorqueZ.Ptr;
            for (int i = WorldKernels.NextForced(fx, fy, fz, tx, ty, tz, 0, n); i < n; i = WorldKernels.NextForced(fx, fy, fz, tx, ty, tz, i + 1, n))
            {
                if ((bodies[i].Flags & BodyFlags.Sleeping) == 0) continue;
                if (!any) dyn.WakeMarks.Resize(n);
                any = true;
                MarkWake(i);
            }
            if (any) WakeMarked();
        }

        void WakeSpanEdges(long tick)
        {
            int n = Bodies.Length;
            bool any = false;
            for (int i = 0; i < Spans.Length; i++)
            {
                ref var s = ref Spans.Ptr[i];
                if ((tick != s.StartTick && tick != s.EndTick) || (uint)s.Body >= (uint)n || (Bodies.Ptr[s.Body].Flags & BodyFlags.Sleeping) == 0) continue;
                if (!any) dyn.WakeMarks.Resize(n);
                any = true;
                MarkWake(s.Body);
            }
            if (any) WakeMarked();
        }

        void WakeAround(int body)
        {
            ref var b = ref Bodies.Ptr[body];
            if (!b.IsAlive) return;
            if ((b.Flags & BodyFlags.Sleeping) != 0)
            {
                dyn.WakeMarks.Resize(Bodies.Length);
                MarkWake(body);
                WakeMarked();
            }
            if (DynamicTree.Nodes.Length > 0) WakeOverlapping(Bounds.Ptr[body]);
        }

        void UpdateSleep(float dt)
        {
            if (!Solver.SleepEnabled) return;
            int nsb = dyn.SolverBodies.Length;
            var sb = dyn.SolverBodies.Ptr;
            dyn.Parent.Reserve(nsb);
            dyn.Parent.Length = nsb;
            dyn.IslandTicks.Reserve(nsb);
            dyn.IslandTicks.Length = nsb;
            var parent = dyn.Parent.Ptr;
            var islandTicks = dyn.IslandTicks.Ptr;
            var s = dyn.Shared;
            s->Sleep = new SleepJob
            {
                SolverBodies = sb,
                Motions = Motions.Ptr,
                Bodies = Bodies.Ptr,
                Infos = dyn.PairInfos.Ptr,
                Map = dyn.SolverMap.Ptr,
                Parent = parent,
                IslandTicks = islandTicks,
                Speed = Solver.SleepVelocityOr,
                Ticks = (int)MathF.Ceiling(Solver.SleepTimeOr / dt)
            };
            s->Count = nsb;
            StepTeam.Phase(s, StepPhase.SleepTicks);
            s->Count = dyn.PairInfos.Length;
            StepTeam.Phase(s, StepPhase.SleepUnion);
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var jp = ref dyn.JointPreps.Ptr[i];
                if (jp.Active == 0) continue;
                if (sb[jp.A].InvMass > 0f && sb[jp.B].InvMass > 0f) StepKernels.Link(parent, jp.A, jp.B);
            }
            s->Count = nsb;
            StepTeam.Phase(s, StepPhase.SleepMin);
            s->Count = dyn.PairInfos.Length;
            StepTeam.Phase(s, StepPhase.SleepBlock);
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var jp = ref dyn.JointPreps.Ptr[i];
                if (jp.Active == 0) continue;
                if (sb[jp.A].InvMass > 0f && jp.B > 0 && sb[jp.B].InvMass == 0f) islandTicks[StepKernels.Root(parent, jp.A)] = 0;
                if (sb[jp.B].InvMass > 0f && jp.A > 0 && sb[jp.A].InvMass == 0f) islandTicks[StepKernels.Root(parent, jp.B)] = 0;
            }
            s->Count = nsb;
            StepTeam.Phase(s, StepPhase.SleepApply);
        }
    }
}
