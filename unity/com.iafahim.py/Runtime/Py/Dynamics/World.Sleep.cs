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
            var c = new CandidateCollector { Ids = dyn.Candidates };
            c.Ids.Clear();
            DynamicTree.Overlap(box.Expanded(CollisionTolerance), ref c);
            dyn.Candidates = c.Ids;
            dyn.WakeMarks.Resize(Bodies.Length);
            for (int k = 0; k < dyn.Candidates.Length; k++)
            {
                int j = dyn.Candidates.Ptr[k];
                if ((Bodies.Ptr[j].Flags & BodyFlags.Sleeping) != 0) MarkWake(j);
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
            for (int i = 0; i < n; i++)
            {
                if ((bodies[i].Flags & BodyFlags.Sleeping) == 0) continue;
                if (fx[i] == 0f && fy[i] == 0f && fz[i] == 0f && tx[i] == 0f && ty[i] == 0f && tz[i] == 0f) continue;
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

        int Find(int* parent, int i)
        {
            while (parent[i] != i)
            {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            return i;
        }

        void Union(int* parent, int a, int b)
        {
            a = Find(parent, a);
            b = Find(parent, b);
            if (a == b) return;
            if (a < b) parent[b] = a;
            else parent[a] = b;
        }

        void UpdateSleep(float dt)
        {
            if (!Solver.SleepEnabled) return;
            int nsb = dyn.SolverBodies.Length;
            var sb = dyn.SolverBodies.Ptr;
            var motions = Motions.Ptr;
            var bodies = Bodies.Ptr;
            var map = dyn.SolverMap.Ptr;
            float speed = Solver.SleepVelocityOr;
            int ticks = (int)MathF.Ceiling(Solver.SleepTimeOr / dt);
            dyn.Parent.Resize(nsb);
            dyn.IslandTicks.Resize(nsb);
            var parent = dyn.Parent.Ptr;
            var islandTicks = dyn.IslandTicks.Ptr;
            for (int i = 0; i < nsb; i++) parent[i] = i;
            for (int i = 1; i < nsb; i++)
            {
                ref var m = ref motions[sb[i].Body];
                if (sb[i].InvMass > 0f)
                {
                    if (StepKernels.SleepSpeed(m) < speed) m.SleepTicks = m.SleepTicks < ticks ? m.SleepTicks + 1 : ticks;
                    else m.SleepTicks = 0;
                }
                else m.SleepTicks = 0;
            }
            for (int p = 0; p < dyn.PairInfos.Length; p++)
            {
                ref var info = ref dyn.PairInfos.Ptr[p];
                if (info.ConstraintCount == 0 || info.Touching == 0) continue;
                int a = map[info.A], b = map[info.B];
                bool ma = sb[a].InvMass > 0f, mb = sb[b].InvMass > 0f;
                if (ma && mb) Union(parent, a, b);
            }
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var jp = ref dyn.JointPreps.Ptr[i];
                if (jp.Active == 0) continue;
                if (sb[jp.A].InvMass > 0f && sb[jp.B].InvMass > 0f) Union(parent, jp.A, jp.B);
            }
            for (int i = 1; i < nsb; i++) islandTicks[i] = int.MaxValue;
            for (int i = 1; i < nsb; i++)
            {
                int r = Find(parent, i);
                int t = sb[i].InvMass > 0f ? motions[sb[i].Body].SleepTicks : 0;
                if (t < islandTicks[r]) islandTicks[r] = t;
            }
            for (int p = 0; p < dyn.PairInfos.Length; p++)
            {
                ref var info = ref dyn.PairInfos.Ptr[p];
                if (info.ConstraintCount == 0) continue;
                int a = map[info.A], b = map[info.B];
                bool ma = sb[a].InvMass > 0f, mb = sb[b].InvMass > 0f;
                if (ma && !mb && a > 0 && b > 0) islandTicks[Find(parent, a)] = 0;
                if (mb && !ma && a > 0 && b > 0) islandTicks[Find(parent, b)] = 0;
            }
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var jp = ref dyn.JointPreps.Ptr[i];
                if (jp.Active == 0) continue;
                if (sb[jp.A].InvMass > 0f && jp.B > 0 && sb[jp.B].InvMass == 0f) islandTicks[Find(parent, jp.A)] = 0;
                if (sb[jp.B].InvMass > 0f && jp.A > 0 && sb[jp.A].InvMass == 0f) islandTicks[Find(parent, jp.B)] = 0;
            }
            for (int i = 1; i < nsb; i++)
            {
                if (sb[i].InvMass <= 0f) continue;
                int r = Find(parent, i);
                if (islandTicks[r] < ticks) continue;
                int body = sb[i].Body;
                ref var m = ref motions[body];
                bodies[body].Flags |= BodyFlags.Sleeping;
                m.SleepIsland = sb[r].Body;
                m.Linear = default;
                m.Angular = default;
            }
        }
    }
}
