using System;

namespace Py
{
    public unsafe partial struct World
    {
        struct CandidateCollector : IBodyCollector
        {
            public Buf<int> Ids;

            public bool Add(int body)
            {
                Ids.Add(body);
                return true;
            }
        }

        void FindPairs(float dt)
        {
            int n = Bodies.Length;
            var bodies = Bodies.Ptr;
            var motions = Motions.Ptr;
            dyn.Swept.Resize(n);
            var sw = dyn.Swept.Ptr;
            var grow = default(V3);
            bool sleep = Solver.SleepEnabled;
            if (sleep) grow = new V3(CollisionTolerance * 0.5f) + M.Abs(Gravity) * (dt * dt);
            var s = dyn.Shared;
            var ws = s->Scratch;
            s->Sweep = new SweepJob
            {
                Bodies = bodies,
                Motions = motions,
                Bounds = Bounds.Ptr,
                Swept = sw,
                Gravity = Gravity,
                Grow = grow,
                Dt = dt,
                Half = CollisionTolerance * 0.5f
            };
            s->Count = n;
            StepPool.Phase(s, StepPhase.Sweep);
            int sleeping = 0;
            for (int k = 0; k < s->Workers; k++)
            {
                grow = M.Max(grow, ws[k].Grow);
                sleeping += ws[k].Sleeping;
            }
            dyn.Sleeping = sleeping;
            Lap(2);
            dyn.Woken.Clear();
            dyn.WakeMarks.Resize(n);
            dyn.AnyWake = false;
            s->Pairs = new PairJob
            {
                Bodies = bodies,
                Motions = motions,
                Materials = Materials.Ptr,
                Swept = sw,
                WakeMarks = dyn.WakeMarks.Ptr,
                StaticTree = StaticTree,
                DynamicTree = DynamicTree,
                Grow = grow,
                WakeSpeed = Solver.SleepVelocityOr,
                Count = n,
                Sleep = sleep
            };
            StepPool.Phase(s, StepPhase.Pairs);
            Lap(3);
            int total = 0;
            for (int k = 0; k < s->Workers; k++)
            {
                if (ws[k].Wake) dyn.AnyWake = true;
                total += ws[k].Keys.Length;
            }
            dyn.PairKeys.Reserve(total);
            dyn.PairKeys.Length = total;
            s->KeysOut = dyn.PairKeys.Ptr;
            StepPool.Phase(s, StepPhase.MergeKeys);
            if (sleep) WakeJointPartners();
            if (dyn.AnyWake)
            {
                WakeMarked();
                for (int k = 0; k < dyn.Woken.Length; k++) StepKernels.SweepBody(s->Sweep, dyn.Woken.Ptr[k], ref grow);
                s->Pairs.Grow = grow;
                dyn.WokenKeys.Clear();
                for (int k = 0; k < dyn.Woken.Length; k++)
                {
                    int i = dyn.Woken.Ptr[k];
                    if ((bodies[i].Mode & Modes.NoCollide) != 0) continue;
                    StepKernels.PairsFor(s->Pairs, i, false, false, ref dyn.WokenKeys, ref dyn.Candidates);
                }
                StepKernels.SortKeys(ref dyn.WokenKeys, ref dyn.PairScratch);
                dyn.PairScratch.Reserve(dyn.PairKeys.Length + dyn.WokenKeys.Length);
                dyn.PairScratch.Length = StepKernels.MergeUnique(dyn.PairKeys.Ptr, dyn.PairKeys.Length, dyn.WokenKeys.Ptr, dyn.WokenKeys.Length, dyn.PairScratch.Ptr);
                (dyn.PairKeys, dyn.PairScratch) = (dyn.PairScratch, dyn.PairKeys);
            }
            Lap(4);
        }

        void WakeJointPartners()
        {
            var bodies = Bodies.Ptr;
            int n = Bodies.Length;
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var j = ref Joints.Ptr[i];
                if (j.Enabled == 0 || j.Broken != 0) continue;
                if ((uint)j.BodyA >= (uint)n || (uint)j.BodyB >= (uint)n) continue;
                bool sa = (bodies[j.BodyA].Flags & BodyFlags.Sleeping) != 0, sb = (bodies[j.BodyB].Flags & BodyFlags.Sleeping) != 0;
                if (sa == sb) continue;
                int awake = sa ? j.BodyB : j.BodyA;
                if (!bodies[awake].IsAlive || !bodies[awake].IsDynamic) continue;
                MarkWake(sa ? j.BodyA : j.BodyB);
            }
        }

        void BuildManifolds(float dt)
        {
            var s = dyn.Shared;
            s->Narrow = new NarrowJob
            {
                Keys = dyn.PairKeys.Ptr,
                Bodies = Bodies.Ptr,
                Motions = Motions.Ptr,
                Materials = Materials.Ptr,
                States = dyn.States.Ptr,
                Map = dyn.SolverMap.Ptr,
                Shapes = Shapes,
                Dt = dt,
                Tolerance = CollisionTolerance,
                Touch = Solver.TouchDistanceOr
            };
            s->Count = dyn.PairKeys.Length;
            var ws = s->Scratch;
            (dyn.Manifolds, ws[0].Manifolds) = (ws[0].Manifolds, dyn.Manifolds);
            (dyn.PairInfos, ws[0].Infos) = (ws[0].Infos, dyn.PairInfos);
            StepPool.Phase(s, StepPhase.Narrow);
            Lap(6);
            (dyn.Manifolds, ws[0].Manifolds) = (ws[0].Manifolds, dyn.Manifolds);
            (dyn.PairInfos, ws[0].Infos) = (ws[0].Infos, dyn.PairInfos);
            if (s->Workers > 1)
            {
                int mc = 0, ic = 0;
                for (int k = 0; k < s->Workers; k++)
                {
                    mc += ws[k].ManifoldCount;
                    ic += ws[k].InfoCount;
                }
                dyn.Manifolds.Reserve(mc);
                dyn.PairInfos.Reserve(ic);
                dyn.Manifolds.Length = mc;
                dyn.PairInfos.Length = ic;
                s->ManifoldsOut = dyn.Manifolds.Ptr;
                s->InfosOut = dyn.PairInfos.Ptr;
                StepPool.Phase(s, StepPhase.NarrowCopy);
            }
            Lap(7);
        }
    }
}
