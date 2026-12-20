using System;

namespace Py
{
    public unsafe partial struct World
    {
        struct CandidateCollector : IBodyCollector
        {
            public Buf<int>* Ids;

            public bool Add(int body)
            {
                Ids->Add(body);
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
            dyn.Roles.Resize(n);
            s->Sweep = new SweepJob
            {
                Bodies = bodies,
                Motions = motions,
                Bounds = Bounds.Ptr,
                Swept = sw,
                Gravity = Gravity,
                Grow = grow,
                Dt = dt,
                Half = CollisionTolerance * 0.5f,
                Roles = dyn.Roles.Ptr,
                Materials = Materials.Ptr,
                WakeSpeed = Solver.SleepVelocityOr,
                Sleep = sleep
            };
            s->Count = n;
            StepTeam.Phase(s, StepPhase.Sweep);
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
            TreePairsPhase(s->Workers > 1 ? 128 * s->Workers : 0);
            Lap(3);
            int total = 0;
            bool coldWorker = false;
            for (int k = 0; k < s->Workers; k++)
            {
                if (ws[k].Wake) dyn.AnyWake = true;
                total += ws[k].Keys.Length;
                coldWorker |= ws[k].Keys.Capacity == 0;
            }
            if (coldWorker && total != 0)
                for (int k = 0; k < s->Workers; k++) ws[k].Keys.Reserve(1);
            dyn.PairKeys.Reserve(total);
            dyn.PairKeys.Length = total;
            s->KeysOut = dyn.PairKeys.Ptr;
            StepTeam.Phase(s, StepPhase.MergeKeys);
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

        void TreePairsPhase(int target)
        {
            var s = dyn.Shared;
            ref var tree = ref DynamicTree;
            int nodes = tree.Wide.Length;
            if (dyn.LeafBase.Length != nodes || dyn.LeafBuilds != tree.Builds)
            {
                dyn.LeafBase.Resize(nodes);
                int leaves = TreePairs.Leaves(tree.Wide.Ptr, nodes, dyn.LeafBase.Ptr);
                if (dyn.Leaves.Capacity == 0 && leaves > 1 && leaves <= 4) dyn.Leaves = AlignedBuf<LeafBlock>.Exact(4);
                ResizeScratch(ref dyn.Leaves, leaves);
                dyn.LeafBuilds = tree.Builds;
            }
            ResizeScratch(ref dyn.SweptNodes, nodes);
            s->Roles = dyn.Roles.Ptr;
            s->Tree = new TreePairJob
            {
                Bodies = Bodies.Ptr,
                Motions = Motions.Ptr,
                Materials = Materials.Ptr,
                WakeMarks = dyn.WakeMarks.Ptr,
                Nodes = tree.Wide.Ptr,
                Swept = dyn.SweptNodes.Ptr,
                Items = tree.Items.Ptr,
                SweptBounds = dyn.Swept.Ptr,
                Roles = dyn.Roles.Ptr,
                LeafBase = dyn.LeafBase.Ptr,
                Leaves = dyn.Leaves.Ptr,
                StaticNodes = StaticTree.Wide.Ptr,
                StaticItems = StaticTree.Items.Ptr,
                Next = &s->TaskNext.Value,
                Grow = s->Pairs.Grow,
                NodeCount = nodes,
                StaticCount = StaticTree.Wide.Length,
                Count = Bodies.Length
            };
            s->Count = nodes;
            StepTeam.Phase(s, StepPhase.TreeGather);
            TreePairs.Refit(dyn.SweptNodes.Ptr, nodes);
            const int rootTasks = 4 + 6 + 16;
            int capacity = rootTasks;
            if (target > 0)
            {
                long d = tree.Items.Length;
                long possiblePairs = d * (d + 1) / 2 + d * StaticTree.Items.Length;
                capacity += (int)Math.Min(10L * target, possiblePairs);
                dyn.PairTaskScratch.Reserve(capacity);
            }
            dyn.PairTasks.Reserve(capacity);
            s->Tree.Tasks = dyn.PairTasks.Ptr;
            s->Tree.TaskCount = TreePairs.Plan(s->Tree, dyn.PairTasks.Ptr, dyn.PairTaskScratch.Ptr, capacity, target);
            s->TaskNext.Value = 0;
            s->Count = Bodies.Length;
            StepTeam.Phase(s, StepPhase.TreePairs);
        }

        internal int PairPathMismatches(int target)
        {
            var s = EnsureShared(1);
            float dt = FixedDelta;
            UpdateStaticBroadphase();
            UpdateBounds(0, Bodies.Length);
            FinishBroadphase();
            int n = Bodies.Length;
            dyn.Swept.Resize(n);
            dyn.Roles.Resize(n);
            dyn.WakeMarks.Resize(n);
            bool sleep = Solver.SleepEnabled;
            var grow = sleep ? new V3(CollisionTolerance * 0.5f) + M.Abs(Gravity) * (dt * dt) : default;
            s->Sweep = new SweepJob { Bodies = Bodies.Ptr, Motions = Motions.Ptr, Bounds = Bounds.Ptr, Swept = dyn.Swept.Ptr, Gravity = Gravity, Grow = grow, Dt = dt, Half = CollisionTolerance * 0.5f, Roles = dyn.Roles.Ptr, Materials = Materials.Ptr, WakeSpeed = Solver.SleepVelocityOr, Sleep = sleep };
            StepKernels.Sweep(s->Sweep, 0, n, ref grow);
            s->Pairs = new PairJob { Bodies = Bodies.Ptr, Motions = Motions.Ptr, Materials = Materials.Ptr, Swept = dyn.Swept.Ptr, WakeMarks = dyn.WakeMarks.Ptr, StaticTree = StaticTree, DynamicTree = DynamicTree, Grow = grow, WakeSpeed = Solver.SleepVelocityOr, Count = n, Sleep = sleep };
            for (int i = 0; i < n; i++) dyn.WakeMarks.Ptr[i] = 0;
            var keys = new Buf<ulong>(64);
            var scratch = new Buf<ulong>(64);
            var marks = new Buf<byte>(n);
            bool wakeOld = StepKernels.Pairs(s->Pairs, 0, n, ref keys, ref dyn.Candidates);
            StepKernels.SortKeys(ref keys, ref scratch);
            marks.AddRange(dyn.WakeMarks.Ptr, n);
            for (int i = 0; i < n; i++) dyn.WakeMarks.Ptr[i] = 0;
            TreePairsPhase(target);
            ref var got = ref s->Scratch[0].Keys;
            int bad = got.Length == keys.Length && s->Scratch[0].Wake == wakeOld ? 0 : 1;
            for (int i = 0; bad == 0 && i < keys.Length; i++) if (got.Ptr[i] != keys.Ptr[i]) bad++;
            for (int i = 0; i < n; i++) if (marks.Ptr[i] != dyn.WakeMarks.Ptr[i]) bad++;
            for (int i = 0; i < n; i++) dyn.WakeMarks.Ptr[i] = 0;
            keys.Dispose();
            scratch.Dispose();
            marks.Dispose();
            return bad;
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
            bool persist = Solver.PersistentContacts;
            if (!persist)
            {
                ContactCache.Clear();
                GapCache.Clear();
            }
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
            if (persist)
            {
                float d = Solver.PersistentDistanceOr;
                float half = M.Sin(0.5f * Solver.PersistentAngleOr);
                s->Narrow.Cache = ContactCache.Ptr;
                s->Narrow.CacheCount = ContactCache.Length;
                s->Narrow.Gaps = GapCache.Ptr;
                s->Narrow.GapCount = GapCache.Length;
                s->Narrow.PersistDistanceSq = d * d;
                s->Narrow.PersistSinSq = half * half;
                s->Narrow.PersistFrames = Solver.PersistentFramesOr;
                s->Narrow.Persist = true;
            }
            s->Count = dyn.PairKeys.Length;
            var ws = s->Scratch;
            (dyn.Manifolds, ws[0].Manifolds) = (ws[0].Manifolds, dyn.Manifolds);
            (dyn.PairInfos, ws[0].Infos) = (ws[0].Infos, dyn.PairInfos);
            if (persist)
            {
                (dyn.CacheNext, ws[0].Cache) = (ws[0].Cache, dyn.CacheNext);
                (dyn.GapNext, ws[0].Gaps) = (ws[0].Gaps, dyn.GapNext);
            }
            StepTeam.Phase(s, StepPhase.Narrow);
            Lap(6);
            (dyn.Manifolds, ws[0].Manifolds) = (ws[0].Manifolds, dyn.Manifolds);
            (dyn.PairInfos, ws[0].Infos) = (ws[0].Infos, dyn.PairInfos);
            if (persist)
            {
                (dyn.CacheNext, ws[0].Cache) = (ws[0].Cache, dyn.CacheNext);
                (dyn.GapNext, ws[0].Gaps) = (ws[0].Gaps, dyn.GapNext);
            }
            if (s->Workers > 1)
            {
                int mc = 0, ic = 0, cc = 0, gc = 0;
                for (int k = 0; k < s->Workers; k++)
                {
                    mc += ws[k].ManifoldCount;
                    ic += ws[k].InfoCount;
                    cc += ws[k].CacheCount;
                    gc += ws[k].GapCount;
                }
                dyn.Manifolds.Reserve(mc);
                dyn.PairInfos.Reserve(ic);
                dyn.Manifolds.Length = mc;
                dyn.PairInfos.Length = ic;
                s->ManifoldsOut = dyn.Manifolds.Ptr;
                s->InfosOut = dyn.PairInfos.Ptr;
                if (persist)
                {
                    dyn.CacheNext.Reserve(cc);
                    dyn.CacheNext.Length = cc;
                    s->CacheOut = dyn.CacheNext.Ptr;
                    dyn.GapNext.Reserve(gc);
                    dyn.GapNext.Length = gc;
                    s->GapsOut = dyn.GapNext.Ptr;
                }
                StepTeam.Phase(s, StepPhase.NarrowCopy);
            }
            if (persist)
            {
                (ContactCache, dyn.CacheNext) = (dyn.CacheNext, ContactCache);
                (GapCache, dyn.GapNext) = (dyn.GapNext, GapCache);
            }
            Lap(7);
        }
    }
}
