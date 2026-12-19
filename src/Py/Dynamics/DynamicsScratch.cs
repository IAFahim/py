using System;
using System.Runtime.InteropServices;

namespace Py
{
    unsafe struct DynamicsScratch
    {
        public StepShared* Shared;
        public IntPtr SharedRaw;
        public AlignedBuf<WorkerScratch> Workers;
        public Buf<SolverBody> SolverBodies;
        public Buf<int> SolverMap;
        public Buf<Aabb> Swept;
        public Buf<byte> Roles;
        public Buf<int> LeafBase;
        public AlignedBuf<LeafBlock> Leaves;
        public int LeafBuilds;
        public AlignedBuf<WideNode> SweptNodes;
        public Buf<PairTask> PairTasks;
        public Buf<PairTask> PairTaskScratch;
        public Buf<ulong> PairKeys;
        public Buf<ulong> PairScratch;
        public Buf<ulong> WokenKeys;
        public Buf<int> Candidates;
        public Buf<Manifold> Manifolds;
        public Buf<CachedManifold> CacheNext;
        public Buf<CachedGap> GapNext;
        public Buf<V3> ManifoldScratch;
        public Buf<PairInfo> PairInfos;
        public AlignedBuf<BodyState> States;
        public AlignedBuf<ContactBlock> Blocks;
        public AlignedBuf<ContactImpulses> Impulses;
        public Buf<float> RelVel;
        public Buf<int> Slots;
        public Buf<ulong> BodyColors;
        public Buf<int> ColorLanes;
        public Buf<int> ColorStart;
        public Buf<int> ColorPoints;
        public Buf<int> ColorSplit;
        public int ColorCount;
        public int PointCount;
        public bool Scalar;
        public bool Fresh;
        public long FreshTick;
        public bool Narrow;
        public Buf<byte> WakeMarks;
        public Buf<int> Woken;
        public Buf<int> Parent;
        public Buf<int> IslandTicks;
        public Buf<WarmContact> WarmMerge;
        public Buf<TouchPair> TouchingMerge;
        public bool AnyWake;
        public int Sleeping;
        public Buf<WarmContact> WarmNext;
        public Buf<WarmContact> WarmKept;
        public Buf<TouchPair> TouchingNext;
        public Buf<JointPrep> JointPreps;
        public long LapStart;
        public fixed long LapTicks[18];

        public void Dispose()
        {
            SolverBodies.Dispose();
            SolverMap.Dispose();
            Swept.Dispose();
            Roles.Dispose();
            LeafBase.Dispose();
            Leaves.Dispose();
            SweptNodes.Dispose();
            PairTasks.Dispose();
            PairTaskScratch.Dispose();
            PairKeys.Dispose();
            PairScratch.Dispose();
            WokenKeys.Dispose();
            Candidates.Dispose();
            Manifolds.Dispose();
            CacheNext.Dispose();
            GapNext.Dispose();
            ManifoldScratch.Dispose();
            PairInfos.Dispose();
            States.Dispose();
            Blocks.Dispose();
            Impulses.Dispose();
            RelVel.Dispose();
            Slots.Dispose();
            BodyColors.Dispose();
            ColorLanes.Dispose();
            ColorStart.Dispose();
            ColorPoints.Dispose();
            ColorSplit.Dispose();
            WakeMarks.Dispose();
            Woken.Dispose();
            Parent.Dispose();
            IslandTicks.Dispose();
            WarmMerge.Dispose();
            TouchingMerge.Dispose();
            WarmNext.Dispose();
            WarmKept.Dispose();
            TouchingNext.Dispose();
            JointPreps.Dispose();
            for (int i = 0; i < Workers.Length; i++) Workers.Ptr[i].Dispose();
            Workers.Dispose();
            if (Shared != null) StepPool.Forget(Shared);
            if (SharedRaw != IntPtr.Zero) PyMemory.Free((void*)SharedRaw);
            SharedRaw = IntPtr.Zero;
            Shared = null;
        }
    }
}
