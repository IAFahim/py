using System;

namespace Py
{
    struct DynamicsScratch
    {
        public Buf<SolverBody> SolverBodies;
        public Buf<int> SolverMap;
        public Buf<Aabb> Swept;
        public Buf<ulong> PairKeys;
        public Buf<ulong> PairScratch;
        public Buf<int> Candidates;
        public Buf<Manifold> Manifolds;
        public Buf<V3> ManifoldScratch;
        public Buf<PairInfo> PairInfos;
        public Buf<ContactConstraint> Constraints;
        public Buf<SolverPoint> Points;
        public Buf<WarmContact> WarmNext;
        public Buf<TouchPair> TouchingNext;
        public Buf<JointPrep> JointPreps;

        public void Dispose()
        {
            SolverBodies.Dispose();
            SolverMap.Dispose();
            Swept.Dispose();
            PairKeys.Dispose();
            PairScratch.Dispose();
            Candidates.Dispose();
            Manifolds.Dispose();
            ManifoldScratch.Dispose();
            PairInfos.Dispose();
            Constraints.Dispose();
            Points.Dispose();
            WarmNext.Dispose();
            TouchingNext.Dispose();
            JointPreps.Dispose();
        }
    }
}
