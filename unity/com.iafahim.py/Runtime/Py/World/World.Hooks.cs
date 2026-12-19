using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        void SyncColumns()
        {
            int cap = Bodies.Capacity;
            Motions.Reserve(cap);
            Bounds.Reserve(cap);
            ForceY.Resize(cap);
            ForceZ.Resize(cap);
            TorqueX.Resize(cap);
            TorqueY.Resize(cap);
            TorqueZ.Resize(cap);
            MassDirty.Resize(cap >> 6);
            ForceX.Resize(cap);
        }

        public void SetMassDirty(int id) => MassDirty.Ptr[id >> 6] |= 1UL << (id & 63);

        public void RefreshMasses() => WorldKernels.RefreshMasses(MassDirty.Ptr, MassDirty.Length, Bodies.Ptr, Motions.Ptr, Bodies.Length, Shapes.Shapes.Ptr);

        public void ApplyForces(float dt) => WorldKernels.ApplyForces(Bodies.Ptr, Motions.Ptr, ForceX.Ptr, ForceY.Ptr, ForceZ.Ptr, TorqueX.Ptr, TorqueY.Ptr, TorqueZ.Ptr, 0, Bodies.Length, dt);
    }
}
