using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        void SyncColumns()
        {
            int cap = Bodies.Capacity;
            SyncColumn(ref stamps, WatchStart + (cap >> 5));
            if (stamps.Ptr[WatchCount] != 0)
            {
                stamps.AsSpan().Slice(WatchCount).Clear();
                watchedFilters.Clear();
            }
            Motions.Reserve(cap);
            Bounds.Reserve(cap);
            SyncColumn(ref ForceY, cap);
            SyncColumn(ref ForceZ, cap);
            SyncColumn(ref TorqueX, cap);
            SyncColumn(ref TorqueY, cap);
            SyncColumn(ref TorqueZ, cap);
            SyncColumn(ref MassDirty, cap >> 6);
            SyncColumn(ref ForceX, cap);
        }

        static void SyncColumn<T>(ref Buf<T> column, int size) where T : unmanaged
        {
            if (column.IsCreated) column.Resize(size);
            else
            {
                column = Buf<T>.Exact(size);
                column.Length = size;
            }
        }

        public void SetMassDirty(int id) => MassDirty.Ptr[id >> 6] |= 1UL << (id & 63);

        public void RefreshMasses() => WorldKernels.RefreshMasses(MassDirty.Ptr, MassDirty.Length, Bodies.Ptr, Motions.Ptr, Bodies.Length, Shapes.Shapes.Ptr);

        public void ApplyForces(float dt) => WorldKernels.ApplyForces(Bodies.Ptr, Motions.Ptr, ForceX.Ptr, ForceY.Ptr, ForceZ.Ptr, TorqueX.Ptr, TorqueY.Ptr, TorqueZ.Ptr, 0, Bodies.Length, dt);
    }
}
