using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        internal readonly bool DynamicTreeCurrent => treeOpen == 0 && builtDynamicVersion == dynamicVersion && DynamicTree.Nodes.Length > 0;

        internal readonly void MarkDynamic(in Aabb box, ulong* marks)
        {
            var c = new MarkCollector { Marks = marks };
            DynamicTree.Overlap(box, ref c);
        }

        struct MarkCollector : IBodyCollector
        {
            public ulong* Marks;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public bool Add(int body)
            {
                Marks[body >> 6] |= 1UL << (body & 63);
                return true;
            }
        }
    }
}
