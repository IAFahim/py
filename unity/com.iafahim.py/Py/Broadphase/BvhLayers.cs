using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct Bvh
    {
        const int Mixed = int.MinValue;

        public bool Layered
        {
            readonly get => layered;
            set
            {
                layered = value;
                if (!value) layers.Clear();
            }
        }

        internal readonly bool LayersReady => layered && layerBuilds == Builds && layers.Length == Wide.Length * 4;

        internal struct LayerCheck
        {
            public int Body;
            public Filter Filter;
        }

        internal readonly LayerCheck* LayerChecks => (LayerCheck*)(layers.Ptr + layers.Length);

        internal LayerCheck* PrepareLayers(int capacity)
        {
            int nw = Wide.Length;
            layers.Reserve(nw * 4 + (capacity * sizeof(LayerCheck) + sizeof(Filter) - 1) / sizeof(Filter));
            layers.Resize(nw * 4);
            return LayerChecks;
        }

        internal void OpenLayers()
        {
            layers.AsSpan().Fill(new Filter(uint.MaxValue, uint.MaxValue, Mixed));
            layerBuilds = Builds;
        }

        internal void RefreshLayers(Body* bodies, byte* watched)
        {
            int nw = Wide.Length;
            layerBuilds = Builds;
            var items = Items.Ptr;
            var out4 = layers.Ptr;
            for (int w = nw - 1; w >= 0; w--)
            {
                var n = Wide.Ptr + w;
                for (int k = 0; k < 4; k++)
                {
                    int c = n->Count[k];
                    Filter acc = default;
                    bool any = false, positive = false;
                    if (c > 0)
                    {
                        int first = n->Child[k];
                        if (watched == null)
                        {
                            for (int p = first; p < first + c; p++) Merge(ref acc, ref any, ref positive, bodies[items[p]].Filter);
                        }
                        else
                        {
                            for (int p = first; p < first + c; p++)
                            {
                                int id = items[p];
                                if (watched[id] != 0)
                                {
                                    acc = new Filter(uint.MaxValue, uint.MaxValue, Mixed);
                                    break;
                                }
                                Merge(ref acc, ref any, ref positive, bodies[id].Filter);
                            }
                        }
                    }
                    else if (c == 0)
                    {
                        int child = n->Child[k];
                        var cn = Wide.Ptr + child;
                        for (int j = 0; j < 4; j++)
                            if (cn->Count[j] >= 0) Merge(ref acc, ref any, ref positive, out4[child * 4 + j]);
                    }
                    if (positive && acc.GroupIndex <= 0) acc.GroupIndex = Mixed;
                    out4[w * 4 + k] = acc;
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Merge(ref Filter acc, ref bool any, ref bool positive, in Filter f)
        {
            positive |= f.GroupIndex > 0 || f.GroupIndex == Mixed;
            if (!any)
            {
                acc = f;
                any = true;
                return;
            }
            acc.BelongsTo |= f.BelongsTo;
            acc.CollidesWith |= f.CollidesWith;
            if (acc.GroupIndex != f.GroupIndex) acc.GroupIndex = 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int LayerMask(Filter* l, in Filter q)
        {
            int m = 0;
            for (int k = 0; k < 4; k++)
                if (l[k].GroupIndex == Mixed ? q.GroupIndex > 0 || ((q.BelongsTo & l[k].CollidesWith) != 0u && (l[k].BelongsTo & q.CollidesWith) != 0u) : Filter.IsEnabled(q, l[k])) m |= 1 << k;
            return m;
        }

        internal readonly bool Excludes(in Filter filter) => Wide.Length == 0 || (LayersReady && LayerMask(layers.Ptr, filter) == 0);

        [SkipLocalsInit]
        internal readonly void SweepLayered<C>(in V3 origin, in V3 delta, in V3 inflate, float maxFraction, in Filter filter, ref C visitor) where C : struct, ISweepVisitor
        {
            if (!LayersReady)
            {
                Sweep(origin, delta, inflate, maxFraction, ref visitor);
                return;
            }
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            float max = maxFraction;
            if (Wide.Length == 0) return;
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            var wide = Wide.Ptr;
            var items = Items.Ptr;
            var lay = layers.Ptr;
            int* st = stackalloc int[Py.Wide.StackSize];
            float* sd = stackalloc float[Py.Wide.StackSize];
            float* enter = stackalloc float[4];
            int sp = 0;
            st[sp] = 0;
            sd[sp++] = float.NegativeInfinity;
            while (sp > 0)
            {
                --sp;
                if (sd[sp] > max) continue;
                int code = st[sp];
                if (code < 0)
                {
                    int leaf = ~code;
                    int first = leaf >> 3, end = first + (leaf & 7);
                    for (int i = first; i < end; i++)
                        if (!visitor.Visit(items[i], ref max)) return;
                    continue;
                }
                var n = wide + code;
                int mask = LayerMask(lay + code * 4, filter);
                if (mask == 0) continue;
                mask &= Py.Wide.RayMask(n, above, below, inv, inflate, max, enter);
                sp = Py.Wide.PushOrdered(n, mask, enter, st, sd, sp);
            }
        }
    }
}
