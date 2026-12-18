using System;
using System.Runtime.CompilerServices;

namespace Py.Character
{
    public unsafe struct DynamicGrid
    {
        public Buf<int> Start;
        public Buf<int> Ids;
        public Buf<Aabb> Boxes;
        public Buf<int> Large;
        public Buf<int> Cells;
        public float CellSize;
        public float InverseCell;
        public float Reach;
        public float OriginX;
        public float OriginZ;
        public int Width;
        public int Height;
        public int Stamp;
        public Aabb* Source;

        const float MaxCoordinate = 1e9f;

        public static DynamicGrid Create(int capacity)
        {
            var g = new DynamicGrid();
            g.Start = new Buf<int>(16);
            g.Ids = new Buf<int>(capacity);
            g.Boxes = new Buf<Aabb>(capacity);
            g.Large = new Buf<int>(16);
            g.Cells = new Buf<int>(capacity);
            g.CellSize = 1f;
            g.InverseCell = 1f;
            return g;
        }

        public readonly bool IsCurrent(in World world) => Stamp != 0 && Stamp == world.BroadphaseStamp && Source == world.Bounds.Ptr;

        public void Build(in World world)
        {
            int n = world.DynamicIds.Length;
            int* ids = world.DynamicIds.Ptr;
            Aabb* bounds = world.Bounds.Ptr;
            float sum = 0f;
            int counted = 0;
            for (int i = 0; i < n; i++)
            {
                float e = Extent(bounds[ids[i]]);
                if (e >= 0f && e < MaxCoordinate)
                {
                    sum += e;
                    counted++;
                }
            }
            float mean = counted > 0 ? M.Max(0.05f, sum / counted) : 1f;
            float limit = 4f * mean;
            float reach = 0f;
            float lx = float.MaxValue, lz = float.MaxValue, hx = -float.MaxValue, hz = -float.MaxValue;
            Large.Clear();
            for (int i = 0; i < n; i++)
            {
                ref var b = ref bounds[ids[i]];
                if (!Small(b, limit)) continue;
                reach = M.Max(reach, Extent(b));
                lx = M.Min(lx, b.min.x);
                lz = M.Min(lz, b.min.z);
                hx = M.Max(hx, b.min.x);
                hz = M.Max(hz, b.min.z);
            }
            Reach = reach * 1.001f + 1e-3f;
            float cs = M.Max(mean, 0.05f);
            int width = 1, height = 1;
            if (lx <= hx)
            {
                long cap = 2L * n + 1024;
                while (true)
                {
                    float fw = MathF.Floor((hx - lx) / cs) + 1f;
                    float fh = MathF.Floor((hz - lz) / cs) + 1f;
                    if (fw * fh <= cap)
                    {
                        width = (int)fw;
                        height = (int)fh;
                        break;
                    }
                    cs *= 1.5f;
                }
            }
            else
            {
                lx = 0f;
                lz = 0f;
            }
            CellSize = cs;
            InverseCell = 1f / cs;
            OriginX = lx;
            OriginZ = lz;
            Width = width;
            Height = height;
            int cells = width * height;
            Start.Resize(cells + 2);
            int* start = Start.Ptr;
            new Span<int>(start, cells + 2).Clear();
            Cells.Resize(n);
            int* cellOf = Cells.Ptr;
            int kept = 0;
            for (int i = 0; i < n; i++)
            {
                int id = ids[i];
                ref var b = ref bounds[id];
                if (!Small(b, limit))
                {
                    Large.Add(id);
                    cellOf[i] = -1;
                    continue;
                }
                int c = Cell(b.min);
                cellOf[i] = c;
                start[c + 1]++;
                kept++;
            }
            for (int k = 0; k < cells; k++) start[k + 1] += start[k];
            start[cells + 1] = kept;
            Ids.Resize(kept);
            Boxes.Resize(kept);
            int* entries = Ids.Ptr;
            Aabb* boxes = Boxes.Ptr;
            for (int i = n - 1; i >= 0; i--)
            {
                int c = cellOf[i];
                if (c < 0) continue;
                int id = ids[i];
                int pos = --start[c + 1];
                entries[pos] = id;
                boxes[pos] = bounds[id];
            }
            Stamp = world.BroadphaseStamp;
            Source = bounds;
        }

        public readonly bool Gather(in World world, in Aabb box, in Filter filter, ref Buf<int> found)
        {
            float x0 = (box.min.x - Reach - OriginX) * InverseCell;
            float z0 = (box.min.z - Reach - OriginZ) * InverseCell;
            float x1 = (box.max.x - OriginX) * InverseCell;
            float z1 = (box.max.z - OriginZ) * InverseCell;
            if (!(x0 > -MaxCoordinate && z0 > -MaxCoordinate && x1 < MaxCoordinate && z1 < MaxCoordinate)) return false;
            int cx0 = (int)MathF.Floor(x0);
            int cz0 = (int)MathF.Floor(z0);
            int cx1 = (int)MathF.Floor(x1);
            int cz1 = (int)MathF.Floor(z1);
            if (cx0 < 0) cx0 = 0;
            if (cz0 < 0) cz0 = 0;
            if (cx1 >= Width) cx1 = Width - 1;
            if (cz1 >= Height) cz1 = Height - 1;
            Body* bodies = world.Bodies.Ptr;
            Aabb* bounds = world.Bounds.Ptr;
            if (cx0 <= cx1)
            {
                int* start = Start.Ptr;
                int* entries = Ids.Ptr;
                Aabb* boxes = Boxes.Ptr;
                for (int cz = cz0; cz <= cz1; cz++)
                {
                    int row = cz * Width;
                    int end = start[row + cx1 + 2];
                    for (int e = start[row + cx0 + 1]; e < end; e++)
                    {
                        if (!boxes[e].Overlaps(box)) continue;
                        int id = entries[e];
                        if (Accept(bodies, bounds, id, box, filter)) found.Add(id);
                    }
                }
            }
            int* large = Large.Ptr;
            for (int i = 0, c = Large.Length; i < c; i++)
            {
                int id = large[i];
                if (Accept(bodies, bounds, id, box, filter)) found.Add(id);
            }
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool Accept(Body* bodies, Aabb* bounds, int id, in Aabb box, in Filter filter)
        {
            if (!bounds[id].Overlaps(box)) return false;
            ref var b = ref bodies[id];
            return b.IsAlive && (b.Mode & Modes.NoQuery) == 0 && Filter.IsEnabled(filter, b.Filter);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Extent(in Aabb b) => M.Max(b.max.x - b.min.x, b.max.z - b.min.z);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Small(in Aabb b, float limit)
        {
            float e = Extent(b);
            return e >= 0f && e <= limit && b.min.x > -MaxCoordinate && b.min.x < MaxCoordinate && b.min.z > -MaxCoordinate && b.min.z < MaxCoordinate;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly int Cell(V3 p)
        {
            int cx = (int)MathF.Floor((p.x - OriginX) * InverseCell);
            int cz = (int)MathF.Floor((p.z - OriginZ) * InverseCell);
            cx = cx < 0 ? 0 : cx >= Width ? Width - 1 : cx;
            cz = cz < 0 ? 0 : cz >= Height ? Height - 1 : cz;
            return cz * Width + cx;
        }

        public void Dispose()
        {
            Start.Dispose();
            Ids.Dispose();
            Boxes.Dispose();
            Large.Dispose();
            Cells.Dispose();
        }
    }
}
