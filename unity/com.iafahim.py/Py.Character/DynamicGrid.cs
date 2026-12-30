using System;
using System.Runtime.CompilerServices;

namespace Py.Character
{
    public struct GridChunk
    {
        public float Sum;
        public float Reach;
        public float Lx;
        public float Lz;
        public float Hx;
        public float Hz;
        public int Counted;
        public int Large;
    }

    public unsafe struct DynamicGrid
    {
        public Buf<int> Start;
        public Buf<int> Ids;
        public Buf<Aabb> Boxes;
        public Buf<int> Large;
        public Buf<int> Cells;
        public Buf<GridChunk> Chunks;
        public float CellSize;
        public float InverseCell;
        public float Reach;
        public float Limit;
        public float OriginX;
        public float OriginZ;
        public int Width;
        public int Height;
        public int Stamp;
        public Aabb* Source;

        const float MaxCoordinate = 1e9f;
        public const int ChunkSize = 4096;

        public static DynamicGrid Create(int capacity)
        {
            var g = new DynamicGrid();
            g.Start = new Buf<int>(16);
            g.Ids = new Buf<int>(capacity);
            g.Boxes = new Buf<Aabb>(capacity);
            g.Large = new Buf<int>(16);
            g.Cells = new Buf<int>(capacity);
            g.Chunks = new Buf<GridChunk>(4);
            g.CellSize = 1f;
            g.InverseCell = 1f;
            return g;
        }

        public readonly bool IsCurrent(in World world) => Stamp != 0 && Stamp == world.BroadphaseStamp && Source == world.Bounds.Ptr;

        public void Build(in World world)
        {
            BeginBuild(world);
            FinishBuild(world);
        }

        public void FinishBuild(in World world)
        {
            int chunks = Chunks.Length;
            for (int k = 0; k < chunks; k++) MeasureChunk(world, k);
            FinishMeasure();
            for (int k = 0; k < chunks; k++) BoundChunk(world, k);
            int cells = FinishBounds(world);
            for (int k = 0; k < chunks; k++) BuildChunk(world, k);
            CountCells(world, 0, cells);
            FinishCount(world);
            ScatterCells(world, 0, cells);
        }

        public int BeginBuild(in World world)
        {
            int chunks = (world.DynamicIds.Length + ChunkSize - 1) / ChunkSize;
            Chunks.Resize(chunks);
            return chunks;
        }

        public readonly void MeasureChunk(in World world, int k)
        {
            int* ids = world.DynamicIds.Ptr;
            Aabb* bounds = world.Bounds.Ptr;
            int lo = k * ChunkSize, hi = Math.Min(world.DynamicIds.Length, lo + ChunkSize);
            float sum = 0f;
            int counted = 0;
            for (int i = lo; i < hi; i++)
            {
                float e = Extent(bounds[ids[i]]);
                if (e >= 0f && e < MaxCoordinate)
                {
                    sum += e;
                    counted++;
                }
            }
            ref var c = ref Chunks.Ptr[k];
            c.Sum = sum;
            c.Counted = counted;
        }

        public void FinishMeasure()
        {
            float sum = 0f;
            int counted = 0;
            for (int k = 0; k < Chunks.Length; k++)
            {
                sum += Chunks.Ptr[k].Sum;
                counted += Chunks.Ptr[k].Counted;
            }
            float mean = counted > 0 ? M.Max(0.05f, sum / counted) : 1f;
            CellSize = mean;
            Limit = 4f * mean;
        }

        public readonly void BoundChunk(in World world, int k)
        {
            int* ids = world.DynamicIds.Ptr;
            Aabb* bounds = world.Bounds.Ptr;
            int lo = k * ChunkSize, hi = Math.Min(world.DynamicIds.Length, lo + ChunkSize);
            float limit = Limit;
            float reach = 0f;
            float lx = float.MaxValue, lz = float.MaxValue, hx = -float.MaxValue, hz = -float.MaxValue;
            int large = 0;
            for (int i = lo; i < hi; i++)
            {
                ref var b = ref bounds[ids[i]];
                if (!Small(b, limit))
                {
                    large++;
                    continue;
                }
                reach = M.Max(reach, Extent(b));
                lx = M.Min(lx, b.min.x);
                lz = M.Min(lz, b.min.z);
                hx = M.Max(hx, b.min.x);
                hz = M.Max(hz, b.min.z);
            }
            ref var c = ref Chunks.Ptr[k];
            c.Reach = reach;
            c.Lx = lx;
            c.Lz = lz;
            c.Hx = hx;
            c.Hz = hz;
            c.Large = large;
        }

        public int FinishBounds(in World world)
        {
            int n = world.DynamicIds.Length;
            float reach = 0f;
            float lx = float.MaxValue, lz = float.MaxValue, hx = -float.MaxValue, hz = -float.MaxValue;
            int large = 0;
            for (int k = 0; k < Chunks.Length; k++)
            {
                ref var c = ref Chunks.Ptr[k];
                reach = M.Max(reach, c.Reach);
                lx = M.Min(lx, c.Lx);
                lz = M.Min(lz, c.Lz);
                hx = M.Max(hx, c.Hx);
                hz = M.Max(hz, c.Hz);
                int count = c.Large;
                c.Large = large;
                large += count;
            }
            Large.Resize(large);
            Reach = reach * 1.001f + 1e-3f;
            float cs = CellSize;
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
            Start.Ptr[0] = 0;
            Cells.Resize(n);
            return cells;
        }

        public readonly void BuildChunk(in World world, int k)
        {
            int* ids = world.DynamicIds.Ptr;
            Aabb* bounds = world.Bounds.Ptr;
            int* cellOf = Cells.Ptr;
            int* large = Large.Ptr + Chunks.Ptr[k].Large;
            int lo = k * ChunkSize, hi = Math.Min(world.DynamicIds.Length, lo + ChunkSize);
            float limit = Limit;
            for (int i = lo; i < hi; i++)
            {
                ref var b = ref bounds[ids[i]];
                if (Small(b, limit)) cellOf[i] = Cell(b.min);
                else
                {
                    cellOf[i] = -1;
                    *large++ = ids[i];
                }
            }
        }

        public readonly void CountCells(in World world, int c0, int c1)
        {
            int n = world.DynamicIds.Length;
            int* start = Start.Ptr;
            int* cellOf = Cells.Ptr;
            new Span<int>(start + c0 + 1, c1 - c0).Clear();
            for (int i = 0; i < n; i++)
            {
                int c = cellOf[i];
                if (c >= c0 && c < c1) start[c + 1]++;
            }
        }

        public void FinishCount(in World world)
        {
            int cells = Width * Height;
            int* start = Start.Ptr;
            for (int k = 0; k < cells; k++) start[k + 1] += start[k];
            int kept = start[cells];
            start[cells + 1] = kept;
            Ids.Resize(kept);
            Boxes.Resize(kept);
            Stamp = world.BroadphaseStamp;
            Source = world.Bounds.Ptr;
        }

        public readonly void ScatterCells(in World world, int c0, int c1)
        {
            int* ids = world.DynamicIds.Ptr;
            Aabb* bounds = world.Bounds.Ptr;
            int* start = Start.Ptr;
            int* cellOf = Cells.Ptr;
            int* entries = Ids.Ptr;
            Aabb* boxes = Boxes.Ptr;
            for (int i = world.DynamicIds.Length - 1; i >= 0; i--)
            {
                int c = cellOf[i];
                if (c < c0 || c >= c1) continue;
                int id = ids[i];
                int pos = --start[c + 1];
                entries[pos] = id;
                boxes[pos] = bounds[id];
            }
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
            Chunks.Dispose();
            Stamp = 0;
            Source = null;
        }
    }
}
