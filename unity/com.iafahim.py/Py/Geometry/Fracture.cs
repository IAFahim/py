using System;

namespace Py
{
    [Serializable]
    public struct FracturePiece
    {
        public Pose Local;
        public int Shape;
        public float Mass;
        public float Volume;
    }

    [Serializable]
    public struct FractureBond
    {
        public V3 Point;
        public int A;
        public int B;
        public float Area;
    }

    public unsafe struct Fracture : IDisposable
    {
        public Buf<FracturePiece> Pieces;
        public Buf<FractureBond> Bonds;
        public V3 HalfExtents;
        public int IntactShape;
        public float Mass;

        public static Fracture Bricks(ref ShapeStore shapes, V3 halfExtents, int nx, int ny, int nz, float mass)
        {
            nx = nx < 1 ? 1 : nx;
            ny = ny < 1 ? 1 : ny;
            nz = nz < 1 ? 1 : nz;
            var f = Begin(ref shapes, halfExtents, mass, nx * ny * nz);
            var size = new V3(2f * halfExtents.x / nx, 2f * halfExtents.y / ny, 2f * halfExtents.z / nz);
            var half = size * 0.5f;
            int shape = shapes.AddBox(V3.Zero, half, Q.Identity);
            float vol = shapes[shape].Mass.Volume;
            for (int y = 0; y < ny; y++)
                for (int z = 0; z < nz; z++)
                    for (int x = 0; x < nx; x++)
                    {
                        var c = new V3(-halfExtents.x + size.x * (x + 0.5f), -halfExtents.y + size.y * (y + 0.5f), -halfExtents.z + size.z * (z + 0.5f));
                        f.Pieces.Add(new FracturePiece { Local = new Pose(Q.Identity, c), Shape = shape, Volume = vol });
                    }
            for (int y = 0; y < ny; y++)
                for (int z = 0; z < nz; z++)
                    for (int x = 0; x < nx; x++)
                    {
                        int i = (y * nz + z) * nx + x;
                        var c = f.Pieces.Ptr[i].Local.pos;
                        if (x + 1 < nx) f.Bonds.Add(new FractureBond { A = i, B = i + 1, Area = size.y * size.z, Point = c + new V3(half.x, 0f, 0f) });
                        if (z + 1 < nz) f.Bonds.Add(new FractureBond { A = i, B = i + nx, Area = size.x * size.y, Point = c + new V3(0f, 0f, half.z) });
                        if (y + 1 < ny) f.Bonds.Add(new FractureBond { A = i, B = i + nx * nz, Area = size.x * size.z, Point = c + new V3(0f, half.y, 0f) });
                    }
            f.Spread();
            return f;
        }

        public static Fracture Voronoi(ref ShapeStore shapes, V3 halfExtents, int count, ulong seed, float mass)
        {
            count = count < 1 ? 1 : count;
            var f = Begin(ref shapes, halfExtents, mass, count);
            var seeds = new Buf<V3>(count);
            ulong s = seed == 0 ? 0x9E3779B97F4A7C15ul : seed;
            var inner = halfExtents * 0.98f;
            for (int i = 0; i < count; i++)
            {
                var p = default(V3);
                p.x = (Next(ref s) * 2f - 1f) * inner.x;
                p.y = (Next(ref s) * 2f - 1f) * inner.y;
                p.z = (Next(ref s) * 2f - 1f) * inner.z;
                seeds.Add(p);
            }
            float eps = M.CMax(halfExtents) * 1e-5f;
            var cell = Cell.Create();
            var hull = new Buf<V3>(64);
            var remap = new Buf<int>(count);
            remap.Resize(count);
            for (int i = 0; i < count; i++)
            {
                cell.Box(halfExtents);
                var si = seeds.Ptr[i];
                for (int j = 0; j < count && cell.FaceCount > 0; j++)
                {
                    if (j == i) continue;
                    var dj = seeds.Ptr[j] - si;
                    float l2 = M.LengthSq(dj);
                    if (l2 <= eps * eps) continue;
                    var n = dj * (1f / MathF.Sqrt(l2));
                    float d = M.Dot(n, (si + seeds.Ptr[j]) * 0.5f);
                    cell.Clip(n, d, j, eps);
                }
                remap.Ptr[i] = -1;
                if (cell.FaceCount < 4) continue;
                hull.Clear();
                var c = cell.Centroid();
                for (int k = 0; k < cell.Verts.Length; k++) hull.Add(cell.Verts.Ptr[k] - c);
                int shape = shapes.AddConvexHull(new ReadOnlySpan<V3>(hull.Ptr, hull.Length));
                float vol = shapes[shape].Mass.Volume;
                if (!(vol > 0f)) continue;
                remap.Ptr[i] = f.Pieces.Add(new FracturePiece { Local = new Pose(Q.Identity, c), Shape = shape, Volume = vol });
                for (int k = 0; k < cell.FaceCount; k++)
                {
                    int t = cell.Tag.Ptr[k];
                    if (t <= i) continue;
                    float area = cell.Area(k, out var mid);
                    if (area > eps * eps) f.Bonds.Add(new FractureBond { A = i, B = t, Area = area, Point = mid });
                }
            }
            int w = 0;
            for (int b = 0; b < f.Bonds.Length; b++)
            {
                var bond = f.Bonds.Ptr[b];
                bond.A = remap.Ptr[bond.A];
                bond.B = remap.Ptr[bond.B];
                if (bond.A >= 0 && bond.B >= 0) f.Bonds.Ptr[w++] = bond;
            }
            f.Bonds.Length = w;
            f.Spread();
            remap.Dispose();
            hull.Dispose();
            cell.Dispose();
            seeds.Dispose();
            return f;
        }

        static Fracture Begin(ref ShapeStore shapes, V3 halfExtents, float mass, int pieces)
        {
            var f = default(Fracture);
            f.Pieces = new Buf<FracturePiece>(pieces);
            f.Bonds = new Buf<FractureBond>(pieces * 3);
            f.HalfExtents = halfExtents;
            f.Mass = mass;
            f.IntactShape = shapes.AddBox(V3.Zero, halfExtents, Q.Identity);
            return f;
        }

        void Spread()
        {
            float total = 0f;
            for (int i = 0; i < Pieces.Length; i++) total += Pieces.Ptr[i].Volume;
            float density = total > 0f ? Mass / total : 0f;
            for (int i = 0; i < Pieces.Length; i++) Pieces.Ptr[i].Mass = Pieces.Ptr[i].Volume * density;
        }

        static float Next(ref ulong s)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            return (s >> 40) * (1f / 16777216f);
        }

        public void Dispose()
        {
            Pieces.Dispose();
            Bonds.Dispose();
        }

        struct Cell : IDisposable
        {
            public Buf<V3> Verts;
            public Buf<int> Start;
            public Buf<int> Tag;
            Buf<V3> nextVerts;
            Buf<int> nextStart;
            Buf<int> nextTag;
            Buf<V3> cap;
            Buf<float> key;

            public readonly int FaceCount => Start.Length;

            public static Cell Create()
            {
                var c = default(Cell);
                c.Verts = new Buf<V3>(128);
                c.Start = new Buf<int>(32);
                c.Tag = new Buf<int>(32);
                c.nextVerts = new Buf<V3>(128);
                c.nextStart = new Buf<int>(32);
                c.nextTag = new Buf<int>(32);
                c.cap = new Buf<V3>(32);
                c.key = new Buf<float>(32);
                return c;
            }

            readonly int End(int f) => f + 1 < Start.Length ? Start.Ptr[f + 1] : Verts.Length;

            public void Box(V3 h)
            {
                Verts.Clear();
                Start.Clear();
                Tag.Clear();
                Quad(new V3(h.x, -h.y, -h.z), new V3(h.x, h.y, -h.z), new V3(h.x, h.y, h.z), new V3(h.x, -h.y, h.z));
                Quad(new V3(-h.x, -h.y, -h.z), new V3(-h.x, -h.y, h.z), new V3(-h.x, h.y, h.z), new V3(-h.x, h.y, -h.z));
                Quad(new V3(-h.x, h.y, -h.z), new V3(-h.x, h.y, h.z), new V3(h.x, h.y, h.z), new V3(h.x, h.y, -h.z));
                Quad(new V3(-h.x, -h.y, -h.z), new V3(h.x, -h.y, -h.z), new V3(h.x, -h.y, h.z), new V3(-h.x, -h.y, h.z));
                Quad(new V3(-h.x, -h.y, h.z), new V3(h.x, -h.y, h.z), new V3(h.x, h.y, h.z), new V3(-h.x, h.y, h.z));
                Quad(new V3(-h.x, -h.y, -h.z), new V3(-h.x, h.y, -h.z), new V3(h.x, h.y, -h.z), new V3(h.x, -h.y, -h.z));
            }

            void Quad(V3 a, V3 b, V3 c, V3 d)
            {
                Start.Add(Verts.Length);
                Tag.Add(-1);
                Verts.Add(a);
                Verts.Add(b);
                Verts.Add(c);
                Verts.Add(d);
            }

            public void Clip(V3 n, float d, int tag, float eps)
            {
                float hi = -float.MaxValue;
                for (int k = 0; k < Verts.Length; k++) hi = M.Max(hi, M.Dot(n, Verts.Ptr[k]) - d);
                if (hi <= eps) return;
                nextVerts.Clear();
                nextStart.Clear();
                nextTag.Clear();
                cap.Clear();
                for (int f = 0; f < Start.Length; f++)
                {
                    int s = Start.Ptr[f], e = End(f);
                    int first = nextVerts.Length;
                    for (int k = s; k < e; k++)
                    {
                        var a = Verts.Ptr[k];
                        var b = Verts.Ptr[k + 1 < e ? k + 1 : s];
                        float da = M.Dot(n, a) - d, db = M.Dot(n, b) - d;
                        bool ina = da <= eps, inb = db <= eps;
                        if (ina)
                        {
                            nextVerts.Add(a);
                            if (da >= -eps) AddCap(a, eps);
                        }
                        if (da < -eps && db > eps || da > eps && db < -eps)
                        {
                            var p = a + (b - a) * (da / (da - db));
                            nextVerts.Add(p);
                            AddCap(p, eps);
                        }
                    }
                    if (nextVerts.Length - first >= 3)
                    {
                        nextStart.Add(first);
                        nextTag.Add(Tag.Ptr[f]);
                    }
                    else nextVerts.Length = first;
                }
                if (cap.Length >= 3) Cap(n, tag);
                (Verts, nextVerts) = (nextVerts, Verts);
                (Start, nextStart) = (nextStart, Start);
                (Tag, nextTag) = (nextTag, Tag);
            }

            void AddCap(V3 p, float eps)
            {
                float e2 = eps * eps * 4f;
                for (int k = 0; k < cap.Length; k++)
                    if (M.LengthSq(cap.Ptr[k] - p) <= e2) return;
                cap.Add(p);
            }

            void Cap(V3 n, int tag)
            {
                var c = default(V3);
                for (int k = 0; k < cap.Length; k++) c += cap.Ptr[k];
                c *= 1f / cap.Length;
                M.OrthonormalBasis(n, out var t1, out var t2);
                key.Clear();
                for (int k = 0; k < cap.Length; k++)
                {
                    var r = cap.Ptr[k] - c;
                    key.Add(-Angle(M.Dot(r, t1), M.Dot(r, t2)));
                }
                for (int i = 1; i < cap.Length; i++)
                {
                    float kk = key.Ptr[i];
                    var vv = cap.Ptr[i];
                    int j = i - 1;
                    for (; j >= 0 && key.Ptr[j] > kk; j--)
                    {
                        key.Ptr[j + 1] = key.Ptr[j];
                        cap.Ptr[j + 1] = cap.Ptr[j];
                    }
                    key.Ptr[j + 1] = kk;
                    cap.Ptr[j + 1] = vv;
                }
                nextStart.Add(nextVerts.Length);
                nextTag.Add(tag);
                for (int k = 0; k < cap.Length; k++) nextVerts.Add(cap.Ptr[k]);
            }

            static float Angle(float x, float y)
            {
                float s = MathF.Abs(x) + MathF.Abs(y);
                if (s <= 0f) return 0f;
                float p = x / s;
                return y >= 0f ? 1f - p : 3f + p;
            }

            public readonly V3 Centroid()
            {
                var c = default(V3);
                for (int k = 0; k < Verts.Length; k++) c += Verts.Ptr[k];
                return c * (1f / Verts.Length);
            }

            public readonly float Area(int f, out V3 mid)
            {
                int s = Start.Ptr[f], e = End(f);
                var o = Verts.Ptr[s];
                var sum = default(V3);
                mid = default;
                for (int k = s; k < e; k++) mid += Verts.Ptr[k];
                mid *= 1f / (e - s);
                for (int k = s + 1; k + 1 < e; k++) sum += M.Cross(Verts.Ptr[k] - o, Verts.Ptr[k + 1] - o);
                return 0.5f * M.Length(sum);
            }

            public void Dispose()
            {
                Verts.Dispose();
                Start.Dispose();
                Tag.Dispose();
                nextVerts.Dispose();
                nextStart.Dispose();
                nextTag.Dispose();
                cap.Dispose();
                key.Dispose();
            }
        }
    }
}
