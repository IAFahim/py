using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class MathBench
    {
        const int N = Data.N;
        V3* a, b, ua, ub, c0, c1, c2;
        float* f, g, t;
        Q* q, r;
        ulong* bits;

        [GlobalSetup]
        public void Setup()
        {
            a = Data.Vectors(0x9E3779B97F4A7C15ul, 4f);
            b = Data.Vectors(0x2545F4914F6CDD1Dul, 4f);
            ua = Data.Units(0x1234567887654321ul);
            ub = Data.Units(0x0F1E2D3C4B5A6978ul);
            f = Data.Floats(0x5851F42D4C957F2Dul, 1f);
            g = Data.Floats(0x14057B7EF767814Ful, 3f);
            t = Data.Floats(0x27BB2EE687B0B0FDul, 0.5f);
            q = Data.Rotations(0x3C6EF372FE94F82Aul);
            r = Data.Rotations(0xA54FF53A5F1D36F1ul);
            c0 = Data.Alloc<V3>(N);
            c1 = Data.Alloc<V3>(N);
            c2 = Data.Alloc<V3>(N);
            bits = Data.Alloc<ulong>(N);
            ulong s = 0x6A09E667F3BCC908ul;
            for (int i = 0; i < N; i++)
            {
                var m = M3.FromQ(q[i]);
                c0[i] = m.c0;
                c1[i] = m.c1;
                c2[i] = m.c2;
                t[i] += 0.5f;
                Data.Next(ref s);
                bits[i] = s | (1ul << 63);
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            Data.Free(a);
            Data.Free(b);
            Data.Free(ua);
            Data.Free(ub);
            Data.Free(f);
            Data.Free(g);
            Data.Free(t);
            Data.Free(q);
            Data.Free(r);
            Data.Free(c0);
            Data.Free(c1);
            Data.Free(c2);
            Data.Free(bits);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Dot()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Dot(a[i], b[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Cross()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.Cross(a[i], b[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float LengthSq()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.LengthSq(a[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Length()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Length(a[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float DistanceSq()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.DistanceSq(a[i], b[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Distance()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Distance(a[i], b[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Normalize()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.Normalize(a[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float NormalizeSafe()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.NormalizeSafe(a[i], V3.Up);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float MinV3()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.Min(a[i], b[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float MaxV3()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.Max(a[i], b[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Abs()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.Abs(a[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float MinFloat()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Min(f[i], g[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float MaxFloat()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Max(f[i], g[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int MinInt()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += M.Min((int)bits[i], i);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int MaxInt()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += M.Max((int)bits[i], i);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Clamp()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Clamp(g[i], -1f, 1f);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Saturate()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Saturate(g[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float LerpFloat()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Lerp(f[i], g[i], t[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float LerpV3()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.Lerp(a[i], b[i], t[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Sign()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Sign(f[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CMax()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.CMax(a[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CMin()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.CMin(a[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ProjectOnPlane()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.ProjectOnPlane(a[i], ub[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Project()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.Project(a[i], ub[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ClampLength()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.ClampLength(a[i], 2f);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float DotQ()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Dot(q[i], r[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float FromTo()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Data.Sum(M.FromTo(ua[i], ub[i]));
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float LookRotation()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Data.Sum(M.LookRotation(ua[i], V3.Up));
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float FromBasis()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Data.Sum(M.FromBasis(c0[i], c1[i], c2[i]));
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Slerp()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Data.Sum(M.Slerp(q[i], r[i], t[i]));
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AngularDelta()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M.AngularDelta(q[i], r[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AngleBetween()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.AngleBetween(a[i], b[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Tan()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Tan(f[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Atan()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Atan(g[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Acos()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Acos(f[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Asin()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += M.Asin(f[i]);
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float OrthonormalBasis()
        {
            V3 s = default;
            for (int i = 0; i < N; i++)
            {
                M.OrthonormalBasis(ua[i], out var t1, out var t2);
                s += t1 + t2;
            }
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int TrailingZeros()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += M.TrailingZeros(bits[i] >> (i & 31));
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Negate()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += -a[i];
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ScaleLeft()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += f[i] * a[i];
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float DivideScalar()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += a[i] / (t[i] + 1f);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float DivideV3()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += a[i] / (M.Abs(b[i]) + V3.One);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int EqualsV3()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += a[i].Equals(a[(i * 7) & (N - 1)]) ? 1 : 0;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int EqualsQ()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += q[i].Equals(q[(i * 7) & (N - 1)]) ? 1 : 0;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float M3FromQ()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += M3.FromQ(q[i]).c1;
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float M3TimesV3()
        {
            V3 s = default;
            var m = M3.FromQ(q[0]);
            for (int i = 0; i < N; i++) s += m * a[i];
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float M3TimesM3()
        {
            var m = M3.Identity;
            var n = new M3(c0[1], c1[1], c2[1]);
            for (int i = 0; i < N; i++) m = n * m;
            return Data.Sum(m.c0 + m.c1 + m.c2);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float M3Transpose()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += new M3(c0[i], c1[i], c2[i]).Transpose().c0;
            return Data.Sum(s);
        }
    }
}
