using System.Diagnostics;
using System.Runtime.InteropServices;
using Py;
using Py.Character;

namespace Py.Character.Bench;

public struct CastRecord
{
    public Convex Moving;
    public Convex Target;
    public V3 Translation;
    public float MaxFraction;
    public int Hit;
    public float Fraction;
    public V3 Position;
    public V3 Normal;
}

public static unsafe class CastCorpus
{
    struct Near : IBodyCollector
    {
        public Buf<int>* Found;

        public bool Add(int body)
        {
            Found->Add(body);
            return true;
        }
    }

    public static int Run(int count, int frames, string path)
    {
        Console.WriteLine($"py cast corpus: {count} characters after {frames} frames, {RuntimeInformation.FrameworkDescription}, {RuntimeInformation.ProcessArchitecture}, record {sizeof(CastRecord)} B, Convex {sizeof(Convex)} B");
        using var b = new Program.Bench(count, 1);
        for (int i = 0; i < frames; i++) b.Step();
        var records = new Buf<CastRecord>(count * 8);
        var near = new Buf<int>(64);
        ref var w = ref *b.W;
        ref var sys = ref *b.Sys;
        for (int i = 0; i < count; i++)
        {
            ref var st = ref sys.States.Ptr[i];
            int self = sys.Bodies.Ptr[i];
            ref var shape = ref w.Shapes.Shapes.Ptr[w.Bodies.Ptr[self].Shape];
            var moving = Convex.FromShape(w.Shapes, shape, st.Pose);
            var down = -st.GroundingUp * sys.Props.Ptr[i].GroundSnappingDistance;
            var move = st.RelativeVelocity * (1f / 60f) + M.NormalizeSafe(st.RelativeVelocity) * CharacterConstants.CollisionOffset;
            var bounds = Aabb.Transform(st.Pose, shape.LocalBounds);
            var reach = new V3(M.Max(M.Length(move), M.Length(down)) + 0.1f);
            near.Clear();
            var c = new Near { Found = &near };
            w.OverlapAabb(new Aabb(bounds.min - reach, bounds.max + reach), Filter.Default, ref c);
            for (int k = 0; k < near.Length; k++)
            {
                int other = near.Ptr[k];
                if (other == self) continue;
                ref var body = ref w.Bodies.Ptr[other];
                ref var ts = ref w.Shapes.Shapes.Ptr[body.Shape];
                if (ts.Type != ShapeType.Sphere && ts.Type != ShapeType.Capsule && ts.Type != ShapeType.Box) continue;
                var target = Convex.FromShape(w.Shapes, ts, body.Pose);
                Add(ref records, moving, down, target);
                if (M.LengthSq(move) > 0f) Add(ref records, moving, move, target);
            }
        }
        int n = records.Length;
        int boxes = 0;
        for (int i = 0; i < n; i++) boxes += records.Ptr[i].Target.Type == ShapeType.Box ? 1 : 0;
        int hits = 0;
        for (int i = 0; i < n; i++) hits += records.Ptr[i].Hit;
        for (int r = 0; r < 3; r++) Replay(records.Ptr, n, -1);
        Console.WriteLine($"  {n} casts ({boxes} against boxes, {n - boxes} round against round), {hits} hits");
        Console.WriteLine($"  C# Narrow.CastConvex, best of 15: all {Best(records.Ptr, n, -1):F1} ns, round-box {Best(records.Ptr, n, 0):F1} ns, round-round {Best(records.Ptr, n, 1):F1} ns per cast");
        using (var fs = File.Create(path))
            fs.Write(new ReadOnlySpan<byte>(records.Ptr, n * sizeof(CastRecord)));
        Console.WriteLine($"  wrote {path}; compare with benchmarks/c-baseline/run.sh {path}");
        near.Dispose();
        records.Dispose();
        return 0;
    }

    static void Add(ref Buf<CastRecord> records, in Convex moving, V3 translation, in Convex target)
    {
        CastRecord r;
        r.Moving = moving;
        r.Moving.Verts = null;
        r.Target = target;
        r.Target.Verts = null;
        r.Translation = translation;
        r.MaxFraction = 1f;
        r.Hit = Narrow.CastConvex(r.Moving, r.Translation, r.Target, 1f, out r.Fraction, out r.Position, out r.Normal) ? 1 : 0;
        records.Add(r);
    }

    static double Best(CastRecord* r, int n, int kind)
    {
        double best = double.MaxValue;
        for (int round = 0; round < 15; round++) best = Math.Min(best, Replay(r, n, kind));
        return best;
    }

    static double Replay(CastRecord* r, int n, int kind)
    {
        float sink = 0f;
        int done = 0;
        long t0 = Stopwatch.GetTimestamp();
        for (int rep = 0; rep < 5; rep++)
            for (int i = 0; i < n; i++)
            {
                ref var c = ref r[i];
                if (kind >= 0 && (c.Target.Type == ShapeType.Box ? 0 : 1) != kind) continue;
                Narrow.CastConvex(c.Moving, c.Translation, c.Target, c.MaxFraction, out float f, out _, out _);
                sink += f;
                done++;
            }
        double ns = (Stopwatch.GetTimestamp() - t0) * 1e9 / Stopwatch.Frequency / Math.Max(1, done);
        return float.IsNaN(sink) ? double.MaxValue : ns;
    }
}
