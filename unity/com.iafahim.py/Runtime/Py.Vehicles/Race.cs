using System;

namespace Py.Vehicles
{
    [Serializable]
    public struct Gate
    {
        public Pose Pose;
        public float HalfWidth;
        public float HalfHeight;

        public Gate(Pose pose, float halfWidth, float halfHeight)
        {
            Pose = pose;
            HalfWidth = halfWidth;
            HalfHeight = halfHeight;
        }
    }

    [Serializable]
    public struct RaceProgress
    {
        public int Lap;
        public int Next;
        public long LastTick;
    }

    public static class Race
    {
        public static bool Crossed(in Gate gate, V3 from, V3 to)
        {
            var a = gate.Pose.InverseApply(from);
            var b = gate.Pose.InverseApply(to);
            if (a.z >= 0f || b.z < 0f) return false;
            float t = -a.z / (b.z - a.z);
            float x = a.x + (b.x - a.x) * t;
            float y = a.y + (b.y - a.y) * t;
            return MathF.Abs(x) <= gate.HalfWidth && MathF.Abs(y) <= gate.HalfHeight;
        }

        public static bool Advance(ReadOnlySpan<Gate> gates, ref RaceProgress progress, V3 from, V3 to, long tick)
        {
            if (gates.Length == 0 || (uint)progress.Next >= (uint)gates.Length || !Crossed(gates[progress.Next], from, to)) return false;
            if (progress.Next == 0) progress.Lap++;
            progress.Next = progress.Next + 1 == gates.Length ? 0 : progress.Next + 1;
            progress.LastTick = tick;
            return true;
        }

        public static bool Advance(ReadOnlySpan<Gate> gates, ref RaceProgress progress, V3 from, V3 to, long tick, int laps)
        {
            if (laps < 1 || laps == int.MaxValue || Finished(progress, laps) || (progress.Lap > 0 && tick <= progress.LastTick)) return false;
            return Advance(gates, ref progress, from, to, tick);
        }

        public static int Score(in RaceProgress progress, int gateCount) =>
            progress.Lap == 0 ? 0 : (progress.Lap - 1) * gateCount + (progress.Next == 0 ? gateCount : progress.Next);

        public static bool Finished(in RaceProgress progress, int laps) => progress.Lap > laps;

        public static float Remaining(ReadOnlySpan<Gate> gates, in RaceProgress progress, V3 position) =>
            gates.Length == 0 ? 0f : M.Distance(gates[progress.Next].Pose.pos, position);

        public static Pose Respawn(ReadOnlySpan<Gate> gates, in RaceProgress progress)
        {
            if (gates.Length == 0) return Pose.Identity;
            int last = progress.Next == 0 ? gates.Length - 1 : progress.Next - 1;
            return gates[last].Pose;
        }

        public static bool OutOfBounds(in Aabb bounds, V3 position) =>
            position.x < bounds.min.x || position.y < bounds.min.y || position.z < bounds.min.z ||
            position.x > bounds.max.x || position.y > bounds.max.y || position.z > bounds.max.z;

        public static void Rank(ReadOnlySpan<Gate> gates, ReadOnlySpan<RaceProgress> progress, ReadOnlySpan<V3> positions, int laps, Span<int> order)
        {
            int n = progress.Length;
            for (int i = 0; i < n; i++) order[i] = i;
            for (int i = 1; i < n; i++)
            {
                int v = order[i];
                int k = i - 1;
                while (k >= 0 && Ahead(gates, progress, positions, laps, v, order[k]))
                {
                    order[k + 1] = order[k];
                    k--;
                }
                order[k + 1] = v;
            }
        }

        static bool Ahead(ReadOnlySpan<Gate> gates, ReadOnlySpan<RaceProgress> progress, ReadOnlySpan<V3> positions, int laps, int a, int b)
        {
            ref readonly var pa = ref progress[a];
            ref readonly var pb = ref progress[b];
            bool fa = Finished(pa, laps), fb = Finished(pb, laps);
            if (fa != fb) return fa;
            if (fa) return pa.LastTick != pb.LastTick ? pa.LastTick < pb.LastTick : a < b;
            int sa = Score(pa, gates.Length), sb = Score(pb, gates.Length);
            if (sa != sb) return sa > sb;
            float ra = Remaining(gates, pa, positions[a]), rb = Remaining(gates, pb, positions[b]);
            if (ra != rb) return ra < rb;
            return a < b;
        }
    }
}
