using System;

namespace Py.Vehicles
{
    public struct RaceMovement
    {
        public NetEntity Entity;
        public V3 From;
        public V3 To;
    }

    public struct RaceStanding
    {
        public RaceProgress Progress;
        public uint User;
        public int Generation;
        public int Rank;

        internal readonly bool Matches(uint user, int generation) => User == user && Generation == generation;
    }

    public partial struct RaceRound
    {
        public const int MaxRacers = 64;
        public long Tick { get; private set; }
        public long StartTick { get; private set; }
        public long Deadline { get; private set; }
        public uint Id { get; private set; }
        public int Count { get; private set; }
        public int Laps { get; private set; }
        public int GateCount { get; private set; }
        public int GraceTicks { get; private set; }
        public readonly bool Closed => Count > 0 && Tick >= Deadline;

        readonly bool Valid => Id != 0 && Count > 0 && Count <= MaxRacers &&
            StartTick >= 0 && Deadline >= StartTick && Deadline - StartTick <= uint.MaxValue &&
            GraceTicks >= 0 && Laps > 0 && Laps < ushort.MaxValue && GateCount > 0 &&
            GateCount <= ushort.MaxValue && (long)Laps * GateCount < int.MaxValue;

        readonly bool ValidRow(in RaceStanding s)
        {
            ref readonly RaceProgress p = ref s.Progress;
            if (s.Generation <= 0 || s.Rank < 1 || s.Rank > Count || p.Lap < 0 || p.Lap > Laps + 1 || (uint)p.Next >= (uint)GateCount) return false;
            if (p.Lap == 0) return p.Next == 0 && p.LastTick == 0;
            if (p.LastTick < StartTick || p.LastTick > Tick) return false;
            if (Race.Finished(p, Laps) && (p.Next != (GateCount == 1 ? 0 : 1) || Deadline - p.LastTick > GraceTicks)) return false;
            return Race.Score(p, GateCount) <= p.LastTick - StartTick + 1;
        }

        public bool Begin(uint id, long startTick, long deadline, int graceTicks, int laps, int gateCount,
            ReadOnlySpan<NetEntity> roster, Span<RaceStanding> standings)
        {
            var round = new RaceRound
            {
                Id = id, StartTick = startTick, Deadline = deadline, GraceTicks = graceTicks,
                Laps = laps, GateCount = gateCount, Count = roster.Length, Tick = -1
            };
            if (!round.Valid || standings.Length != roster.Length) return false;
            for (int i = 0; i < roster.Length; i++)
                if (roster[i].Generation <= 0) return false;
            for (int i = 0; i < roster.Length; i++)
                standings[i] = new RaceStanding { User = roster[i].User, Generation = roster[i].Generation, Rank = i + 1 };
            this = round;
            return true;
        }

        public bool Step(long tick, ReadOnlySpan<Gate> gates, ReadOnlySpan<RaceMovement> movement, Span<RaceStanding> standings)
        {
            if (Count == 0 || Closed || tick <= Tick || gates.Length != GateCount || movement.Length != Count || standings.Length != Count) return false;
            if (tick < StartTick || tick > Deadline)
            {
                Tick = Math.Min(tick, Deadline);
                return true;
            }

            Span<RaceProgress> progress = stackalloc RaceProgress[Count];
            Span<V3> positions = stackalloc V3[Count];
            Span<int> order = stackalloc int[Count];
            int finished = 0;
            for (int i = 0; i < Count; i++)
            {
                ref readonly RaceMovement m = ref movement[i];
                ref readonly RaceStanding s = ref standings[i];
                if (!ValidRow(s)) return false;
                progress[i] = s.Progress;
                bool present = s.Matches(m.Entity.User, m.Entity.Generation);
                positions[i] = present ? m.To : new V3(float.PositiveInfinity);
                if (present)
                {
                    if (!float.IsFinite(M.LengthSq(m.From)) || !float.IsFinite(M.LengthSq(m.To))) return false;
                    Race.Advance(gates, ref progress[i], m.From, m.To, tick, Laps);
                }
                if (Race.Finished(progress[i], Laps)) finished++;
            }

            Race.Rank(gates, progress, positions, Laps, order);
            for (int i = 0; i < Count; i++)
            {
                standings[i].Progress = progress[i];
                standings[order[i]].Rank = i + 1;
            }
            Tick = tick;
            if (finished == Count) Deadline = tick;
            else if (finished > 0 && Deadline - tick > GraceTicks) Deadline = tick + GraceTicks;
            return true;
        }
    }
}
