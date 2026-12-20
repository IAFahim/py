using System;

namespace Py.Vehicles
{
    public unsafe partial struct RaceRound
    {
        public const byte Tag = 0xBA;
        const int HeaderBytes = 38;
        const int EntryBytes = 17;
        public readonly int PacketBytes => HeaderBytes + EntryBytes * Count;

        static void Put(ref byte* dst, uint value)
        {
            dst[0] = (byte)value;
            dst[1] = (byte)(value >> 8);
            dst[2] = (byte)(value >> 16);
            dst[3] = (byte)(value >> 24);
            dst += 4;
        }

        static uint Get(ref byte* src)
        {
            uint value = (uint)(src[0] | src[1] << 8 | src[2] << 16 | src[3] << 24);
            src += 4;
            return value;
        }

        static void WriteTick(ref byte* dst, long tick)
        {
            Put(ref dst, (uint)tick);
            Put(ref dst, (uint)(tick >> 32));
        }

        static long ReadTick(ref byte* src)
        {
            uint lo = Get(ref src);
            return (long)Get(ref src) << 32 | lo;
        }

        readonly bool ValidStandings(ReadOnlySpan<RaceStanding> standings)
        {
            Span<byte> order = stackalloc byte[Count];
            ulong ranks = 0;
            for (int i = 0; i < Count; i++)
            {
                ref readonly RaceStanding entry = ref standings[i];
                if (!ValidRow(entry)) return false;
                int index = entry.Rank - 1;
                ulong bit = 1UL << index;
                if ((ranks & bit) != 0) return false;
                ranks |= bit;
                order[index] = (byte)i;
            }
            for (int i = 1; i < Count; i++)
            {
                ref readonly RaceProgress earlier = ref standings[order[i - 1]].Progress;
                ref readonly RaceProgress later = ref standings[order[i]].Progress;
                if (Race.Score(earlier, GateCount) < Race.Score(later, GateCount)) return false;
                if (Race.Finished(later, Laps) && (earlier.LastTick > later.LastTick ||
                    (earlier.LastTick == later.LastTick && order[i - 1] > order[i]))) return false;
            }
            return Closed || !Race.Finished(standings[order[Count - 1]].Progress, Laps);
        }

        public readonly int Write(ReadOnlySpan<RaceStanding> standings, byte* dst, int capacity)
        {
            if (Tick < 0 || Count == 0 || standings.Length != Count || dst == null || capacity < PacketBytes) return -1;
            if (!ValidStandings(standings)) return -1;
            *dst++ = Tag;
            *dst++ = (byte)Count;
            Put(ref dst, Id);
            WriteTick(ref dst, StartTick);
            WriteTick(ref dst, Tick);
            WriteTick(ref dst, Deadline);
            Put(ref dst, (uint)Laps | (uint)GateCount << 16);
            Put(ref dst, (uint)GraceTicks);
            for (int i = 0; i < Count; i++)
            {
                ref readonly RaceStanding s = ref standings[i];
                Put(ref dst, s.User);
                Put(ref dst, (uint)s.Generation);
                Put(ref dst, (uint)s.Progress.Lap | (uint)s.Progress.Next << 16);
                Put(ref dst, s.Progress.Lap == 0 ? 0 : (uint)(s.Progress.LastTick - StartTick));
                *dst++ = (byte)s.Rank;
            }
            return PacketBytes;
        }

        public bool Receive(uint expectedId, byte* src, int length, Span<RaceStanding> standings)
        {
            if (src == null || Closed || length < HeaderBytes || src[0] != Tag || src[1] != standings.Length) return false;
            var next = new RaceRound { Count = src[1] };
            if (length != next.PacketBytes) return false;
            src += 2;
            next.Id = Get(ref src);
            next.StartTick = ReadTick(ref src);
            next.Tick = ReadTick(ref src);
            next.Deadline = ReadTick(ref src);
            uint course = Get(ref src);
            next.Laps = (ushort)course;
            next.GateCount = (int)(course >> 16);
            next.GraceTicks = (int)Get(ref src);
            if (next.Id != expectedId || !next.Valid || next.Tick < 0 || next.Tick > next.Deadline) return false;
            if (Count != 0 && (next.Id != Id || next.Tick <= Tick || next.Count != Count || next.StartTick != StartTick ||
                next.Deadline > Deadline || next.GateCount != GateCount || next.Laps != Laps || next.GraceTicks != GraceTicks)) return false;

            Span<RaceStanding> rows = stackalloc RaceStanding[next.Count];
            for (int i = 0; i < next.Count; i++)
            {
                uint user = Get(ref src);
                int generation = (int)Get(ref src);
                uint progress = Get(ref src);
                int lap = (ushort)progress;
                int gate = (int)(progress >> 16);
                uint elapsed = Get(ref src);
                if (elapsed > next.Deadline - next.StartTick || (lap == 0 && elapsed != 0)) return false;
                var p = new RaceProgress { Lap = lap, Next = gate, LastTick = lap == 0 ? 0 : next.StartTick + elapsed };
                var s = new RaceStanding { User = user, Generation = generation, Rank = *src++, Progress = p };
                rows[i] = s;
            }
            if (!next.ValidStandings(rows)) return false;
            if (Count != 0)
            {
                for (int i = 0; i < Count; i++)
                {
                    ref readonly RaceStanding old = ref standings[i];
                    ref readonly RaceStanding s = ref rows[i];
                    if (!old.Matches(s.User, s.Generation)) return false;
                    ref readonly RaceProgress p = ref s.Progress;
                    int gained = Race.Score(p, GateCount) - Race.Score(old.Progress, GateCount);
                    if (gained < 0 || (gained == 0 ? p.LastTick != old.Progress.LastTick : p.LastTick - Tick < gained)) return false;
                    if (Race.Finished(old.Progress, Laps) && s.Rank != old.Rank) return false;
                }
            }
            rows.CopyTo(standings);
            this = next;
            return true;
        }
    }
}
