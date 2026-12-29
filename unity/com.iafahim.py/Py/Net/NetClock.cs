using System.Runtime.CompilerServices;

namespace Py
{
    public struct NetClockSettings
    {
        public int Lead;
        public int MinMargin;
        public int JitterScale;
        public int Interval;
        public int BigError;
        public int Snap;
        public int DepthLow;
        public int DepthHigh;
        public int Window;
        public int TrimLimit;

        public static NetClockSettings Default(int lead) => new NetClockSettings
        {
            Lead = lead < 0 ? 0 : lead,
            MinMargin = 64,
            JitterScale = 8,
            Interval = 4,
            BigError = 4,
            Snap = 48,
            DepthLow = 1,
            DepthHigh = 3,
            Window = 48,
            TrimLimit = 24,
        };
    }

    public unsafe struct NetClock
    {
        public const int MaxWindow = 64;
        public NetClockSettings Settings;
        public long Local;
        public long Offset;
        public int Srtt;
        public int RttVar;
        public int Trim;
        public int Samples;
        public int Synced;
        public int Started;
        public int LastDepth;
        public int Since;
        public int Drift;
        public int Reports;
        public long HoldUntil;
        public long LastDown;
        public long Extra;
        public long Skipped;
        public long Snaps;
        public fixed int Depths[MaxWindow];

        public static NetClock Create(in NetClockSettings settings)
        {
            var c = default(NetClock);
            c.Settings = settings;
            if (c.Settings.Window < 1) c.Settings.Window = 1;
            if (c.Settings.Window > MaxWindow) c.Settings.Window = MaxWindow;
            if (c.Settings.Interval < 1) c.Settings.Interval = 1;
            if (c.Settings.BigError < 1) c.Settings.BigError = 1;
            if (c.Settings.Snap < c.Settings.BigError) c.Settings.Snap = c.Settings.BigError;
            if (c.Settings.TrimLimit < 0) c.Settings.TrimLimit = 0;
            if (c.Settings.DepthHigh < c.Settings.DepthLow) c.Settings.DepthHigh = c.Settings.DepthLow;
            return c;
        }

        public readonly ushort Stamp => (ushort)Local;

        public readonly int HalfRtt => Samples > 0 ? Srtt >> 1 : Settings.Lead << 7;

        public readonly int Margin
        {
            get
            {
                int m = (int)(((long)RttVar * Settings.JitterScale) >> 2);
                return m > Settings.MinMargin ? m : Settings.MinMargin;
            }
        }

        public readonly long ServerNow => (Offset + (Local << 8)) >> 8;

        public readonly long Target => (Offset + (Local << 8) + HalfRtt + Margin + 256 + Trim + 255) >> 8;

        public readonly int WindowMin
        {
            get
            {
                int n = Reports < Settings.Window ? Reports : Settings.Window;
                int m = int.MaxValue;
                fixed (int* d = Depths)
                {
                    for (int i = 0; i < n; i++) m = d[i] < m ? d[i] : m;
                }

                return m;
            }
        }

        public void OnState(long serverTick, in NetSync sync)
        {
            if ((sync.Has & 1) != 0)
            {
                int rtt = (ushort)((ushort)Local - (ushort)sync.Echo) - sync.Hold;
                if (rtt >= 0 && rtt < 16384)
                {
                    int r = rtt << 8;
                    if (Samples == 0)
                    {
                        Srtt = r;
                        RttVar = r >> 1;
                    }
                    else
                    {
                        int err = r - Srtt;
                        Srtt += err >> 3;
                        RttVar += ((err < 0 ? -err : err) - RttVar) >> 2;
                    }

                    Samples++;
                }
            }

            if ((sync.Has & 2) != 0) Depth(sync.Depth);

            long est = (serverTick << 8) + HalfRtt - (Local << 8);
            long diff = est - Offset;
            if (Synced == 0 || diff > (long)Settings.Snap << 8 || diff < -((long)Settings.Snap << 8))
            {
                Offset = est;
                Synced = 1;
            }
            else
            {
                Offset += diff >> 3;
            }
        }

        void Depth(int depth)
        {
            LastDepth = depth;
            fixed (int* d = Depths) d[Reports % Settings.Window] = depth;
            Reports++;
            int limit = Settings.TrimLimit << 8;
            if (depth < Settings.DepthLow)
            {
                if (Local < HoldUntil) return;
                int deficit = Settings.DepthLow - depth;
                Trim += deficit << 8;
                if (Trim > limit) Trim = limit;
                HoldUntil = Local + (Srtt >> 8) + deficit * Settings.Interval + 2;
                LastDown = Local;
                return;
            }

            if (Reports >= Settings.Window && Local - LastDown >= Settings.Window && WindowMin > Settings.DepthHigh)
            {
                Trim -= 256;
                if (Trim < -limit) Trim = -limit;
                LastDown = Local;
            }
        }

        public int Advance(long tick)
        {
            Local++;
            Since++;
            if (Synced == 0) return 0;
            long e = Target - (tick + 1);
            if (Started == 0)
            {
                Started = 1;
                Since = 0;
                if (e >= 0) return e + 1 > 1024 ? 1024 : (int)(e + 1);
            }

            if (e > Settings.Snap)
            {
                Snaps++;
                return e + 1 > 1024 ? 1024 : (int)(e + 1);
            }

            if (e < -Settings.Snap)
            {
                Snaps++;
                Skipped++;
                return 0;
            }

            Drift = e > 0 ? (Drift > 0 ? Drift + 1 : 1) : e < 0 ? (Drift < 0 ? Drift - 1 : -1) : 0;
            int patient = 4 * Settings.Interval;
            if (e >= 1 && (e >= Settings.BigError || (Since >= Settings.Interval && (e >= 2 || Drift >= patient))))
            {
                Since = 0;
                Drift = 0;
                Extra++;
                return 2;
            }

            if (e <= -1 && (e <= -Settings.BigError || (Since >= Settings.Interval && (e <= -2 || Drift <= -patient))))
            {
                Since = 0;
                Drift = 0;
                Skipped++;
                return 0;
            }

            return 1;
        }
    }

    public struct NetEcho
    {
        public int Stamp;
        public long At;
        public int Has;
        public int Depth;
        public int DepthMin;
        public long Consumed;

        public static NetEcho Create() => new NetEcho { DepthMin = int.MaxValue };

        public void OnInput(int stamp, long producing)
        {
            ushort s = (ushort)stamp;
            if (Has != 0 && (short)(ushort)(s - (ushort)Stamp) <= 0) return;
            Stamp = s;
            At = producing;
            Has = 1;
        }

        public void OnConsume(long newest, long tick)
        {
            if (newest == long.MinValue) return;
            long d = newest - tick;
            int v = d < -StatePacket.MaxSyncDepth ? -StatePacket.MaxSyncDepth : d > StatePacket.MaxSyncDepth ? StatePacket.MaxSyncDepth : (int)d;
            Depth = v;
            if (v < DepthMin) DepthMin = v;
            Consumed++;
        }

        public NetSync Report(long tick)
        {
            long hold = tick - At;
            var s = new NetSync { Echo = Stamp, Hold = hold < 0 ? 0 : hold > int.MaxValue ? int.MaxValue : (int)hold };
            if (Has != 0) s.Has |= 1;
            if (DepthMin != int.MaxValue)
            {
                s.Has |= 2;
                s.Depth = DepthMin;
            }

            DepthMin = int.MaxValue;
            return s;
        }
    }
}
