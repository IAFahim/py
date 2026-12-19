namespace Py.Vehicles
{
    public struct VehicleNetSettings
    {
        public int MaxStateBytes;
        public int History;
        public int Redundancy;
        public int SendInterval;
        public int MaxRewind;
        public int Lead;
        public int InterpolationDelay;
        public float SmoothingRate;

        public static VehicleNetSettings Default(int maxStateBytes) => new VehicleNetSettings
        {
            MaxStateBytes = maxStateBytes,
            History = 64,
            Redundancy = 8,
            SendInterval = 1,
            MaxRewind = 30,
            Lead = 8,
            InterpolationDelay = 6,
            SmoothingRate = 0.1f,
        };
    }

    public struct ShotCommand
    {
        public long Tick;
        public float Fraction;
        public V3 From;
        public V3 To;
        public Filter Filter;
    }

    public struct ShotResult
    {
        public int Client;
        public int Accepted;
        public long ServerTick;
        public ShotCommand Shot;
        public RayHit Hit;
    }

    public struct InputPacketHeader
    {
        public uint Magic;
        public int Count;
        public long Ack;
        public long FirstTick;
        public int HasShot;
        public int Reserved;
        public ShotCommand Shot;

        public const uint Value = 0x4E495650u;
    }

    public struct SnapshotPacketHeader
    {
        public uint Magic;
        public int Length;
        public long Tick;
        public long Baseline;

        public const uint Value = 0x4E535650u;
    }
}
