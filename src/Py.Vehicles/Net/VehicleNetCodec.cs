using System;
using System.Runtime.CompilerServices;

namespace Py.Vehicles
{
    public struct VehicleInputHeader
    {
        public int Stamp;
        public int Count;
        public int HasShot;
        public long Ack;
        public long Last;
    }

    public static unsafe class VehicleInputs
    {
        public const byte Tag = 0xB9;
        public const int Scale = 1024;
        public const int MaxCount = 32;
        const float Inv = 1f / Scale;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Fixed(float v, int lo, int hi)
        {
            if (float.IsNaN(v)) return 0;
            float f = MathF.Floor(v * Scale + 0.5f);
            return f < lo ? lo : f > hi ? hi : (int)f;
        }

        public static void Pack(in VehicleInput input, out int steering, out int throttle, out int brake, out int handbrake, out int flags)
        {
            steering = Fixed(input.Steering, -Scale, Scale);
            throttle = Fixed(input.Throttle, 0, Scale);
            brake = Fixed(input.Brake, 0, Scale);
            handbrake = Fixed(input.Handbrake, 0, Scale);
            flags = (input.ShiftUp ? 1 : 0) | (input.ShiftDown ? 2 : 0) | (input.ToggleEngine ? 4 : 0);
        }

        public static VehicleInput Unpack(int steering, int throttle, int brake, int handbrake, int flags) => new VehicleInput
        {
            Steering = steering * Inv,
            Throttle = throttle * Inv,
            Brake = brake * Inv,
            Handbrake = handbrake * Inv,
            ShiftUp = (flags & 1) != 0,
            ShiftDown = (flags & 2) != 0,
            ToggleEngine = (flags & 4) != 0,
        };

        public static VehicleInput Quantise(in VehicleInput input)
        {
            Pack(in input, out int s, out int t, out int b, out int h, out int f);
            return Unpack(s, t, b, h, f);
        }

        public static int MaxPacketBytes(int count)
        {
            int n = count < 0 ? 0 : count > MaxCount ? MaxCount : count;
            int bits = 8 + 16 + 33 + 32 + 13 + n * (1 + 4 * 25 + 3) + 1 + 65 + 7 * 32 + 3 * 32 + 65;
            return (bits + 7) / 8;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static uint Bits(float f) => *(uint*)&f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Float(uint u) => *(float*)&u;

        public static int Write(byte* dst, int capacity, int stamp, long ack, long last, ReadOnlySpan<VehicleInput> inputs, in ShotCommand shot, bool hasShot)
        {
            int count = inputs.Length;
            if (dst == null || count > MaxCount) return -1;
            var w = BitWriter.Create(dst, capacity);
            bool ok = w.Write(Tag, 8) && w.Write((uint)stamp & 0xFFFFu, 16) && w.WriteBit(ack != long.MinValue) && (ack == long.MinValue || w.Write((uint)ack, 32)) && w.Write((uint)last, 32) && w.WriteGamma((uint)count);
            int ps = 0, pt = 0, pb = 0, ph = 0, pf = 0;
            for (int j = count - 1; ok && j >= 0; j--)
            {
                Pack(in inputs[j], out int s, out int t, out int b, out int h, out int f);
                if (j == count - 1)
                {
                    ok = w.WriteSigned(s) && w.WriteGamma((uint)t) && w.WriteGamma((uint)b) && w.WriteGamma((uint)h) && w.Write((uint)f, 3);
                }
                else
                {
                    bool same = s == ps && t == pt && b == pb && h == ph && f == pf;
                    ok = w.WriteBit(same) && (same || (w.WriteSigned(s - ps) && w.WriteSigned(t - pt) && w.WriteSigned(b - pb) && w.WriteSigned(h - ph) && w.Write((uint)f, 3)));
                }

                ps = s;
                pt = t;
                pb = b;
                ph = h;
                pf = f;
            }

            ok = ok && w.WriteBit(hasShot);
            if (ok && hasShot)
            {
                long back = last - shot.Tick;
                int b = back < int.MinValue ? int.MinValue : back > int.MaxValue ? int.MaxValue : (int)back;
                ok = w.WriteSigned(b) && w.Write(Bits(shot.Fraction), 32)
                    && w.Write(Bits(shot.From.x), 32) && w.Write(Bits(shot.From.y), 32) && w.Write(Bits(shot.From.z), 32)
                    && w.Write(Bits(shot.To.x), 32) && w.Write(Bits(shot.To.y), 32) && w.Write(Bits(shot.To.z), 32)
                    && w.Write(shot.Filter.BelongsTo, 32) && w.Write(shot.Filter.CollidesWith, 32) && w.WriteSigned(shot.Filter.GroupIndex);
            }

            return ok ? w.Flush() : -1;
        }

        public static int Read(byte* src, int length, long reference, out VehicleInputHeader header, Span<VehicleInput> inputs, out ShotCommand shot)
        {
            header = default;
            shot = default;
            var r = BitReader.Create(src, length);
            if (!r.Read(8, out uint tag) || tag != Tag || !r.Read(16, out uint stamp) || !r.ReadBit(out bool hasAck)) return -1;
            uint ackLow = 0;
            if (hasAck && !r.Read(32, out ackLow)) return -1;
            if (!r.Read(32, out uint lastLow) || !r.ReadGamma(out uint count) || count > MaxCount || count > (uint)inputs.Length) return -1;
            header.Stamp = (int)stamp;
            header.Ack = hasAck ? StatePacket.Unwrap(ackLow, reference) : long.MinValue;
            header.Last = StatePacket.Unwrap(lastLow, reference);
            header.Count = (int)count;
            int s = 0, t = 0, b = 0, h = 0;
            uint f = 0;
            for (int j = (int)count - 1; j >= 0; j--)
            {
                if (j == (int)count - 1)
                {
                    if (!r.ReadSigned(out s) || !r.ReadGamma(out uint ut) || !r.ReadGamma(out uint ub) || !r.ReadGamma(out uint uh) || !r.Read(3, out f)) return -1;
                    t = (int)ut;
                    b = (int)ub;
                    h = (int)uh;
                }
                else
                {
                    if (!r.ReadBit(out bool same)) return -1;
                    if (!same)
                    {
                        if (!r.ReadSigned(out int ds) || !r.ReadSigned(out int dt) || !r.ReadSigned(out int db) || !r.ReadSigned(out int dh) || !r.Read(3, out f)) return -1;
                        s += ds;
                        t += dt;
                        b += db;
                        h += dh;
                    }
                }

                if (s < -Scale || s > Scale || (uint)t > Scale || (uint)b > Scale || (uint)h > Scale) return -1;
                inputs[j] = Unpack(s, t, b, h, (int)f);
            }

            if (!r.ReadBit(out bool hasShot)) return -1;
            if (hasShot)
            {
                if (!r.ReadSigned(out int back) || !r.Read(32, out uint fr)
                    || !r.Read(32, out uint fx) || !r.Read(32, out uint fy) || !r.Read(32, out uint fz)
                    || !r.Read(32, out uint tx) || !r.Read(32, out uint ty) || !r.Read(32, out uint tz)
                    || !r.Read(32, out uint belongs) || !r.Read(32, out uint collides) || !r.ReadSigned(out int group)) return -1;
                shot.Tick = header.Last - back;
                shot.Fraction = Float(fr);
                shot.From = new V3(Float(fx), Float(fy), Float(fz));
                shot.To = new V3(Float(tx), Float(ty), Float(tz));
                shot.Filter = new Filter(belongs, collides, group);
                header.HasShot = 1;
            }

            return (int)count;
        }
    }

    public static unsafe class VehicleNetState
    {
        public const int MaxWheels = 4;
        public const int CarFields = 10;
        public const int WheelFields = 5;
        public const int ExtraCount = CarFields + MaxWheels * WheelFields;
        const int Limit = 1 << 30;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Fixed(float v, float scale)
        {
            if (float.IsNaN(v)) return 0;
            float f = MathF.Floor(v * scale + 0.5f);
            return f < -Limit ? -Limit : f > Limit ? Limit : (int)f;
        }

        public static int Quantise(ref VehicleSim sim, Span<int> extras, bool store)
        {
            int cars = sim.CarCount;
            if (extras.Length < cars * ExtraCount) return -1;
            int active = 0;
            for (int v = 0; v < cars; v++)
            {
                Span<int> e = extras.Slice(v * ExtraCount, ExtraCount);
                if (!sim.IsActive(v))
                {
                    e.Clear();
                    continue;
                }

                active++;
                ref VehicleInput input = ref sim.Inputs.Ptr[v];
                VehicleInputs.Pack(in input, out e[0], out e[1], out e[2], out e[3], out e[4]);
                ref VehicleState st = ref sim.States.Ptr[v];
                e[5] = Fixed(st.SteeringPosition, 1024f);
                e[6] = Fixed(st.EngineAngularVelocity, 2f);
                e[7] = Fixed(st.GearRatio, 1024f);
                e[8] = st.Gear;
                e[9] = st.EngineRunning;
                ref readonly VehicleSpec spec = ref sim.Specs.Ptr[v];
                int wheels = spec.WheelCount < MaxWheels ? spec.WheelCount : MaxWheels;
                for (int k = 0; k < MaxWheels; k++)
                {
                    int o = CarFields + k * WheelFields;
                    if (k >= wheels)
                    {
                        e.Slice(o, WheelFields).Clear();
                        continue;
                    }

                    ref WheelState w = ref sim.Wheels.Ptr[spec.FirstWheel + k];
                    e[o] = Fixed(w.AngularVelocity, 16f);
                    e[o + 1] = w.StaticAnchorSet;
                    e[o + 2] = w.StaticAnchorSet != 0 ? Fixed(w.StaticAnchor.x, 1024f) : 0;
                    e[o + 3] = w.StaticAnchorSet != 0 ? Fixed(w.StaticAnchor.y, 1024f) : 0;
                    e[o + 4] = w.StaticAnchorSet != 0 ? Fixed(w.StaticAnchor.z, 1024f) : 0;
                }

                if (store) Store(ref sim, v, e, true);
            }

            return active;
        }

        static void Store(ref VehicleSim sim, int v, ReadOnlySpan<int> e, bool inputs)
        {
            if (inputs) sim.Inputs.Ptr[v] = VehicleInputs.Unpack(e[0], e[1], e[2], e[3], e[4]);
            ref VehicleState st = ref sim.States.Ptr[v];
            st.SteeringPosition = e[5] * (1f / 1024f);
            st.EngineAngularVelocity = e[6] * (1f / 2f);
            st.GearRatio = e[7] * (1f / 1024f);
            st.Gear = e[8];
            st.EngineRunning = e[9];
            ref readonly VehicleSpec spec = ref sim.Specs.Ptr[v];
            int wheels = spec.WheelCount < MaxWheels ? spec.WheelCount : MaxWheels;
            for (int k = 0; k < wheels; k++)
            {
                int o = CarFields + k * WheelFields;
                ref WheelState w = ref sim.Wheels.Ptr[spec.FirstWheel + k];
                w.AngularVelocity = e[o] * (1f / 16f);
                w.StaticAnchorSet = (byte)(e[o + 1] != 0 ? 1 : 0);
                if (w.StaticAnchorSet != 0) w.StaticAnchor = new V3(e[o + 2] * (1f / 1024f), e[o + 3] * (1f / 1024f), e[o + 4] * (1f / 1024f));
            }
        }

        public static int Apply(ref VehicleSim sim, ReadOnlySpan<int> extras, ReadOnlySpan<QBody> table, long tick, int own)
        {
            int cars = sim.CarCount;
            if (extras.Length < cars * ExtraCount || table.Length < cars) return 0;
            int applied = 0;
            for (int v = 0; v < cars; v++)
            {
                if (table[v].Valid == 0 || table[v].Tick != tick || !sim.IsActive(v)) continue;
                Store(ref sim, v, extras.Slice(v * ExtraCount, ExtraCount), v != own);
                applied++;
            }

            return applied;
        }
    }
}
