using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public struct BitMark
    {
        public int Position;
        public int Bits;
        public ulong Scratch;
    }

    public unsafe struct BitWriter
    {
        public byte* Data;
        public int Capacity;
        public int Position;
        public int Bits;
        public ulong Scratch;
        public bool Overflow;

        public static BitWriter Create(byte* data, int capacity) => new BitWriter
        {
            Data = data,
            Capacity = data == null || capacity < 0 ? 0 : capacity,
        };

        public readonly long BitCount => (long)Position * 8 + Bits;

        public readonly int ByteCount => Position + ((Bits + 7) >> 3);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Write(uint value, int bits)
        {
            if (Overflow || (uint)bits > 32u || BitCount + bits > (long)Capacity * 8)
            {
                Overflow = true;
                return false;
            }

            ulong v = bits == 32 ? value : value & ((1u << bits) - 1u);
            ulong s = Scratch | (v << Bits);
            int b = Bits + bits;
            if (BitConverter.IsLittleEndian && Position + 8 <= Capacity)
            {
                *(ulong*)(Data + Position) = s;
                int adv = b >> 3;
                Position += adv;
                Scratch = s >> (adv << 3);
                Bits = b & 7;
                return true;
            }

            while (b >= 8)
            {
                Data[Position++] = (byte)s;
                s >>= 8;
                b -= 8;
            }

            Scratch = s;
            Bits = b;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool WriteBit(bool bit) => Write(bit ? 1u : 0u, 1);

        public bool WriteGamma(uint value)
        {
            ulong v = (ulong)value + 1ul;
            int n = BitMath.Log2(v);
            if (BitCount + 2L * n + 1 > (long)Capacity * 8)
            {
                Overflow = true;
                return false;
            }

            uint low = (uint)(v & ((1ul << n) - 1ul));
            if (n <= 15) return Write((1u << n) | (low << (n + 1)), 2 * n + 1);
            return Write(0u, n) && Write(1u, 1) && Write(low, n);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool WriteSigned(int value) => WriteGamma(BitMath.ZigZag(value));

        public readonly BitMark Mark() => new BitMark { Position = Position, Bits = Bits, Scratch = Scratch };

        public void Rewind(in BitMark mark)
        {
            Position = mark.Position;
            Bits = mark.Bits;
            Scratch = mark.Scratch;
            Overflow = false;
        }

        public int Flush()
        {
            if (Overflow) return -1;
            if (Bits > 0) Data[Position] = (byte)Scratch;
            return ByteCount;
        }
    }

    public unsafe struct BitReader
    {
        public byte* Data;
        public int Length;
        public int Position;
        public int Bits;
        public ulong Scratch;
        public bool Failed;

        public static BitReader Create(byte* data, int length) => new BitReader
        {
            Data = data,
            Length = data == null || length < 0 ? 0 : length,
        };

        public readonly long BitsLeft => (long)(Length - Position) * 8 + Bits;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Read(int bits, out uint value)
        {
            value = 0;
            if (Failed || (uint)bits > 32u)
            {
                Failed = true;
                return false;
            }

            if (Bits < bits) Fill();

            if (Bits < bits)
            {
                Failed = true;
                return false;
            }

            value = bits == 32 ? (uint)Scratch : (uint)(Scratch & ((1ul << bits) - 1ul));
            Scratch >>= bits;
            Bits -= bits;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        void Fill()
        {
            int take = (64 - Bits) >> 3;
            if (BitConverter.IsLittleEndian && Position + 8 <= Length)
            {
                ulong word = *(ulong*)(Data + Position) & (ulong.MaxValue >> (64 - (take << 3)));
                Scratch |= word << Bits;
                Position += take;
                Bits += take << 3;
                return;
            }

            while (Bits <= 56 && Position < Length)
            {
                Scratch |= (ulong)Data[Position++] << Bits;
                Bits += 8;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool ReadBit(out bool bit)
        {
            bool ok = Read(1, out uint v);
            bit = v != 0;
            return ok;
        }

        public bool ReadGamma(out uint value)
        {
            value = 0;
            int zeros = 0;
            while (true)
            {
                if (Bits <= 56) Fill();

                if (Failed || Bits == 0)
                {
                    Failed = true;
                    return false;
                }

                ulong window = Bits == 64 ? Scratch : Scratch & ((1ul << Bits) - 1ul);
                if (window == 0)
                {
                    zeros += Bits;
                    Scratch = 0;
                    Bits = 0;
                    if (zeros > 32)
                    {
                        Failed = true;
                        return false;
                    }

                    continue;
                }

                int tz = M.TrailingZeros(window);
                zeros += tz;
                if (zeros > 32)
                {
                    Failed = true;
                    return false;
                }

                int used = tz + 1;
                Scratch = used == 64 ? 0ul : Scratch >> used;
                Bits -= used;
                break;
            }

            if (!Read(zeros, out uint low)) return false;
            ulong v = (1ul << zeros) | low;
            value = (uint)(v - 1ul);
            return true;
        }

        public bool ReadSigned(out int value)
        {
            bool ok = ReadGamma(out uint v);
            value = BitMath.UnZigZag(v);
            return ok;
        }
    }

    public static class BitMath
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static uint ZigZag(int v) => (uint)((v << 1) ^ (v >> 31));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int UnZigZag(uint v) => (int)(v >> 1) ^ -(int)(v & 1u);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int Log2(ulong v)
        {
#if NET
            return System.Numerics.BitOperations.Log2(v);
#else
            return Log2Scalar(v);
#endif
        }

        internal static int Log2Scalar(ulong v)
        {
            int n = 0;
            if (v >= 1ul << 32) { v >>= 32; n += 32; }
            if (v >= 1ul << 16) { v >>= 16; n += 16; }
            if (v >= 1ul << 8) { v >>= 8; n += 8; }
            if (v >= 1ul << 4) { v >>= 4; n += 4; }
            if (v >= 1ul << 2) { v >>= 2; n += 2; }
            if (v >= 1ul << 1) n += 1;
            return n;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int GammaBits(uint value) => 2 * Log2((ulong)value + 1ul) + 1;

        public static int BitsFor(int count)
        {
            if (count <= 1) return 0;
            return Log2((ulong)(count - 1)) + 1;
        }
    }
}
