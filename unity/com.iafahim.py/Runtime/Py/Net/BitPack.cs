using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
#endif

namespace Py
{
    internal interface IPackMode
    {
        bool Checked { get; }
    }

    internal struct FastPack : IPackMode
    {
        public readonly bool Checked => false;
    }

    internal struct SafePack : IPackMode
    {
        public readonly bool Checked => true;
    }

    internal unsafe struct PackWriter
    {
        public byte* Data;
        public long Limit;
        public int Position;
        public int Bits;
        public ulong Scratch;
        public bool Overflow;

        public static PackWriter Create(byte* data, int capacity) => new PackWriter
        {
            Data = data,
            Limit = (long)(capacity < 0 ? 0 : capacity) * 8,
        };

        public readonly long BitCount
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => (long)Position * 8 + Bits;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Roomy(long bits) => BitCount + bits + 64 <= Limit;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Put(ulong v, int n) => Put<SafePack>(v, n);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Put<T>(ulong v, int n) where T : struct, IPackMode
        {
            ulong s = Scratch | (v << Bits);
            int b = Bits + n;
            if (!default(T).Checked)
            {
                Store(Data + Position, s);
                int adv = b >> 3;
                Position += adv;
                Scratch = s >> (adv << 3);
                Bits = b & 7;
                return;
            }

            if (Overflow || (long)Position * 8 + b > Limit)
            {
                Overflow = true;
                return;
            }

            int p = Position;
            while (b >= 8)
            {
                Data[p++] = (byte)s;
                s >>= 8;
                b -= 8;
            }

            Position = p;
            Scratch = s;
            Bits = b;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Store(byte* p, ulong s)
        {
            if (BitConverter.IsLittleEndian)
            {
                *(ulong*)p = s;
                return;
            }

            for (int i = 0; i < 8; i++) p[i] = (byte)(s >> (8 * i));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Gamma(uint value) => Gamma<SafePack>(value);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Gamma<T>(uint value) where T : struct, IPackMode
        {
            ulong v = (ulong)value + 1ul;
            int n = BitMath.Log2(v);
            ulong low = v & ((1ul << n) - 1ul);
            if (n <= 27)
            {
                Put<T>((1ul << n) | (low << (n + 1)), 2 * n + 1);
                return;
            }

            if (default(T).Checked && BitCount + 2 * n + 1 > Limit)
            {
                Overflow = true;
                return;
            }

            Put<T>(1ul << n, n + 1);
            Put<T>(low, n);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Signed(int value) => Gamma<SafePack>(BitMath.ZigZag(value));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Signed<T>(int value) where T : struct, IPackMode => Gamma<T>(BitMath.ZigZag(value));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int SignedBits(int value) => 2 * BitMath.Log2((ulong)BitMath.ZigZag(value) + 1ul) + 1;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static ulong Code(int value, int bits)
        {
            ulong v = (ulong)BitMath.ZigZag(value) + 1ul;
            int n = bits >> 1;
            return (1ul << n) | ((v & ((1ul << n) - 1ul)) << (n + 1));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Signed3<T>(ulong head, int headBits, int a, int b, int c, int la, int lb, int lc) where T : struct, IPackMode
        {
            int total = headBits + la + lb + lc;
            if (total <= 56)
            {
                Put<T>(head | (Code(a, la) << headBits) | (Code(b, lb) << (headBits + la)) | (Code(c, lc) << (headBits + la + lb)), total);
                return;
            }

            Put<T>(head, headBits);
            Signed<T>(a);
            Signed<T>(b);
            Signed<T>(c);
        }

        public readonly BitMark Mark() => new BitMark { Position = Position, Bits = Bits, Scratch = Scratch };

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Rewind(in BitMark mark)
        {
            Position = mark.Position;
            Bits = mark.Bits;
            Scratch = mark.Scratch;
            Overflow = false;
        }

        public readonly int Flush()
        {
            if (Overflow) return -1;
            if (Bits > 0) Data[Position] = (byte)Scratch;
            return Position + ((Bits + 7) >> 3);
        }
    }

    internal unsafe struct PackPad
    {
        public const int Bytes = 256;
        public fixed byte Data[Bytes];
    }

    internal unsafe struct PackReader
    {
        public const int Need = 1024;

        public byte* Data;
        public long Pos;
        public long End;

        public static PackReader Create(byte* data, int length, byte* pad, int padBytes, long need)
        {
            var r = new PackReader { Data = data, End = data == null || length < 0 ? 0 : (long)length * 8 };
            r.Ensure(pad, padBytes, need);
            return r;
        }

        public readonly bool Failed
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => Pos > End;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Ensure(byte* pad, int padBytes, long need)
        {
            if (Data != pad && End - Pos < need) this = Rebased(this, pad, padBytes);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static PackReader Rebased(PackReader r, byte* pad, int padBytes)
        {
            long from = r.Pos >> 3;
            long count = (r.End >> 3) - from;
            for (int i = 0; i < padBytes; i++) pad[i] = i < count ? r.Data[from + i] : (byte)0;
            r.Data = pad;
            r.Pos -= from << 3;
            r.End -= from << 3;
            return r;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly ulong Peek() => Load(Data + (Pos >> 3)) >> (int)(Pos & 7);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        void Fail()
        {
            End = -1;
            Pos = 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static ulong Load(byte* p)
        {
            if (BitConverter.IsLittleEndian) return *(ulong*)p;
            ulong s = 0;
            for (int i = 0; i < 8; i++) s |= (ulong)p[i] << (8 * i);
            return s;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public uint Read(int n) => (uint)ReadWide(n);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ulong ReadWide(int n)
        {
            if (Pos + n > End)
            {
                Fail();
                return 0;
            }

            ulong v = Peek() & ((1ul << n) - 1ul);
            Pos += n;
            return v;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Bit() => ReadWide(1) != 0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public uint Gamma()
        {
            ulong window = Peek();
            int zeros = M.TrailingZeros(window);
            long len = 2 * zeros + 1;
            if (zeros > 32 || Pos + len > End)
            {
                Fail();
                return 0;
            }

            ulong low;
            if (zeros <= 28)
            {
                low = (window >> (zeros + 1)) & ((1ul << zeros) - 1ul);
            }
            else
            {
                Pos += zeros + 1;
                low = Peek() & ((1ul << zeros) - 1ul);
                Pos -= zeros + 1;
            }

            Pos += len;
            return (uint)(((1ul << zeros) | low) - 1ul);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public int Signed() => BitMath.UnZigZag(Gamma());

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public ulong Take(int n)
        {
            ulong v = Peek() & ((1ul << n) - 1ul);
            Pos += n;
            return v;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool TakeBit()
        {
            long p = Pos;
            Pos = p + 1;
            return ((Data[p >> 3] >> (int)(p & 7)) & 1) != 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void Bad() => End = -1;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static long Signed3(byte* d, long pos, out int a, out int b, out int c, ref bool bad)
        {
            int shift = (int)(pos & 7);
            ulong w = Load(d + (pos >> 3)) >> shift;
            int z1 = M.TrailingZeros(w);
            ulong w2 = w >> (2 * z1 + 1);
            int z2 = M.TrailingZeros(w2);
            ulong w3 = w2 >> (2 * z2 + 1);
            int z3 = M.TrailingZeros(w3);
            int total = 2 * (z1 + z2 + z3) + 3;
            if (total + shift > 64)
            {
                long next = Slow3(d, pos, out a, out b, out c, out bool fail);
                bad |= fail;
                return next;
            }

            a = Unpack(w, z1);
            b = Unpack(w2, z2);
            c = Unpack(w3, z3);
            return pos + total;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Unpack(ulong w, int z) => BitMath.UnZigZag((uint)(((1ul << z) | ((w >> (z + 1)) & ((1ul << z) - 1ul))) - 1ul));

        [MethodImpl(MethodImplOptions.NoInlining)]
        static long Slow3(byte* data, long pos, out int a, out int b, out int c, out bool bad)
        {
            bad = false;
            a = Slow(data, ref pos, ref bad);
            b = Slow(data, ref pos, ref bad);
            c = Slow(data, ref pos, ref bad);
            return pos;
        }

        static int Slow(byte* data, ref long pos, ref bool bad)
        {
            ulong w = Load(data + (pos >> 3)) >> (int)(pos & 7);
            int zeros = M.TrailingZeros(w);
            if (zeros > 32)
            {
                zeros = 32;
                bad = true;
            }

            pos += zeros + 1;
            ulong low = (Load(data + (pos >> 3)) >> (int)(pos & 7)) & ((1ul << zeros) - 1ul);
            pos += zeros;
            return BitMath.UnZigZag((uint)(((1ul << zeros) | low) - 1ul));
        }
    }

    internal static unsafe class QDiff
    {
        public const uint Pos = 0x7u;
        public const uint Rot = 0x1038u;
        public const uint Lin = 0x1C0u;
        public const uint Ang = 0xE00u;
        public const uint All = 0x3FFFu;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static uint Mask(in QBody a, in QBody b)
        {
#if NET
            ref int ra = ref Unsafe.As<QBody, int>(ref Unsafe.AsRef(in a));
            ref int rb = ref Unsafe.As<QBody, int>(ref Unsafe.AsRef(in b));
            if (Vector512.IsHardwareAccelerated)
            {
                return ~(uint)Vector512.Equals(Vector512.LoadUnsafe(ref ra), Vector512.LoadUnsafe(ref rb)).ExtractMostSignificantBits() & All;
            }

            if (Vector256.IsHardwareAccelerated)
            {
                uint lo = Vector256.Equals(Vector256.LoadUnsafe(ref ra), Vector256.LoadUnsafe(ref rb)).ExtractMostSignificantBits();
                uint hi = Vector256.Equals(Vector256.LoadUnsafe(ref ra, 8), Vector256.LoadUnsafe(ref rb, 8)).ExtractMostSignificantBits();
                return ~(lo | (hi << 8)) & All;
            }

            if (Vector128.IsHardwareAccelerated)
            {
                uint m0 = Vector128.Equals(Vector128.LoadUnsafe(ref ra), Vector128.LoadUnsafe(ref rb)).ExtractMostSignificantBits();
                uint m1 = Vector128.Equals(Vector128.LoadUnsafe(ref ra, 4), Vector128.LoadUnsafe(ref rb, 4)).ExtractMostSignificantBits();
                uint m2 = Vector128.Equals(Vector128.LoadUnsafe(ref ra, 8), Vector128.LoadUnsafe(ref rb, 8)).ExtractMostSignificantBits();
                uint m3 = Vector128.Equals(Vector128.LoadUnsafe(ref ra, 12), Vector128.LoadUnsafe(ref rb, 12)).ExtractMostSignificantBits();
                return ~(m0 | (m1 << 4) | (m2 << 8) | (m3 << 12)) & All;
            }
#endif
            return Scalar(in a, in b);
        }

        public static uint Scalar(in QBody a, in QBody b) =>
            D(a.Px, b.Px, 0) | D(a.Py, b.Py, 1) | D(a.Pz, b.Pz, 2)
            | D(a.Ra, b.Ra, 3) | D(a.Rb, b.Rb, 4) | D(a.Rc, b.Rc, 5)
            | D(a.Lx, b.Lx, 6) | D(a.Ly, b.Ly, 7) | D(a.Lz, b.Lz, 8)
            | D(a.Ax, b.Ax, 9) | D(a.Ay, b.Ay, 10) | D(a.Az, b.Az, 11)
            | D(a.Largest, b.Largest, 12) | D(a.Valid, b.Valid, 13);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static uint D(int a, int b, int bit) => (uint)(a != b ? 1 : 0) << bit;
    }
}
