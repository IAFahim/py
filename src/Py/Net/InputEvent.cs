using System.Runtime.CompilerServices;

namespace Py
{
    public static class InputEvent
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static byte Press(byte counter) => (byte)(counter + 1);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int Presses(byte counter, byte seen) => (byte)(counter - seen);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool Consume(byte counter, ref byte seen)
        {
            bool pressed = counter != seen;
            seen = counter;
            return pressed;
        }
    }
}
