using System;
using System.Runtime.CompilerServices;

namespace Py
{
    internal struct MaterialPair
    {
        internal uint Key;
        internal float Friction;
        internal float Restitution;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static uint KeyOf(ushort a, ushort b) => a <= b ? ((uint)a << 16) | b : ((uint)b << 16) | a;

        internal static unsafe int LowerBound(MaterialPair* pairs, int count, uint key)
        {
            int lo = 0;
            while (lo < count)
            {
                int mid = lo + ((count - lo) >> 1);
                if (pairs[mid].Key < key) lo = mid + 1;
                else count = mid;
            }
            return lo;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static unsafe bool Apply(MaterialPair* pairs, int count, ushort a, ushort b, ref float friction, ref float restitution)
        {
            uint key = KeyOf(a, b);
            int i = LowerBound(pairs, count, key);
            if (i == count || pairs[i].Key != key) return false;
            friction = pairs[i].Friction;
            restitution = pairs[i].Restitution;
            return true;
        }
    }

    public unsafe partial struct World
    {

        public void SetMaterialPair(ushort a, ushort b, float friction, float restitution)
        {
            if (a >= Materials.Length) throw new ArgumentOutOfRangeException(nameof(a));
            if (b >= Materials.Length) throw new ArgumentOutOfRangeException(nameof(b));
            uint key = MaterialPair.KeyOf(a, b);
            int count = materialPairs.Length;
            int i = MaterialPair.LowerBound(materialPairs.Ptr, count, key);
            if (i == count || materialPairs.Ptr[i].Key != key)
            {
                if (count == materialPairs.Capacity) materialPairs.Reserve(count + 1);
                for (int j = count; j > i; j--) materialPairs.Ptr[j] = materialPairs.Ptr[j - 1];
                materialPairs.Length = count + 1;
            }
            materialPairs.Ptr[i] = new MaterialPair { Key = key, Friction = friction, Restitution = restitution };
        }

        public readonly bool TryGetMaterialPair(ushort a, ushort b, out float friction, out float restitution)
        {
            friction = 0f;
            restitution = 0f;
            return MaterialPair.Apply(materialPairs.Ptr, materialPairs.Length, a, b, ref friction, ref restitution);
        }

        public bool RemoveMaterialPair(ushort a, ushort b)
        {
            uint key = MaterialPair.KeyOf(a, b);
            int count = materialPairs.Length;
            int i = MaterialPair.LowerBound(materialPairs.Ptr, count, key);
            if (i == count || materialPairs.Ptr[i].Key != key) return false;
            for (int j = i + 1; j < count; j++) materialPairs.Ptr[j - 1] = materialPairs.Ptr[j];
            materialPairs.Length = count - 1;
            return true;
        }
    }
}
