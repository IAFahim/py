using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct Filter : IEquatable<Filter>
    {
        public uint BelongsTo;
        public uint CollidesWith;
        public int GroupIndex;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Filter(uint belongsTo, uint collidesWith, int groupIndex = 0)
        {
            BelongsTo = belongsTo;
            CollidesWith = collidesWith;
            GroupIndex = groupIndex;
        }

        public static Filter Default => new Filter(0xffffffffu, 0xffffffffu);
        public static Filter Zero => default;

        public readonly bool IsEmpty
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            get => BelongsTo == 0u || CollidesWith == 0u;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool IsEnabled(in Filter a, in Filter b)
        {
            if (a.GroupIndex > 0 && a.GroupIndex == b.GroupIndex) return true;
            if (a.GroupIndex < 0 && a.GroupIndex == b.GroupIndex) return false;
            return (a.BelongsTo & b.CollidesWith) != 0u && (b.BelongsTo & a.CollidesWith) != 0u;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Filter Union(in Filter a, in Filter b) => new Filter(
            a.BelongsTo | b.BelongsTo,
            a.CollidesWith | b.CollidesWith,
            a.GroupIndex == b.GroupIndex ? a.GroupIndex : 0);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly bool Equals(Filter o) => BelongsTo == o.BelongsTo && CollidesWith == o.CollidesWith && GroupIndex == o.GroupIndex;

        public override readonly bool Equals(object? obj) => obj is Filter o && Equals(o);

        public override readonly int GetHashCode() => HashCode.Combine(BelongsTo, CollidesWith, GroupIndex);
    }

    public enum CombinePolicy : byte
    {
        GeometricMean,
        Minimum,
        Maximum,
        ArithmeticMean
    }

    public enum CollisionResponse : byte
    {
        Collide,
        CollideRaiseEvents,
        RaiseTriggerEvents,
        None
    }

    [Serializable]
    public struct Material : IEquatable<Material>
    {
        public float Friction;
        public float Restitution;
        public CombinePolicy FrictionCombine;
        public CombinePolicy RestitutionCombine;
        public CollisionResponse Response;
        public byte CustomTags;

        public static Material Default => new Material
        {
            Friction = 0.5f,
            Restitution = 0f,
            FrictionCombine = CombinePolicy.GeometricMean,
            RestitutionCombine = CombinePolicy.Maximum,
            Response = CollisionResponse.Collide,
            CustomTags = 0
        };

        public static float Combine(float a, float b, CombinePolicy pa, CombinePolicy pb)
        {
            var p = (CombinePolicy)M.Max((int)pa, (int)pb);
            switch (p)
            {
                case CombinePolicy.GeometricMean: return MathF.Sqrt(a * b);
                case CombinePolicy.Minimum: return M.Min(a, b);
                case CombinePolicy.Maximum: return M.Max(a, b);
                default: return (a + b) * 0.5f;
            }
        }

        public readonly bool Equals(Material o) =>
            Friction == o.Friction && Restitution == o.Restitution && FrictionCombine == o.FrictionCombine &&
            RestitutionCombine == o.RestitutionCombine && Response == o.Response && CustomTags == o.CustomTags;

        public override readonly bool Equals(object? obj) => obj is Material o && Equals(o);

        public override readonly int GetHashCode() => HashCode.Combine(Friction, Restitution, (int)FrictionCombine, (int)RestitutionCombine, (int)Response, CustomTags);
    }
}
