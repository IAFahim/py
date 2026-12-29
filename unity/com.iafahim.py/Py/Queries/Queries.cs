using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public interface IHit
    {
        float Fraction { get; }
        int Body { get; }
    }

    public interface ICollector<T> where T : unmanaged, IHit
    {
        bool EarlyOutOnFirstHit { get; }
        float MaxFraction { get; }
        int Count { get; }
        bool Add(in T hit);
    }

    public interface IBodyCollector
    {
        bool Add(int body);
    }

    [Serializable]
    public struct RayInput
    {
        public V3 Start;
        public V3 End;
        public Filter Filter;
        public int IgnoreBody;

        public RayInput(V3 start, V3 end, Filter filter, int ignoreBody = -1)
        {
            Start = start;
            End = end;
            Filter = filter;
            IgnoreBody = ignoreBody;
        }
    }

    [Serializable]
    public struct CastInput
    {
        public int Shape;
        public Pose Start;
        public V3 Translation;
        public Filter Filter;
        public int IgnoreBody;

        public CastInput(int shape, Pose start, V3 translation, Filter filter, int ignoreBody = -1)
        {
            Shape = shape;
            Start = start;
            Translation = translation;
            Filter = filter;
            IgnoreBody = ignoreBody;
        }
    }

    [Serializable]
    public struct DistanceInput
    {
        public int Shape;
        public Pose Pose;
        public float MaxDistance;
        public Filter Filter;
        public int IgnoreBody;

        public DistanceInput(int shape, Pose pose, float maxDistance, Filter filter, int ignoreBody = -1)
        {
            Shape = shape;
            Pose = pose;
            MaxDistance = maxDistance;
            Filter = filter;
            IgnoreBody = ignoreBody;
        }
    }

    [Serializable]
    public struct PointInput
    {
        public V3 Position;
        public float MaxDistance;
        public Filter Filter;
        public int IgnoreBody;

        public PointInput(V3 position, float maxDistance, Filter filter, int ignoreBody = -1)
        {
            Position = position;
            MaxDistance = maxDistance;
            Filter = filter;
            IgnoreBody = ignoreBody;
        }
    }

    [Serializable]
    public struct RayHit : IHit
    {
        public float Fraction;
        public V3 Position;
        public V3 Normal;
        public int Body;
        public int SubKey;
        public ushort Material;

        float IHit.Fraction => Fraction;
        int IHit.Body => Body;
    }

    [Serializable]
    public struct CastHit : IHit
    {
        public float Fraction;
        public V3 Position;
        public V3 Normal;
        public int Body;
        public int SubKey;
        public ushort Material;

        float IHit.Fraction => Fraction;
        int IHit.Body => Body;
    }

    [Serializable]
    public struct DistanceHit : IHit
    {
        public float Distance;
        public V3 Position;
        public V3 Normal;
        public int Body;
        public int SubKey;
        public ushort Material;

        public readonly float Fraction => Distance;
        float IHit.Fraction => Distance;
        int IHit.Body => Body;
    }

    public struct ClosestCollector<T> : ICollector<T> where T : unmanaged, IHit
    {
        public T Hit;
        float max;
        int count;

        public ClosestCollector(float maxFraction)
        {
            Hit = default;
            max = maxFraction;
            count = 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal void Limit(float maxFraction)
        {
            max = maxFraction;
            count = 0;
        }

        public readonly bool EarlyOutOnFirstHit => false;
        public readonly float MaxFraction => max;
        public readonly int Count => count;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Add(in T hit)
        {
            float f = hit.Fraction;
            if (f > max) return false;
            if (count > 0 && f == max && hit.Body >= Hit.Body) return false;
            max = f;
            Hit = hit;
            count = 1;
            return true;
        }
    }

    public struct AnyCollector<T> : ICollector<T> where T : unmanaged, IHit
    {
        public T Hit;
        readonly float max;
        int count;

        public AnyCollector(float maxFraction)
        {
            Hit = default;
            max = maxFraction;
            count = 0;
        }

        public readonly bool EarlyOutOnFirstHit => true;
        public readonly float MaxFraction => max;
        public readonly int Count => count;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Add(in T hit)
        {
            if (hit.Fraction > max) return false;
            Hit = hit;
            count = 1;
            return true;
        }
    }

    public struct AllCollector<T> : ICollector<T> where T : unmanaged, IHit
    {
        public Buf<T> Hits;
        readonly float max;

        public AllCollector(float maxFraction, Buf<T> storage)
        {
            Hits = storage;
            Hits.Clear();
            max = maxFraction;
        }

        public readonly bool EarlyOutOnFirstHit => false;
        public readonly float MaxFraction => max;
        public readonly int Count => Hits.Length;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Add(in T hit)
        {
            if (hit.Fraction > max) return false;
            Hits.Add(hit);
            return true;
        }
    }

    public struct BodyListCollector : IBodyCollector
    {
        public Buf<int> Bodies;

        public BodyListCollector(Buf<int> storage)
        {
            Bodies = storage;
            Bodies.Clear();
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Add(int body)
        {
            Bodies.Add(body);
            return true;
        }
    }
}
