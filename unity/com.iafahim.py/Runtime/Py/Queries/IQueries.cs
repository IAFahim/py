namespace Py
{
    public interface IQueries
    {
        bool CastRay<C>(in RayInput input, ref C collector) where C : struct, ICollector<RayHit>;
        bool CastShape<C>(in CastInput input, ref C collector) where C : struct, ICollector<CastHit>;
        bool Distance<C>(in DistanceInput input, ref C collector) where C : struct, ICollector<DistanceHit>;
        void OverlapAabb<C>(in Aabb box, in Filter filter, ref C collector) where C : struct, IBodyCollector;
    }

    public partial struct World : IQueries
    {
    }
}
