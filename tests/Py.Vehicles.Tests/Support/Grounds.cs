using Py.Vehicles;

namespace Py.Vehicles.Testing
{
    public struct NoGround : IWheelGround
    {
        public bool CastWheel(in WheelCast cast, out WheelGroundHit hit)
        {
            hit = default;
            return false;
        }
    }

    public struct FacingAwayGround : IWheelGround
    {
        public bool CastWheel(in WheelCast cast, out WheelGroundHit hit)
        {
            hit = default;
            hit.Normal = cast.Direction;
            hit.Point = cast.Origin + cast.Direction * (cast.Length * 0.5f + cast.Radius);
            hit.Distance = cast.Length * 0.5f;
            hit.Body = -1;
            return true;
        }
    }

    public struct LeftSideGround : IWheelGround
    {
        public PlaneGround Plane;
        public float SplitX;

        public bool CastWheel(in WheelCast cast, out WheelGroundHit hit)
        {
            if (cast.Origin.x > SplitX)
            {
                hit = default;
                return false;
            }

            return Plane.CastWheel(in cast, out hit);
        }
    }
}
