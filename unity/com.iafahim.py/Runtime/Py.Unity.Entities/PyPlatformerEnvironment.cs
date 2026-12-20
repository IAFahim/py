#if PY_ENTITIES
using System;
using Py.Character;

namespace Py.Unity
{
    internal unsafe struct PyPlatformerEnvironment : IDisposable
    {
        Buf<PyPlatformerZone> zones;
        VolumeSet volumes;
        Buf<JumpPad> pads;
        Buf<V3> fixedPoints;
        internal Buf<RopeAnchor> Attached;

        internal readonly PlatformerEnv View => PlatformerEnv.From(volumes, pads, fixedPoints, Attached);

        internal void Clear()
        {
            zones.Clear();
            fixedPoints.Clear();
            Attached.Clear();
        }

        static bool Before(V3 a, V3 b) => a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.z < b.z;

        static bool Before(in PyPlatformerZone a, in PyPlatformerZone b)
        {
            if (a.Priority != b.Priority) return a.Priority > b.Priority;
            if (a.Kind != b.Kind) return a.Kind < b.Kind;
            if (!a.Region.min.Equals(b.Region.min)) return Before(a.Region.min, b.Region.min);
            if (!a.Region.max.Equals(b.Region.max)) return Before(a.Region.max, b.Region.max);
            if (!a.Vector.Equals(b.Vector)) return Before(a.Vector, b.Vector);
            if (a.Strength != b.Strength) return a.Strength < b.Strength;
            if (a.InnerRadius != b.InnerRadius) return a.InnerRadius < b.InnerRadius;
            return a.Falloff < b.Falloff;
        }

        internal void Add(in PyPlatformerZone zone)
        {
            int i = zones.Add(zone);
            while (i > 0 && Before(zone, zones.Ptr[i - 1]))
            {
                zones.Ptr[i] = zones.Ptr[i - 1];
                i--;
            }
            zones.Ptr[i] = zone;
        }

        internal void Add(V3 point, int body)
        {
            if (body < 0)
            {
                int i = fixedPoints.Add(point);
                while (i > 0 && Before(point, fixedPoints.Ptr[i - 1]))
                {
                    fixedPoints.Ptr[i] = fixedPoints.Ptr[i - 1];
                    i--;
                }
                fixedPoints.Ptr[i] = point;
                return;
            }
            var anchor = new RopeAnchor { Body = body, Point = point };
            int j = Attached.Add(anchor);
            while (j > 0)
            {
                ref var prior = ref Attached.Ptr[j - 1];
                if (body > prior.Body || (body == prior.Body && !Before(point, prior.Point))) break;
                Attached.Ptr[j] = prior;
                j--;
            }
            Attached.Ptr[j] = anchor;
        }

        internal readonly bool HasAnchor(in PlatformerState state)
        {
            int id = state.Anchored ? state.AnchorBody : -1;
            var point = state.Anchored ? state.LocalAnchor : state.Anchor;
            int lo = 0, hi = id < 0 ? fixedPoints.Length : Attached.Length;
            while (lo < hi)
            {
                int mid = lo + ((hi - lo) >> 1);
                int body = id < 0 ? -1 : Attached.Ptr[mid].Body;
                var target = id < 0 ? fixedPoints.Ptr[mid] : Attached.Ptr[mid].Point;
                if (body == id && target.Equals(point)) return true;
                if (body < id || (body == id && Before(target, point))) lo = mid + 1;
                else hi = mid;
            }
            return false;
        }

        internal void Prepare()
        {
            volumes.Water.Clear();
            volumes.Gravity.Clear();
            pads.Clear();
            for (int i = 0; i < zones.Length; i++)
            {
                ref var z = ref zones.Ptr[i];
                switch (z.Kind)
                {
                    case PyPlatformerZoneKind.Water:
                        volumes.Water.Add(new WaterVolume { Region = z.Region, Up = V3.Up, Surface = z.Region.max.y, Filter = z.Filter });
                        break;
                    case PyPlatformerZoneKind.JumpPad:
                        pads.Add(new JumpPad { Region = z.Region, Velocity = z.Vector });
                        break;
                    case PyPlatformerZoneKind.PointGravity:
                    case PyPlatformerZoneKind.DirectionalGravity:
                        volumes.Gravity.Add(new GravityZone
                        {
                            Region = z.Region,
                            Kind = z.Kind == PyPlatformerZoneKind.PointGravity ? GravityKind.Point : GravityKind.Directional,
                            Center = z.Region.Center,
                            Gravity = z.Vector,
                            Radius = z.Region.Extents.x * 0.5f,
                            InnerRadius = z.InnerRadius,
                            Strength = z.Strength,
                            Filter = z.Filter,
                            Falloff = z.Falloff,
                            Additive = z.Additive ? (byte)1 : (byte)0
                        });
                        break;
                }
            }
        }

        public void Dispose()
        {
            zones.Dispose();
            volumes.Dispose();
            pads.Dispose();
            fixedPoints.Dispose();
            Attached.Dispose();
        }
    }
}
#endif
