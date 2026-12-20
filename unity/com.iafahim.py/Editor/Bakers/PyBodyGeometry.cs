#if PY_ENTITIES
using System;
using System.Collections.Generic;
using UnityEngine;

namespace Py.Unity
{
    public struct PyBodyGeometry
    {
        public V3 Center;
        public V3 BoxSize;
        public float Radius;
        public float Height;

        public static bool Supported(PyShapeKind kind) =>
            kind == PyShapeKind.Box || kind == PyShapeKind.Sphere || kind == PyShapeKind.Capsule || kind == PyShapeKind.Cylinder;

        static bool Finite(V3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);

        public static bool Editable(Vector3 scale)
        {
            var s = PyAuthoringMath.Abs(scale);
            return Finite(s) && s.x > 1e-6f && s.y > 1e-6f && s.z > 1e-6f;
        }

        public static PyBodyGeometry Scaled(PyBodyAsset asset, Vector3 scale)
        {
            var b = asset.ToDefinition(default, Quaternion.identity, scale);
            return new PyBodyGeometry
            {
                Center = b.Center,
                BoxSize = b.Size * 2f,
                Radius = b.Size.x,
                Height = 2f * (b.Shape == PyShapeKind.Capsule ? b.Size.y + b.Size.x : b.Size.y)
            };
        }

        public static bool TryFit(PyShapeKind kind, IReadOnlyList<V3> points, out PyBodyGeometry fitted)
        {
            fitted = default;
            if (!Supported(kind) || points.Count == 0) return false;
            V3 min = points[0], max = min;
            for (int i = 0; i < points.Count; i++)
            {
                var point = points[i];
                if (!Finite(point)) return false;
                min = M.Min(min, point);
                max = M.Max(max, point);
            }
            var size = max - min;
            if (!Finite(size) || size.Equals(default)) return false;
            var center = min + size * 0.5f;
            if (kind == PyShapeKind.Box)
            {
                fitted = new PyBodyGeometry { Center = center, BoxSize = size };
                return true;
            }

            float radiusSq = 0f;
            for (int i = 0; i < points.Count; i++)
            {
                var d = points[i] - center;
                float distanceSq = kind == PyShapeKind.Sphere ? M.LengthSq(d) : d.x * d.x + d.z * d.z;
                radiusSq = MathF.Max(radiusSq, distanceSq);
            }
            if (!float.IsFinite(radiusSq)) return false;
            float radius = MathF.Sqrt(radiusSq);
            float height = size.y;
            if (kind == PyShapeKind.Capsule)
            {
                float segment = 0f;
                for (int i = 0; i < points.Count; i++)
                {
                    var d = points[i] - center;
                    float cap = MathF.Sqrt(MathF.Max(0f, radiusSq - (d.x * d.x + d.z * d.z)));
                    segment = MathF.Max(segment, MathF.Abs(d.y) - cap);
                }
                height = 2f * (radius + segment);
            }
            fitted = new PyBodyGeometry { Center = center, Radius = radius, Height = height };
            return float.IsFinite(height);
        }

        public readonly bool TryUnscale(PyShapeKind kind, Vector3 scale, out PyBodyGeometry local)
        {
            local = default;
            if (!Supported(kind) || !Editable(scale)) return false;
            var s = PyAuthoringMath.Abs(scale);
            var inv = new V3(1f / s.x, 1f / s.y, 1f / s.z);
            local.Center = Center * inv;
            if (!Finite(local.Center)) return false;
            const float minimum = 0.001f;
            if (kind == PyShapeKind.Box)
            {
                if (!Finite(BoxSize)) return false;
                local.BoxSize = M.Max(BoxSize * inv, new V3(minimum));
                return Finite(local.BoxSize);
            }
            if (!float.IsFinite(Radius)) return false;
            float radial = MathF.Max(s.x, s.z);
            if (kind == PyShapeKind.Sphere) radial = MathF.Max(radial, s.y);
            local.Radius = MathF.Max(minimum, Radius / radial);
            if (!float.IsFinite(local.Radius)) return false;
            if (kind == PyShapeKind.Sphere) return true;
            if (!float.IsFinite(Height)) return false;
            float height = kind == PyShapeKind.Capsule ? MathF.Max(Height, 2f * local.Radius * radial) : Height;
            local.Height = MathF.Max(minimum, height / s.y);
            return float.IsFinite(local.Height);
        }

        public readonly void Apply(PyBodyAsset asset)
        {
            if (!Supported(asset.Shape)) return;
            asset.Center = PyAuthoringMath.ToVector(Center);
            if (asset.Shape == PyShapeKind.Box) asset.BoxSize = PyAuthoringMath.ToVector(BoxSize);
            else
            {
                asset.Radius = Radius;
                if (asset.Shape != PyShapeKind.Sphere) asset.Height = Height;
            }
        }
    }
}
#endif
