#if PY_ENTITIES
using System;
using UnityEngine;

namespace Py.Unity
{
    public static class PyAuthoringMath
    {
        public static V3 ToPy(Vector3 v) => new V3(v.x, v.y, v.z);

        public static Q ToPy(Quaternion q) => new Q(q.x, q.y, q.z, q.w);

        public static Vector3 ToVector(V3 v) => new Vector3(v.x, v.y, v.z);

        public static Pose ToPose(Vector3 position, Quaternion rotation) => new Pose(ToPy(rotation), ToPy(position));

        public static V3 Abs(Vector3 v) => new V3(MathF.Abs(v.x), MathF.Abs(v.y), MathF.Abs(v.z));

        public static Filter ToFilter(LayerMask belongsTo, LayerMask collidesWith) => new Filter((uint)belongsTo.value, (uint)collidesWith.value);

        public const float DegreesToRadians = MathF.PI / 180f;
    }
}
#endif
