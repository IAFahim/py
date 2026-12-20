#if PY_ENTITIES
using UnityEngine;

namespace Py.Unity
{
    public static class PyGizmos
    {
        public static void Capsule(Vector3 center, float radius, float halfSegment)
        {
            var up = new Vector3(0f, halfSegment, 0f);
            Gizmos.DrawWireSphere(center + up, radius);
            Gizmos.DrawWireSphere(center - up, radius);
            Gizmos.DrawLine(center + up + new Vector3(radius, 0f, 0f), center - up + new Vector3(radius, 0f, 0f));
            Gizmos.DrawLine(center + up - new Vector3(radius, 0f, 0f), center - up - new Vector3(radius, 0f, 0f));
            Gizmos.DrawLine(center + up + new Vector3(0f, 0f, radius), center - up + new Vector3(0f, 0f, radius));
            Gizmos.DrawLine(center + up - new Vector3(0f, 0f, radius), center - up - new Vector3(0f, 0f, radius));
        }

        static void Cylinder(Vector3 center, float radius, float halfHeight)
        {
            const int sides = 20;
            var up = new Vector3(0f, halfHeight, 0f);
            var first = center + new Vector3(radius, 0f, 0f);
            var previous = first;
            for (int i = 1; i <= sides; i++)
            {
                M.SinCos(2f * M.Pi * i / sides, out float sin, out float cos);
                var next = i == sides ? first : center + new Vector3(radius * cos, 0f, radius * sin);
                Gizmos.DrawLine(previous + up, next + up);
                Gizmos.DrawLine(previous - up, next - up);
                if (i % (sides / 4) == 0) Gizmos.DrawLine(next + up, next - up);
                previous = next;
            }
        }

        public static void Body(in PyBodyDefinition body, Vector3 position, Quaternion rotation)
        {
            var previous = Gizmos.matrix;
            Gizmos.matrix = Matrix4x4.TRS(position, rotation, Vector3.one);
            var center = PyAuthoringMath.ToVector(body.Center);
            switch (body.Shape)
            {
                case PyShapeKind.Sphere:
                    Gizmos.DrawWireSphere(center, body.Size.x);
                    break;
                case PyShapeKind.Cylinder:
                    Cylinder(center, body.Size.x, body.Size.y);
                    break;
                case PyShapeKind.Capsule:
                    Capsule(center, body.Size.x, body.Size.y);
                    break;
                default:
                    Gizmos.DrawWireCube(center, PyAuthoringMath.ToVector(body.Size) * 2f);
                    break;
            }
            Gizmos.matrix = previous;
        }
    }
}
#endif
