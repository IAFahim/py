#if PY_ENTITIES
using Unity.Entities;
using UnityEngine;

namespace Py.Unity
{
    public sealed class PyPlatformerZoneBaker : Baker<PyPlatformerZoneAuthoring>
    {
        public override void Bake(PyPlatformerZoneAuthoring authoring)
        {
            var t = GetComponent<Transform>();
            AddComponent(GetEntity(TransformUsageFlags.None), authoring.ToZone(t.position, t.lossyScale));
        }
    }

    public sealed class PyRopeAnchorBaker : Baker<PyRopeAnchorAuthoring>
    {
        public override void Bake(PyRopeAnchorAuthoring authoring)
        {
            var point = PyAuthoringMath.ToPy(GetComponent<Transform>().position);
            var target = DependsOn(authoring.Body);
            var body = Entity.Null;
            if (target != null)
            {
                if (DependsOn(target.Body) == null)
                {
                    Debug.LogError("py Rope Anchor on '" + authoring.name + "' needs a configured py Body. Assign that body's asset or clear the anchor's Body for a fixed point.", authoring);
                    return;
                }
                var t = GetComponent<Transform>(target);
                point = PyAuthoringMath.ToPose(t.position, t.rotation).InverseApply(point);
                body = GetEntity(target, TransformUsageFlags.None);
            }
            AddComponent(GetEntity(TransformUsageFlags.None), new PyRopeAnchor { Body = body, Point = point, RequiresBody = target != null });
        }
    }
}
#endif
