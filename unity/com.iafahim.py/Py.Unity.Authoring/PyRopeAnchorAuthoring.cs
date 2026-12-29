#if PY_ENTITIES
using UnityEngine;

namespace Py.Unity
{
    [DisallowMultipleComponent]
    [AddComponentMenu("py/py Rope Anchor")]
    public sealed class PyRopeAnchorAuthoring : MonoBehaviour
    {
        [Tooltip("Optional moving py Body. The attachment starts at this object's position and follows that body's rotation and movement. Leave empty for a fixed point.")]
        public PyBodyAuthoring? Body;

        void OnDrawGizmosSelected()
        {
            var point = transform.position;
            Gizmos.DrawWireSphere(point, 0.15f);
            Gizmos.DrawLine(point, point - new Vector3(0f, 1f, 0f));
            if (Body != null) Gizmos.DrawLine(point, Body.transform.position);
        }
    }
}
#endif
