#if PY_ENTITIES
using UnityEngine;

namespace Py.Unity
{
    [DisallowMultipleComponent]
    [AddComponentMenu("py/py Body")]
    public sealed class PyBodyAuthoring : MonoBehaviour
    {
        [Tooltip("Mode, mass, shape, surface and layers, shared by every object that uses the same asset. The shape follows this object's position, rotation and scale.")]
        public PyBodyAsset? Body;

        void OnDrawGizmosSelected()
        {
            if (Body == null) return;
            var t = transform;
            PyGizmos.Body(Body.ToDefinition(t.position, t.rotation, t.lossyScale), t.position, t.rotation);
        }
    }
}
#endif
