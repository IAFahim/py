#if PY_ENTITIES
using UnityEngine;

namespace Py.Unity
{
    [DisallowMultipleComponent]
    [AddComponentMenu("py/py World")]
    public sealed class PyWorldAuthoring : MonoBehaviour
    {
        [Tooltip("Gravity, solver passes and room for bodies. One py World per SubScene set; py bodies, characters and vehicles do nothing until one is loaded.")]
        public PyWorldAsset? Settings;
    }
}
#endif
