#if PY_ENTITIES
using UnityEngine;

namespace Py.Unity
{
    [DisallowMultipleComponent]
    [AddComponentMenu("py/py Character")]
    public sealed class PyCharacterAuthoring : MonoBehaviour
    {
        [Tooltip("Size, speeds, jump, slopes, steps and layers. Put this on the object at the character's feet; game code moves it by writing PyCharacterInput.")]
        public PyCharacterAsset? Character;

        void OnDrawGizmosSelected()
        {
            if (Character == null) return;
            var definition = Character.ToDefinition();
            var t = transform;
            Gizmos.matrix = Matrix4x4.TRS(t.position, t.rotation, Vector3.one);
            PyGizmos.Capsule(new Vector3(0f, definition.Height * 0.5f, 0f), definition.Radius, definition.Height * 0.5f - definition.Radius);
        }
    }
}
#endif
