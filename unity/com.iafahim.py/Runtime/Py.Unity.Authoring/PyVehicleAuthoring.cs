#if PY_ENTITIES
using UnityEngine;

namespace Py.Unity
{
    [DisallowMultipleComponent]
    [AddComponentMenu("py/py Vehicle")]
    public sealed class PyVehicleAuthoring : MonoBehaviour
    {
        [Tooltip("Chassis, wheels, engine, gearbox, steering and brakes. Game code drives it by writing PyVehicleInput.")]
        public PyVehicleAsset? Vehicle;

        void OnDrawGizmosSelected()
        {
            if (Vehicle == null) return;
            var t = transform;
            Gizmos.matrix = Matrix4x4.TRS(t.position, t.rotation, Vector3.one);
            Gizmos.DrawWireCube(Vector3.zero, Vehicle.Size);
            if (Vehicle.Wheels == null) return;
            foreach (var wheel in Vehicle.Wheels)
            {
                var rest = wheel.Position - new Vector3(0f, Vehicle.SuspensionLength, 0f);
                Gizmos.DrawLine(wheel.Position, rest);
                Gizmos.DrawWireSphere(rest, Vehicle.WheelRadius);
            }
        }
    }
}
#endif
