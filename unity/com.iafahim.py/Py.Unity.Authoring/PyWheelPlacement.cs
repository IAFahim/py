#if PY_ENTITIES
using System;
using UnityEngine;

namespace Py.Unity
{
    [Serializable]
    public struct PyWheelPlacement
    {
        [Tooltip("Where the top of the suspension sits, in metres from the chassis pivot. +Z is forward, +X is right.")]
        public Vector3 Position;
        [Tooltip("Steering lock in degrees. 0 for wheels that do not steer.")]
        public float MaxSteerDegrees;
        [Tooltip("Ackermann: how much more the inner wheel turns than the outer one, 0 to 1.")]
        public float Ackermann;
        [Tooltip("Share of the engine torque this wheel gets. 0 for wheels that are not driven.")]
        public float MotorShare;
        [Tooltip("Share of the brake torque this wheel gets.")]
        public float BrakeShare;
        [Tooltip("Share of the handbrake torque this wheel gets. 0 for front wheels.")]
        public float HandbrakeShare;
        [Tooltip("The wheel on the other end of the same axle, as an index into Wheels, for the anti-roll bar. -1 for none.")]
        public int AxlePair;
    }
}
#endif
