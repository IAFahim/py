using UnityEditor;
using UnityEngine;

namespace Py.Unity
{
    static class PyLayoutCheck
    {
        [InitializeOnLoadMethod]
        static void Check()
        {
            int bad = PyUnityLayout.Check();
            if (bad != 0) Debug.LogError("py: layout of V3, Q or Pose no longer matches Unity.Mathematics (mask " + bad + "); PyUnity conversions are unsafe.");
#if PY_UNITY_PHYSICS
            int physics = PyPhysicsLayout.Check();
            if (physics != 0) Debug.LogError("py: layout of Filter, Aabb or PointInput no longer matches Unity Physics (mask " + physics + "); PyPhysics conversions are unsafe.");
#endif
        }
    }
}
