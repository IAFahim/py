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
        }
    }
}
