#if PY_ENTITIES
using UnityEngine;

namespace Py.Unity
{
    [CreateAssetMenu(menuName = "py/World Settings", fileName = "py World")]
    public sealed class PyWorldAsset : ScriptableObject
    {
        [Tooltip("Gravity in metres per second squared. Characters have their own gravity on their Character asset.")]
        public Vector3 Gravity = new Vector3(0f, -9.81f, 0f);
        [Tooltip("Bodies the world makes room for at start. It grows past this when more are added, with one copy each time.")]
        [Min(64)] public int Capacity = 1024;
        [Tooltip("Solver passes per substep. More makes stacks stiffer and costs time.")]
        [Range(1, 16)] public int SolverIterations = 4;
        [Tooltip("Substeps per fixed tick. More makes fast and heavy contacts steadier and costs time.")]
        [Range(1, 8)] public int Substeps = 1;

        public PyWorldSettings ToSettings() => new PyWorldSettings
        {
            Gravity = PyAuthoringMath.ToPy(Gravity),
            Capacity = Capacity,
            SolverIterations = SolverIterations,
            Substeps = Substeps
        };
    }
}
#endif
