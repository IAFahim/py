using UnityEngine;

namespace Py.Unity.Bench
{
    [UnityEngine.Scripting.Preserve]
    public sealed class BenchRunner : MonoBehaviour
    {
        void Start()
        {
            Application.Quit(BenchMain.RunFromCommandLine());
        }
    }
}
