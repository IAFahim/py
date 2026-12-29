#if PY_ENTITIES && UNITY_EDITOR && STUDIO_AUTHORING
using Studio.Authoring;

namespace Py.Unity
{
    public sealed class PyJsonExport : IJsonExport
    {
        public string Id => "com.iafahim.py";
        public string DisplayName => "Py physics scene";
        public bool CanExport => PySceneExport.CanExport;
        public void Write(string directory) => PySceneExport.Write(directory);
    }
}
#endif
