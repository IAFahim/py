using System;

namespace Unity.Entities
{
    public struct UnityObjectRef<T> where T : UnityEngine.Object
    {
        int instanceId;

        public readonly bool IsValid() => instanceId != 0;
        public readonly T Value => null;

        public static implicit operator UnityObjectRef<T>(T instance) => new UnityObjectRef<T> { instanceId = instance == null ? 0 : 1 };
    }

    public class InitializationSystemGroup : ComponentSystemGroup
    {
    }
}

namespace Unity.Scenes
{
    public sealed class SubScene : UnityEngine.MonoBehaviour
    {
        public UnityEditor.SceneAsset SceneAsset { get; set; }
        public bool AutoLoadScene { get; set; }
    }
}

namespace UnityEngine
{
    public struct Vector2
    {
        public float x;
        public float y;

        public static Vector2 zero => default;
    }

    public struct Color
    {
        public Color(float r, float g, float b)
        {
        }
    }

    public enum PrimitiveType
    {
        Sphere,
        Capsule,
        Cylinder,
        Cube,
        Plane,
        Quad
    }

    public class GameObject : Object
    {
        public GameObject(string name)
        {
        }

        public Transform transform => null;
        public T AddComponent<T>() where T : Component => null;
        public T GetComponent<T>() where T : Component => null;
        public static GameObject CreatePrimitive(PrimitiveType type) => null;
    }

    public class Collider : Component
    {
    }

    public class Renderer : Component
    {
        public Material sharedMaterial { get; set; }
    }

    public class MeshRenderer : Renderer
    {
    }

    public class Material : Object
    {
        public Material(Material source)
        {
        }

        public Color color { get; set; }
    }

    public class Camera : Behaviour
    {
        public static Camera main => null;
    }

}

namespace UnityEngine.Rendering
{
    public class RenderPipelineAsset : UnityEngine.ScriptableObject
    {
        public UnityEngine.Material defaultMaterial => null;
    }

    public static class GraphicsSettings
    {
        public static RenderPipelineAsset currentRenderPipeline => null;
    }
}

namespace UnityEngine.SceneManagement
{
    public struct Scene
    {
        public string path => null;
    }

    public static class SceneManager
    {
        public static Scene GetActiveScene() => default;
    }
}

namespace UnityEngine.InputSystem
{
    public enum InputActionType
    {
        Value,
        Button,
        PassThrough
    }

    public sealed class InputAction
    {
        public string name => null;
        public InputActionMap actionMap => null;
        public bool enabled => false;
        public void Enable()
        {
        }
        public TValue ReadValue<TValue>() where TValue : struct => default;
        public bool WasPressedThisFrame() => false;
        public bool IsPressed() => false;
    }

    public sealed class InputActionMap
    {
        public string name => null;
    }

    public class InputActionReference : UnityEngine.ScriptableObject
    {
        public InputAction action => null;
    }

    public class InputActionAsset : UnityEngine.ScriptableObject
    {
        public string ToJson() => null;
    }

    public static class InputActionSetupExtensions
    {
        public static InputActionMap AddActionMap(this InputActionAsset asset, string name) => null;
        public static InputAction AddAction(this InputActionMap map, string name, InputActionType type = default, string binding = null, string interactions = null, string processors = null, string groups = null, string expectedControlLayout = null) => null;
        public static CompositeSyntax AddCompositeBinding(this InputAction action, string composite, string interactions = null, string processors = null) => default;
        public static BindingSyntax AddBinding(this InputAction action, string path, string interactions = null, string processors = null, string groups = null) => default;

        public struct CompositeSyntax
        {
            public CompositeSyntax With(string name, string binding, string groups = null, string processors = null) => this;
        }

        public struct BindingSyntax
        {
        }
    }
}

namespace UnityEditor
{
    public class SceneAsset : UnityEngine.Object
    {
    }

    [AttributeUsage(AttributeTargets.Method)]
    public sealed class MenuItem : Attribute
    {
        public MenuItem(string itemName)
        {
        }
    }

    [Flags]
    public enum ImportAssetOptions
    {
        Default = 0,
        ForceUpdate = 1,
        ForceSynchronousImport = 8
    }

    public static class AssetDatabase
    {
        public static T LoadAssetAtPath<T>(string assetPath) where T : UnityEngine.Object => null;
        public static UnityEngine.Object[] LoadAllAssetsAtPath(string assetPath) => Array.Empty<UnityEngine.Object>();
        public static void CreateAsset(UnityEngine.Object asset, string path)
        {
        }
        public static bool IsValidFolder(string path) => false;
        public static string CreateFolder(string parentFolder, string newFolderName) => null;
        public static void ImportAsset(string path, ImportAssetOptions options = ImportAssetOptions.Default)
        {
        }
        public static string[] FindAssets(string filter) => Array.Empty<string>();
        public static string GUIDToAssetPath(string guid) => null;
        public static T GetBuiltinExtraResource<T>(string path) where T : UnityEngine.Object => null;
    }

    public static class EditorUtility
    {
        public static bool DisplayDialog(string title, string message, string ok, string cancel) => false;
    }
}

namespace UnityEditor.SceneManagement
{
    public enum NewSceneSetup
    {
        EmptyScene,
        DefaultGameObjects
    }

    public enum NewSceneMode
    {
        Single,
        Additive
    }

    public static class EditorSceneManager
    {
        public static bool SaveCurrentModifiedScenesIfUserWantsTo() => true;
        public static UnityEngine.SceneManagement.Scene NewScene(NewSceneSetup setup, NewSceneMode mode) => default;
        public static bool SaveScene(UnityEngine.SceneManagement.Scene scene, string dstScenePath) => true;
        public static UnityEngine.SceneManagement.Scene OpenScene(string scenePath) => default;
    }
}
