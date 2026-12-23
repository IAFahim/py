using System;
using System.IO;
using System.Linq;
using Py.Unity;
using Unity.Scenes;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;
using Object = UnityEngine.Object;

namespace PyPlayground
{
    public static class PlaygroundBuilder
    {
        const string ObjectsFile = "Playground Objects.unity";
        const string SceneFile = "Playground.unity";
        const string Settings = "Settings";

        [MenuItem("py Playground/Build Scene")]
        public static void BuildAndOpen()
        {
            if (SceneManager.GetActiveScene().path == Folder() + "/" + SceneFile)
                return;
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
                return;
            var scene = Build();
            if (SceneManager.GetActiveScene().path != scene)
                EditorSceneManager.OpenScene(scene);
        }

        [MenuItem("py Playground/Rebuild Scene…")]
        static void RebuildScene()
        {
            var folder = Folder();
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())
                return;
            var scenes = new[] { ObjectsFile, SceneFile }.Select(file => folder + "/" + file).Where(File.Exists).ToArray();
            if (scenes.Length != 0 && !EditorUtility.DisplayDialog("Rebuild py Playground", "Replace these saved scenes? The assets in " + folder + "/" + Settings + " are kept.\n\n" + string.Join("\n", scenes), "Rebuild", "Cancel"))
                return;
            BuildScenes(folder, rebuild: true);
        }

        public static string Build()
        {
            var folder = Folder();
            var scene = folder + "/" + SceneFile;
            return File.Exists(scene) ? scene : BuildScenes(folder, rebuild: false);
        }

        static string BuildScenes(string folder, bool rebuild)
        {
            var objects = folder + "/" + ObjectsFile;
            if (rebuild || !File.Exists(objects))
                BuildObjects(folder, objects);
            var main = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
            var camera = Camera.main;
            camera.transform.position = new Vector3(0f, 24f, -40f);
            camera.transform.LookAt(new Vector3(0f, 0f, 0f));
            var host = new GameObject("Playground Objects");
            var subScene = host.AddComponent<SubScene>();
            subScene.SceneAsset = AssetDatabase.LoadAssetAtPath<SceneAsset>(objects);
            subScene.AutoLoadScene = true;
            var scene = folder + "/" + SceneFile;
            if (!EditorSceneManager.SaveScene(main, scene))
                throw new InvalidOperationException("Could not save " + scene + ".");
            if (GraphicsSettings.currentRenderPipeline == null)
                Debug.LogWarning("This project uses the Built-in render pipeline, so the SubScene objects stay invisible. Use a project made from the Universal 3D template.");
            Debug.Log("py Playground: built " + scene + ". Press Play: the wrecking ball swings into the crates, WASD and Space move the character (walk forward into the green gate to push it open), the arrow keys and Right Shift drive the car.");
            return scene;
        }

        static void BuildObjects(string folder, string path)
        {
            var objects = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            var settings = folder + "/" + Settings;
            if (!AssetDatabase.IsValidFolder(settings))
                AssetDatabase.CreateFolder(folder, Settings);
            var world = LoadOrCreate<PyWorldAsset>(settings + "/World.asset", asset => { });
            var ground = LoadOrCreate<PyBodyAsset>(settings + "/Ground.asset", asset => asset.Mode = PyBodyMode.Static);
            var crate = LoadOrCreate<PyBodyAsset>(settings + "/Crate.asset", asset => asset.Mass = 20f);
            var ball = LoadOrCreate<PyBodyAsset>(settings + "/Ball.asset", asset =>
            {
                asset.Shape = PyShapeKind.Sphere;
                asset.Mass = 5f;
                asset.Restitution = 0.5f;
            });
            var gate = LoadOrCreate<PyBodyAsset>(settings + "/Gate.asset", asset => asset.Mass = 15f);
            var wreckingBall = LoadOrCreate<PyBodyAsset>(settings + "/Wrecking Ball.asset", asset =>
            {
                asset.Shape = PyShapeKind.Sphere;
                asset.Mass = 200f;
            });
            var player = LoadOrCreate<PyCharacterAsset>(settings + "/Player.asset", asset => { });
            var car = LoadOrCreate<PyVehicleAsset>(settings + "/Car.asset", asset => { });
            var controls = LoadOrCreateControls(settings + "/Controls.inputactions");
            var groundLook = LoadOrCreateMaterial(settings + "/Ground.mat", new Color(0.32f, 0.34f, 0.36f));
            var crateLook = LoadOrCreateMaterial(settings + "/Crate.mat", new Color(0.75f, 0.55f, 0.3f));
            var ballLook = LoadOrCreateMaterial(settings + "/Ball.mat", new Color(0.85f, 0.3f, 0.25f));
            var playerLook = LoadOrCreateMaterial(settings + "/Player.mat", new Color(0.2f, 0.45f, 0.9f));
            var carLook = LoadOrCreateMaterial(settings + "/Car.mat", new Color(0.95f, 0.8f, 0.2f));
            var jointLook = LoadOrCreateMaterial(settings + "/Joint.mat", new Color(0.3f, 0.75f, 0.45f));

            new GameObject("py World").AddComponent<PyWorldAuthoring>().Settings = world;
            Body("Ground", PrimitiveType.Cube, ground, groundLook, new Vector3(0f, -0.5f, 0f), Quaternion.identity, new Vector3(120f, 1f, 120f));
            Body("Ramp", PrimitiveType.Cube, ground, groundLook, new Vector3(-12f, 1f, 8f), Quaternion.Euler(-15f, 0f, 0f), new Vector3(6f, 0.5f, 12f));
            for (int row = 0; row < 4; row++)
                for (int i = 0; i < 4 - row; i++)
                    Body("Crate", PrimitiveType.Cube, crate, crateLook, new Vector3(6f + i * 1.05f + row * 0.525f, 0.5f + row * 1.0f, 4f), Quaternion.identity, Vector3.one);
            for (int i = 0; i < 4; i++)
                Body("Ball", PrimitiveType.Sphere, ball, ballLook, new Vector3(-4f + i * 1.5f, 4f + i * 1.5f, 6f), Quaternion.identity, Vector3.one);

            var post = Body("Gate Post", PrimitiveType.Cube, ground, groundLook, new Vector3(-1f, 1f, -3f), Quaternion.identity, new Vector3(0.2f, 2f, 0.2f));
            var panel = Body("Gate", PrimitiveType.Cube, gate, jointLook, new Vector3(0.2f, 1.05f, -3f), Quaternion.identity, new Vector3(2f, 1.7f, 0.1f));
            var hinge = Joint("Gate Hinge", PyJointKind.Hinge, post, panel, new Vector3(0.5f, 0f, 0f), new Vector3(-0.55f, 0f, 0f));
            hinge.Limit = true;
            hinge.LowerAngle = -100f;
            hinge.UpperAngle = 100f;
            hinge.Drive = PyJointDrive.Target;
            hinge.Target = 0f;
            hinge.Stiffness = 60f;
            hinge.Damping = 10f;
            hinge.MaxEffort = 300f;

            var beam = Body("Wrecking Ball Anchor", PrimitiveType.Cube, ground, groundLook, new Vector3(12f, 6.5f, 4f), Quaternion.identity, new Vector3(0.4f, 0.4f, 0.4f));
            var wrecker = Body("Wrecking Ball", PrimitiveType.Sphere, wreckingBall, jointLook, new Vector3(17.5f, 6.5f, 4f), Quaternion.identity, Vector3.one);
            var rope = Joint("Wrecking Ball Rope", PyJointKind.Rope, beam, wrecker, Vector3.zero, Vector3.zero);
            rope.Maximum = 5.5f;

            var character = new GameObject("Player");
            character.transform.position = new Vector3(0f, 0f, -6f);
            character.AddComponent<PyCharacterAuthoring>().Character = player;
            var characterControls = character.AddComponent<PlaygroundCharacterControlsAuthoring>();
            characterControls.Move = Reference(controls, "Character", "Move");
            characterControls.Jump = Reference(controls, "Character", "Jump");
            Look("Capsule", PrimitiveType.Capsule, character.transform, playerLook, new Vector3(0f, 1f, 0f), Quaternion.identity, Vector3.one);

            var vehicle = new GameObject("Car");
            vehicle.transform.position = new Vector3(0f, 1f, -18f);
            vehicle.AddComponent<PyVehicleAuthoring>().Vehicle = car;
            var carControls = vehicle.AddComponent<PlaygroundCarControlsAuthoring>();
            carControls.Drive = Reference(controls, "Car", "Drive");
            carControls.Handbrake = Reference(controls, "Car", "Handbrake");
            Look("Chassis", PrimitiveType.Cube, vehicle.transform, carLook, Vector3.zero, Quaternion.identity, car.Size);
            foreach (var wheel in car.Wheels)
                Look("Wheel", PrimitiveType.Cylinder, vehicle.transform, groundLook, wheel.Position - new Vector3(0f, car.SuspensionLength, 0f), Quaternion.Euler(0f, 0f, 90f), new Vector3(car.WheelRadius * 2f, car.WheelWidth * 0.5f, car.WheelRadius * 2f));

            if (!EditorSceneManager.SaveScene(objects, path))
                throw new InvalidOperationException("Could not save " + path + ".");
        }

        static GameObject Look(string name, PrimitiveType shape, Transform parent, Material material, Vector3 position, Quaternion rotation, Vector3 scale)
        {
            var look = GameObject.CreatePrimitive(shape);
            look.name = name;
            Object.DestroyImmediate(look.GetComponent<Collider>());
            if (parent != null) look.transform.SetParent(parent, false);
            look.transform.localPosition = position;
            look.transform.localRotation = rotation;
            look.transform.localScale = scale;
            look.GetComponent<MeshRenderer>().sharedMaterial = material;
            return look;
        }

        static PyBodyAuthoring Body(string name, PrimitiveType shape, PyBodyAsset body, Material material, Vector3 position, Quaternion rotation, Vector3 scale)
        {
            var authoring = Look(name, shape, null, material, position, rotation, scale).AddComponent<PyBodyAuthoring>();
            authoring.Body = body;
            return authoring;
        }

        static PyJointAuthoring Joint(string name, PyJointKind kind, PyBodyAuthoring a, PyBodyAuthoring b, Vector3 anchorA, Vector3 anchorB)
        {
            var joint = new GameObject(name).AddComponent<PyJointAuthoring>();
            joint.Kind = kind;
            joint.BodyA = a;
            joint.BodyB = b;
            joint.AnchorA = anchorA;
            joint.AnchorB = anchorB;
            return joint;
        }

        static T LoadOrCreate<T>(string path, Action<T> setUp) where T : ScriptableObject
        {
            var existing = AssetDatabase.LoadAssetAtPath<T>(path);
            if (existing != null)
                return existing;
            CheckAvailable(path);
            var asset = ScriptableObject.CreateInstance<T>();
            setUp(asset);
            AssetDatabase.CreateAsset(asset, path);
            return AssetDatabase.LoadAssetAtPath<T>(path);
        }

        static Material LoadOrCreateMaterial(string path, Color colour)
        {
            var existing = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (existing != null)
                return existing;
            CheckAvailable(path);
            var source = GraphicsSettings.currentRenderPipeline?.defaultMaterial ?? AssetDatabase.GetBuiltinExtraResource<Material>("Default-Material.mat");
            AssetDatabase.CreateAsset(new Material(source) { color = colour }, path);
            return AssetDatabase.LoadAssetAtPath<Material>(path);
        }

        static string LoadOrCreateControls(string path)
        {
            if (AssetDatabase.LoadAssetAtPath<InputActionAsset>(path) != null)
                return path;
            CheckAvailable(path);
            var controls = ScriptableObject.CreateInstance<InputActionAsset>();
            controls.name = "Controls";
            var character = controls.AddActionMap("Character");
            var move = character.AddAction("Move", InputActionType.Value, expectedControlLayout: "Vector2");
            move.AddCompositeBinding("2DVector").With("Up", "<Keyboard>/w").With("Down", "<Keyboard>/s").With("Left", "<Keyboard>/a").With("Right", "<Keyboard>/d");
            move.AddBinding("<Gamepad>/leftStick");
            var jump = character.AddAction("Jump", InputActionType.Button);
            jump.AddBinding("<Keyboard>/space");
            jump.AddBinding("<Gamepad>/buttonSouth");
            var car = controls.AddActionMap("Car");
            var drive = car.AddAction("Drive", InputActionType.Value, expectedControlLayout: "Vector2");
            drive.AddCompositeBinding("2DVector").With("Up", "<Keyboard>/upArrow").With("Down", "<Keyboard>/downArrow").With("Left", "<Keyboard>/leftArrow").With("Right", "<Keyboard>/rightArrow");
            drive.AddBinding("<Gamepad>/rightStick");
            var handbrake = car.AddAction("Handbrake", InputActionType.Button);
            handbrake.AddBinding("<Keyboard>/rightShift");
            handbrake.AddBinding("<Gamepad>/rightShoulder");
            File.WriteAllText(path, controls.ToJson());
            Object.DestroyImmediate(controls);
            AssetDatabase.ImportAsset(path, ImportAssetOptions.ForceSynchronousImport);
            return path;
        }

        static InputActionReference Reference(string controls, string map, string action)
        {
            foreach (var asset in AssetDatabase.LoadAllAssetsAtPath(controls))
                if (asset is InputActionReference reference && reference.action != null && reference.action.name == action && reference.action.actionMap != null && reference.action.actionMap.name == map)
                    return reference;
            throw new InvalidOperationException(controls + " has no " + map + "/" + action + " action. Add it back, or delete the file and run py Playground > Rebuild Scene… to make it again.");
        }

        static void CheckAvailable(string path)
        {
            if (File.Exists(path) || Directory.Exists(path))
                throw new InvalidOperationException("Cannot create the py Playground asset because " + path + " already exists and is not the expected type.");
        }

        static string Folder()
        {
            foreach (var guid in AssetDatabase.FindAssets("PlaygroundBuilder t:MonoScript"))
            {
                var path = AssetDatabase.GUIDToAssetPath(guid);
                if (Path.GetFileNameWithoutExtension(path) == nameof(PlaygroundBuilder))
                    return Path.GetDirectoryName(Path.GetDirectoryName(path)).Replace(Path.DirectorySeparatorChar, '/');
            }
            throw new InvalidOperationException("PlaygroundBuilder.cs was not found under Assets. Import the Playground sample from the Package Manager first.");
        }
    }
}
