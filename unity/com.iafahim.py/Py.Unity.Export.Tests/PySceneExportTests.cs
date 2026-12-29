using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.Serialization.Json;
using NUnit.Framework;
using UnityEditor.PackageManager;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using AssetDatabase = UnityEditor.AssetDatabase;
using Object = UnityEngine.Object;

namespace Py.Unity
{
    public sealed class PySceneExportTests
    {
        readonly List<ScriptableObject> assets = new List<ScriptableObject>();
        Scene previous;
        Scene scene;
        NewSceneSetup? startup;
        string directory = "";
        string assetFolder = "";
        string FilePath => Path.Combine(directory, "physics.json");

        [SetUp]
        public void SetUp()
        {
            scene = default;
            directory = "";
            previous = SceneManager.GetActiveScene();
            startup = null;
            if (string.IsNullOrEmpty(previous.path))
            {
                if (!Application.isBatchMode || SceneManager.sceneCount != 1 || previous.isDirty)
                    throw new InvalidOperationException("Save the untitled scene before running the py export tests.");
                startup = previous.rootCount == 0 ? NewSceneSetup.EmptyScene : NewSceneSetup.DefaultGameObjects;
            }
            var mode = startup.HasValue ? NewSceneMode.Single : NewSceneMode.Additive;
            scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, mode);
            Activate(scene);
            directory = Directory.CreateDirectory(Path.Combine(Path.GetTempPath(), Guid.NewGuid().ToString("N"))).FullName;
            var world = Add<PyWorldAuthoring>("World");
            var settings = Asset<PyWorldAsset>();
            settings.Gravity = new Vector3(0, -12, 0);
            settings.Capacity = 128;
            settings.SolverIterations = 6;
            settings.Substeps = 2;
            world.Settings = settings;
        }

        static void Activate(Scene target)
        {
            if (SceneManager.GetActiveScene() != target)
                SceneManager.SetActiveScene(target);
            Assert.AreEqual(target, SceneManager.GetActiveScene(), "Could not activate the requested scene.");
        }

        T Asset<T>() where T : ScriptableObject
        {
            var asset = ScriptableObject.CreateInstance<T>();
            assets.Add(asset);
            return asset;
        }

        static T Add<T>(string name) where T : MonoBehaviour => new GameObject(name).AddComponent<T>();

        [TearDown]
        public void TearDown()
        {
            try
            {
                if (scene.IsValid() && scene.isLoaded)
                {
                    if (startup.HasValue && SceneManager.sceneCount == 1)
                        EditorSceneManager.NewScene(startup.Value, NewSceneMode.Single);
                    else
                    {
                        if (previous.IsValid() && previous.isLoaded) Activate(previous);
                        EditorSceneManager.CloseScene(scene, true);
                    }
                }
            }
            finally
            {
                foreach (var asset in assets)
                    if (asset != null && !UnityEditor.EditorUtility.IsPersistent(asset)) Object.DestroyImmediate(asset);
                assets.Clear();
                if (Directory.Exists(directory))
                {
                    File.Delete(FilePath);
                    Directory.Delete(directory);
                }
                if (assetFolder.Length > 0)
                {
                    var folder = assetFolder;
                    assetFolder = "";
                    Assert.IsTrue(AssetDatabase.DeleteAsset(folder), folder);
                }
            }
        }

        static PyRigidScene Read(string path)
        {
            using var stream = File.OpenRead(path);
            return new DataContractJsonSerializer(typeof(PyRigidScene)).ReadObject(stream) as PyRigidScene
                ?? throw new InvalidDataException(path);
        }

        [Test]
        public void ScaledBoxMatchesPortableQueryFixture()
        {
            var ledge = Add<PyBodyAuthoring>("Ledge");
            var body = Asset<PyBodyAsset>();
            body.Mode = PyBodyMode.Static;
            body.BoxSize = new Vector3(4, 1, 2);
            body.BelongsTo = 2;
            body.CollidesWith = 4;
            body.Friction = 0.25f;
            ledge.Body = body;
            ledge.transform.position = new Vector3(3, 1, 0);
            ledge.transform.localScale = new Vector3(2, 1, 1);

            Assert.IsTrue(PySceneExport.CanExport);
            PySceneExport.Write(directory);
            var first = File.ReadAllBytes(FilePath);
            File.Delete(FilePath);
            PySceneExport.Write(directory);
            CollectionAssert.AreEqual(first, File.ReadAllBytes(FilePath));
            string package = PackageInfo.FindForAssembly(GetType().Assembly).resolvedPath;
            var expected = Read(Path.Combine(package, "Py.Unity.Export.Tests/ledge.json"));
            var actual = Read(FilePath);
            Assert.AreEqual(expected.Version, actual.Version);
            Assert.AreEqual(expected.World, actual.World);
            Assert.AreEqual(1, actual.Bodies.Count);
            Assert.AreEqual(expected.Bodies[0].Id, actual.Bodies[0].Id);
            Assert.AreEqual(expected.Bodies[0].Definition, actual.Bodies[0].Definition);
        }

        [Test]
        public void BakedLinksMovementAndWheelTablesSurviveExport()
        {
            var a = Add<PyBodyAuthoring>("Post");
            a.Body = Asset<PyBodyAsset>();
            a.Body.Mode = PyBodyMode.Static;
            var b = Add<PyBodyAuthoring>("Weight");
            b.Body = Asset<PyBodyAsset>();
            b.Body.Shape = PyShapeKind.Sphere;
            b.transform.position = new Vector3(0, 3, 0);
            var rope = Add<PyJointAuthoring>("Tether");
            rope.BodyA = a;
            rope.BodyB = b;
            rope.Kind = PyJointKind.Rope;
            rope.Maximum = 5;
            Add<PyRopeAnchorAuthoring>("Socket").Body = b;
            Add<PyRopeAnchorAuthoring>("Fixed");
            var actor = Add<PyCharacterAuthoring>("Hero");
            actor.Character = Asset<PyCharacterAsset>();
            actor.Character.JumpSpeed = 14;
            actor.Platformer = Asset<PyPlatformerAsset>();
            actor.Platformer.AirJumps = 2;
            Add<PyPlatformerZoneAuthoring>("Pool").Priority = 9;
            var vehicle = Asset<PyVehicleAsset>();
            Add<PyVehicleAuthoring>("Car").Vehicle = vehicle;
            vehicle.WheelRadius = 0.42f;
            vehicle.TorqueCurve[0] = 0.73f;

            PySceneExport.Write(directory);
            var data = Read(FilePath);
            Assert.AreEqual("Post", data.Joints[0].BodyA);
            Assert.AreEqual("Weight", data.Joints[0].BodyB);
            Assert.AreEqual(5f, data.Joints[0].MaxDistance);
            Assert.AreEqual("Weight", data.Anchors[0].Body);
            Assert.AreEqual(-3f, data.Anchors[0].Point.y);
            Assert.AreEqual("", data.Anchors[1].Body);
            Assert.AreEqual(14f, data.Characters[0].Control.Control.JumpSpeed);
            Assert.AreEqual(2, data.Characters[0].Platformer.GetValueOrDefault().Settings.AirJumps);
            Assert.AreEqual(9, data.Zones[0].Definition.Priority);
            Assert.AreEqual(vehicle.Wheels.Length, data.Vehicles[0].Wheels.Length);
            Assert.AreEqual(0.42f, data.Vehicles[0].Wheels[0].Radius);
            Assert.AreEqual(0.73f, data.Vehicles[0].Table[0]);
            Assert.AreEqual(vehicle.ReverseGear, data.Vehicles[0].Table[vehicle.TableLength - 1]);
        }

        [TestCase(false)]
        [TestCase(true)]
        public void ReopenedSceneDistinguishesEmptyLinksFromDeletedPlatformer(bool deletePlatformer)
        {
            var anchor = Add<PyRopeAnchorAuthoring>("Fixed");
            anchor.transform.position = new Vector3(1, 2, 3);
            var actor = Add<PyCharacterAuthoring>("Hero");
            actor.Character = Asset<PyCharacterAsset>();
            if (deletePlatformer) actor.Platformer = Asset<PyPlatformerAsset>();

            var guid = AssetDatabase.CreateFolder("Assets", "PyExport-" + Guid.NewGuid().ToString("N"));
            Assert.IsNotEmpty(guid);
            assetFolder = AssetDatabase.GUIDToAssetPath(guid);
            Assert.IsNotEmpty(assetFolder);
            foreach (var asset in assets)
                AssetDatabase.CreateAsset(asset, assetFolder + "/" + asset.GetType().Name + ".asset");
            var platformerPath = deletePlatformer ? AssetDatabase.GetAssetPath(actor.Platformer) : "";
            var path = assetFolder + "/Test.unity";
            Assert.IsTrue(EditorSceneManager.SaveScene(scene, path));
            PySceneExport.Write(directory);
            Assert.AreEqual(deletePlatformer, Read(FilePath).Characters[0].Platformer.HasValue);
            var expected = File.ReadAllBytes(FilePath);
            File.Delete(FilePath);

            if (startup.HasValue)
            {
                Assert.AreEqual(1, SceneManager.sceneCount);
                scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            }
            else
            {
                Activate(previous);
                Assert.IsTrue(EditorSceneManager.CloseScene(scene, true));
            }
            Assert.IsFalse(SceneManager.GetSceneByPath(path).IsValid());
            if (deletePlatformer)
                Assert.IsTrue(AssetDatabase.DeleteAsset(platformerPath));

            scene = EditorSceneManager.OpenScene(path, startup.HasValue ? OpenSceneMode.Single : OpenSceneMode.Additive);
            Activate(scene);
            if (deletePlatformer)
            {
                var error = Assert.Throws<InvalidOperationException>(() => PySceneExport.Write(directory));
                StringAssert.Contains("missing Platformer on 'Hero'", error.Message);
                Assert.IsEmpty(Directory.GetFiles(directory));
                return;
            }

            PySceneExport.Write(directory);
            CollectionAssert.AreEqual(expected, File.ReadAllBytes(FilePath));
            var data = Read(FilePath);
            Assert.AreEqual("Fixed", data.Anchors[0].Id);
            Assert.AreEqual("", data.Anchors[0].Body);
            Assert.AreEqual(new V3(1, 2, 3), data.Anchors[0].Point);
            Assert.AreEqual("Hero", data.Characters[0].Id);
            Assert.IsFalse(data.Characters[0].Platformer.HasValue);
            StringAssert.Contains("\"Platformer\"", File.ReadAllText(FilePath));
        }

        [Test]
        public void InvalidContentLeavesDirectoryEmptyAndExistingFileIntact()
        {
            var body = Add<PyBodyAuthoring>("A");
            Assert.Throws<InvalidOperationException>(() => PySceneExport.Write(directory));
            body.Body = Asset<PyBodyAsset>();
            var duplicate = Add<PyBodyAuthoring>("A");
            duplicate.Body = body.Body;
            Assert.Throws<InvalidOperationException>(() => PySceneExport.Write(directory));
            duplicate.name = "B";
            var joint = Add<PyJointAuthoring>("Joint");
            joint.BodyA = body;
            Assert.Throws<InvalidOperationException>(() => PySceneExport.Write(directory));
            joint.BodyB = duplicate;
            body.Body.Mass = float.NaN;
            Assert.Throws<InvalidOperationException>(() => PySceneExport.Write(directory));
            Assert.IsEmpty(Directory.GetFiles(directory));
            File.WriteAllText(FilePath, "existing");
            Assert.Throws<ArgumentException>(() => PySceneExport.Write(directory));
            Assert.AreEqual("existing", File.ReadAllText(FilePath));
        }
    }
}
