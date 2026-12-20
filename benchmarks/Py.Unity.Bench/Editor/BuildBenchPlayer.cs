using System;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Py.Unity.Bench
{
    public static class BuildBenchPlayer
    {
        const string ScenePath = "Assets/PyBench.unity";

        public static void Build()
        {
            string[] commandLine = Environment.GetCommandLineArgs();
            string playerPath = Argument(commandLine, "-pybench-player") ?? "Builds/PyBench/PyBench";
            var backend = Argument(commandLine, "-pybench-backend") == "coreclr" ? ScriptingImplementation.CoreCLR : ScriptingImplementation.IL2CPP;
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            EditorSceneManager.SaveScene(scene, ScenePath);
            PlayerSettings.SetScriptingBackend(NamedBuildTarget.Standalone, backend);
            var options = new BuildPlayerOptions
            {
                scenes = new[] { ScenePath },
                locationPathName = playerPath,
                target = BuildTarget.StandaloneLinux64,
                options = BuildOptions.None
            };
            BuildReport report = BuildPipeline.BuildPlayer(options);
            Debug.Log($"pybench build {report.summary.result} {backend} {report.summary.totalErrors} errors at {playerPath}");
            EditorApplication.Exit(report.summary.result == BuildResult.Succeeded ? 0 : 1);
        }

        public static void RunInEditor()
        {
            string[] commandLine = Environment.GetCommandLineArgs();
            BenchMain.Run(Argument(commandLine, "-pybench") ?? "pybench.csv", int.Parse(Argument(commandLine, "-pybench-rounds") ?? "1"), Argument(commandLine, "-pybench-only"));
            EditorApplication.Exit(0);
        }

        static string? Argument(string[] commandLine, string name)
        {
            for (int i = 0; i < commandLine.Length - 1; i++) if (commandLine[i] == name) return commandLine[i + 1];
            return null;
        }
    }
}
