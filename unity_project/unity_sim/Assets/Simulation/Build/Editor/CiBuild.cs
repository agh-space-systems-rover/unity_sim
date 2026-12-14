using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace UnitySim.Build
{
    // Batch-mode entry point for building a standalone Linux player with
    // every scene in Assets/Simulation/Scenes. Used by the GitHub workflow:
    //
    //   Unity -batchmode -projectPath unity_project/unity_sim \
    //     -executeMethod UnitySim.Build.CiBuild.BuildLinux \
    //     -customBuildPath build/unity_sim
    //
    // The RealSense native plugin must already be compiled and copied to
    // PluginPath, since the player cannot build it at runtime.
    public static class CiBuild
    {
        private const string ScenesDir = "Assets/Simulation/Scenes";
        private const string BootstrapPath = "Assets/Simulation/Build/" + SceneSelector.BootstrapScene + ".unity";
        private const string PluginPath = "Assets/Simulation/RealSense/UnityRSPublisherPlugin.so";
        private const string DefaultOutput = "Builds/StandaloneLinux64/unity_sim";

        public static void BuildLinux()
        {
            int exitCode = 1;
            try
            {
                exitCode = Build(GetArg("-customBuildPath") ?? DefaultOutput);
            }
            catch (Exception e)
            {
                Debug.LogException(e);
            }
            EditorApplication.Exit(exitCode);
        }

        private static int Build(string output)
        {
            ConfigurePlugin();
            EnsureBootstrapScene();

            string[] maps = Directory.GetFiles(ScenesDir, "*.unity")
                .Select(p => p.Replace('\\', '/'))
                .OrderBy(p => p, StringComparer.Ordinal)
                .ToArray();
            string[] scenes = new[] { BootstrapPath }.Concat(maps).ToArray();
            Debug.Log("Building scenes:\n  " + string.Join("\n  ", scenes));

            BuildReport report = BuildPipeline.BuildPlayer(new BuildPlayerOptions
            {
                scenes = scenes,
                locationPathName = output,
                target = BuildTarget.StandaloneLinux64,
                targetGroup = BuildTargetGroup.Standalone,
                options = BuildOptions.None,
            });

            BuildSummary summary = report.summary;
            Debug.Log($"Build {summary.result}: {summary.outputPath}, {summary.totalSize / (1024 * 1024)} MiB, " +
                      $"{summary.totalErrors} errors, {summary.totalWarnings} warnings, took {summary.totalTime}");
            return summary.result == BuildResult.Succeeded ? 0 : 1;
        }

        // The plugin's .meta is not tracked, so set its platforms explicitly
        // instead of relying on whatever a fresh import defaults to.
        private static void ConfigurePlugin()
        {
            if (!(AssetImporter.GetAtPath(PluginPath) is PluginImporter importer))
                throw new BuildFailedException(
                    $"{PluginPath} not found. Build unity_rs_publisher_plugin with CMake and copy the library there first.");

            importer.SetCompatibleWithAnyPlatform(false);
            importer.SetCompatibleWithEditor(true);
            importer.SetEditorData("OS", "Linux");
            importer.SetEditorData("CPU", "x86_64");
            importer.SetCompatibleWithPlatform(BuildTarget.StandaloneLinux64, true);
            importer.SetPlatformData(BuildTarget.StandaloneLinux64, "CPU", "x86_64");
            importer.SaveAndReimport();
        }

        private static void EnsureBootstrapScene()
        {
            if (File.Exists(BootstrapPath))
                return;
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            if (!EditorSceneManager.SaveScene(scene, BootstrapPath))
                throw new BuildFailedException($"Failed to save {BootstrapPath}");
        }

        private static string GetArg(string name)
        {
            string[] args = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(args, name);
            return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
        }
    }
}
