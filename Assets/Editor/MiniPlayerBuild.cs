using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEngine;

// Windows x64 standalone player with only Mini_Arena (headless tests and the windowed live demo):
//   Unity -batchmode -nographics -quit -executeMethod MiniPlayerBuild.Build -logFile <log>
// Output: Unity/.build/mini_arena/MiniArena.exe (outside the amr_ware_house repo).
// The scene list is passed to BuildPipeline directly, so EditorBuildSettings stay untouched. The window settings
// (windowed 1280x720, resizable) are set for this build only and the previous PlayerSettings restored afterwards;
// MiniSimArgs also forces the window at start, because Unity caches the last screen mode in the registry.
// Run it: MiniArena.exe [-batchmode -nographics] -logFile <f> [-fullscreen] [-rosIP .. -rosPort .. -startPose x,y,yaw ...]
public static class MiniPlayerBuild
{
    const string Scene = MiniArenaBuilder.ScenePath;
    static readonly string Output = Path.GetFullPath(Path.Combine(Application.dataPath, "../../.build/mini_arena/MiniArena.exe"));
    public const int WindowWidth = 1280, WindowHeight = 720;

    [MenuItem("Tools/AMR/Build Mini Arena Player (Win64)")]
    public static void Build()
    {
        if (!File.Exists(Scene)) throw new InvalidOperationException("Missing " + Scene + "; run MiniArenaBuilder.Build first.");
        Directory.CreateDirectory(Path.GetDirectoryName(Output));
        var options = new BuildPlayerOptions
        {
            scenes = new[] { Scene },
            locationPathName = Output,
            target = BuildTarget.StandaloneWindows64,
            targetGroup = BuildTargetGroup.Standalone,
            options = BuildOptions.None,
        };
        var mode = PlayerSettings.fullScreenMode;
        bool native = PlayerSettings.defaultIsNativeResolution, resizable = PlayerSettings.resizableWindow;
        int width = PlayerSettings.defaultScreenWidth, height = PlayerSettings.defaultScreenHeight;
        BuildReport report;
        try
        {
            PlayerSettings.fullScreenMode = FullScreenMode.Windowed;
            PlayerSettings.defaultIsNativeResolution = false;
            PlayerSettings.defaultScreenWidth = WindowWidth;
            PlayerSettings.defaultScreenHeight = WindowHeight;
            PlayerSettings.resizableWindow = true;
            report = BuildPipeline.BuildPlayer(options);
        }
        finally
        {
            PlayerSettings.fullScreenMode = mode;
            PlayerSettings.defaultIsNativeResolution = native;
            PlayerSettings.defaultScreenWidth = width;
            PlayerSettings.defaultScreenHeight = height;
            PlayerSettings.resizableWindow = resizable;
        }
        var summary = report.summary;
        Debug.Log("[MiniPlayerBuild] " + summary.result + ": " + summary.outputPath + ", " + summary.totalErrors + " errors, " +
                  (summary.totalSize / (1024 * 1024)) + " MB, " + summary.totalTime);
        if (summary.result != BuildResult.Succeeded) throw new InvalidOperationException("Player build failed: " + summary.result);
    }
}
