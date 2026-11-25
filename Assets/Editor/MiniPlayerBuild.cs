using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEngine;

// Windows x64 standalone player with only Mini_Dorm, for headless overnight tests:
//   Unity -batchmode -nographics -quit -executeMethod MiniPlayerBuild.Build -logFile <log>
// Output: Unity/.build/mini_dorm/MiniDorm.exe (outside the amr_ware_house repo).
// The scene list is passed to BuildPipeline directly, so EditorBuildSettings stay untouched, and no PlayerSettings
// are changed (MiniSimArgs sets runInBackground / vSync / frame cap at runtime instead).
// Run it: MiniDorm.exe -batchmode -nographics -logFile <f> [-rosIP .. -rosPort .. -startPose x,y,yaw ...]
public static class MiniPlayerBuild
{
    const string Scene = "Assets/Scenes/Mini_Dorm.unity";
    static readonly string Output = Path.GetFullPath(Path.Combine(Application.dataPath, "../../.build/mini_dorm/MiniDorm.exe"));

    [MenuItem("Tools/AMR/Build Mini Dorm Player (Win64)")]
    public static void Build()
    {
        if (!File.Exists(Scene)) throw new InvalidOperationException("Missing " + Scene + "; run MiniDormBuilder.Build first.");
        Directory.CreateDirectory(Path.GetDirectoryName(Output));
        var options = new BuildPlayerOptions
        {
            scenes = new[] { Scene },
            locationPathName = Output,
            target = BuildTarget.StandaloneWindows64,
            targetGroup = BuildTargetGroup.Standalone,
            options = BuildOptions.None,
        };
        BuildReport report = BuildPipeline.BuildPlayer(options);
        var summary = report.summary;
        Debug.Log("[MiniPlayerBuild] " + summary.result + ": " + summary.outputPath + ", " + summary.totalErrors + " errors, " +
                  (summary.totalSize / (1024 * 1024)) + " MB, " + summary.totalTime);
        if (summary.result != BuildResult.Succeeded) throw new InvalidOperationException("Player build failed: " + summary.result);
    }
}
