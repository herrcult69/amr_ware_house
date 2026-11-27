using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// Opt-in batch Play Mode smoke test of Mini_Arena with the optional features ON (wheel odometry, 1 cm scan noise),
// set on the open scene in memory only (never saved). Needs no ROS endpoint: publishers queue while unconnected.
// Fails on any exception or error log, or if a publisher disabled itself in Start.
//   Unity -batchmode -nographics -executeMethod MiniPlayCheck.Run -logFile <log>   (no -quit: it exits itself)
[InitializeOnLoad]
public static class MiniPlayCheck
{
    const string Key = "MiniPlayCheck.Active";
    const double SimSeconds = 4.0;
    static readonly string ReportDir = Path.GetFullPath(Path.Combine(Application.dataPath, "../../.diagnostics/mini"));

    static MiniPlayCheck()
    {
        if (!Application.isBatchMode || !SessionState.GetBool(Key, false)) return;
        EditorApplication.update += Tick;
        Application.logMessageReceived += (message, stack, type) =>
        {
            if (type != LogType.Error && type != LogType.Exception && type != LogType.Assert) return;
            SessionState.SetString(Key + ".Errors", SessionState.GetString(Key + ".Errors", "") + type + ": " + message + "\n");
        };
    }

    public static void Run()
    {
        if (!Application.isBatchMode) throw new InvalidOperationException("Batch-only.");
        Directory.CreateDirectory(ReportDir);
        EditorSceneManager.OpenScene("Assets/Scenes/Mini_Arena.unity", OpenSceneMode.Single);
        var odom = UnityEngine.Object.FindObjectsOfType<PlanarOdometryPublisher>().Single();
        odom.useWheelOdometry = true;
        PrefabUtility.RecordPrefabInstancePropertyModifications(odom);   // survive the Play Mode domain reload
        var scan = UnityEngine.Object.FindObjectsOfType<PlanarLaserScanPublisher>().Single();
        scan.rangeNoiseSigma = 0.01f;
        PrefabUtility.RecordPrefabInstancePropertyModifications(scan);
        // Offline: a scene ROSConnection is preferred over the Resources prefab; never connect to a live ROS.
        new GameObject("ROSConnection_Offline").AddComponent<Unity.Robotics.ROSTCPConnector.ROSConnection>().ConnectOnStart = false;
        SessionState.SetBool(Key, true);
        SessionState.SetString(Key + ".Errors", "");
        SessionState.SetString(Key + ".Deadline", DateTime.UtcNow.AddMinutes(5).Ticks.ToString());
        EditorApplication.EnterPlaymode();
    }

    static void Tick()
    {
        bool expired = DateTime.UtcNow.Ticks > long.Parse(SessionState.GetString(Key + ".Deadline", "0"));
        if (!expired && (!EditorApplication.isPlaying || Time.timeAsDouble < SimSeconds)) return;
        string result;
        int code;
        if (expired) { result = "FAIL: timed out before " + SimSeconds + " s of Play Mode"; code = 1; }
        else
        {
            var odom = UnityEngine.Object.FindObjectsOfType<PlanarOdometryPublisher>().Single();
            var scan = UnityEngine.Object.FindObjectsOfType<PlanarLaserScanPublisher>().Single();
            var status = UnityEngine.Object.FindObjectsOfType<MiniStatusPublisher>().Single();
            var monitor = UnityEngine.Object.FindObjectsOfType<MiniGroundTruthMonitor>().Single();
            int relays = UnityEngine.Object.FindObjectsOfType<MiniContactRelay>().Length;
            var pallets = UnityEngine.Object.FindObjectsOfType<Rigidbody>().Where(r => r.name.StartsWith("Mini_Pallet")).ToArray();
            float palletSpeed = pallets.Max(r => r.velocity.magnitude);
            string errors = SessionState.GetString(Key + ".Errors", "");
            bool ok = monitor.enabled && relays > 0 && odom.enabled && odom.useWheelOdometry && scan.enabled && scan.rangeNoiseSigma > 0f && status.enabled && errors.Length == 0 && palletSpeed < 0.01f;
            result = (ok ? "PASS" : "FAIL") + ": " + Time.timeAsDouble.ToString("0.00") + " s Play Mode, wheel odometry " + odom.enabled +
                     ", scan enabled " + scan.enabled + " noise " + scan.rangeNoiseSigma + ", status " + status.enabled + ", ground-truth monitor " + monitor.enabled + " (" + relays + " contact relays), " + pallets.Length +
                     " pallets at rest (max speed " + palletSpeed.ToString("0.0000") + " m/s)\nerrors:\n" + errors;
            code = ok ? 0 : 1;
        }
        SessionState.SetBool(Key, false);
        File.WriteAllText(Path.Combine(ReportDir, "mini-play.txt"), result.Replace("\r\n", "\n"));
        Debug.Log("[MiniPlayCheck] " + result);
        EditorApplication.Exit(code);
    }
}
