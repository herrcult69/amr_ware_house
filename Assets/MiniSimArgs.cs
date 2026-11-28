using System;
using System.Globalization;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;

/// <summary>
/// Mini_Arena only (placed by MiniArenaBuilder). Reads player command-line options before anything connects or
/// simulates, and publishes the ground-truth pose for the overnight tests.
///   -rosIP &lt;ip&gt; -rosPort &lt;port&gt;      ROS-TCP endpoint (default: ROSConnectionPrefab, 127.0.0.1:10000)
///   -startPose x,y,yawdeg              start in the spawn-relative ROS map frame of locations_mini_arena.yaml;
///                                      /odom keeps the spawn as its origin, so it reports (x, y, yaw), not (0, 0, 0)
///   -wheelOdom 0|1  -scanNoise &lt;m&gt;  -obstacle 0|1  -timeScale &lt;f&gt;  -fps &lt;n&gt; (player only, default 100)
///   -fullscreen  (windowed player only; default a 1280x720 window, size from -screen-width / -screen-height)
///   -odomTrack &lt;m&gt;  -odomRadius &lt;m&gt;   wheel-odometry track width / wheel radius; 0 or absent = prefab value
///   -imu 0|1  -imuPreset calibrated|pessimistic|off   1: add ImuPublisher (/imu, 100 Hz) on the robot body, odom on
///                                      /wheel_odom without TF (the EKF owns odom -> drive_center). Default 0 = /odom + TF
/// /ground_truth/odom: nav_msgs/Odometry, frame map, child drive_center, spawn-relative, 20 Hz, fixed sim time.
/// </summary>
[DefaultExecutionOrder(-1000)]
[DisallowMultipleComponent]
public class MiniSimArgs : MonoBehaviour
{
    [Tooltip("Unity pose of drive_centre at the saved spawn = ROS map origin. Set by MiniArenaBuilder.")]
    public Vector3 spawnPosition;
    public float spawnYaw;
    public string groundTruthTopic = "/ground_truth/odom";
    [Min(1f)] public float groundTruthHz = 20f;

    private ROSConnection ros;
    private Transform robotBase;
    private Quaternion spawnRotation;
    private double previousTime = double.NegativeInfinity;
    private Vector3 previousPosition;
    private float previousYaw;
    private bool loggedFirst;

    static string Arg(string[] args, string key)
    {
        int i = Array.IndexOf(args, key);
        return i >= 0 && i + 1 < args.Length ? args[i + 1] : null;
    }

    static float ParseFloat(string s, string key)
    {
        if (!float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out float v))
            throw new ArgumentException("[MiniSimArgs] Bad " + key + " value: " + s);
        return v;
    }

    void Awake()
    {
        string[] args = Environment.GetCommandLineArgs();
        spawnRotation = Quaternion.Euler(0f, spawnYaw, 0f);
        Application.runInBackground = true;
        if (!Application.isEditor)
        {
            // Headless player: no vSync; a frame cap keeps the CPU sane (physics still steps at the fixed timestep).
            QualitySettings.vSyncCount = 0;
            string fps = Arg(args, "-fps");
            Application.targetFrameRate = fps != null ? (int)ParseFloat(fps, "-fps") : 100;
            // Windowed player: Unity restores the last screen mode from the registry, so force a 1280x720 window
            // (-screen-width / -screen-height override the size) unless -fullscreen. Nothing to do in -batchmode.
            if (!Application.isBatchMode)
            {
                if (Array.IndexOf(args, "-fullscreen") >= 0)
                    Screen.SetResolution(Display.main.systemWidth, Display.main.systemHeight, FullScreenMode.FullScreenWindow);
                else
                {
                    string sw = Arg(args, "-screen-width"), sh = Arg(args, "-screen-height");
                    Screen.SetResolution(sw != null ? (int)ParseFloat(sw, "-screen-width") : 1280,
                                         sh != null ? (int)ParseFloat(sh, "-screen-height") : 720, FullScreenMode.Windowed);
                }
            }
        }

        ros = ROSConnection.GetOrCreateInstance();   // before its Start(), which connects
        string ip = Arg(args, "-rosIP"), port = Arg(args, "-rosPort");
        if (ip != null) ros.RosIPAddress = ip;
        if (port != null) ros.RosPort = (int)ParseFloat(port, "-rosPort");
        ros.RegisterPublisher<OdometryMsg>(groundTruthTopic);

        var odom = FindObjectOfType<PlanarOdometryPublisher>();
        if (odom == null || odom.robotBase == null)
        {
            Debug.LogError("[MiniSimArgs] No PlanarOdometryPublisher with robotBase in the scene.", this);
            enabled = false;
            return;
        }
        robotBase = odom.robotBase;
        // The odom origin is the saved spawn, whatever -startPose says, so /odom matches the map and the locations.
        odom.useExplicitOrigin = true;
        odom.explicitOriginPosition = spawnPosition;
        odom.explicitOriginYaw = spawnYaw;

        string start = Arg(args, "-startPose");
        if (start != null)
        {
            string[] p = start.Split(',');
            if (p.Length != 3) throw new ArgumentException("[MiniSimArgs] -startPose wants x,y,yawdeg, got " + start);
            Teleport(ParseFloat(p[0], "-startPose x"), ParseFloat(p[1], "-startPose y"), ParseFloat(p[2], "-startPose yaw"));
        }

        string wheel = Arg(args, "-wheelOdom");
        if (wheel != null) odom.useWheelOdometry = wheel == "1";
        string track = Arg(args, "-odomTrack"), radius = Arg(args, "-odomRadius");
        if (track != null && ParseFloat(track, "-odomTrack") > 0f) odom.trackWidth = ParseFloat(track, "-odomTrack");
        if (radius != null && ParseFloat(radius, "-odomRadius") > 0f) odom.wheelRadius = ParseFloat(radius, "-odomRadius");
        string imu = Arg(args, "-imu"), imuPreset = Arg(args, "-imuPreset");
        if (imu == "1")
        {
            var preset = ImuPublisher.NoisePreset.Calibrated;
            if (imuPreset != null && !Enum.TryParse(imuPreset, true, out preset))
                throw new ArgumentException("[MiniSimArgs] Bad -imuPreset value: " + imuPreset);
            // drive_centre is a plain child of base_link (same axes), so the gyro sits on base_link's ArticulationBody.
            var body = robotBase.GetComponentInParent<ArticulationBody>();
            var gyro = body.gameObject.AddComponent<ImuPublisher>();   // Start() runs later, after these fields
            gyro.body = body;
            gyro.poseReference = robotBase;   // same link as /ground_truth/odom
            gyro.preset = preset;
            odom.odomTopic = "/wheel_odom";
            odom.publishTf = false;
        }
        string noise = Arg(args, "-scanNoise");
        if (noise != null)
            foreach (var scan in FindObjectsOfType<PlanarLaserScanPublisher>()) scan.rangeNoiseSigma = Mathf.Max(0f, ParseFloat(noise, "-scanNoise"));
        if (Arg(args, "-obstacle") == "0")
            foreach (var walker in FindObjectsOfType<HumanWalker>()) walker.gameObject.SetActive(false);
        string timeScale = Arg(args, "-timeScale");
        if (timeScale != null) Time.timeScale = Mathf.Max(0.01f, ParseFloat(timeScale, "-timeScale"));

        Debug.Log(string.Format(CultureInfo.InvariantCulture,
            "[MiniSimArgs] ros {0}:{1}, startPose {2}, wheelOdom {3} (track {9}, radius {10}), scanNoise {4}, obstacle {5}, timeScale {6}, fixedDt {7}, targetFps {8}, imu {11} ({12}), odom {13} tf {14}",
            ros.RosIPAddress, ros.RosPort, start ?? "spawn", odom.useWheelOdometry,
            noise ?? "0", Arg(args, "-obstacle") ?? "1", Time.timeScale, Time.fixedDeltaTime, Application.targetFrameRate,
            odom.trackWidth, odom.wheelRadius, imu == "1", imu == "1" ? (imuPreset ?? "calibrated") : "-", odom.odomTopic, odom.publishTf));
    }

    // Logs the window the player ended up with (SetResolution applies at the end of the frame).
    System.Collections.IEnumerator Start()
    {
        if (Application.isEditor || Application.isBatchMode) yield break;
        yield return null;
        yield return null;
        Debug.Log(string.Format(CultureInfo.InvariantCulture, "[MiniSimArgs] Screen {0}x{1} {2}", Screen.width, Screen.height, Screen.fullScreenMode));
    }

    // Moves the robot so drive_centre sits at ROS map (x, y, yaw) relative to the spawn, before the first physics step.
    void Teleport(float x, float y, float yawDeg)
    {
        Vector3 target = spawnPosition + spawnRotation * new Vector3(-y, 0f, x);   // ROS (x, y) -> Unity (-y, z=x)
        Quaternion targetRotation = Quaternion.Euler(0f, spawnYaw - yawDeg, 0f);     // ROS yaw is counter-clockwise
        Transform root = robotBase.root;
        Quaternion baseInRoot = Quaternion.Inverse(root.rotation) * robotBase.rotation;
        Vector3 offset = Quaternion.Inverse(root.rotation) * (robotBase.position - root.position);
        Quaternion newRootRotation = targetRotation * Quaternion.Inverse(baseInRoot);
        root.SetPositionAndRotation(target - newRootRotation * offset, newRootRotation);
        Physics.SyncTransforms();
        // The wrapper has no ArticulationBody: the articulation root (base_link) must be teleported explicitly.
        var body = robotBase.GetComponentInParent<ArticulationBody>();
        body.TeleportRoot(body.transform.position, body.transform.rotation);
    }

    void FixedUpdate()
    {
        double now = Time.fixedTimeAsDouble;
        double dt = now - previousTime;
        if (dt < 1.0 / groundTruthHz - 0.5 * Time.fixedDeltaTime) return;

        Vector3 position = robotBase.position;
        float yaw = robotBase.eulerAngles.y;
        Vector3 rel = Quaternion.Inverse(spawnRotation) * (position - spawnPosition);
        double heading = -Mathf.DeltaAngle(spawnYaw, yaw) * Mathf.Deg2Rad;
        uint sec = (uint)Math.Floor(now);
        var msg = new OdometryMsg();
        msg.header.frame_id = "map";
        msg.header.stamp = new TimeMsg(sec, (uint)((now - sec) * 1000000000.0));
        msg.child_frame_id = "drive_center";
        msg.pose.pose.position = new PointMsg(rel.z, -rel.x, 0);
        msg.pose.pose.orientation = new QuaternionMsg(0, 0, Math.Sin(heading / 2), Math.Cos(heading / 2));
        if (!double.IsInfinity(previousTime))
        {
            Vector3 v = Quaternion.Inverse(Quaternion.Euler(0, yaw, 0)) * ((position - previousPosition) / (float)dt);
            msg.twist.twist.linear = new Vector3Msg(v.z, -v.x, 0);
            msg.twist.twist.angular = new Vector3Msg(0, 0, -Mathf.DeltaAngle(previousYaw, yaw) * Mathf.Deg2Rad / dt);
        }
        ros.Publish(groundTruthTopic, msg);
        if (!loggedFirst)
        {
            loggedFirst = true;
            Debug.Log(string.Format(CultureInfo.InvariantCulture, "[MiniSimArgs] ground truth at t={0:0.00}: map x {1:0.000} y {2:0.000} yaw {3:0.0} deg",
                now, rel.z, -rel.x, heading * Mathf.Rad2Deg));
        }
        previousTime = now;
        previousPosition = position;
        previousYaw = yaw;
    }
}
