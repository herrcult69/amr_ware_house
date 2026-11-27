using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using Unity.Robotics.UrdfImporter;

// Builds Assets/Prefabs/xstack_mini.prefab from the ROS repo's xstack_mini.urdf with the URDF Importer, then applies
// the XStackMigration-style post-import steps (controller, publishers, layers, footprint preview) for the mini.
// Re-runnable: re-copies the URDF and overwrites the prefab. Never touches xstack_amr or any scene.
//   Unity -batchmode -nographics -quit -executeMethod XStackMiniImport.Build -logFile <log>
public static class XStackMiniImport
{
    public const string PrefabPath = "Assets/Prefabs/xstack_mini.prefab";
    const string UrdfAsset = "Assets/amr_description/urdf/xstack_mini.urdf";
    static readonly string UrdfSource = Path.GetFullPath(Path.Combine(Application.dataPath,
        "../../../CollaborativeAMRStockerization/catkin_ws/src/amr_description/urdf/xstack_mini.urdf"));

    // StackerController for a ~2 kg robot (plan s7 Unity 2). Drive: damping is per (deg/s) of velocity error,
    // force limit is the joint torque in N m: TT stall ~0.08 N m = ~2.5 N at the 32.5 mm wheel.
    public const float WheelRadius = 0.0325f, TrackWidth = 0.200f, MaxLift = 0.17f;
    const float WheelDamping = 10f, WheelForceLimit = 0.08f;
    // Calibrated (effective) wheel-odometry geometry, UMBmark-style (Unity brief #6, plans/mini-sim/results.md):
    // straight runs give the effective rolling radius (on the Mini_Arena mesh floor it is the nominal 32.5 mm within
    // 0.1%, so no correction), then in-place spins give the effective track (~0.6% wider than the 0.200 m axle:
    // the wheels scrub in a spin). The controller keeps the nominal values above.
    public const float OdomWheelRadius = WheelRadius, OdomTrackWidth = 0.2012f;
    const float LiftStiffness = 10000f, LiftDamping = 100f, LiftForceLimit = 20f;
    // Lidar (RPLIDAR C1): 360 deg, 500 rays = 0.72 deg, 0.05-12 m, 10 Hz.
    const int ScanRays = 500;
    const float ScanFov = 360f, ScanMin = 0.05f, ScanMax = 12f, ScanHz = 10f;
    // L298N heatsink (v3.py: 23 x 16 x 22 mm centred at CAD (-50, 0, 70) mm), not in the URDF. ROS base_link frame.
    static readonly Vector3 HeatsinkRos = new Vector3(-0.050f, 0f, 0.070f), HeatsinkSizeRos = new Vector3(0.023f, 0.016f, 0.022f);

    static Vector3 RosToUnity(Vector3 r) => new Vector3(-r.y, r.z, r.x);
    static void Require(bool ok, string message) { if (!ok) throw new InvalidOperationException(message); }
    static Transform Link(GameObject root, string name) => root.GetComponentsInChildren<Transform>(true).Single(t => t.name == name);

    [MenuItem("Tools/AMR/Build XStack Mini Prefab")]
    public static void Build()
    {
        Require(File.Exists(UrdfSource), "URDF not found: " + UrdfSource);
        Directory.CreateDirectory(Path.GetDirectoryName(Path.Combine(Application.dataPath, "..", UrdfAsset)));
        File.Copy(UrdfSource, Path.Combine(Application.dataPath, "..", UrdfAsset), true);
        AssetDatabase.ImportAsset(UrdfAsset, ImportAssetOptions.ForceUpdate);

        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        Selection.activeObject = null;
        var settings = ImportSettings.DefaultSettings();
        settings.chosenAxis = ImportSettings.axisType.yAxis;
        settings.convexMethod = ImportSettings.convexDecomposer.unity;
        settings.OverwriteExistingPrefabs = true;
        GameObject root = null;
        var importer = UrdfRobotExtensions.Create(Path.GetFullPath(UrdfAsset), settings, false);
        while (importer.MoveNext()) root = importer.Current ?? root;
        Require(root != null, "URDF import returned no robot.");
        root.name = "xstack_mini";

        // The importer's keyboard joint Controller would fight StackerController (xstack_amr has none either).
        foreach (var c in root.GetComponents<Unity.Robotics.UrdfImporter.Control.Controller>()) UnityEngine.Object.DestroyImmediate(c);

        // Like xstack_amr: the URDF root link (here drive_center) is a stationary wrapper without an ArticulationBody;
        // base_link is the articulation root. The odometry needs a moving reference, so add drive_centre under
        // base_link at the ground-projected wheel axle (URDF base_joint: base_link is 0.050 m ahead of drive_center).
        var baseBody = Link(root, "base_link").GetComponent<ArticulationBody>();
        Require(baseBody != null && baseBody.transform.parent.GetComponentInParent<ArticulationBody>() == null,
            "base_link must be the articulation root.");
        var driveCentre = new GameObject("drive_centre").transform;
        driveCentre.SetParent(baseBody.transform, false);
        driveCentre.localPosition = RosToUnity(new Vector3(-0.050f, 0f, 0f));

        // Layers: whole robot on RobotBody (not scanned); the parts the real C1 sees at its 77.5 mm scan plane
        // (4 brass standoffs, L298N heatsink, mast uprights) on Default so the scan shows their shadows (plan s5).
        int robotLayer = LayerMask.NameToLayer("RobotBody");
        Require(robotLayer >= 0, "RobotBody layer missing.");
        foreach (var t in root.GetComponentsInChildren<Transform>(true)) t.gameObject.layer = robotLayer;
        var baseLink = Link(root, "base_link");
        int standoffs = 0;
        foreach (var col in baseLink.GetComponentsInChildren<Collider>(true))
        {
            if (col.GetComponentInParent<ArticulationBody>().transform != baseLink) continue;
            Vector3 p = baseLink.InverseTransformPoint(col.transform.TransformPoint(Vector3.zero)); // Unity local
            bool isStandoff = Mathf.Abs(Mathf.Abs(p.x) - 0.060f) < 0.002f && Mathf.Abs(p.y - 0.096f) < 0.002f;
            if (!isStandoff) continue;
            col.gameObject.name = "standoff_occluder_" + standoffs++;
            col.gameObject.layer = 0;
        }
        Require(standoffs == 4, "Expected 4 standoff colliders on base_link, found " + standoffs);
        var heatsink = new GameObject("l298n_heatsink_occluder");
        heatsink.layer = 0;
        heatsink.transform.SetParent(baseLink, false);
        heatsink.transform.localPosition = RosToUnity(HeatsinkRos);
        var hsBox = heatsink.AddComponent<BoxCollider>();
        hsBox.size = new Vector3(HeatsinkSizeRos.y, HeatsinkSizeRos.z, HeatsinkSizeRos.x);
        var mast = Link(root, "mast_link");
        foreach (var col in mast.GetComponentsInChildren<Collider>(true))
            if (col.GetComponentInParent<ArticulationBody>().transform == mast) col.gameObject.layer = 0;
        // laser_link (C1 body / cradle) stays on RobotBody, which the scan mask excludes.

        var controller = root.AddComponent<StackerController>();
        controller.leftWheel = Link(root, "left_wheel_link").GetComponent<ArticulationBody>();
        controller.rightWheel = Link(root, "right_wheel_link").GetComponent<ArticulationBody>();
        controller.forkCarriage = Link(root, "fork_carriage_link").GetComponent<ArticulationBody>();
        Require(controller.leftWheel && controller.rightWheel && controller.forkCarriage, "Wheel or lift joint missing.");
        controller.wheelRadius = WheelRadius;
        controller.trackWidth = TrackWidth;
        controller.minLiftHeight = 0f;
        controller.maxLiftHeight = MaxLift;
        controller.enableHeadingHold = false;
        controller.disableRearCaster = false;
        controller.wheelDamping = WheelDamping;
        controller.wheelForceLimit = WheelForceLimit;
        controller.liftStiffness = LiftStiffness;
        controller.liftDamping = LiftDamping;
        controller.liftForceLimit = LiftForceLimit;
        controller.solverIterations = 32;
        controller.solverVelocityIterations = 8;
        controller.manualSpeed = 0.2f;
        controller.manualTurnRate = 0.6f;
        controller.manualLiftSpeed = 0.02f;

        var odom = root.AddComponent<PlanarOdometryPublisher>();
        odom.robotBase = driveCentre;
        odom.childFrameId = "drive_center";
        odom.publishHz = 50f;
        odom.useWheelOdometry = false;
        odom.wheelRadius = OdomWheelRadius;
        odom.trackWidth = OdomTrackWidth;

        root.AddComponent<MiniStatusPublisher>().forkCarriage = controller.forkCarriage;

        var scan = Link(root, "laser_link").gameObject.AddComponent<PlanarLaserScanPublisher>();
        scan.rayCount = ScanRays;
        scan.fieldOfView = ScanFov;
        scan.rangeMin = ScanMin;
        scan.rangeMax = ScanMax;
        scan.publishHz = ScanHz;
        scan.rangeNoiseSigma = 0f;
        scan.obstacleMask = Physics.DefaultRaycastLayers & ~(1 << robotLayer);

        // Fork tines: 2 mm contact offset (default 10 mm) so fork + pallet/rack offsets (4 mm) stay below the 5 mm pocket
        // clearance; otherwise PhysX keeps phantom fork-pallet contacts that push or pull an idle pallet (brief #5).
        foreach (var fork in new[] { "left_fork_link", "right_fork_link" })
            Link(root, fork).gameObject.AddComponent<MiniContactOffset>().contactOffset = 0.002f;

        // Same rectangle as config/robot_mini.yaml (drive_center frame), padding 0.01.
        var preview = driveCentre.gameObject.AddComponent<FootprintPreview>();
        preview.front = 0.175f;
        preview.rear = 0.27f;
        preview.halfWidth = 0.115f;
        preview.padding = 0.01f;

        PrefabUtility.SaveAsPrefabAsset(root, PrefabPath, out bool ok);
        Require(ok, "Saving " + PrefabPath + " failed.");
        UnityEngine.Object.DestroyImmediate(root);
        AssetDatabase.SaveAssets();
        Debug.Log("[XStackMiniImport] Saved " + PrefabPath);
    }
}
