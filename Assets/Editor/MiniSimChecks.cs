using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// Batch-only checks for the XStack Mini (no Play Mode, no ROS, nothing saved):
//   Unity -batchmode -nographics -quit -executeMethod MiniSimChecks.Run -logFile <log>
// 1. Prefab: link/joint names, joint types and lift limits, controller/publisher settings, layers.
// 2. Offline physics in Mini_Dorm: drive, turn, lift; wheel-joint odometry (same maths as
//    PlanarOdometryPublisher.useWheelOdometry) against ground truth.
// 3. Scan probe at spawn: the 500 C1 rays as PlanarLaserScanPublisher casts them; self-hit sectors.
// Reports go to Unity/.diagnostics/mini/.
public static class MiniSimChecks
{
    static readonly string ReportDir = Path.GetFullPath(Path.Combine(Application.dataPath, "../../.diagnostics/mini"));
    static string N(double v) => v.ToString("0.0000", CultureInfo.InvariantCulture);
    static void Require(bool ok, string message) { if (!ok) throw new InvalidOperationException(message); }
    static Transform Link(GameObject root, string name) => root.GetComponentsInChildren<Transform>(true).Single(t => t.name == name);

    public static void Run()
    {
        Require(Application.isBatchMode, "Batch-only.");
        Directory.CreateDirectory(ReportDir);
        var report = new StringBuilder();
        CheckXStackUnchanged(report);
        CheckPrefab(report);
        CheckMotion(report);
        CheckScan(report);
        CheckWalkerYield(report);
        File.WriteAllText(Path.Combine(ReportDir, "mini-checks.txt"), report.ToString().Replace("\r\n", "\n"));
        Debug.Log("[MiniSimChecks] PASS\n" + report);
    }


    // xstack_amr must deserialize the new options at their off defaults (its prefab file is not modified).
    static void CheckXStackUnchanged(StringBuilder report)
    {
        var root = PrefabUtility.LoadPrefabContents("Assets/Prefabs/xstack_amr.prefab");
        try
        {
            var odom = root.GetComponent<PlanarOdometryPublisher>();
            var scan = root.GetComponentInChildren<PlanarLaserScanPublisher>(true);
            Require(!odom.useWheelOdometry && odom.leftWheel == null && odom.wheelRadius == 0f && odom.childFrameId == "drive_center", "xstack odometry options changed.");
            Require(scan.rangeNoiseSigma == 0f && scan.fieldOfView < 360f, "xstack scan options changed.");
            Require(root.GetComponent<MiniStatusPublisher>() == null, "xstack has a MiniStatusPublisher.");
            report.AppendLine("PASS xstack_amr: useWheelOdometry=false, rangeNoiseSigma=0, scan " + scan.rayCount + " rays / " + scan.fieldOfView + " deg, no MiniStatusPublisher.");
        }
        finally { PrefabUtility.UnloadPrefabContents(root); }
    }
    static void CheckPrefab(StringBuilder report)
    {
        var root = PrefabUtility.LoadPrefabContents(XStackMiniImport.PrefabPath);
        try
        {
            foreach (string name in new[] { "drive_center", "base_link", "drive_centre", "left_wheel_link", "right_wheel_link",
                         "front_left_caster_link", "front_right_caster_link", "laser_link", "mast_link", "fork_carriage_link",
                         "left_fork_link", "right_fork_link", "left_side_panel_link", "right_side_panel_link" })
                Link(root, name);
            var c = root.GetComponent<StackerController>();
            Require(c != null, "StackerController missing.");
            Require(c.leftWheel.name == "left_wheel_link" && c.rightWheel.name == "right_wheel_link" && c.forkCarriage.name == "fork_carriage_link", "Wrong joint references.");
            Require(c.leftWheel.jointType == ArticulationJointType.RevoluteJoint && c.rightWheel.jointType == ArticulationJointType.RevoluteJoint, "Wheels must be revolute.");
            Require(c.forkCarriage.jointType == ArticulationJointType.PrismaticJoint, "Lift must be prismatic.");
            var lift = c.forkCarriage.xDrive;
            Require(Mathf.Abs(lift.lowerLimit) < 1e-4f && Mathf.Abs(lift.upperLimit - 0.17f) < 1e-4f, "Lift limits " + lift.lowerLimit + ".." + lift.upperLimit + " (want 0..0.17).");
            Require(Mathf.Approximately(c.wheelRadius, 0.0325f) && Mathf.Approximately(c.trackWidth, 0.2f) && Mathf.Approximately(c.maxLiftHeight, 0.17f), "Wrong controller geometry.");
            var odom = root.GetComponent<PlanarOdometryPublisher>();
            Require(odom.robotBase.name == "drive_centre" && odom.childFrameId == "drive_center" && !odom.useWheelOdometry && odom.publishHz == 50f, "Wrong odometry settings.");
            Require(odom.wheelRadius == XStackMiniImport.OdomWheelRadius && odom.trackWidth == XStackMiniImport.OdomTrackWidth, "Odometry not calibrated: radius " + odom.wheelRadius + " track " + odom.trackWidth);
            var status = root.GetComponent<MiniStatusPublisher>();
            Require(status != null && status.forkCarriage == c.forkCarriage, "MiniStatusPublisher missing or unwired.");
            var scan = Link(root, "laser_link").GetComponent<PlanarLaserScanPublisher>();
            int robotLayer = LayerMask.NameToLayer("RobotBody");
            Require(scan.rayCount == 500 && scan.fieldOfView == 360f && scan.rangeMin == 0.05f && scan.rangeMax == 12f && scan.publishHz == 10f && scan.rangeNoiseSigma == 0f, "Wrong scan settings.");
            Require((scan.obstacleMask.value & (1 << robotLayer)) == 0 && (scan.obstacleMask.value & 1) != 0, "Scan mask must exclude RobotBody and include Default.");
            Require(Link(root, "laser_link").GetComponentsInChildren<Collider>(true).All(col => col.gameObject.layer == robotLayer), "C1 collider must be on the ignored RobotBody layer.");
            var seen = root.GetComponentsInChildren<Collider>(true).Where(col => col.gameObject.layer == 0).Select(col => col.name).ToArray();
            Require(seen.Count(s => s.StartsWith("standoff_occluder_")) == 4 && seen.Contains("l298n_heatsink_occluder"), "Occluders missing.");
            float mass = root.GetComponentsInChildren<ArticulationBody>().Sum(b => b.mass);
            Require(mass > 1.8f && mass < 2.2f, "Total mass " + mass + " kg (want ~2).");
            report.AppendLine("PASS prefab: links, joints, lift limits " + lift.lowerLimit + ".." + lift.upperLimit + " m, total mass " + N(mass) + " kg, scan-visible colliders: " + string.Join(", ", seen));
        }
        finally { PrefabUtility.UnloadPrefabContents(root); }
    }

    // moveTo: optional Unity position for the robot root (open floor for motion tests; the spawn is 8 cm from the near wall).
    // Mini_Obstacle stops short of what is in its path (brief #5), the Milestone Human prefab keeps walking through.
    static void CheckWalkerYield(StringBuilder report)
    {
        var human = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Prefabs/Human.prefab").GetComponent<HumanWalker>();
        Require(!human.yieldToObstacles, "Human.prefab HumanWalker yields (must stay off outside Mini_Dorm).");
        EditorSceneManager.OpenScene("Assets/Scenes/Mini_Dorm.unity", OpenSceneMode.Single);
        var w = UnityEngine.Object.FindObjectsOfType<HumanWalker>().Single();
        Require(w.yieldToObstacles && w.yieldClearance == MiniDormBuilder.OBSTACLE_YIELD_GAP, "Mini_Obstacle does not yield.");
        Vector3 dir = w.pathEnd.normalized, p = w.transform.position;
        float step = w.speed * Time.fixedDeltaTime, r = MiniDormBuilder.OBSTACLE_D / 2f;
        var probe = GameObject.CreatePrimitive(PrimitiveType.Cube);
        probe.transform.localScale = Vector3.one * 0.1f;
        string Test(float gap, float side)
        {
            probe.transform.position = p + dir * side * (r + gap + 0.05f) + Vector3.up * 0.1f;
            Physics.SyncTransforms();
            return w.PathBlocked(dir, step) ? "blocked" : "clear";
        }
        string near = Test(w.yieldClearance - 0.005f, 1f), far = Test(w.yieldClearance + step + 0.005f, 1f), touching = Test(-0.005f, 1f), behind = Test(-0.005f, -1f);
        Vector3 side = Vector3.Cross(Vector3.up, dir);
        string Place(Vector3 at)
        {
            probe.transform.position = at + Vector3.up * 0.1f;
            Physics.SyncTransforms();
            return w.PathBlocked(dir, step) ? "blocked" : "clear";
        }
        // Corner: a box beside the path whose edge pokes 1 mm into the swept band, its near face 30 mm ahead of the body
        // centre: the round body reaches that corner after ~13 mm (< step + clearance).
        string corner = Place(p + dir * (0.03f + 0.05f) + side * (r - 0.001f + 0.05f));
        // Alongside: a box touching the body's side (1 mm overlap), centred on the body: the walker may walk away.
        string alongside = Place(p + side * (r - 0.001f + 0.05f));
        UnityEngine.Object.DestroyImmediate(probe);
        Require(near == "blocked" && far == "clear" && touching == "blocked" && behind == "clear" && corner == "blocked" && alongside == "clear" && w.yieldTurnBackAfter > 0f,
            "walker yield: ahead gap-5mm " + near + ", ahead gap+step+5mm " + far + ", overlapping ahead " + touching + ", overlapping behind " + behind +
            ", corner 1 mm into the path " + corner + ", touching alongside " + alongside + ", turn back " + w.yieldTurnBackAfter);
        report.AppendLine("PASS walker yield: Human.prefab off; Mini_Obstacle gap " + N(w.yieldClearance) + " m, wait " + w.yieldResumeDelay + " s, turn back after " + w.yieldTurnBackAfter +
            " s; box ahead at gap-5mm blocked, at gap+step+5mm clear, overlapping ahead blocked, overlapping behind clear, corner 1 mm into the path ~13 mm ahead blocked, touching alongside clear.");
    }

    static StackerController OpenDorm(out PhysicsScene physics, Vector3? moveTo = null)
    {
        var scene = EditorSceneManager.OpenScene("Assets/Scenes/Mini_Dorm.unity", OpenSceneMode.Single);
        physics = scene.GetPhysicsScene();
        var c = UnityEngine.Object.FindObjectsOfType<StackerController>().Single();
        if (moveTo.HasValue)
        {
            var rootBody = Link(c.gameObject, "base_link").GetComponent<ArticulationBody>();
            Vector3 offset = rootBody.transform.position - c.transform.position;
            c.transform.position = moveTo.Value;
            Physics.SyncTransforms();
            rootBody.TeleportRoot(moveTo.Value + offset, rootBody.transform.rotation);
        }
        c.SendMessage("FindArticulationBodies");
        c.ConfigureJoints();
        c.SendMessage("ConfigureFriction");
        c.SetLiftPosition(0);
        c.SetWheelVelocities(0, 0);
        Physics.SyncTransforms();
        for (int i = 0; i < 100; i++) physics.Simulate(0.01f);
        return c;
    }

    static void CheckMotion(StringBuilder report)
    {
        var originalMode = Physics.simulationMode;
        var csv = new StringBuilder("command,gt_forward_m,gt_left_m,gt_yaw_rad,wheel_forward_m,wheel_left_m,wheel_yaw_rad,stop_speed_mps,tilt_deg,pass\n");
        bool passed = true;
        try
        {
            Physics.simulationMode = SimulationMode.Script;
            foreach (var cmd in new[] { new Vector2(0.10f, 0), new Vector2(-0.08f, 0), new Vector2(0, 0.5f), new Vector2(0, -0.5f), new Vector2(0.15f, 0.3f), new Vector2(0.04f, 0) })
            {
                var c = OpenDorm(out var physics, new Vector3(MiniDormBuilder.START_X, 0f, 0.80f));
                var odom = UnityEngine.Object.FindObjectsOfType<PlanarOdometryPublisher>().Single();
                Transform b = odom.robotBase;
                Vector3 start = b.position;
                float yaw0 = b.eulerAngles.y;
                // Wheel odometry, same as PlanarOdometryPublisher.IntegrateWheels (calibrated geometry from the publisher).
                float wr = odom.wheelRadius > 0f ? odom.wheelRadius : c.wheelRadius, tw = odom.trackWidth > 0f ? odom.trackWidth : c.trackWidth;
                double x = 0, y = 0, th = 0;
                float pl = c.leftWheel.jointPosition[0], pr = c.rightWheel.jointPosition[0];
                for (int i = 0; i < 400; i++)
                {
                    c.SetWheelVelocities(cmd.x, cmd.y);
                    physics.Simulate(0.01f);
                    float l = c.leftWheel.jointPosition[0], r = c.rightWheel.jointPosition[0];
                    double dl = Mathf.DeltaAngle(pl * Mathf.Rad2Deg, l * Mathf.Rad2Deg) * Mathf.Deg2Rad * wr;
                    double dr = Mathf.DeltaAngle(pr * Mathf.Rad2Deg, r * Mathf.Rad2Deg) * Mathf.Deg2Rad * wr;
                    pl = l; pr = r;
                    double ds = 0.5 * (dl + dr), dth = (dr - dl) / tw, mid = th + 0.5 * dth;
                    x += ds * Math.Cos(mid); y += ds * Math.Sin(mid); th += dth;
                }
                Vector3 rel = Quaternion.Inverse(Quaternion.Euler(0, yaw0, 0)) * (b.position - start);
                double gx = rel.z, gy = -rel.x, gth = -Mathf.DeltaAngle(yaw0, b.eulerAngles.y) * Mathf.Deg2Rad;
                c.SetWheelVelocities(0, 0);
                for (int i = 0; i < 150; i++) physics.Simulate(0.01f);
                var body = Link(c.gameObject, "base_link").GetComponent<ArticulationBody>();
                float tilt = Vector3.Angle(body.transform.up, Vector3.up);
                double expectX = cmd.y == 0 ? cmd.x * 4.0 : double.NaN;
                bool ok = (cmd.y == 0 ? Math.Abs(gx - expectX) < 0.25 * Math.Abs(expectX) + 0.01 : gth * Math.Sign(cmd.y) > 0.5 * Math.Abs(cmd.y) * 4.0 * 0.5)
                    && Math.Abs(x - gx) < 0.03 + 0.05 * Math.Abs(gx) && Math.Abs(th - gth) < 0.1 + 0.1 * Math.Abs(gth)
                    && body.velocity.magnitude < 0.02f && tilt < 5f;
                passed &= ok;
                csv.AppendLine(string.Join(",", cmd.x.ToString(CultureInfo.InvariantCulture) + " " + cmd.y.ToString(CultureInfo.InvariantCulture),
                    N(gx), N(gy), N(gth), N(x), N(y), N(th), N(body.velocity.magnitude), N(tilt), ok));
            }

            // Lift: 0 -> 0.10 -> 0.17 -> 0; joint position tracks and the forks move up in the world.
            {
                var c = OpenDorm(out var physics, new Vector3(MiniDormBuilder.START_X, 0f, 0.80f));
                var fork = Link(c.gameObject, "left_fork_link");
                float y0 = fork.position.y;
                foreach (float target in new[] { 0.10f, 0.17f, 0.0f })
                {
                    c.SetLiftPosition(target);
                    for (int i = 0; i < 300; i++) physics.Simulate(0.01f);
                    float q = c.forkCarriage.jointPosition[0], rise = fork.position.y - y0;
                    bool ok = Mathf.Abs(q - target) < 0.003f && Mathf.Abs(rise - target) < 0.005f;
                    passed &= ok;
                    csv.AppendLine("lift " + target.ToString(CultureInfo.InvariantCulture) + ",q=" + N(q) + ",fork_rise=" + N(rise) + ",,,,,,," + ok);
                }
            }
        }
        finally { Physics.simulationMode = originalMode; }
        File.WriteAllText(Path.Combine(ReportDir, "mini-motion.csv"), csv.ToString().Replace("\r\n", "\n"));
        report.Append("Motion (4 s per command, 0.01 s steps):\n" + csv);
        Require(passed, "Mini motion/lift test failed; see mini-motion.csv.");
        report.AppendLine("PASS motion, wheel odometry and lift.");
    }

    static void CheckScan(StringBuilder report)
    {
        var originalMode = Physics.simulationMode;
        try
        {
            Physics.simulationMode = SimulationMode.Script;
            var c = OpenDorm(out _);
            var scan = UnityEngine.Object.FindObjectsOfType<PlanarLaserScanPublisher>().Single();
            Transform t = scan.transform;
            int count = scan.rayCount;
            float span = scan.fieldOfView * Mathf.Deg2Rad, step = span / count, min = -span / 2f;
            var csv = new StringBuilder("ros_angle_deg,range_m,collider\n");
            var self = new StringBuilder();
            int selfHits = 0;
            float front = float.NaN;
            for (int i = 0; i < count; i++)
            {
                float a = min + i * step;
                Vector3 dir = Quaternion.AngleAxis(-a * Mathf.Rad2Deg, t.up) * t.forward;
                bool hit = Physics.Raycast(t.position, dir, out RaycastHit h, scan.rangeMax, scan.obstacleMask, QueryTriggerInteraction.Ignore);
                csv.AppendLine(N(a * Mathf.Rad2Deg) + "," + (hit ? N(h.distance) : "inf") + "," + (hit ? h.collider.name : ""));
                if (hit && h.collider.transform.IsChildOf(c.transform))
                {
                    selfHits++;
                    self.Append(N(a * Mathf.Rad2Deg) + ":" + h.collider.name + "@" + N(h.distance) + " ");
                }
                if (i == count / 2) front = hit ? h.distance : float.PositiveInfinity;
            }
            File.WriteAllText(Path.Combine(ReportDir, "mini-scan.csv"), csv.ToString().Replace("\r\n", "\n"));
            report.AppendLine("Scan at spawn: laser height " + N(t.position.y) + " m, ray 0 deg range " + N(front) + " m, self-hit rays " + selfHits + "/" + count);
            report.AppendLine("  self hits: " + self);
            Require(Mathf.Abs(t.position.y - 0.0775f) < 0.003f, "Scan plane not at 77.5 mm.");
            Require(selfHits > 0, "Expected standoff/mast shadows in the scan.");
            report.AppendLine("PASS scan probe.");
        }
        finally { Physics.simulationMode = originalMode; }
    }
}
