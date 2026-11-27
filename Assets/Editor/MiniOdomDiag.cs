using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// Diagnostic (batch, edit-mode scripted physics, scene changes in memory only, never saved): spin xstack_mini in place
// at several Mini_Arena floor positions and compare the wheel-odometry turn (same integration as
// PlanarOdometryPublisher, its calibrated radius/track) with the ground-truth turn. Writes
// Unity/.diagnostics/mini/odom_diag.txt. Used for brief #6 (position-dependent spin slip).
//   Unity -batchmode -nographics -quit -executeMethod MiniOdomDiag.Run -logFile <log>
// Optional env: DIAG_FLOOR=scene|box|tile (default scene, see Open),
// DIAG_W=<rad/s> (default 0.35), DIAG_T=<s> (default 18).
public static class MiniOdomDiag
{
    static readonly string ReportDir = Path.GetFullPath(Path.Combine(Application.dataPath, "../../.diagnostics/mini"));

    public static void Run()
    {
        Directory.CreateDirectory(ReportDir);
        string floorMode = Environment.GetEnvironmentVariable("DIAG_FLOOR") ?? "scene";
        float w = float.Parse(Environment.GetEnvironmentVariable("DIAG_W") ?? "0.35", CultureInfo.InvariantCulture);
        float secs = float.Parse(Environment.GetEnvironmentVariable("DIAG_T") ?? "18", CultureInfo.InvariantCulture);
        var log = new StringBuilder("floor " + floorMode + " w " + w + " T " + secs + "\n");
        EditorSceneManager.OpenScene("Assets/Scenes/Mini_Arena.unity", OpenSceneMode.Single);
        var fc = GameObject.Find("Floor_Collider");
        if (fc != null) { var fm = fc.GetComponent<MeshCollider>().sharedMesh; log.AppendLine("Floor_Collider mesh " + fm.name + " tris " + fm.triangles.Length / 3 + " normal " + fm.normals[0] + " bounds " + fm.bounds); }
        var original = Physics.simulationMode;
        Physics.simulationMode = SimulationMode.Script;
        try
        {
            // ROS map (x, y) -> Unity (ax = START_X - y, ay = START_Y + x)
            foreach (var m in new[] { (0.3f, 0f), (0.55f, 0f), (0.8f, 0f), (0.9f, 0f), (1.0f, 0f), (1.05f, 0f), (1.15f, 0f), (1.3f, 0.05f), (1.6f, 0f), (0.8f, 0.3f), (0.8f, -0.3f), (1.0f, 0.3f), (1.91f, 0.11f), (1.91f, 0.61f) })
                foreach (float sign in new[] { 1f, -1f })
                {
                    var pos = new Vector3(MiniArenaBuilder.START_X - m.Item2, 0f, MiniArenaBuilder.START_Y + m.Item1);
                    var c = Open(out var physics, pos, floorMode);
                    var odom = UnityEngine.Object.FindObjectsOfType<PlanarOdometryPublisher>().Single();
                    Transform b = odom.robotBase;
                    float wr = odom.wheelRadius > 0f ? odom.wheelRadius : c.wheelRadius, tw = odom.trackWidth > 0f ? odom.trackWidth : c.trackWidth;
                    float pl = c.leftWheel.jointPosition[0], pr = c.rightWheel.jointPosition[0];
                    double th = 0, gth = 0; float yawPrev = b.eulerAngles.y; Vector3 p0 = b.position;
                    int steps = Mathf.RoundToInt(secs / 0.01f);
                    for (int i = 0; i < steps + 150; i++)
                    {
                        c.SetWheelVelocities(0f, i < steps ? sign * w : 0f);
                        physics.Simulate(0.01f);
                        float l = c.leftWheel.jointPosition[0], r = c.rightWheel.jointPosition[0];
                        double dl = Mathf.DeltaAngle(pl * Mathf.Rad2Deg, l * Mathf.Rad2Deg) * Mathf.Deg2Rad * wr;
                        double dr = Mathf.DeltaAngle(pr * Mathf.Rad2Deg, r * Mathf.Rad2Deg) * Mathf.Deg2Rad * wr;
                        pl = l; pr = r;
                        th += (dr - dl) / tw;
                        gth += -Mathf.DeltaAngle(yawPrev, b.eulerAngles.y) * Mathf.Deg2Rad;
                        yawPrev = b.eulerAngles.y;
                    }
                    log.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "map ({0:0.00},{1:0.00}) dir {2:+0;-0} gt {3:0.00} deg odom {4:0.00} deg ratio {5:0.0000} drift {6:0.000} m",
                        m.Item1, m.Item2, sign, gth * Mathf.Rad2Deg, th * Mathf.Rad2Deg, th / gth, Vector3.Distance(p0, b.position)));
                }
        }
        finally { Physics.simulationMode = original; }
        File.WriteAllText(Path.Combine(ReportDir, "odom_diag_" + floorMode + ".txt"), log.ToString());
        Debug.Log("[MiniOdomDiag]\n" + log);
    }

    static StackerController Open(out PhysicsScene physics, Vector3 moveTo, string floorMode)
    {
        var scene = EditorSceneManager.OpenScene("Assets/Scenes/Mini_Arena.unity", OpenSceneMode.Single);
        physics = scene.GetPhysicsScene();
        foreach (var walker in UnityEngine.Object.FindObjectsOfType<HumanWalker>()) walker.gameObject.SetActive(false);
        // scene: as built (Floor_Collider = flat triangle-mesh quad). box: the old collider, the 0.02 m thick
        // (ARENA_W + 1) x (ARENA_L + 1) floor box (position-dependent spin slip). tile: a 1 m box centred under the robot.
        var floor = GameObject.Find("Floor");
        var meshFloor = GameObject.Find("Floor_Collider");
        if (floorMode == "box" || floorMode == "tile")
        {
            if (meshFloor != null) UnityEngine.Object.DestroyImmediate(meshFloor);
            if (floor.GetComponent<BoxCollider>() == null) floor.AddComponent<BoxCollider>();
            if (floorMode == "tile")
            {
                floor.transform.position = new Vector3(moveTo.x, -0.01f, moveTo.z);
                floor.transform.localScale = new Vector3(1f, 0.02f, 1f);
            }
        }
        var c = UnityEngine.Object.FindObjectsOfType<StackerController>().Single();
        var rootBody = c.GetComponentsInChildren<ArticulationBody>().First(a => a.isRoot);
        Vector3 offset = rootBody.transform.position - c.transform.position;
        c.transform.position = moveTo;
        Physics.SyncTransforms();
        rootBody.TeleportRoot(moveTo + offset, rootBody.transform.rotation);
        c.SendMessage("FindArticulationBodies");
        c.ConfigureJoints();
        c.SendMessage("ConfigureFriction");
        c.SetLiftPosition(0);
        c.SetWheelVelocities(0, 0);
        Physics.SyncTransforms();
        for (int i = 0; i < 100; i++) physics.Simulate(0.01f);
        return c;
    }
}
