using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// Diagnostic (batch Play Mode, offline, scene changes in memory only): reverse the robot open-loop from the dock stage
// pose into Mini_Pallet_A3_T2, then A1_T2, and log fork tips, robot attitude, pallet pose/attitude and every PhysX
// contact on the watched pallet (Physics.ContactEvent: separation, normal, impulse). Writes
// Unity/.diagnostics/mini/dock_diag.txt. Used for brief #5 (phantom fork contacts from the 10 mm contact offset).
//   Unity -batchmode -nographics -executeMethod MiniDockDiag.Run -logFile <log>   (no -quit: it exits itself)
// Optional env: DIAG_DISABLE="Walls/Wall_Far_0/Board,..." disables those colliders; DIAG_PALLET_OFFSET=0.002 overrides
// every pallet collider's contactOffset at run time.
[InitializeOnLoad]
public static class MiniDockDiag
{
    const string Key = "MiniDockDiag.Active";
    static readonly string ReportDir = Path.GetFullPath(Path.Combine(Application.dataPath, "../../.diagnostics/mini"));
    // (pallet, stage map x, y, yaw deg)
    static readonly (string pallet, float x, float y)[] Cases = { ("Mini_Pallet_A3_T2", 4.76f, 0.25f), ("Mini_Pallet_A1_T2", 4.76f, -0.25f) };
    const float Lift = 0.128f, Speed = 0.05f, LiftWait = 8f, Drive = 8.6f;

    static int caseIndex = -1;
    static double phaseStart;
    static int phase;
    static StringBuilder log = new StringBuilder();
    static double lastLog;

    static MiniDockDiag()
    {
        if (!Application.isBatchMode || !SessionState.GetBool(Key, false)) return;
        EditorApplication.update += Tick;
        Physics.ContactEvent += OnContacts;
    }

    static int watchId;
    static void OnContacts(PhysicsScene scene, Unity.Collections.NativeArray<ContactPairHeader>.ReadOnly headers)
    {
        if (phase == 0 || watchId == 0) return;
        for (int h = 0; h < headers.Length; h++)
        {
            var header = headers[h];
            for (int p = 0; p < header.PairCount; p++)
            {
                ref readonly var pair = ref header.GetContactPair(p);
                var a = pair.Collider; var b = pair.OtherCollider;
                if (a == null || b == null) continue;
                bool mine = a.attachedRigidbody != null && a.attachedRigidbody.GetInstanceID() == watchId
                         || b.attachedRigidbody != null && b.attachedRigidbody.GetInstanceID() == watchId;
                if (!mine) continue;
                var sb = new StringBuilder();
                for (int k = 0; k < pair.ContactCount; k++)
                {
                    var c = pair.GetContactPoint(k);
                    sb.Append(" [p " + c.Position.ToString("F4") + " n " + c.Normal.ToString("F2") + " sep " + F(c.Separation) + " imp " + c.Impulse.ToString("F5") + "]");
                }
                log.AppendLine(string.Format(CultureInfo.InvariantCulture, "  c t {0:0.000} {1}/{2} x {3}/{4} imp {5}{6}", Time.timeAsDouble,
                    a.transform.parent?.name, a.name, b.transform.parent?.name, b.name, pair.ImpulseSum.ToString("F5"), sb));
            }
        }
    }

    public static void Run()
    {
        Directory.CreateDirectory(ReportDir);
        EditorSceneManager.OpenScene("Assets/Scenes/Mini_Arena.unity", OpenSceneMode.Single);
        new GameObject("ROSConnection_Offline").AddComponent<Unity.Robotics.ROSTCPConnector.ROSConnection>().ConnectOnStart = false;
        foreach (var w in UnityEngine.Object.FindObjectsOfType<HumanWalker>()) { w.gameObject.SetActive(false); }
        string dis = Environment.GetEnvironmentVariable("DIAG_DISABLE");
        if (!string.IsNullOrEmpty(dis)) foreach (var path in dis.Split(',')) { var go = GameObject.Find(path); Debug.Log("[MiniDockDiag] disable " + path + " found " + (go != null)); var col = go.GetComponent<Collider>(); col.enabled = false; PrefabUtility.RecordPrefabInstancePropertyModifications(col); }
        foreach (var rb in UnityEngine.Object.FindObjectsOfType<Rigidbody>()) if (rb.name.StartsWith("Mini_Pallet")) foreach (var col in rb.GetComponentsInChildren<Collider>()) { col.providesContacts = true; var po = Environment.GetEnvironmentVariable("DIAG_PALLET_OFFSET"); if (!string.IsNullOrEmpty(po)) col.contactOffset = float.Parse(po, CultureInfo.InvariantCulture); PrefabUtility.RecordPrefabInstancePropertyModifications(col); }
        SessionState.SetBool(Key, true);
        SessionState.SetString(Key + ".Deadline", DateTime.UtcNow.AddMinutes(6).Ticks.ToString());
        EditorApplication.EnterPlaymode();
    }

    static string F(float v) => v.ToString("0.0000", CultureInfo.InvariantCulture);
    static float Signed(float a) => Mathf.DeltaAngle(0f, a);

    static void Tick()
    {
        bool expired = DateTime.UtcNow.Ticks > long.Parse(SessionState.GetString(Key + ".Deadline", "0"));
        if (expired) Finish("timeout");
        if (!EditorApplication.isPlaying || Time.timeAsDouble < 0.5) return;
        var stacker = UnityEngine.Object.FindObjectOfType<StackerController>();
        var args = UnityEngine.Object.FindObjectOfType<MiniSimArgs>();
        var robotBase = UnityEngine.Object.FindObjectOfType<PlanarOdometryPublisher>().robotBase;
        double t = Time.timeAsDouble;
        if (caseIndex < 0 || (phase == 2 && t - phaseStart > Drive))
        {
            stacker.SetWheelVelocities(0f, 0f);
            caseIndex++;
            if (caseIndex >= Cases.Length) { Finish("done"); return; }
            stacker.SetLiftPosition(0f);
            var c = Cases[caseIndex];
            typeof(MiniSimArgs).GetMethod("Teleport", BindingFlags.NonPublic | BindingFlags.Instance).Invoke(args, new object[] { c.x, c.y, 180f });
            log.AppendLine("=== " + c.pallet + " stage " + c.x + "," + c.y);
            var prb = GameObject.Find("Pallets/" + c.pallet).GetComponent<Rigidbody>();
            watchId = prb.GetInstanceID();
            foreach (var rb2 in UnityEngine.Object.FindObjectsOfType<Rigidbody>()) if (rb2.name.StartsWith("Mini_Pallet")) foreach (var col in rb2.GetComponentsInChildren<Collider>()) { var po = Environment.GetEnvironmentVariable("DIAG_PALLET_OFFSET"); if (!string.IsNullOrEmpty(po)) col.contactOffset = float.Parse(po, CultureInfo.InvariantCulture); }
            log.AppendLine("offset " + prb.GetComponentInChildren<Collider>().contactOffset);
            phase = 0; phaseStart = t;
        }
        var cs = Cases[caseIndex];
        if (phase == 1 && t - phaseStart > 3.0 && t - phaseStart < 6.0) GameObject.Find("Pallets/" + cs.pallet).GetComponent<Rigidbody>().WakeUp();
        if (phase == 0 && t - phaseStart > 1.0) { stacker.SetLiftPosition(Lift); phase = 1; phaseStart = t; }
        else if (phase == 1 && t - phaseStart > LiftWait) { stacker.SetWheelVelocities(-Speed, 0f); phase = 2; phaseStart = t; }
        if (t - lastLog < 0.1) return;
        lastLog = t;
        var pallet = GameObject.Find("Pallets/" + cs.pallet).transform;
        var deck = pallet.Find("TopDeck");
        Transform lf = robotBase.root.GetComponentsInChildren<Transform>().First(x => x.name == "left_fork_link");
        Transform rf = robotBase.root.GetComponentsInChildren<Transform>().First(x => x.name == "right_fork_link");
        Transform bl = robotBase.root.GetComponentsInChildren<Transform>().First(x => x.name == "base_link");
        // URDF tine box: centre (-0.09375, 0, 0), 0.1875 long, 0.010 thick (Unity link frames follow the importer; use bounds of the tine collider instead)
        string Tip(Transform f)
        {
            var col = f.GetComponentsInChildren<Collider>().OrderByDescending(cc => cc.bounds.size.x + cc.bounds.size.z).First();
            var b = col.bounds;
            // tip = the point of the tine bounds furthest along the robot's rear (fork) direction
            Vector3 rear = -bl.forward; // ROS +x of base_link is Unity forward after import
            Vector3 p = b.center + Vector3.Scale(b.extents, new Vector3(Mathf.Sign(rear.x), 0, Mathf.Sign(rear.z)));
            Vector3 local = pallet.InverseTransformPoint(new Vector3(b.center.x, b.min.y, b.center.z));
            return "tipZw " + F(p.z) + " bottomY " + F(b.min.y) + " topY " + F(b.max.y) + " centreXw " + F(b.center.x) + " inPalletX " + F(local.x);
        }
        log.AppendLine(string.Format(CultureInfo.InvariantCulture,
            "t {0:0.00} ph {1} base pos {2} {3} {4} pitch {5:0.00} roll {6:0.00} yaw {7:0.00} lift {8} | L {9} | R {10} | pallet {11} {12} {13} eul {14:0.00} {15:0.00} {16:0.00} v {17}",
            t, phase, F(bl.position.x), F(bl.position.y), F(bl.position.z), Signed(bl.eulerAngles.x), Signed(bl.eulerAngles.z), bl.eulerAngles.y,
            F(stacker.forkCarriage.jointPosition[0]), Tip(lf), Tip(rf),
            F(deck.position.x), F(pallet.position.y), F(deck.position.z), Signed(pallet.eulerAngles.x), Signed(pallet.eulerAngles.y), Signed(pallet.eulerAngles.z),
            F(pallet.GetComponent<Rigidbody>().velocity.magnitude)));
    }

    static void Finish(string why)
    {
        SessionState.SetBool(Key, false);
        log.AppendLine("end: " + why);
        File.WriteAllText(Path.Combine(ReportDir, "dock_diag.txt"), log.ToString().Replace("\r\n", "\n"));
        EditorApplication.Exit(0);
    }
}
