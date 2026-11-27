using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

/// <summary>
/// Mini_Arena only (placed by MiniArenaBuilder). Ground truth the ROS side cannot sense, for the docking sweep:
///
/// /ground_truth/pallets (std_msgs/String, 5 Hz): JSON {"Mini_Pallet_A1_T1": [x, y, z, yaw_deg], ...}
///   Keys = pallet root names (the locations_mini_arena.yaml "unity:" field without the "Pallets/" prefix).
///   x, y = TopDeck centre in the spawn-relative ROS map frame (same as /ground_truth/odom and the YAML);
///   z = pallet base height above the floor (m); yaw_deg = map heading of the pallet's fork-entry axis
///   (local +Z, pointing out to the aisle as built) = the YAML dock yaw while the pallet sits in its bay.
///
/// /ground_truth/fork_contacts (std_msgs/String, on every change + 2 Hz): flat JSON
///   {"stamp": sim_s, "max_impulse": N_s, "active": ["part|object", ...], "part|object": count, ...}
///   count = cumulative contact starts since the player started (a pair touching now that was not touching in the
///   previous physics step; touching = a contact point within touchSeparation 1 mm, or a non-zero impulse; PhysX
///   near-contacts inside its 10 mm contact offset are ignored); "active" = pairs touching in
///   the last physics step; max_impulse = largest single-step contact impulse (N s) seen with any listed object.
///   part = robot link (left_fork_link, right_fork_link, fork_carriage_link, base_link, mast_link, *_wheel_link, ...).
///   object = "Mini_Pallet_A1_T1/Runner_L|Runner_C|Runner_R|TopDeck|LoadBox", "Mini_Rack3_A/Post_F1|Tier2Shelf|...",
///   "Mini_Station", "Wall_Near_0", "Static_Box", "Mini_Obstacle". Floor and the robot itself are not counted.
///   Fork top vs pallet TopDeck underside = expected while lifting; fork vs Runner_* = side hit during insertion.
/// </summary>
[DisallowMultipleComponent]
public class MiniGroundTruthMonitor : MonoBehaviour
{
    public string palletTopic = "/ground_truth/pallets";
    public string contactTopic = "/ground_truth/fork_contacts";
    [Min(0.1f)] public float palletHz = 5f;
    [Min(0.1f)] public float contactHz = 2f;
    [Tooltip("A contact point counts as touching at or below this separation (m); PhysX also reports pairs up to the contact offset (10 mm) apart.")]
    public float touchSeparation = 0.001f;

    struct Pallet { public string name; public Transform root, deck; }

    private ROSConnection ros;
    private Vector3 spawnPosition;
    private Quaternion spawnRotationInverse;
    private Transform robotRoot;
    private Pallet[] pallets;
    private readonly SortedDictionary<string, int> counts = new SortedDictionary<string, int>(StringComparer.Ordinal);
    private readonly HashSet<string> touching = new HashSet<string>();   // filled by this physics step's callbacks
    private SortedSet<string> active = new SortedSet<string>(StringComparer.Ordinal);
    private float maxImpulse;
    private bool changed;
    private double nextPallets, nextContacts;
    private readonly Dictionary<Collider, string> objectNames = new Dictionary<Collider, string>();
    private readonly ContactPoint[] contactBuffer = new ContactPoint[64];

    void Start()
    {
        var args = FindObjectOfType<MiniSimArgs>();
        var odom = FindObjectOfType<PlanarOdometryPublisher>();
        if (args == null || odom == null || odom.robotBase == null)
        {
            Debug.LogError("[MiniGroundTruth] Needs MiniSimArgs (spawn frame) and the robot's PlanarOdometryPublisher.", this);
            enabled = false;
            return;
        }
        spawnPosition = args.spawnPosition;
        spawnRotationInverse = Quaternion.Inverse(Quaternion.Euler(0f, args.spawnYaw, 0f));
        robotRoot = odom.robotBase.root;
        foreach (var body in robotRoot.GetComponentsInChildren<ArticulationBody>(true))
        {
            var relay = body.GetComponent<MiniContactRelay>();
            if (relay == null) relay = body.gameObject.AddComponent<MiniContactRelay>();
            relay.monitor = this;
        }

        pallets = FindObjectsOfType<Rigidbody>()
            .Where(r => r.name.StartsWith("Mini_Pallet", StringComparison.Ordinal) && r.transform.Find("TopDeck") != null)
            .Select(r => new Pallet { name = r.name, root = r.transform, deck = r.transform.Find("TopDeck") })
            .OrderBy(p => p.name, StringComparer.Ordinal).ToArray();

        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(palletTopic);
        ros.RegisterPublisher<StringMsg>(contactTopic);
        Debug.Log("[MiniGroundTruth] " + pallets.Length + " pallets, contact relays on " +
                  robotRoot.GetComponentsInChildren<MiniContactRelay>(true).Length + " robot links");
    }

    // Called by MiniContactRelay after each physics step, for every robot link touching something.
    public void Report(Collision collision, bool started)
    {
        string obj = ObjectName(collision.collider);
        if (obj == null) return;
        // PhysX reports pairs as soon as they are within the contact offset (default 10 mm), before they touch.
        // Count only real touches: a contact point at most touchSeparation apart, or a non-zero impulse.
        int n = collision.GetContacts(contactBuffer);
        float impulse = collision.impulse.magnitude;
        for (int i = 0; i < n; i++)
        {
            if (contactBuffer[i].separation > touchSeparation && impulse <= 0f) continue;
            var link = contactBuffer[i].thisCollider.GetComponentInParent<ArticulationBody>();
            touching.Add((link != null ? link.name : "robot") + "|" + obj);
            if (impulse > maxImpulse) { maxImpulse = impulse; changed = true; }
        }
    }

    // Arena object name for a collider, or null for the floor, the robot itself and anything unknown.
    string ObjectName(Collider c)
    {
        if (objectNames.TryGetValue(c, out string cached)) return cached;
        string name = null;
        if (!c.transform.IsChildOf(robotRoot))
        {
            for (Transform t = c.transform; t != null; t = t.parent)
            {
                string n = t.name;
                if (n.StartsWith("Mini_Pallet", StringComparison.Ordinal) || n.StartsWith("Mini_Rack", StringComparison.Ordinal))
                { name = t == c.transform ? n : n + "/" + c.name; break; }
                if (n.StartsWith("Mini_Station", StringComparison.Ordinal) || n.StartsWith("Wall_", StringComparison.Ordinal) ||
                    n == "Static_Box" || n.StartsWith("Mini_Obstacle", StringComparison.Ordinal))
                { name = n; break; }
            }
        }
        objectNames[c] = name;
        return name;
    }

    void FixedUpdate()
    {
        if (ros == null) return;
        double now = Time.fixedTimeAsDouble;
        double halfStep = 0.5 * Time.fixedDeltaTime;

        // Callbacks of the previous physics step arrived after the last FixedUpdate: take them as the active set.
        var nowActive = new SortedSet<string>(touching, StringComparer.Ordinal);
        touching.Clear();
        if (!nowActive.SetEquals(active))
        {
            foreach (var key in nowActive)   // a pair that was not touching in the previous step = one contact start
                if (!active.Contains(key)) { counts.TryGetValue(key, out int c); counts[key] = c + 1; }
            active = nowActive;
            changed = true;
        }

        if (changed || now >= nextContacts - halfStep)
        {
            ros.Publish(contactTopic, new StringMsg(ContactJson(now)));
            nextContacts = now + 1.0 / contactHz;
            changed = false;
        }
        if (now >= nextPallets - halfStep)
        {
            ros.Publish(palletTopic, new StringMsg(PalletJson()));
            nextPallets = now + 1.0 / palletHz;
        }
    }

    static string F(double v) => v.ToString("0.0000", CultureInfo.InvariantCulture);

    string ContactJson(double now)
    {
        var sb = new StringBuilder("{\"stamp\": ").Append(F(now)).Append(", \"max_impulse\": ").Append(F(maxImpulse)).Append(", \"active\": [");
        sb.Append(string.Join(", ", active.Select(k => "\"" + k + "\""))).Append(']');
        foreach (var kv in counts) sb.Append(", \"").Append(kv.Key).Append("\": ").Append(kv.Value);
        return sb.Append('}').ToString();
    }

    string PalletJson()
    {
        var sb = new StringBuilder("{");
        for (int i = 0; i < pallets.Length; i++)
        {
            var p = pallets[i];
            Vector3 r = spawnRotationInverse * (p.deck.position - spawnPosition);
            Vector3 d = spawnRotationInverse * p.root.forward;
            double yaw = Math.Atan2(-d.x, d.z) * Mathf.Rad2Deg;   // ROS (x, y) = (Unity z, -Unity x), as RosLocationExport
            if (yaw < 0) yaw += 360.0;
            if (i > 0) sb.Append(", ");
            sb.Append('"').Append(p.name).Append("\": [").Append(F(r.z)).Append(", ").Append(F(-r.x)).Append(", ")
              .Append(F(p.root.position.y)).Append(", ").Append(yaw.ToString("0.00", CultureInfo.InvariantCulture)).Append(']');
        }
        return sb.Append('}').ToString();
    }
}
