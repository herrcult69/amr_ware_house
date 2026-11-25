using UnityEngine;

/// <summary>
/// Walks a kinematic Rigidbody back and forth between its start position and start + pathEnd at constant speed,
/// pausing at each end. The two leg transforms swing in opposite phase so the lidar sees a real two-leg gait.
/// Obstacle only: it is seen through /scan, no ROS-TCP topic involved.
/// </summary>
[RequireComponent(typeof(Rigidbody))]
public class HumanWalker : MonoBehaviour
{
    [Tooltip("Path end relative to the start position, world axes (m).")]
    public Vector3 pathEnd = new Vector3(4f, 0f, 0f);
    public float speed = 1.0f;          // m/s
    public float pauseTime = 1.0f;      // s at each end

    [Header("Gait")]
    public Transform legLeft;
    public Transform legRight;
    public float legSwing = 0.25f;      // +/- m along the walking direction
    public float strideHz = 1.0f;       // full gait cycles per second

    [Header("Yield (off by default)")]
    [Tooltip("Stop before touching anything in the walking direction, wait, then resume once the path stays clear.")]
    public bool yieldToObstacles = false;
    [Tooltip("Gap (m) between the body and the obstacle ahead at which the walker stops.")]
    public float yieldClearance = 0.02f;
    [Tooltip("The path must stay clear this long (s) before the walker resumes.")]
    public float yieldResumeDelay = 1.0f;
    [Tooltip("Still blocked after this long (s): turn round and walk back to the other end, as a person would. 0 = wait forever.")]
    public float yieldTurnBackAfter = 3.0f;
    [Tooltip("Lateral skin (m) added to the body radius for the check, so a grazing contact also counts as a touch.")]
    public float yieldSkin = 0.002f;
    public LayerMask yieldMask = ~0;
    public int YieldCount { get; private set; }   // number of stops so far (diagnostics)
    public bool Yielding { get; private set; }

    Rigidbody rb;
    Vector3 a, b;
    bool towardB = true;
    float pauseLeft;
    float gaitPhase;
    Vector3 legLeftRest, legRightRest;
    float clearFor, yieldStart;
    string blocker = "";
    CapsuleCollider body;

    void Awake()
    {
        rb = GetComponent<Rigidbody>();
        rb.isKinematic = true;
        a = transform.position;
        b = a + pathEnd;
        if (legLeft) legLeftRest = legLeft.localPosition;
        if (legRight) legRightRest = legRight.localPosition;
        body = GetComponentInChildren<CapsuleCollider>();
        Face(b - a);
    }

    void FixedUpdate()
    {
        float dt = Time.fixedDeltaTime;
        if (pauseLeft > 0f)
        {
            pauseLeft -= dt;
            SwingLegs(false);
            return;
        }

        Vector3 target = towardB ? b : a;
        Vector3 pos = rb.position;
        if (yieldToObstacles && body != null)
        {
            if (PathBlocked(target - pos, speed * dt))
            {
                if (!Yielding) { YieldCount++; yieldStart = Time.time; Debug.Log("[HumanWalker] " + name + " yields at " + pos.ToString("F3") + " for " + blocker); }
                Yielding = true;
                clearFor = 0f;
                SwingLegs(false);
                if (yieldTurnBackAfter > 0f && Time.time - yieldStart >= yieldTurnBackAfter)
                {
                    // Deadlock breaker (the robot may be waiting for us too): head for the other end instead.
                    towardB = !towardB;
                    Face((towardB ? b : a) - pos);
                    Yielding = false;
                    Debug.Log("[HumanWalker] " + name + " turns back after " + (Time.time - yieldStart).ToString("F1") + " s");
                }
                return;
            }
            if (Yielding)
            {
                clearFor += dt;
                if (clearFor < yieldResumeDelay) { SwingLegs(false); return; }
                Yielding = false;
                Debug.Log("[HumanWalker] " + name + " resumes after " + (Time.time - yieldStart).ToString("F1") + " s");
            }
        }
        Vector3 step = Vector3.MoveTowards(pos, target, speed * dt);
        rb.MovePosition(step);
        gaitPhase += strideHz * dt;
        SwingLegs(true);

        if ((target - step).sqrMagnitude < 1e-6f)
        {
            towardB = !towardB;
            pauseLeft = pauseTime;
            Face((towardB ? b : a) - target);
        }
    }

    /// <summary>
    /// True if the body capsule, moved <paramref name="step"/> + yieldClearance along <paramref name="dir"/>, would touch
    /// another collider, or already touches one that lies ahead. Casts start 5 mm above the body bottom (floor).
    /// </summary>
    public bool PathBlocked(Vector3 dir, float step)
    {
        if (body == null) body = GetComponentInChildren<CapsuleCollider>();
        dir.y = 0f;
        if (body == null || dir.sqrMagnitude < 1e-9f) return false;
        dir.Normalize();
        Transform t = body.transform;
        Vector3 s = t.lossyScale;
        float r = body.radius * Mathf.Max(Mathf.Abs(s.x), Mathf.Abs(s.z));
        float half = Mathf.Max(body.height * Mathf.Abs(s.y) / 2f, r);
        Vector3 c = t.TransformPoint(body.center);
        Vector3 up = t.up;
        const float floorGap = 0.005f;
        float rr = Mathf.Max(0.001f, Mathf.Min(r, half - floorGap / 2f)) + Mathf.Max(0f, yieldSkin);
        Vector3 top = c + up * (half - rr), bottom = c - up * (half - rr - floorGap);   // bottom stays 5 mm above the floor
        foreach (var hit in Physics.CapsuleCastAll(top, bottom, rr, dir, step + yieldClearance, yieldMask, QueryTriggerInteraction.Ignore))
        {
            if (hit.collider.transform.IsChildOf(transform)) continue;
            blocker = hit.collider.transform.parent != null ? hit.collider.transform.parent.name + "/" + hit.collider.name : hit.collider.name;
            blocker += " (" + hit.distance.ToString("F3") + " m)";
            if (hit.distance > 0f) return true;
            // Overlapping at the start (already touching, e.g. the robot drove into us): blocked only if it lies clearly
            // ahead, so a walker touched from the side or from behind can step away along its path instead of
            // freezing. Something whose edge pokes into the path ahead is caught above by the sweep (distance > 0).
            Vector3 q = hit.collider.ClosestPoint(c);
            if (Vector3.Dot(q - c, dir) > 0.25f * r) return true;
        }
        return false;
    }

    void Face(Vector3 dir)
    {
        dir.y = 0f;
        if (dir.sqrMagnitude < 1e-6f) return;
        // Snap while paused (or at start): the legs then swing along the new walking direction.
        transform.rotation = Quaternion.LookRotation(dir.normalized, Vector3.up);
    }

    void SwingLegs(bool walking)
    {
        // Legs are children of the root, which faces the walking direction, so local z is the walking direction.
        float s = walking ? Mathf.Sin(gaitPhase * 2f * Mathf.PI) * legSwing : 0f;
        if (legLeft) legLeft.localPosition = legLeftRest + new Vector3(0f, 0f, s);
        if (legRight) legRight.localPosition = legRightRest + new Vector3(0f, 0f, -s);
    }

    void OnDrawGizmos()
    {
        Vector3 from = Application.isPlaying ? a : transform.position;
        Vector3 to = Application.isPlaying ? b : transform.position + pathEnd;
        Gizmos.color = Color.yellow;
        Gizmos.DrawLine(from, to);
        Gizmos.DrawWireSphere(from, 0.1f);
        Gizmos.DrawWireSphere(to, 0.1f);
    }
}
