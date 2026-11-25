using UnityEngine;

/// <summary>
/// Added at runtime by MiniGroundTruthMonitor to every ArticulationBody of the robot. Unity delivers
/// OnCollision* messages to the GameObject that owns the ArticulationBody (also for static colliders,
/// which never get their own callbacks), so this is the one place every robot contact shows up.
/// </summary>
[DisallowMultipleComponent]
public class MiniContactRelay : MonoBehaviour
{
    [HideInInspector] public MiniGroundTruthMonitor monitor;

    void OnCollisionEnter(Collision collision) { if (monitor != null) monitor.Report(collision, true); }
    void OnCollisionStay(Collision collision) { if (monitor != null) monitor.Report(collision, false); }
}
