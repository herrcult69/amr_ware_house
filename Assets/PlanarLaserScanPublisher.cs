using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Sensor;

// Attach to laser_link. Local Unity +Z is forward, +Y is up.
// Ideal instantaneous planar scan; /clock remains owned by the odometry publisher.
[DisallowMultipleComponent]
public class PlanarLaserScanPublisher : MonoBehaviour
{
    [Range(2, 1440)] public int rayCount = 19;
    [Tooltip("Degrees. 360 gives a full-circle scan with no duplicated ray at +-180.")]
    [Range(1f, 360f)] public float fieldOfView = 90f;
    [Min(0f)] public float rangeMin = 0.05f;
    [Min(0.01f)] public float rangeMax = 10f;
    [Min(1f)] public float publishHz = 10f;
    public LayerMask obstacleMask = Physics.DefaultRaycastLayers;
    [Tooltip("Gaussian range noise (m, 1 sigma) added to valid hits. 0 = ideal scan.")]
    [Min(0f)] public float rangeNoiseSigma = 0f;

    private ROSConnection ros;
    private double previousScanTime;
    private uint sequence;
    private System.Random noise;

    void Start()
    {
        if (rangeMin < 0f || rangeMax <= rangeMin || publishHz <= 0f)
        {
            Debug.LogError("[LaserScan] Require 0 <= Range Min < Range Max and Publish Hz > 0.", this);
            enabled = false;
            return;
        }
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<LaserScanMsg>("/scan");
        previousScanTime = Time.timeAsDouble;
    }

    void LateUpdate()
    {
        double now = Time.timeAsDouble;
        double elapsed = now - previousScanTime;
        if (elapsed <= 0 || elapsed < 1.0 / Math.Max(1f, publishHz)) return;
        if (rangeMin < 0f || rangeMax <= rangeMin) return;

        int count = Mathf.Clamp(rayCount, 2, 1440);
        float span = Mathf.Clamp(fieldOfView, 1f, 360f) * Mathf.Deg2Rad;
        bool fullCircle = fieldOfView >= 360f;
        float angleMin = -span / 2f;
        // Full circle: count rays at span/count so the last ray does not repeat the first.
        float angleStep = fullCircle ? span / count : span / (count - 1);
        var scan = new LaserScanMsg();
        uint seconds = (uint)Math.Floor(now);
        scan.header.seq = sequence++;
        scan.header.stamp = new TimeMsg(seconds, (uint)((now - seconds) * 1000000000.0));
        scan.header.frame_id = "laser_link";
        scan.angle_min = angleMin;
        scan.angle_max = angleMin + (count - 1) * angleStep;
        scan.angle_increment = angleStep;
        scan.time_increment = 0f; // All rays sample the same physics state.
        scan.scan_time = (float)elapsed;
        scan.range_min = rangeMin;
        scan.range_max = rangeMax;
        scan.ranges = new float[count]; // Fresh array: do not mutate an enqueued message.
        scan.intensities = new float[0];

        for (int i = 0; i < count; i++)
        {
            // Đổi góc ROS sang Unity: 
            // Rad2Deg: đổi radian sang độ.
            // Dấu -: đổi chiều quay để giữ đúng trái–phải.
            float rosAngle = angleMin + i * angleStep;
            float unityAngle = -rosAngle * Mathf.Rad2Deg;


            Vector3 direction = Quaternion.AngleAxis(unityAngle, transform.up)
                * transform.forward;
            bool detected = Physics.Raycast(transform.position, direction,
                out RaycastHit hit, rangeMax, obstacleMask, QueryTriggerInteraction.Ignore);

            // Too-close returns are invalid, not evidence of free space.
            scan.ranges[i] = !detected ? float.PositiveInfinity
                : hit.distance < rangeMin ? float.NegativeInfinity : hit.distance;
            if (detected && hit.distance >= rangeMin && rangeNoiseSigma > 0f)
                scan.ranges[i] = Mathf.Clamp(hit.distance + rangeNoiseSigma * Gaussian(), rangeMin, rangeMax);
            float drawnDistance = detected ? hit.distance : rangeMax;
            Debug.DrawRay(transform.position, direction * drawnDistance,
                detected ? Color.green : Color.red, (float)elapsed);
        }

        ros.Publish("/scan", scan);
        previousScanTime = now;
    }

    // Standard normal sample (Box-Muller); fixed seed so noisy runs are repeatable.
    float Gaussian()
    {
        if (noise == null) noise = new System.Random(12345);
        double u1 = 1.0 - noise.NextDouble(), u2 = noise.NextDouble();
        return (float)(Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2));
    }
}
