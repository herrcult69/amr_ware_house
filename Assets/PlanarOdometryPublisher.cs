using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Tf2;
using RosMessageTypes.Rosgraph;

/// <summary>
/// Lesson 1: ideal planar odometry from Unity ground-truth pose, not wheel encoders.
/// Publishes /clock; ROS /use_sim_time must be true. Assumes Unity +Z is robot forward.
/// Attach once per scene. Legacy: track moving base_link, publish base_footprint.
/// XStack: track moving drive_centre, publish drive_center (ground-projected axle).
/// Unity hierarchy names do not define ROS TF. Never track the stationary wrapper.
/// </summary>
public class PlanarOdometryPublisher : MonoBehaviour
{
    [Tooltip("Moving pose reference: legacy base_link or XStack drive_centre. Height is projected to zero.")]
    public Transform robotBase;
    public string childFrameId = "base_footprint";
    [Tooltip("Odometry topic. Mini + IMU: /wheel_odom, so the EKF owns /odom.")]
    public string odomTopic = "/odom";
    [Tooltip("Broadcast odom -> child frame on /tf. Off when another node (EKF) owns that transform.")]
    public bool publishTf = true;
    private static PlanarOdometryPublisher clockOwner;
    [Tooltip("/odom and /tf rate.")]
    [Min(1f)] public float publishHz = 50f;
    [Tooltip("/clock rate, independent of publishHz. Every ROS sim-time timer ticks on this clock, so it should be the fastest topic. Capped at the physics rate (1 / Fixed Timestep).")]
    [Min(1f)] public float clockHz = 100f;

    [Header("Wheel Odometry (optional, default off = ground truth)")]
    [Tooltip("Integrate the left/right wheel joint angles every physics step, like the robot's encoder firmware, instead of publishing the ground-truth pose. Drifts with wheel slip.")]
    public bool useWheelOdometry = false;
    [Tooltip("Left/right drive wheel joints. Empty: taken from the StackerController on this robot.")]
    public ArticulationBody leftWheel;
    public ArticulationBody rightWheel;
    [Tooltip("Wheel radius / track width (m). 0: taken from the StackerController on this robot.")]
    [Min(0f)] public float wheelRadius = 0f;
    [Min(0f)] public float trackWidth = 0f;

    [Header("Explicit odom origin (optional, default off = origin at the start pose)")]
    [Tooltip("Use the Unity pose below as the odom origin instead of the robot pose at the first physics step, so a robot teleported away from its spawn still reports its pose in the spawn-relative map frame.")]
    public bool useExplicitOrigin = false;
    public Vector3 explicitOriginPosition;
    [Tooltip("Unity yaw (deg) of the origin; ROS +x points along it.")]
    public float explicitOriginYaw;

    private double wheelX, wheelY, wheelHeading, wheelDistance, wheelTurn;
    private float previousLeftAngle, previousRightAngle;

    private double previousClockTime = double.NegativeInfinity;
    private ROSConnection ros;
    private Vector3 origin;
    private Quaternion originYaw;
    private Vector3 previousPosition;
    private float previousYaw;
    private double previousTime;
    private bool initialized;

    void OnDestroy()
    {
        if (clockOwner == this) clockOwner = null;
    }

    void Start()
    {
        if (string.IsNullOrWhiteSpace(childFrameId) || childFrameId.StartsWith("/") || childFrameId == "odom")
        {
            Debug.LogError("[Odometry] Set a nonempty child frame without a leading slash, distinct from odom.", this);
            enabled = false;
            return;
        }
        if (clockOwner != null && clockOwner != this)
        {
            Debug.LogError("[Odometry] Only one /odom, /tf and /clock publisher may run per scene.", this);
            enabled = false;
            return;
        }
        if (robotBase == null)
        {
            Debug.LogError("[Odometry] Assign the moving base_link or drive_centre to Robot Base.", this);
            enabled = false;
            return;
        }

        if (robotBase.name == "base_footprint" && robotBase.GetComponent<ArticulationBody>() == null)
        {
            Debug.LogError("[Odometry] This base_footprint is a stationary wrapper. Assign the moving pose reference instead.", this);
            enabled = false;
            return;
        }

        if (string.IsNullOrWhiteSpace(odomTopic))
        {
            Debug.LogError("[Odometry] Set a nonempty odom topic.", this);
            enabled = false;
            return;
        }

        clockOwner = this;
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<OdometryMsg>(odomTopic);
        if (publishTf) ros.RegisterPublisher<TFMessageMsg>("/tf");
        ros.RegisterPublisher<ClockMsg>("/clock");
    }

    // FixedUpdate so /clock, /odom and /tf share one time source (fixed sim time) that ticks at the physics rate
    // regardless of the render frame rate. The half-step slack keeps floating-point error from skipping a tick.
    void FixedUpdate()
    {
        double now = Time.fixedTimeAsDouble;
        double halfStep = 0.5 * Time.fixedDeltaTime;
        // Capture the actual moving link, not the stationary prefab wrapper.
        if (!initialized)
        {
            origin = useExplicitOrigin ? explicitOriginPosition : robotBase.position;
            originYaw = Quaternion.Euler(0f, useExplicitOrigin ? explicitOriginYaw : robotBase.eulerAngles.y, 0f);
            previousPosition = robotBase.position;
            previousYaw = robotBase.eulerAngles.y;
            previousTime = now;
            if (useWheelOdometry && !InitWheelOdometry())
            {
                enabled = false;
                return;
            }
            initialized = true;
            return;
        }
        if (useWheelOdometry) IntegrateWheels();

        // Clock first, on its own timer, so the clock is never behind the odom/tf stamped at the same tick.
        if (now - previousClockTime >= 1.0 / Math.Max(1f, clockHz) - halfStep)
        {
            uint clockSec = (uint)Math.Floor(now);
            ros.Publish("/clock", new ClockMsg(new TimeMsg(clockSec, (uint)((now - clockSec) * 1000000000.0))));
            previousClockTime = now;
        }

        double dt = now - previousTime;
        if (dt < 1.0 / Math.Max(1f, publishHz) - halfStep) return;

        Vector3 position = robotBase.position;
        float yaw = robotBase.eulerAngles.y;
        Vector3 relative = Quaternion.Inverse(originYaw) * (position - origin);
        // Unity: X right, Y up, Z forward. ROS: X forward, Y left, Z up.
        double heading = -Mathf.DeltaAngle(originYaw.eulerAngles.y, yaw) * Mathf.Deg2Rad;
        var rotation = new QuaternionMsg(0, 0, Math.Sin(heading / 2), Math.Cos(heading / 2));
        Vector3 bodyVelocity = Quaternion.Inverse(Quaternion.Euler(0, yaw, 0))
            * ((position - previousPosition) / (float)dt);
        double angularZ = -Mathf.DeltaAngle(previousYaw, yaw) * Mathf.Deg2Rad / dt;
        // ROS-frame pose/twist; ground truth unless the wheel-odometry option replaces them.
        double poseX = relative.z, poseY = -relative.x, linearX = bodyVelocity.z, linearY = -bodyVelocity.x;
        if (useWheelOdometry)
        {
            poseX = wheelX;
            poseY = wheelY;
            heading = wheelHeading;
            rotation = new QuaternionMsg(0, 0, Math.Sin(heading / 2), Math.Cos(heading / 2));
            linearX = wheelDistance / dt;
            linearY = 0;
            angularZ = wheelTurn / dt;
            wheelDistance = 0;
            wheelTurn = 0;
        }

        double seconds = now;
        uint sec = (uint)Math.Floor(seconds);
        var stamp = new TimeMsg(sec, (uint)((seconds - sec) * 1000000000.0));

        var odom = new OdometryMsg();
        odom.header.frame_id = "odom";
        odom.header.stamp = stamp;
        odom.child_frame_id = childFrameId;
        odom.pose.pose.position = new PointMsg(poseX, poseY, 0);
        odom.pose.pose.orientation = rotation;
        odom.twist.twist.linear = new Vector3Msg(linearX, linearY, 0);
        odom.twist.twist.angular = new Vector3Msg(0, 0, angularZ);
        // Zero covariance is intentional for this ideal ground-truth lesson only.

        var transformMessage = new TransformStampedMsg();
        transformMessage.header.frame_id = "odom";
        transformMessage.header.stamp = stamp;
        transformMessage.child_frame_id = childFrameId;
        transformMessage.transform.translation = new Vector3Msg(poseX, poseY, 0);
        transformMessage.transform.rotation = rotation;

        ros.Publish(odomTopic, odom);
        if (publishTf) ros.Publish("/tf", new TFMessageMsg(new[] { transformMessage }));
        previousPosition = position;
        previousYaw = yaw;
        previousTime = now;
    }

    // Resolve wheels and geometry for the wheel-odometry option; false (with an error) if anything is missing.
    bool InitWheelOdometry()
    {
        var controller = GetComponentInParent<StackerController>() ?? robotBase.GetComponentInParent<StackerController>();
        if (controller != null)
        {
            if (leftWheel == null) leftWheel = controller.leftWheel;
            if (rightWheel == null) rightWheel = controller.rightWheel;
            if (wheelRadius <= 0f) wheelRadius = controller.wheelRadius;
            if (trackWidth <= 0f) trackWidth = controller.trackWidth;
        }
        if (leftWheel == null || rightWheel == null || wheelRadius <= 0f || trackWidth <= 0f)
        {
            Debug.LogError("[Odometry] Wheel odometry needs both wheel joints, a wheel radius and a track width.", this);
            return false;
        }
        previousLeftAngle = leftWheel.jointPosition[0];
        previousRightAngle = rightWheel.jointPosition[0];
        wheelX = wheelY = wheelHeading = wheelDistance = wheelTurn = 0;
        if (useExplicitOrigin)
        {
            // Start the dead reckoning at the current pose in the origin frame (ROS x = Unity z, ROS y = -Unity x).
            Vector3 rel = Quaternion.Inverse(originYaw) * (robotBase.position - origin);
            wheelX = rel.z;
            wheelY = -rel.x;
            wheelHeading = -Mathf.DeltaAngle(originYaw.eulerAngles.y, robotBase.eulerAngles.y) * Mathf.Deg2Rad;
        }
        return true;
    }

    // Encoder-style dead reckoning, ROS frame (x forward, y left), started at the spawn pose like the ground truth.
    // A positive joint angle step turns the wheel forward (StackerController drives +targetVelocity for +linear.x).
    void IntegrateWheels()
    {
        float left = leftWheel.jointPosition[0], right = rightWheel.jointPosition[0];
        double dl = Mathf.DeltaAngle(previousLeftAngle * Mathf.Rad2Deg, left * Mathf.Rad2Deg) * Mathf.Deg2Rad * wheelRadius;
        double dr = Mathf.DeltaAngle(previousRightAngle * Mathf.Rad2Deg, right * Mathf.Rad2Deg) * Mathf.Deg2Rad * wheelRadius;
        previousLeftAngle = left;
        previousRightAngle = right;
        double ds = 0.5 * (dl + dr), dth = (dr - dl) / trackWidth;
        double mid = wheelHeading + 0.5 * dth;
        wheelX += ds * Math.Cos(mid);
        wheelY += ds * Math.Sin(mid);
        wheelHeading = Math.Atan2(Math.Sin(wheelHeading + dth), Math.Cos(wheelHeading + dth));
        wheelDistance += ds;
        wheelTurn += dth;
    }
}
