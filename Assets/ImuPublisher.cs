using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

/// <summary>
/// Simulated gyro + accelerometer on the moving robot link. Publishes sensor_msgs/Imu on /imu (frame imu_link),
/// stamped with Time.fixedTimeAsDouble: the same fixed sim time PlanarOdometryPublisher sends on /clock.
/// Orientation is not estimated (orientation_covariance[0] = -1). Gyro noise: white noise, residual bias left after
/// startup calibration, bias random walk, scale-factor error. Seeded, so runs are repeatable.
/// </summary>
public class ImuPublisher : MonoBehaviour
{
    public enum NoisePreset { Calibrated, Pessimistic, Custom, Off }

    [Tooltip("Moving robot link (legacy base_link or XStack drive_centre) with an ArticulationBody.")]
    public ArticulationBody body;
    public string topic = "/imu";
    public string frameId = "imu_link";
    [Tooltip("Publish rate. Capped at the physics rate (1 / Fixed Timestep).")]
    [Min(1f)] public float publishHz = 100f;
    [Tooltip("Add +g on ROS z like a real accelerometer (REP-145). Off: gravity-free linear acceleration.")]
    public bool includeGravity = true;

    [Header("Gyro noise (Calibrated / Pessimistic overwrite the fields below; Custom keeps them)")]
    public NoisePreset preset = NoisePreset.Calibrated;
    [Tooltip("Angle random walk, deg/s/sqrt(Hz). Per-sample std = value / sqrt(dt).")]
    [Min(0f)] public float whiteNoise = 0.005f;
    [Tooltip("Bias left after startup calibration, deg/s. Constant per run, sign from the seed.")]
    [Min(0f)] public float residualBias = 0.01f;
    [Tooltip("Bias random walk, deg/s/sqrt(s).")]
    [Min(0f)] public float biasRandomWalk = 0.0001f;
    [Tooltip("Scale-factor error, %. Measured rate = (1 + value/100) * true rate.")]
    [Min(0f)] public float scaleFactorError = 0.1f;
    public int seed = 12345;
    [Tooltip("Accelerometer std, m/s^2 (only feeds the covariance; the finite-difference accel is not noised).")]
    [Min(0f)] public float accelStd = 0.05f;
    [Tooltip("Transform whose real rotation the gyro measures (the ground-truth pose link). Empty: Body.")]
    public Transform poseReference;

    private ROSConnection ros;
    private ImuGyroNoise noise;
    private Vector3 previousVelocity;
    private Quaternion previousRotation;
    private GyroVector3d rotationSum;   // body-frame rotation vector (Unity, rad) done since the last publish
    private double previousTime;
    private bool initialized;

    void OnValidate() => ApplyPreset();

    void ApplyPreset()
    {
        switch (preset)
        {
            case NoisePreset.Calibrated:
                whiteNoise = 0.005f; residualBias = 0.01f; biasRandomWalk = 0.0001f; scaleFactorError = 0.1f; break;
            case NoisePreset.Pessimistic:
                whiteNoise = 0.005f; residualBias = 0.05f; biasRandomWalk = 0.001f; scaleFactorError = 0.5f; break;
            case NoisePreset.Off:
                whiteNoise = 0f; residualBias = 0f; biasRandomWalk = 0f; scaleFactorError = 0f; break;
        }
    }

    void Start()
    {
        if (body == null)
        {
            Debug.LogError("[IMU] Assign the moving robot ArticulationBody to Body.", this);
            enabled = false;
            return;
        }
        if (string.IsNullOrWhiteSpace(frameId) || frameId.StartsWith("/"))
        {
            Debug.LogError("[IMU] Set a nonempty frame id without a leading slash.", this);
            enabled = false;
            return;
        }
        ApplyPreset();
        if (preset == NoisePreset.Off)
            Debug.LogWarning("[IMU] Noise preset Off: ideal gyro, debug only.", this);
        if (1.0 / publishHz < Time.fixedDeltaTime - 1e-6)
            Debug.LogWarning($"[IMU] {publishHz} Hz is above the physics rate {1.0 / Time.fixedDeltaTime:F0} Hz; publishing every step.", this);
        noise = new ImuGyroNoise(seed, whiteNoise, residualBias, biasRandomWalk, scaleFactorError);
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<ImuMsg>(topic);
        if (poseReference == null) poseReference = body.transform;
    }

    // Body-frame rotation vector of q_prev^-1 * q_now, in double (small-angle safe: 2 atan2(|v|, w) * v / |v|).
    static GyroVector3d RotationVector(Quaternion previous, Quaternion current)
    {
        Quaternion d = Quaternion.Inverse(previous) * current;
        double x = d.x, y = d.y, z = d.z, w = d.w;
        if (w < 0) { x = -x; y = -y; z = -z; w = -w; }
        double n = Math.Sqrt(x * x + y * y + z * z);
        double k = n < 1e-12 ? 2.0 : 2.0 * Math.Atan2(n, w) / n;
        return new GyroVector3d(k * x, k * y, k * z);
    }

    // FixedUpdate + fixed sim time: same time source and half-step slack as PlanarOdometryPublisher's /clock.
    void FixedUpdate()
    {
        double now = Time.fixedTimeAsDouble;
        if (!initialized)
        {
            previousVelocity = body.velocity;
            previousRotation = poseReference.rotation;
            previousTime = now;
            initialized = true;
            return;
        }
        // True rate = rotation the pose really did (not the solver's angularVelocity, which runs ~3 % high in
        // skid turns): sum every physics step's delta rotation, average over the publish interval.
        Quaternion rotation = poseReference.rotation;
        rotationSum += RotationVector(previousRotation, rotation);
        previousRotation = rotation;
        double dt = now - previousTime;
        if (dt < 1.0 / Math.Max(1f, publishHz) - 0.5 * Time.fixedDeltaTime) return;

        // World -> body (Unity), then Unity (X right, Y up, Z fwd, left-handed) -> ROS (X fwd, Y left, Z up).
        // Vectors: ros = (u.z, -u.x, u.y). Angular velocity is a pseudovector, so the handedness flip negates it:
        // ros_w = (-u.z, u.x, -u.y); ROS yaw rate = -Unity y rate, matching PlanarOdometryPublisher's angularZ.
        Quaternion toBody = Quaternion.Inverse(body.transform.rotation);
        GyroVector3d w = rotationSum * (1.0 / dt);
        rotationSum = default;
        Vector3 velocity = body.velocity;
        Vector3 a = toBody * ((velocity - previousVelocity) / (float)dt);
        if (includeGravity) a -= toBody * Physics.gravity;

        double wx = noise.Apply(0, -w.z, dt), wy = noise.Apply(1, w.x, dt), wz = noise.Apply(2, -w.y, dt);
        double gyroVar = noise.RateVariance(dt);
        double accelVar = accelStd * accelStd;

        uint sec = (uint)Math.Floor(now);
        var msg = new ImuMsg
        {
            header = new HeaderMsg { frame_id = frameId, stamp = new TimeMsg(sec, (uint)((now - sec) * 1000000000.0)) },
            orientation = new QuaternionMsg(0, 0, 0, 1),
            orientation_covariance = new double[] { -1, 0, 0, 0, 0, 0, 0, 0, 0 },
            angular_velocity = new Vector3Msg(wx, wy, wz),
            angular_velocity_covariance = new double[] { gyroVar, 0, 0, 0, gyroVar, 0, 0, 0, gyroVar },
            linear_acceleration = new Vector3Msg(a.z, -a.x, a.y),
            linear_acceleration_covariance = new double[] { accelVar, 0, 0, 0, accelVar, 0, 0, 0, accelVar },
        };
        ros.Publish(topic, msg);
        previousVelocity = velocity;
        previousTime = now;
    }
}

public struct GyroVector3d
{
    public double x, y, z;
    public GyroVector3d(double x, double y, double z) { this.x = x; this.y = y; this.z = z; }
    public static GyroVector3d operator +(GyroVector3d a, GyroVector3d b) => new GyroVector3d(a.x + b.x, a.y + b.y, a.z + b.z);
    public static GyroVector3d operator *(GyroVector3d a, double k) => new GyroVector3d(a.x * k, a.y * k, a.z * k);
}

/// <summary>Per-axis gyro error model, rad/s in and out. Pure C#, so it can be tested without a scene.</summary>
public class ImuGyroNoise
{
    private readonly System.Random rng;
    private readonly double white, walk, scale;
    private readonly double[] bias = new double[3];
    private readonly double residual;

    public ImuGyroNoise(int seed, double whiteDegPerSecRootHz, double residualBiasDegPerSec,
        double biasWalkDegPerSecRootSec, double scaleErrorPercent)
    {
        rng = new System.Random(seed);
        white = whiteDegPerSecRootHz * Math.PI / 180.0;
        residual = residualBiasDegPerSec * Math.PI / 180.0;
        walk = biasWalkDegPerSecRootSec * Math.PI / 180.0;
        scale = scaleErrorPercent / 100.0;
        for (int i = 0; i < 3; i++) bias[i] = (rng.NextDouble() < 0.5 ? -1 : 1) * residual;
    }

    public double Bias(int axis) => bias[axis];

    // measured = (1 + scale) * true + bias + white; the bias then takes one random-walk step.
    public double Apply(int axis, double trueRate, double dt)
    {
        double measured = (1 + scale) * trueRate + bias[axis] + white / Math.Sqrt(dt) * Gaussian();
        bias[axis] += walk * Math.Sqrt(dt) * Gaussian();
        return measured;
    }

    // Per-sample white noise variance plus the residual bias, (rad/s)^2. Never zero, so the EKF stays sane.
    public double RateVariance(double dt) => Math.Max(white * white / dt + residual * residual, 1e-8);

    private double Gaussian()
    {
        double u1 = 1.0 - rng.NextDouble(), u2 = rng.NextDouble();
        return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
    }
}
