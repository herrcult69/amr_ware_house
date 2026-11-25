using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

/// <summary>
/// XStack Mini firmware stand-in: the two status topics the ESP32 publishes besides /odom.
/// /lift_state  std_msgs/Float32, fork travel q from the bottom (m) = fork_carriage prismatic joint position, 10 Hz.
/// /base_status std_msgs/Float32MultiArray, data = [battery_V, estop (0/1), lift_homed (0/1)], 2 Hz, fixed fake values.
/// Attach once to the mini robot root (next to StackerController). Runs on fixed sim time like /odom.
/// </summary>
[DisallowMultipleComponent]
public class MiniStatusPublisher : MonoBehaviour
{
    [Tooltip("Lift joint. Empty: taken from the StackerController on this robot.")]
    public ArticulationBody forkCarriage;
    public string liftStateTopic = "/lift_state";
    public string baseStatusTopic = "/base_status";
    [Min(0.1f)] public float liftStateHz = 10f;
    [Min(0.1f)] public float baseStatusHz = 2f;

    [Header("Fake /base_status values")]
    public float batteryVoltage = 7.8f;
    public bool estop = false;
    public bool liftHomed = true;

    private ROSConnection ros;
    private double nextLift, nextStatus;

    void Start()
    {
        if (forkCarriage == null)
        {
            var controller = GetComponentInParent<StackerController>();
            if (controller != null) forkCarriage = controller.forkCarriage;
        }
        if (forkCarriage == null)
        {
            Debug.LogError("[MiniStatus] No fork_carriage ArticulationBody; assign Fork Carriage.", this);
            enabled = false;
            return;
        }
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<Float32Msg>(liftStateTopic);
        ros.RegisterPublisher<Float32MultiArrayMsg>(baseStatusTopic);
    }

    void FixedUpdate()
    {
        double now = Time.fixedTimeAsDouble;
        double halfStep = 0.5 * Time.fixedDeltaTime;
        if (now >= nextLift - halfStep)
        {
            ros.Publish(liftStateTopic, new Float32Msg(forkCarriage.jointPosition[0]));
            nextLift = now + 1.0 / liftStateHz;
        }
        if (now >= nextStatus - halfStep)
        {
            var data = new[] { batteryVoltage, estop ? 1f : 0f, liftHomed ? 1f : 0f };
            ros.Publish(baseStatusTopic, new Float32MultiArrayMsg(new MultiArrayLayoutMsg(), data));
            nextStatus = now + 1.0 / baseStatusHz;
        }
    }
}
