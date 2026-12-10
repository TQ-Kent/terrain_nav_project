using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;

namespace TerrainNavigation.Kinematics
{
    /// <summary>
    /// Drives the TurtleBot3's two wheels from /cmd_vel (geometry_msgs/Twist).
    /// </summary>
    public class AGVController : MonoBehaviour
    {
        [Header("Wheel References")]
        public GameObject wheel1;  // Left wheel
        public GameObject wheel2;  // Right wheel

        [Header("Robot Parameters")]
        public float maxLinearSpeed = 2f;       // m/s
        public float maxRotationalSpeed = 1f;   // rad/s
        public float wheelRadius = 0.033f;      // meters (TB3 Waffle)
        public float trackWidth = 0.288f;       // meters (distance between wheels)
        public float forceLimit = 10f;
        public float damping = 10f;

        [Header("ROS Settings")]
        [SerializeField]
        private string m_TopicName = "cmd_vel";
        public float ROSTimeout = 0.5f;

        private ArticulationBody wA1;
        private ArticulationBody wA2;
        private ROSConnection m_ROS;
        private float lastCmdReceived = 0f;
        private float rosLinear = 0f;
        private float rosAngular = 0f;

        void Start()
        {
            if (transform.root.lossyScale != Vector3.one)
            {
                Debug.LogWarning($"AGVController: robot root scale is {transform.root.lossyScale}, not (1,1,1). " +
                                 "Wheels, speeds and odometry will be wrong by that factor; reset the Scale on the robot root.");
            }
            wA1 = wheel1.GetComponent<ArticulationBody>();
            wA2 = wheel2.GetComponent<ArticulationBody>();
            SetParameters(wA1);
            SetParameters(wA2);
            m_ROS = ROSConnection.GetOrCreateInstance();
            m_ROS.Subscribe<TwistMsg>(m_TopicName, ReceiveROSCmd);
        }

        void ReceiveROSCmd(TwistMsg cmdVel)
        {
            rosLinear = (float)cmdVel.linear.x;
            rosAngular = (float)cmdVel.angular.z;
            lastCmdReceived = Time.time;
        }

        [Tooltip("The TB3 URDF wheel inertia (~1e-5) is too small for Unity 6's solver to track a velocity drive; the wheels never spin. This overrides it.")]
        public float wheelInertia = 1e-3f;
        bool m_InertiaApplied;

        // Done in FixedUpdate (not Start) so it runs after UrdfInertial.Start() applies the URDF values.
        void ApplyWheelInertia()
        {
            if (m_InertiaApplied) return;
            m_InertiaApplied = true;
            var tensor = new Vector3(wheelInertia, wheelInertia, wheelInertia);
            wA1.inertiaTensor = tensor;
            wA2.inertiaTensor = tensor;
        }

        void FixedUpdate()
        {
            ApplyWheelInertia();
            if (Time.time - lastCmdReceived > ROSTimeout)
            {
                rosLinear = 0f;
                rosAngular = 0f;
            }
            RobotInput(rosLinear, -rosAngular);
        }

        private void SetParameters(ArticulationBody joint)
        {
            ArticulationDrive drive = joint.xDrive;
            // Unity 6 drives default to Force for prefabs serialized by older versions;
            // use a velocity drive so targetVelocity is actually tracked.
            drive.driveType = ArticulationDriveType.Velocity;
            drive.stiffness = 0f;
            drive.forceLimit = forceLimit;
            drive.damping = damping;
            joint.xDrive = drive;
        }

        private void SetSpeed(ArticulationBody joint, float radiansPerSecond)
        {
            ArticulationDrive drive = joint.xDrive;
            drive.targetVelocity = radiansPerSecond * Mathf.Rad2Deg;
            joint.xDrive = drive;
        }

        /// <summary>
        /// Converts linear + angular velocity to differential wheel speeds.
        /// </summary>
        private void RobotInput(float speed, float rotSpeed)
        {
            speed = Mathf.Clamp(speed, -maxLinearSpeed, maxLinearSpeed);
            rotSpeed = Mathf.Clamp(rotSpeed, -maxRotationalSpeed, maxRotationalSpeed);

            // Differential drive: each wheel is offset by omega * (track / 2).
            float difference = rotSpeed * trackWidth * 0.5f / wheelRadius;
            SetSpeed(wA1, speed / wheelRadius + difference);
            SetSpeed(wA2, speed / wheelRadius - difference);
            if (speed != 0f || rotSpeed != 0f)
            {
                // Articulations can fall asleep; a velocity drive target alone may not wake them.
                wA1.WakeUp();
                wA2.WakeUp();
            }
        }
    }
}
