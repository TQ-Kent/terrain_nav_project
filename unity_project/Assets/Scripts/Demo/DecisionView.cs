using System;
using System.Collections.Generic;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Std;
using TerrainNavigation.Scenarios;
using TerrainNavigation.Sensors;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace TerrainNavigation.Demo
{
    /// <summary>
    /// Draws what the robot believes: Nav2's plan (green), the next seconds of driving (yellow), the lidar range (blue),
    /// its own body and the radius it keeps free of movers (colour of the mode), and each mover it tracks at the size it
    /// estimates, with a paler circle where the mover will be in 2 s (red: the one that caused the mode, orange: others).
    /// Reads /plan and /team_controller/decision.
    /// </summary>
    public class DecisionView : MonoBehaviour
    {
        [Serializable] public class Track { public float x, y, vx, vy, r; }
        [Serializable]
        public class Decision
        {
            public string mode = "";
            public string trigger = "";
            public float v, w;
            public float[] local = new float[0];     // x0, y0, x1, y1, ... in ROS map coordinates
            public Track[] tracks = new Track[0];
            public int cause = -1;                   // index in tracks of the mover behind the mode, -1 = none
            public float mover_radius;
        }

        public static readonly Color Cause = new Color(0.9f, 0.1f, 0.1f), Other = new Color(1f, 0.55f, 0f);
        const float Lift = 1.2f;            // above the obstacles (1 m), or a mover would hide the circle around it
        const float PredictSeconds = 2f;
        const float SlowestMover = 0.12f;   // m/s, AdaptiveHybrid ignores slower ones
        const float Front = 0.069f, Rear = 0.197f, HalfWidth = 0.153f;   // the body around the axle, as in scenario.py

        public Transform robot;
        public Decision Current = new Decision();

        LineRenderer m_Plan, m_Local, m_Lidar, m_Body, m_Safety;
        readonly List<LineRenderer> m_Movers = new List<LineRenderer>();   // three per track: now, in 2 s, the way there
        float m_LidarRange = 3.5f;

        void Start()
        {
            m_Plan = Line("Plan", Color.green);
            m_Local = Line("Local", Color.yellow);
            m_Lidar = Line("Lidar range", new Color(0.15f, 0.5f, 0.9f));
            m_Body = Line("Body", Color.gray);
            m_Body.loop = true;
            m_Body.positionCount = 4;
            m_Safety = Line("Safety radius", Color.gray);
            var sensor = robot.GetComponentInChildren<LaserScanSensor>();
            if (sensor != null) m_LidarRange = sensor.RangeMetersMax;
            var ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<PathMsg>("/plan", OnPlan);
            ros.Subscribe<StringMsg>("/team_controller/decision", OnDecision);
            ros.Subscribe<PoseStampedMsg>("/demo/goal", OnGoal);
        }

        LineRenderer Line(string name, Color color)
        {
            var line = new GameObject(name).AddComponent<LineRenderer>();
            line.transform.SetParent(transform);
            line.material = new Material(Shader.Find("Sprites/Default"));
            line.startColor = line.endColor = color;
            line.startWidth = line.endWidth = 0.04f;
            return line;
        }

        static Vector3 Point(double rosX, double rosY) => ScenarioLoader.ToUnity((float)rosX, (float)rosY, Lift);

        void OnPlan(PathMsg plan)
        {
            m_Plan.positionCount = plan.poses.Length;
            for (var i = 0; i < plan.poses.Length; i++)
                m_Plan.SetPosition(i, Point(plan.poses[i].pose.position.x, plan.poses[i].pose.position.y));
        }

        void OnDecision(StringMsg message)
        {
            Current = JsonUtility.FromJson<Decision>(message.data);
            m_Local.positionCount = Current.local.Length / 2;
            for (var i = 0; i < m_Local.positionCount; i++)
                m_Local.SetPosition(i, Point(Current.local[2 * i], Current.local[2 * i + 1]));
            while (m_Movers.Count < 3 * Current.tracks.Length) m_Movers.Add(Line("Mover", Other));
            for (var i = 0; i < m_Movers.Count; i++)
            {
                var t = i / 3 < Current.tracks.Length ? Current.tracks[i / 3] : null;
                var line = m_Movers[i];
                line.enabled = t != null && new Vector2(t.vx, t.vy).magnitude > SlowestMover;
                if (!line.enabled) continue;
                var color = i / 3 == Current.cause ? Cause : Other;
                if (i % 3 > 0) color.a = 0.45f;
                line.startColor = line.endColor = color;
                var now = Point(t.x, t.y);
                var later = Point(t.x + t.vx * PredictSeconds, t.y + t.vy * PredictSeconds);
                if (i % 3 == 0) Circle(line, now, t.r);
                else if (i % 3 == 1) Circle(line, later, t.r);
                else { line.loop = false; line.positionCount = 2; line.SetPosition(0, now); line.SetPosition(1, later); }
            }
        }

        static void Circle(LineRenderer line, Vector3 centre, float radius)
        {
            const int points = 64;
            line.loop = true;
            line.positionCount = points;
            for (var i = 0; i < points; i++)
            {
                var a = i * 2f * Mathf.PI / points;
                line.SetPosition(i, centre + new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a)) * radius);
            }
        }

        // The Goal disc is made by ScenarioLoader; here it only follows the goals auto_goal picks.
        static void OnGoal(PoseStampedMsg goal)
        {
            var disc = GameObject.Find("Goal");
            if (disc != null) disc.transform.position = ScenarioLoader.ToUnity((float)goal.pose.position.x, (float)goal.pose.position.y, 0.005f);
        }

        void Update()
        {
            var centre = new Vector3(robot.position.x, Lift, robot.position.z);
            Circle(m_Lidar, centre, m_LidarRange);
            Circle(m_Safety, centre, Current.mover_radius);
            var heading = Quaternion.Euler(0f, robot.eulerAngles.y, 0f);   // Unity z is forward, x is right
            m_Body.SetPosition(0, centre + heading * new Vector3(-HalfWidth, 0f, Front));
            m_Body.SetPosition(1, centre + heading * new Vector3(HalfWidth, 0f, Front));
            m_Body.SetPosition(2, centre + heading * new Vector3(HalfWidth, 0f, -Rear));
            m_Body.SetPosition(3, centre + heading * new Vector3(-HalfWidth, 0f, -Rear));
            m_Body.startColor = m_Body.endColor = m_Safety.startColor = m_Safety.endColor = DemoHud.ModeColor(Current.mode);
        }
    }
}
