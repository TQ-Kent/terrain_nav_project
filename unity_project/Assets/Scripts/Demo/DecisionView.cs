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
    /// Draws what the robot is doing: Nav2's plan (green), the next 2 s of the command (yellow), where each tracked
    /// mover will be in 3 s (red) and the lidar range (blue). Reads /plan and /team_controller/decision.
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
        }

        const float Lift = 0.05f;           // lines float just above the floor
        const float PredictSeconds = 3f;

        public Transform robot;
        public Decision Current = new Decision();

        LineRenderer m_Plan, m_Local, m_Lidar;
        readonly List<LineRenderer> m_Predictions = new List<LineRenderer>();
        float m_LidarRange = 3.5f;

        void Start()
        {
            m_Plan = Line("Plan", Color.green);
            m_Local = Line("Local", Color.yellow);
            m_Lidar = Line("Lidar range", new Color(0.15f, 0.5f, 0.9f));
            m_Lidar.loop = true;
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
            line.startWidth = line.endWidth = 0.06f;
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
            while (m_Predictions.Count < Current.tracks.Length) m_Predictions.Add(Line("Prediction", Color.red));
            for (var i = 0; i < m_Predictions.Count; i++)
            {
                m_Predictions[i].enabled = i < Current.tracks.Length;
                if (i >= Current.tracks.Length) continue;
                var t = Current.tracks[i];
                m_Predictions[i].positionCount = 2;
                m_Predictions[i].SetPosition(0, Point(t.x, t.y));
                m_Predictions[i].SetPosition(1, Point(t.x + t.vx * PredictSeconds, t.y + t.vy * PredictSeconds));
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
            const int points = 96;
            m_Lidar.positionCount = points;
            for (var i = 0; i < points; i++)
            {
                var a = i * 2f * Mathf.PI / points;
                m_Lidar.SetPosition(i, robot.position + new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a)) * m_LidarRange + Vector3.up * (Lift - robot.position.y));
            }
        }
    }
}
