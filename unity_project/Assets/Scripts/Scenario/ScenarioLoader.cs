using System;
using System.IO;
using UnityEngine;

namespace TerrainNavigation.Scenarios
{
    /// <summary>
    /// Builds the obstacles of a scenario file when Play starts. The Python simulator reads the same file
    /// (terrain_nav_bringup/scenario.py), in ROS map coordinates: Unity x = -ros_y, Unity z = ros_x.
    /// File: -scenario &lt;path&gt; on the command line, else the path in Logs/scenario.txt, else `defaultScenario`.
    /// </summary>
    public class ScenarioLoader : MonoBehaviour
    {
        [Serializable] public class Box { public float x, y, w, h; }
        [Serializable] public class Circle { public float x, y, r; }
        [Serializable] public class Mover { public float r, x0, y0, x1, y1, speed, t0; }
        [Serializable] public class Point { public float x, y; }
        [Serializable] public class Bounds2D { public float x_min, x_max, y_min, y_max; }
        [Serializable]
        public class Data
        {
            public string about;
            public Point goal;
            public Bounds2D bounds;
            public Box[] boxes = new Box[0];
            public Circle[] circles = new Circle[0];
            public Circle[] unmapped = new Circle[0];   // not in Nav2's map, only the lidar sees them
            public Mover[] movers = new Mover[0];
        }

        public const float PanelWidth = 260f;   // pixels on the left that the demo panel uses; the map is drawn beside it
        const float Height = 1f;
        const float MoveThreshold = 0.05f;   // movers start once the robot has travelled this far

        public string defaultScenario = "../ros2_ws/src/terrain_nav_bringup/scenarios/normal.json";
        public ArticulationBody robot;
        public Material obstacleMaterial;
        public Material moverMaterial;

        Data m_Data;
        public string Title { get; private set; } = "";   // the map's name, shown in the demo panel
        Rigidbody[] m_Movers;
        Vector3 m_Start;
        Quaternion m_StartRotation;
        float m_MovingSince = -1f;

        public static Vector3 ToUnity(float rosX, float rosY, float height) => new Vector3(-rosY, height, rosX);

        /// <summary>Same back-and-forth motion as mover_position() in scenario.py.</summary>
        public static Vector2 MoverPosition(Mover m, float t)
        {
            var a = new Vector2(m.x0, m.y0);
            var b = new Vector2(m.x1, m.y1);
            var length = Vector2.Distance(a, b);
            if (length == 0f) return a;
            var d = Mathf.Repeat((Mathf.Max(t, 0f) + m.t0) * m.speed, 2f * length);
            return Vector2.Lerp(a, b, (d <= length ? d : 2f * length - d) / length);
        }

        static string ScenarioPath(string fallback)
        {
            var args = Environment.GetCommandLineArgs();
            var i = Array.IndexOf(args, "-scenario");
            if (i >= 0 && i + 1 < args.Length) return args[i + 1];
            if (File.Exists("Logs/scenario.txt")) return File.ReadAllText("Logs/scenario.txt").Trim();
            return fallback;
        }

        void Start()
        {
            var path = ScenarioPath(defaultScenario);
            m_Data = JsonUtility.FromJson<Data>(File.ReadAllText(path));
            Debug.Log($"ScenarioLoader: {Path.GetFullPath(path)}");
            Title = Path.GetFileNameWithoutExtension(path);

            foreach (var b in m_Data.boxes)
            {
                var go = Make(PrimitiveType.Cube, "Box", ToUnity(b.x, b.y, Height / 2f), obstacleMaterial);
                go.transform.localScale = new Vector3(b.h, Height, b.w);
            }
            foreach (var c in m_Data.circles) Cylinder("Pole", c.x, c.y, c.r, obstacleMaterial);
            foreach (var c in m_Data.unmapped) Paint(Cylinder("Unmapped", c.x, c.y, c.r, obstacleMaterial), Color.red);
            m_Movers = new Rigidbody[m_Data.movers.Length];
            for (var i = 0; i < m_Movers.Length; i++)
            {
                var m = m_Data.movers[i];
                var p = MoverPosition(m, 0f);
                m_Movers[i] = Cylinder("Mover", p.x, p.y, m.r, moverMaterial).AddComponent<Rigidbody>();
                m_Movers[i].isKinematic = true;
                Track(m);
            }

            var goal = Make(PrimitiveType.Cylinder, "Goal", ToUnity(m_Data.goal.x, m_Data.goal.y, 0.005f), moverMaterial);
            DestroyImmediate(goal.GetComponent<Collider>());   // the lidar must not see it
            goal.transform.localScale = new Vector3(0.5f, 0.005f, 0.5f);
            Paint(goal, new Color(0.1f, 0.8f, 0.2f));
            if (robot != null) { m_Start = robot.transform.position; m_StartRotation = robot.transform.rotation; }
            FitGround(m_Data.bounds);
            FrameCamera(m_Data.bounds);
        }

        static void Paint(GameObject go, Color color) => go.GetComponent<Renderer>().material.color = color;

        // A flat line on the floor showing where a mover travels.
        void Track(Mover m)
        {
            var from = ToUnity(m.x0, m.y0, 0.005f);
            var to = ToUnity(m.x1, m.y1, 0.005f);
            if (from == to) return;
            var line = Make(PrimitiveType.Cube, "Track", (from + to) / 2f, moverMaterial);
            DestroyImmediate(line.GetComponent<Collider>());   // the lidar must not see it
            line.transform.rotation = Quaternion.LookRotation(to - from);
            line.transform.localScale = new Vector3(0.05f, 0.005f, Vector3.Distance(from, to));
        }

        // The floor in the scene is 30 x 30 m around the start; long maps would let the robot drive off it.
        static void FitGround(Bounds2D b)
        {
            var ground = GameObject.Find("Ground");
            if (ground == null) return;
            ground.transform.position = ToUnity((b.x_min + b.x_max) / 2f, (b.y_min + b.y_max) / 2f, 0f);
            // a Unity plane is 10 x 10 m at scale 1
            ground.transform.localScale = new Vector3((b.y_max - b.y_min) / 10f + 1f, 1f, (b.x_max - b.x_min) / 10f + 1f);
        }

        // Fits the top-down camera to the map, which differs in size between scenarios. The robot drives left to right.
        static void FrameCamera(Bounds2D b)
        {
            var camera = Camera.main;
            if (camera == null || !camera.orthographic) return;
            var panel = Mathf.Min(PanelWidth / Screen.width, 0.5f);
            camera.rect = new Rect(panel, 0f, 1f - panel, 1f);
            var centre = ToUnity((b.x_min + b.x_max) / 2f, (b.y_min + b.y_max) / 2f, camera.transform.position.y);
            camera.transform.SetPositionAndRotation(centre, Quaternion.Euler(90f, -90f, 0f));
            camera.orthographicSize = Mathf.Max((b.y_max - b.y_min) / 2f, (b.x_max - b.x_min) / 2f / camera.aspect) + 0.4f;
        }

        GameObject Make(PrimitiveType type, string name, Vector3 position, Material material)
        {
            var go = GameObject.CreatePrimitive(type);
            go.name = name;
            go.transform.SetParent(transform);
            go.transform.position = position;
            if (material != null) go.GetComponent<Renderer>().sharedMaterial = material;
            return go;
        }

        // Centred on the floor and 2 m tall, so the lidar meets the straight side of the capsule collider.
        GameObject Cylinder(string name, float x, float y, float r, Material material)
        {
            var go = Make(PrimitiveType.Cylinder, name, ToUnity(x, y, 0f), material);
            go.transform.localScale = new Vector3(2f * r, Height, 2f * r);
            return go;
        }

        /// <summary>Puts the robot back at the start and the movers back at their first points; they move again once the robot does.</summary>
        public void Restart()
        {
            robot.TeleportRoot(m_Start, m_StartRotation);
            robot.linearVelocity = robot.angularVelocity = Vector3.zero;
            m_MovingSince = -1f;
            for (var i = 0; i < m_Movers.Length; i++)
            {
                var p = MoverPosition(m_Data.movers[i], 0f);
                m_Movers[i].position = ToUnity(p.x, p.y, 0f);
            }
        }

        void FixedUpdate()
        {
            if (m_Movers == null || robot == null) return;
            if (m_MovingSince < 0f)
            {
                var d = robot.transform.position - m_Start;
                if (new Vector2(d.x, d.z).magnitude <= MoveThreshold) return;
                m_MovingSince = Time.fixedTime;
            }
            for (var i = 0; i < m_Movers.Length; i++)
            {
                var p = MoverPosition(m_Data.movers[i], Time.fixedTime - m_MovingSince);
                m_Movers[i].MovePosition(ToUnity(p.x, p.y, 0f));
            }
        }
    }
}
