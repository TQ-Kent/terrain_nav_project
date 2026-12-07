using System.Collections.Generic;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace TerrainNavigation.Tools
{
    /// <summary>
    /// Shows the CBBA task points on the ground so the run can be followed in the Game/Scene view.
    /// ROS (terrain_multirobot task_publisher) publishes /cbba/task_markers as a JSON string:
    /// {"tasks":[{"id":0,"x":4.0,"y":-2.0,"done":false,"robot":-1}, ...]} in the ROS map frame.
    /// Orange = open, green = done (the label shows which robot finished it). Markers have no collider,
    /// so the lidar ignores them.
    /// </summary>
    public class TaskMarkerDisplay : MonoBehaviour
    {
        public string topic = "/cbba/task_markers";
        public float radius = 0.45f;

        [System.Serializable] class TaskInfo { public int id; public float x; public float y; public bool done; public int robot; }
        [System.Serializable] class TaskInfoList { public TaskInfo[] tasks; }

        class Marker { public GameObject disc; public TextMesh label; public Material material; }

        readonly Dictionary<int, Marker> m_Markers = new Dictionary<int, Marker>();
        string m_Pending;
        Font m_Font;

        void Start()
        {
            m_Font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>(topic, msg => m_Pending = msg.data);
        }

        void Update()
        {
            if (m_Pending == null) return;
            var json = m_Pending;
            m_Pending = null;
            TaskInfoList list;
            try { list = JsonUtility.FromJson<TaskInfoList>(json); }
            catch (System.Exception e) { Debug.LogWarning($"TaskMarkerDisplay: bad JSON ({e.Message})"); return; }
            if (list == null || list.tasks == null) return;
            foreach (var t in list.tasks) Apply(t);
        }

        void Apply(TaskInfo t)
        {
            if (!m_Markers.TryGetValue(t.id, out var m))
            {
                m = Create(t.id);
                m_Markers[t.id] = m;
            }
            // ROS (x forward, y left) -> Unity (x right, z forward): unity_x = -ros_y, unity_z = ros_x.
            var p = new Vector3(-t.y, 0.02f, t.x);
            m.disc.transform.position = p;
            // beside the disc: a robot parked on the task would sit under the text
            m.label.transform.position = p + new Vector3(0f, 0.05f, -radius - 0.25f);
            m.material.color = t.done ? new Color(0.1f, 0.8f, 0.2f) : new Color(1f, 0.55f, 0.05f);
            m.label.text = t.done ? $"T{t.id} R{t.robot}" : $"T{t.id}";
        }

        Marker Create(int id)
        {
            var disc = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            disc.name = $"Task_{id}";
            disc.transform.SetParent(transform);
            disc.transform.localScale = new Vector3(radius * 2f, 0.01f, radius * 2f);
            Destroy(disc.GetComponent<Collider>());
            var material = new Material(Shader.Find("Universal Render Pipeline/Lit"));
            disc.GetComponent<Renderer>().material = material;

            var labelGo = new GameObject($"TaskLabel_{id}");
            labelGo.transform.SetParent(transform);
            labelGo.transform.rotation = Quaternion.Euler(90f, 0f, 0f);   // lies flat, readable from the top camera
            var label = labelGo.AddComponent<TextMesh>();
            label.font = m_Font;
            label.fontSize = 48;
            label.characterSize = 0.06f;
            label.anchor = TextAnchor.MiddleCenter;
            label.alignment = TextAlignment.Center;
            label.color = Color.white;
            labelGo.GetComponent<MeshRenderer>().material = m_Font.material;
            return new Marker { disc = disc, label = label, material = material };
        }
    }
}
