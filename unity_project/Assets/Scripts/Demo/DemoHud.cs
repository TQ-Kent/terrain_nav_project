using RosMessageTypes.Std;
using TerrainNavigation.Scenarios;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace TerrainNavigation.Demo
{
    /// <summary>
    /// On-screen panel: the controller's mode and why, Pause/Resume, speed and Restart.
    /// Pause sets Time.timeScale to 0; /clock comes from Unity's time, so Nav2 and the controller pause with it.
    /// </summary>
    public class DemoHud : MonoBehaviour
    {
        public DecisionView view;
        public ScenarioLoader loader;

        ROSConnection m_Ros;
        float m_Scale = 1f;      // the speed the user chose; Time.timeScale is 0 while paused
        bool m_Paused;

        static Color ModeColor(string mode)
        {
            switch (mode)
            {
                case "RPP": return new Color(0.15f, 0.65f, 0.25f);
                case "WAIT": return new Color(0.9f, 0.65f, 0.1f);
                case "VO": return new Color(0.85f, 0.2f, 0.2f);
                case "MPPI": return new Color(0.55f, 0.3f, 0.8f);
                default: return Color.gray;
            }
        }

        // y starts at 50: the ROS connection overlay takes the top 40 pixels
        void Start()
        {
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<StringMsg>("/demo/restart");
        }

        void OnDestroy() => Time.timeScale = 1f;

        void Apply() => Time.timeScale = m_Paused ? 0f : m_Scale;

        void OnGUI()
        {
            var d = view.Current;
            var box = new GUIStyle(GUI.skin.box) { fontSize = 22, fontStyle = FontStyle.Bold, alignment = TextAnchor.MiddleCenter };
            var old = GUI.backgroundColor;
            GUI.backgroundColor = ModeColor(d.mode);
            GUI.Box(new Rect(10, 50, 220, 44), d.mode == "" ? "waiting for ROS" : d.mode, box);
            GUI.backgroundColor = old;
            var text = new GUIStyle(GUI.skin.box) { alignment = TextAnchor.UpperLeft, wordWrap = true, fontSize = 14 };
            GUI.Box(new Rect(10, 98, 220, 74), $"{d.trigger}\nspeed {d.v:0.00} m/s   turn {d.w:0.00} rad/s\nmovers tracked: {d.tracks.Length}", text);

            if (GUI.Button(new Rect(10, 178, 105, 32), m_Paused ? "Resume" : "Pause")) { m_Paused = !m_Paused; Apply(); }
            if (GUI.Button(new Rect(125, 178, 105, 32), m_Scale == 1f ? "Speed x1" : "Speed x0.5")) { m_Scale = m_Scale == 1f ? 0.5f : 1f; Apply(); }
            if (GUI.Button(new Rect(10, 216, 220, 32), "Restart"))
            {
                loader.Restart();
                m_Ros.Publish("/demo/restart", new StringMsg("restart"));
            }
        }
    }
}
