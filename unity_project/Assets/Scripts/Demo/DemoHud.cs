using RosMessageTypes.Std;
using TerrainNavigation.Scenarios;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace TerrainNavigation.Demo
{
    /// <summary>
    /// The panel left of the map: the controller's mode and why, Pause/Resume, speed, Restart and what the lines mean.
    /// Pause sets Time.timeScale to 0; /clock comes from Unity's time, so Nav2 and the controller pause with it.
    /// </summary>
    public class DemoHud : MonoBehaviour
    {
        public DecisionView view;
        public ScenarioLoader loader;

        ROSConnection m_Ros;
        float m_Scale = 1f;      // the speed the user chose; Time.timeScale is 0 while paused
        bool m_Paused;

        public static Color ModeColor(string mode)
        {
            switch (mode)
            {
                case "RPP": case "CRUISE": return new Color(0.15f, 0.65f, 0.25f);
                case "WAIT": case "STOP": return new Color(0.9f, 0.65f, 0.1f);
                case "VO": case "SWERVE": return new Color(0.85f, 0.2f, 0.2f);
                case "MPPI": return new Color(0.55f, 0.3f, 0.8f);
                default: return Color.gray;
            }
        }

        void Start()
        {
            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.RegisterPublisher<StringMsg>("/demo/restart");
        }

        void OnDestroy() => Time.timeScale = 1f;

        void Apply() => Time.timeScale = m_Paused ? 0f : m_Scale;

        static void Fill(Rect area, Color color)
        {
            var old = GUI.color;
            GUI.color = color;
            GUI.DrawTexture(area, Texture2D.whiteTexture);
            GUI.color = old;
        }

        void OnGUI()
        {
            const float w = ScenarioLoader.PanelWidth - 20f;
            var d = view.Current;
            Fill(new Rect(0, 0, ScenarioLoader.PanelWidth, Screen.height), new Color(0.13f, 0.14f, 0.17f));
            var text = new GUIStyle(GUI.skin.label) { wordWrap = true, fontSize = 14 };
            text.normal.textColor = Color.white;
            var badge = new GUIStyle(text) { fontSize = 24, fontStyle = FontStyle.Bold, alignment = TextAnchor.MiddleCenter };

            // y starts at 50: the ROS connection overlay, when it is on, takes the top 40 pixels
            Fill(new Rect(10, 50, w, 44), ModeColor(d.mode));
            GUI.Label(new Rect(10, 50, w, 44), d.mode == "" ? "waiting for ROS" : d.mode, badge);
            GUI.Label(new Rect(10, 100, w, 62), d.trigger, text);
            GUI.Label(new Rect(10, 162, w, 22), $"speed {d.v:0.00} m/s   turn {d.w:0.00} rad/s", text);
            GUI.Label(new Rect(10, 184, w, 22), $"map {loader.Title}   movers {d.tracks.Length}", text);

            if (GUI.Button(new Rect(10, 214, w / 2 - 5, 32), m_Paused ? "Resume" : "Pause")) { m_Paused = !m_Paused; Apply(); }
            if (GUI.Button(new Rect(15 + w / 2, 214, w / 2 - 5, 32), m_Scale == 1f ? "Speed x1" : "Speed x0.5")) { m_Scale = m_Scale == 1f ? 0.5f : 1f; Apply(); }
            if (GUI.Button(new Rect(10, 252, w, 32), "Restart"))
            {
                loader.Restart();
                m_Ros.Publish("/demo/restart", new StringMsg("restart"));
            }

            var legend = new (Color color, string label)[]
            {
                (ModeColor("RPP"), "RPP, CRUISE: follow the plan"), (ModeColor("WAIT"), "WAIT, STOP: stand still"),
                (ModeColor("VO"), "VO, SWERVE: go around"), (ModeColor("MPPI"), "MPPI: get unstuck"),
                (Color.green, "NavFn plan"), (Color.yellow, "next seconds of driving"),
                (DecisionView.Cause, "mover that caused the mode"), (DecisionView.Other, "other tracked mover"),
                (new Color(0.15f, 0.5f, 0.9f), "lidar range"),
            };
            for (var i = 0; i < legend.Length; i++)
            {
                Fill(new Rect(12, 304 + 22 * i, 14, 14), legend[i].color);
                GUI.Label(new Rect(34, 300 + 22 * i, w - 24, 22), legend[i].label, text);
            }
            GUI.Label(new Rect(10, 304 + 22 * legend.Length, w, 44), "pale circle: the mover in 2 s\naround the robot: body, safety radius", text);
        }
    }
}
