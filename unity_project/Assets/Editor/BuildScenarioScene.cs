using System.IO;
using System.Linq;
using TerrainNavigation.Demo;
using TerrainNavigation.Scenarios;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace TerrainNavigation.EditorTools
{
    // Builds Assets/Scenes/Scenario.unity: floor, light, top-down camera, one robot at the origin and a
    // ScenarioLoader that adds the obstacles on Play, and the demo overlay (DecisionView, DemoHud).
    public static class BuildScenarioScene
    {
        public const string ScenePath = "Assets/Scenes/Scenario.unity";

        // ScenarioLoader reads this file on Play. Start the ROS launch with the same scenario.
        [MenuItem("TerrainNav/Choose Map...")]
        public static void ChooseMap()
        {
            var path = EditorUtility.OpenFilePanel("Choose a map",
                Path.GetFullPath("../ros2_ws/src/terrain_nav_bringup/scenarios"), "json");
            if (path.Length == 0) return;
            Directory.CreateDirectory("Logs");
            File.WriteAllText("Logs/scenario.txt", path);
            Debug.Log($"Next Play loads {path}");
        }

        [MenuItem("TerrainNav/Build Scenario Scene")]
        public static void Build()
        {
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene);

            var floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
            floor.name = "Ground";
            floor.transform.localScale = new Vector3(3f, 1f, 3f);   // 30 x 30 m
            floor.GetComponent<Renderer>().sharedMaterial = Material("Floor", new Color(0.75f, 0.75f, 0.72f));

            var sun = new GameObject("Sun").AddComponent<Light>();
            sun.type = LightType.Directional;
            sun.shadows = LightShadows.None;   // seen from above, shadows look like walls
            sun.transform.rotation = Quaternion.Euler(50f, -30f, 0f);

            // straight down, ROS +x (Unity +z) up on screen
            var camera = new GameObject("Main Camera").AddComponent<Camera>();
            camera.tag = "MainCamera";
            camera.orthographic = true;
            camera.orthographicSize = 5.5f;
            camera.transform.SetPositionAndRotation(new Vector3(0f, 15f, 3.5f), Quaternion.Euler(90f, 0f, 0f));

            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Prefabs/TurtleBot3ManualConfig.prefab");
            var robot = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
            robot.transform.position = new Vector3(0f, 0.05f, 0f);

            var loader = new GameObject("Scenario").AddComponent<ScenarioLoader>();
            loader.robot = robot.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot);
            loader.obstacleMaterial = Material("Obstacle", new Color(0.3f, 0.35f, 0.45f));
            loader.moverMaterial = Material("Mover", new Color(0.95f, 0.5f, 0.1f));

            // the demo overlay: the decision lines in the world and the panel on screen
            var view = loader.gameObject.AddComponent<DecisionView>();
            view.robot = loader.robot.transform;
            var hud = loader.gameObject.AddComponent<DemoHud>();
            hud.view = view;
            hud.loader = loader;

            EditorSceneManager.SaveScene(scene, ScenePath);
            EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
            AssetDatabase.SaveAssets();
            Debug.Log($"{ScenePath} built");
        }

        static Material Material(string name, Color color)
        {
            var path = $"Assets/Materials/{name}.mat";
            var m = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (m != null) return m;
            m = new Material(Shader.Find("Universal Render Pipeline/Lit")) { color = color };
            AssetDatabase.CreateAsset(m, path);
            return m;
        }
    }
}
