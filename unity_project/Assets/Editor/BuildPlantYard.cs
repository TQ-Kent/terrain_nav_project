using System.Collections.Generic;
using System.IO;
using System.Linq;
using TerrainNavigation.Core;
using TerrainNavigation.Tools;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.AI;

namespace TerrainNavigation.EditorTools
{
    // Builds Assets/Scenes/PlantYard.unity from the imported plant site and writes the matching Nav2 map.
    // The site is moved so robot0's start is the world origin on ground height 0 (ros_x = z, ros_y = -x).
    public static class BuildPlantYard
    {
        const string Source = "Assets/PlantSite/Scenes/SampleScene.unity";
        const string ScenePath = "Assets/Scenes/PlantYard.unity";
        const string MapDir = "../ros2_ws/src/terrain_multirobot/maps";
        const int Robots = 3;

        // Robot0 start in the source scene, on the west road of the plant pad.
        static readonly Vector2 Start = new Vector2(-14.2f, 27f);
        // Drivable area around robot0's start, in metres (x = east, z = north).
        const float XMin = -5f, XMax = 14f, ZMin = -2f, ZMax = 22f;
        const float Resolution = 0.05f;
        // Height band a robot occupies: above the road markings, below overhead pipes.
        const float Low = 0.03f, High = 0.35f;

        [MenuItem("TerrainNav/Build Plant Yard (3 robots)")]
        public static void Build()
        {
            var scene = EditorSceneManager.OpenScene(Source);
            foreach (var go in scene.GetRootGameObjects())
            {
                foreach (var t in go.GetComponentsInChildren<Transform>(true))
                    GameObjectUtility.RemoveMonoBehavioursWithMissingScript(t.gameObject);
                if (go.name == "NuclearPlant_HUD_Canvas" || go.name == "EventSystem") Object.DestroyImmediate(go);
            }
            foreach (var cam in Object.FindObjectsByType<Camera>(FindObjectsSortMode.None))
                Object.DestroyImmediate(cam.gameObject);

            Physics.SyncTransforms();
            if (!Physics.Raycast(new Vector3(Start.x, 50f, Start.y), Vector3.down, out var ground, 100f))
                throw new System.Exception("no ground collider under the robot start");
            var site = new GameObject("Site");
            foreach (var go in scene.GetRootGameObjects().Where(g => g != site))
                go.transform.SetParent(site.transform, true);
            site.transform.position = -new Vector3(Start.x, ground.point.y, Start.y);

            var workers = site.GetComponentsInChildren<Transform>(true).FirstOrDefault(t => t.name == "Workers_AI");
            AddColliders(site, workers);
            Physics.SyncTransforms();
            WriteMap();

            // Workers have no colliders of their own; without one the lidar cannot see them.
            if (workers != null)
                foreach (Transform worker in workers)
                {
                    var capsule = worker.gameObject.AddComponent<CapsuleCollider>();
                    capsule.radius = 0.25f; capsule.height = 1.4f; capsule.center = new Vector3(0, 0.7f, 0);
                    if (!worker.TryGetComponent<Rigidbody>(out _)) worker.gameObject.AddComponent<Rigidbody>().isKinematic = true;
                }

            PlantYardLook.FixTreeMaterials(site);
            PlantYardLook.UnstackFlatSurfaces(site);
            PlantYardLook.FlattenUnderPad(site);
            PlantYardLook.Light(site);
            // Roads and walkways sit millimetres to centimetres above the pad: lips the small wheels catch on.
            // Drop their colliders and drive on one flat floor.
            foreach (var c in site.GetComponentsInChildren<Collider>())
                if (!(c is TerrainCollider) && c.bounds.size.y < 6f && c.bounds.max.y > -0.05f && c.bounds.max.y < Low
                    && c.bounds.max.x > XMin && c.bounds.min.x < XMax && c.bounds.max.z > ZMin && c.bounds.min.z < ZMax)
                    Object.DestroyImmediate(c);
            var floor = new GameObject("YardFloor").AddComponent<BoxCollider>();
            floor.center = new Vector3((XMin + XMax) / 2f, -0.5f, (ZMin + ZMax) / 2f);
            floor.size = new Vector3(XMax - XMin, 1f, ZMax - ZMin);

            var targets = new List<Transform>();
            var labels = new List<Transform>();
            AddRobots(targets, labels);
            PlantYardLook.AddCamera(targets.ToArray(), labels.ToArray(), new Vector3((XMin + XMax) / 2f, 26f, ZMin - 6f),
                                    new Vector3((XMin + XMax) / 2f, 0f, (ZMin + ZMax) / 2f - 1f));
            new GameObject("TaskMarkers").AddComponent<TaskMarkerDisplay>();
            EditorSceneManager.SaveScene(scene, ScenePath);
            Debug.Log($"{ScenePath} built");
        }

        // Everything inside the yard that a robot could hit gets a collider, so lidar and map agree with the picture.
        static void AddColliders(GameObject site, Transform workers)
        {
            var yard = new Bounds();
            yard.SetMinMax(new Vector3(XMin, Low, ZMin), new Vector3(XMax, High, ZMax));
            foreach (var filter in site.GetComponentsInChildren<MeshFilter>())
            {
                if (workers != null && filter.transform.IsChildOf(workers)) continue;
                if (filter.sharedMesh == null || filter.GetComponent<Collider>() != null) continue;
                if (filter.TryGetComponent<MeshRenderer>(out var r) && r.enabled && r.bounds.Intersects(yard))
                    filter.gameObject.AddComponent<MeshCollider>();
            }
        }

        static void WriteMap()
        {
            // Map image: columns follow ros_x (= z), rows from the top follow decreasing ros_y (= increasing x).
            int width = Mathf.RoundToInt((ZMax - ZMin) / Resolution), height = Mathf.RoundToInt((XMax - XMin) / Resolution);
            var blocked = new bool[width, height];
            var half = new Vector3(Resolution / 2f, (High - Low) / 2f, Resolution / 2f);
            for (int c = 0; c < width; c++)
                for (int r = 0; r < height; r++)
                    blocked[c, r] = Physics.CheckBox(new Vector3(XMin + (r + 0.5f) * Resolution, (Low + High) / 2f,
                                                                 ZMin + (c + 0.5f) * Resolution), half);

            // Mesh colliders are hollow: anything not reachable from the start (inside a building) is occupied.
            var reachable = new bool[width, height];
            var open = new Stack<Vector2Int>();
            open.Push(new Vector2Int(Mathf.RoundToInt(-ZMin / Resolution), Mathf.RoundToInt(-XMin / Resolution)));
            while (open.Count > 0)
            {
                var p = open.Pop();
                if (p.x < 0 || p.y < 0 || p.x >= width || p.y >= height || reachable[p.x, p.y] || blocked[p.x, p.y]) continue;
                reachable[p.x, p.y] = true;
                open.Push(p + Vector2Int.right); open.Push(p + Vector2Int.left);
                open.Push(p + Vector2Int.up); open.Push(p + Vector2Int.down);
            }

            Directory.CreateDirectory(MapDir);
            using (var f = File.Create(MapDir + "/plant_yard.pgm"))
            {
                var header = System.Text.Encoding.ASCII.GetBytes($"P5\n{width} {height}\n255\n");
                f.Write(header, 0, header.Length);
                for (int r = 0; r < height; r++)
                    for (int c = 0; c < width; c++)
                        f.WriteByte(reachable[c, r] ? (byte)254 : (byte)0);
            }
            File.WriteAllText(MapDir + "/plant_yard.yaml",
                "image: plant_yard.pgm\nmode: trinary\nresolution: 0.05\n" +
                $"origin: [{ZMin:0.###}, {-XMax:0.###}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n");
        }

        static void AddRobots(List<Transform> targets, List<Transform> labels)
        {
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Prefabs/TurtleBot3ManualConfig.prefab");
            for (int k = 0; k < Robots; k++)
            {
                var robot = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
                robot.transform.position = new Vector3(new[] { 0f, 0.9f, -0.9f }[k], 0.05f, 0f);   // side by side across the road
                robot.name = $"robot{k}";
                robot.AddComponent<RobotNamespace>().robotNamespace = $"robot{k}";
                // Workers walk the NavMesh: make them steer around the robots. It must follow the moving body.
                var body = robot.GetComponentsInChildren<ArticulationBody>().First(b => b.isRoot);
                var avoid = body.gameObject.AddComponent<NavMeshObstacle>();
                avoid.shape = NavMeshObstacleShape.Capsule;
                avoid.radius = 0.5f;
                avoid.height = 1f;
                targets.Add(body.transform);
                labels.Add(PlantYardLook.StyleRobot(robot, k));
            }
        }
    }
}
