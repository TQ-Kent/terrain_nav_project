using System.Collections.Generic;
using System.Text;
using UnityEditor;
using UnityEngine;

namespace TerrainNavigation.EditorTools
{
    // Builds Assets/Scenes/MazeScene.unity: a fixed (seeded) maze for the algorithm comparison.
    // Same seed -> same maze, so every algorithm is tested on identical geometry.
    public static class BuildMazeScene
    {
        static int Cells = 6;           // maze is Cells x Cells (set from the layout file when one is loaded)
        const int CellChars = 4;        // 3 open characters + 1 wall character per cell
        const float Char = 0.5f;        // metres per character -> 1.5 m corridors, 0.5 m walls, 2 m pitch
        const float WallHeight = 1.0f;
        const int Seed = 42;
        const int ExtraOpenings = 4;    // knocked-out walls so the maze has loops (alternative routes)

        // Robots in the next scene built (1 = the original single robot with un-namespaced topics).
        static int s_RobotCount = 1;

        // Same seed-42 maze with N namespaced robots (robot0..robotN-1), one per cell along the bottom row,
        // 2 m apart. Topics: /robotK/scan, /robotK/cmd_vel; TF frames robotK/base_link, ...
        [MenuItem("TerrainNav/Build Maze Scene (3 robots)")]
        public static void CreateMazeScene3Robots() => CreateMultiRobot(3);

        [MenuItem("TerrainNav/Build Maze Scene (2 robots)")]
        public static void CreateMazeScene2Robots() => CreateMultiRobot(2);

        static void CreateMultiRobot(int count)
        {
            s_RobotCount = count;
            try
            {
                Cells = 6;
                int size = Cells * CellChars + 1;
                var wall = new bool[size, size];
                for (int x = 0; x < size; x++)
                    for (int z = 0; z < size; z++)
                        wall[x, z] = true;
                Carve(wall, new System.Random(Seed));
                BuildFromWalls(wall, size, $"Assets/Scenes/MazeScene_{count}robots.unity", false);
            }
            finally { s_RobotCount = 1; }
        }

        // The first robot is already in the scene (BuildScene.BuildBase). Namespace it and add copies.
        static void SetUpRobots(float cellPitch)
        {
            if (s_RobotCount <= 1) return;
            var first = Object.FindFirstObjectByType<TerrainNavigation.Kinematics.AGVController>();
            if (first == null) { Debug.LogWarning("BuildMazeScene: no robot found for multi-robot setup."); return; }
            var rootGo = first.transform.root.gameObject;
            var prefab = PrefabUtility.GetCorrespondingObjectFromSource(rootGo);
            for (int k = 0; k < s_RobotCount; k++)
            {
                var robot = rootGo;
                if (k > 0)
                {
                    robot = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
                    robot.transform.position = rootGo.transform.position + new Vector3(k * cellPitch, 0, 0);
                }
                robot.name = $"robot{k}";
                var ns = robot.GetComponent<TerrainNavigation.Core.RobotNamespace>();
                if (ns == null) ns = robot.AddComponent<TerrainNavigation.Core.RobotNamespace>();
                ns.robotNamespace = $"robot{k}";
            }
        }

        // A layout file (tools/gen_maze.py, any size) with N namespaced robots, task markers and no goal marker.
        // Scene: Assets/Scenes/Maze_<name>_<N>robots.unity. The ROS side reads the same file (layout:=).
        [MenuItem("TerrainNav/Build Multi-Robot Scene From Layout (2 robots)...")]
        public static void CreateMultiFromLayout2() => MultiFromLayoutDialog(2);
        [MenuItem("TerrainNav/Build Multi-Robot Scene From Layout (3 robots)...")]
        public static void CreateMultiFromLayout3() => MultiFromLayoutDialog(3);
        [MenuItem("TerrainNav/Build Multi-Robot Scene From Layout (4 robots)...")]
        public static void CreateMultiFromLayout4() => MultiFromLayoutDialog(4);

        static void MultiFromLayoutDialog(int count)
        {
            var path = EditorUtility.OpenFilePanel("Maze layout", "tools/mazes", "txt");
            if (string.IsNullOrEmpty(path)) return;
            BuildMultiFromLayout(path, count);
        }

        public static void BuildMultiFromLayout(string layoutPath, int count)
        {
            s_RobotCount = count;
            try { BuildFromLayout(layoutPath, SceneNameFor(layoutPath).Replace(".unity", $"_{count}robots.unity")); }
            finally { s_RobotCount = 1; }
        }

        [MenuItem("TerrainNav/Build Maze Scene")]
        public static void CreateMazeScene()
        {
            Cells = 6;   // the built-in seeded maze is always 6 x 6 (a layout file may have changed it)
            int size = Cells * CellChars + 1;
            var wall = new bool[size, size];
            for (int x = 0; x < size; x++)
                for (int z = 0; z < size; z++)
                    wall[x, z] = true;

            var rng = new System.Random(Seed);
            Carve(wall, rng);

            BuildFromWalls(wall, size, "Assets/Scenes/MazeScene.unity", true);
        }

        // Builds a scene from a layout text file written by tools/gen_maze.py (# = wall, 0.5 m per
        // character, top row = far z). Headless and Unity then run the identical maze, including
        // the obstacle blocks added by --profile.
        [MenuItem("TerrainNav/Build Maze Scene From Layout...")]
        public static void CreateFromLayoutDialog()
        {
            var path = EditorUtility.OpenFilePanel("Maze layout", "tools/mazes", "txt");
            if (string.IsNullOrEmpty(path)) return;
            BuildFromLayout(path, SceneNameFor(path));
        }

        // Batch mode: Unity -batchmode -quit -projectPath unity_project
        //   -executeMethod TerrainNavigation.EditorTools.BuildMazeScene.BuildFromCommandLine
        //   -layout /abs/maze.txt [-scene Assets/Scenes/Maze_name.unity]
        public static void BuildFromCommandLine()
        {
            var args = System.Environment.GetCommandLineArgs();
            string layout = null, scene = null;
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (args[i] == "-layout") layout = args[i + 1];
                if (args[i] == "-scene") scene = args[i + 1];
            }
            if (layout == null) { Debug.LogError("BuildMazeScene: -layout <file> is required."); EditorApplication.Exit(1); return; }
            scene ??= SceneNameFor(layout);
            BuildFromLayout(layout, scene);
        }

        // maze_mixed_s205.txt -> Assets/Scenes/Maze_mixed_s205.unity
        static string SceneNameFor(string layoutPath)
        {
            var name = System.IO.Path.GetFileNameWithoutExtension(layoutPath);
            if (name.StartsWith("maze_")) name = name.Substring(5);
            return "Assets/Scenes/Maze_" + name + ".unity";
        }

        public static void BuildFromLayout(string layoutPath, string scenePath)
        {
            var rows = new List<string>();
            foreach (var line in System.IO.File.ReadAllLines(layoutPath))
                if (line.Length > 0 && !line.StartsWith("//")) rows.Add(line);
            int size = rows.Count;
            if ((size - 1) % CellChars != 0 || size < CellChars + 1)
                throw new System.Exception($"Layout needs 4*cells+1 rows, found {rows.Count}: {layoutPath}");
            Cells = (size - 1) / CellChars;
            var wall = new bool[size, size];
            for (int r = 0; r < size; r++)
            {
                if (rows[r].Length < size)
                    throw new System.Exception($"Layout row {r} has {rows[r].Length} characters, need {size}.");
                for (int x = 0; x < size; x++) wall[x, size - 1 - r] = rows[r][x] == '#';
            }
            BuildFromWalls(wall, size, scenePath);
        }

        static void BuildFromWalls(bool[,] wall, int size, string scenePath, bool setAsBuildScene = false)
        {
            // World position of a character centre; cell (0,0) is centred on the origin (robot start).
            float Pos(int c) => (c + 0.5f) * Char - 2.5f * Char;
            float mazeSize = size * Char;
            float mid = Pos(size / 2);

            BuildScene.BuildBase(new Vector3(0, 0.05f, 0), new Vector3(1, 1, 1), new Vector3(mid, 20, mid));

            var ground = GameObject.Find("Ground");
            ground.transform.position = new Vector3(mid, 0, mid);
            ground.transform.localScale = Vector3.one * (mazeSize / 10f + 1f);

            var cam = GameObject.Find("Main Camera");
            cam.transform.rotation = Quaternion.Euler(90, 0, 0);
            cam.GetComponent<Camera>().orthographic = true;
            cam.GetComponent<Camera>().orthographicSize = mazeSize / 2f + 1f;

            if (!AssetDatabase.IsValidFolder("Assets/Scenes"))
                AssetDatabase.CreateFolder("Assets", "Scenes");
            var root = new GameObject("Maze");
            var material = AssetDatabase.LoadAssetAtPath<Material>("Assets/Scenes/MazeWall.mat");
            if (material == null)
            {
                material = new Material(Shader.Find("Standard")) { color = new Color(0.55f, 0.55f, 0.6f) };
                AssetDatabase.CreateAsset(material, "Assets/Scenes/MazeWall.mat");
            }

            // Merge horizontal runs of wall cells into one box each to keep the object count low.
            int boxes = 0;
            for (int z = 0; z < size; z++)
            {
                int x = 0;
                while (x < size)
                {
                    if (!wall[x, z]) { x++; continue; }
                    int start = x;
                    while (x < size && wall[x, z]) x++;
                    int len = x - start;
                    var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
                    box.name = $"Wall_{boxes++}";
                    box.transform.SetParent(root.transform);
                    box.transform.position = new Vector3((Pos(start) + Pos(x - 1)) / 2f, WallHeight / 2f, Pos(z));
                    box.transform.localScale = new Vector3(len * Char, WallHeight, Char);
                    box.GetComponent<Renderer>().sharedMaterial = material;
                    box.isStatic = true;
                }
            }

            SetUpRobots(CellChars * Char);

            int goalChar = (Cells - 1) * CellChars + 2;
            if (s_RobotCount <= 1)
            {
                // Visual-only goal marker in the far corner cell (no collider, so the lidar ignores it).
                var goal = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                goal.name = "GoalMarker";
                Object.DestroyImmediate(goal.GetComponent<Collider>());
                goal.transform.position = new Vector3(Pos(goalChar), 0.01f, Pos(goalChar));
                goal.transform.localScale = new Vector3(0.6f, 0.01f, 0.6f);
                goal.GetComponent<Renderer>().sharedMaterial = new Material(Shader.Find("Standard")) { color = Color.green };

                // Timer + path trace on the robot (the object that carries AGVController).
                var agv = Object.FindFirstObjectByType<TerrainNavigation.Kinematics.AGVController>();
                if (agv != null) agv.gameObject.AddComponent<TerrainNavigation.Tools.RunTracker>().goal = goal.transform;
                else Debug.LogWarning("BuildMazeScene: no AGVController found; RunTracker not added.");
            }
            else
            {
                // Multi-robot: no single goal and no single-robot timer. Tasks come from ROS (/cbba/task_markers).
                new GameObject("TaskMarkers").AddComponent<TerrainNavigation.Tools.TaskMarkerDisplay>();
            }

            BuildScene.SaveScene(scenePath, setAsBuildScene);

            // Unity (x right, z forward) -> ROS (x forward, y left): ros_x = z, ros_y = -x.
            Debug.Log($"Maze: {boxes} walls, {mazeSize} m square, robot start (ROS) 0,0. " +
                      $"Goal cell centre (ROS) x={Pos(goalChar):F2}, y={-Pos(goalChar):F2}\n" + Layout(wall, size));
        }

        static void Carve(bool[,] wall, System.Random rng)
        {
            // Recursive backtracker over the cell grid.
            var visited = new bool[Cells, Cells];
            var stack = new Stack<Vector2Int>();
            var dirs = new[] { new Vector2Int(1, 0), new Vector2Int(-1, 0), new Vector2Int(0, 1), new Vector2Int(0, -1) };
            visited[0, 0] = true;
            OpenCell(wall, 0, 0);
            stack.Push(Vector2Int.zero);
            while (stack.Count > 0)
            {
                var c = stack.Peek();
                var options = new List<Vector2Int>();
                foreach (var d in dirs)
                {
                    int nx = c.x + d.x, nz = c.y + d.y;
                    if (nx >= 0 && nz >= 0 && nx < Cells && nz < Cells && !visited[nx, nz])
                        options.Add(d);
                }
                if (options.Count == 0) { stack.Pop(); continue; }
                var pick = options[rng.Next(options.Count)];
                var n = c + pick;
                visited[n.x, n.y] = true;
                OpenCell(wall, n.x, n.y);
                OpenPassage(wall, c, pick);
                stack.Push(n);
            }

            // Extra openings between neighbouring cells create loops.
            for (int i = 0; i < ExtraOpenings; i++)
            {
                var c = new Vector2Int(rng.Next(Cells), rng.Next(Cells));
                var d = dirs[rng.Next(dirs.Length)];
                var n = c + d;
                if (n.x >= 0 && n.y >= 0 && n.x < Cells && n.y < Cells)
                    OpenPassage(wall, c, d);
            }
        }

        static void OpenCell(bool[,] wall, int cx, int cz)
        {
            for (int a = 1; a <= 3; a++)
                for (int b = 1; b <= 3; b++)
                    wall[cx * CellChars + a, cz * CellChars + b] = false;
        }

        static void OpenPassage(bool[,] wall, Vector2Int c, Vector2Int d)
        {
            // The wall column/row between two cells, across the 3 open characters.
            int wx = c.x * CellChars + 2 + d.x * 2;
            int wz = c.y * CellChars + 2 + d.y * 2;
            for (int k = -1; k <= 1; k++)
            {
                if (d.x != 0) wall[wx, wz + k] = false;
                else wall[wx + k, wz] = false;
            }
        }

        static string Layout(bool[,] wall, int size)
        {
            var sb = new StringBuilder("Layout (# wall, top row = far z / ROS +x end):\n");
            for (int z = size - 1; z >= 0; z--)
            {
                for (int x = 0; x < size; x++) sb.Append(wall[x, z] ? '#' : ' ');
                sb.Append('\n');
            }
            return sb.ToString();
        }
    }
}
