using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.AI;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace NuclearPlant.Editor
{
    public static class TurtleBotDatasetGenerator
    {
        private const string ScenePath = "Assets/Scenes/SampleScene.unity";
        private const string MaskShaderPath = "Assets/NuclearPlant/Editor/Shaders/DatasetIdMask.shader";
        private const string FloreswaPrefabsFolder = "Assets/Floreswa/Prefabs";
        private const string SkyboxFolder = "Assets/Customizable Skybox/Stylized Sky/Materials";

        private const int ImgWidth = 640;
        private const int ImgHeight = 480;
        private const int JpgQuality = 92;

        // YOLO Class IDs
        private const int ClassWorker = 0;
        private const int ClassHuman = 1;

        private enum ScenarioType
        {
            SingleWorker,
            SingleHuman,
            MultiMixed,
            BackgroundOnly
        }

        private enum ActorPose
        {
            Standing,
            Walking,
            Inspecting,
            DownedBack,
            DownedSide
        }

        private enum LightingProfile
        {
            DefaultNight,
            Daylight,
            Morning,
            Sunset
        }

        private class ActorEntry
        {
            public int Id; // 1..60
            public int ClassId; // 0 = worker, 1 = human
            public string Name;
            public GameObject Root;
            public Transform VisualRoot;
            public Vector3 DefaultVisualLocalPos;
            public Quaternion DefaultVisualLocalRot;
            public WorkerRigAnimator RigAnimator;
            public GameObject DistressBeaconObj;
            public Light DistressBeaconLight;
            public List<SkinnedMeshRenderer> SkinnedRenderers = new List<SkinnedMeshRenderer>();
            public List<MeshRenderer> StaticRenderers = new List<MeshRenderer>();
            public float BaseScale = 0.52f;
            public float GroundOffsetY = 0.05f; // Feet sit at root.y - GroundOffsetY
            public bool IsSceneOriginal;
            public bool IsActiveInFrame;
            public ActorPose CurrentPose;
        }

        private struct NavTri
        {
            public Vector3 A, B, C;
            public float CumulativeArea;
        }

        private struct BoundingBoxResult
        {
            public int ActorId;
            public int ClassId;
            public float Cx; // normalized [0..1]
            public float Cy; // normalized [0..1] (top-down for YOLO)
            public float W;  // normalized [0..1]
            public float H;  // normalized [0..1]
            public int MinX, MaxX, MinY, MaxY; // pixel coords (top-down y=0 at top)
            public int VisiblePixels;
            public int UnoccludedPixels;
            public float VisibilityRatio;
        }

        private class OccluderEntry
        {
            public Renderer Renderer;
            public int SubmeshCount;
        }

        // Menu items for manual re-runs inside Unity Editor
        [MenuItem("Tools/NuclearPlant/Run TurtleBot Dataset Pilot (36 images)")]
        public static void RunPilotMenu() => RunPilot();

        [MenuItem("Tools/NuclearPlant/Generate Full TurtleBot Dataset (5000 images)")]
        public static void GenerateFullDatasetMenu() => GenerateFullDataset();

        public static void RunPilot()
        {
            string outDir = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "TurtleBot_Dataset_Pilot"));
            GenerateDataset(outDir, totalImages: 36, valCount: 8, previewOverlayTarget: 36, seed: 202601);
        }

        public static void GenerateFullDataset()
        {
            string outDir = Path.GetFullPath(Path.Combine(Application.dataPath, "..", "TurtleBot_Dataset"));
            GenerateDataset(outDir, totalImages: 5000, valCount: 1000, previewOverlayTarget: 30, seed: 202642);
        }

        private static void GenerateDataset(string outputRoot, int totalImages, int valCount, int previewOverlayTarget, int seed)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;

            EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
            Debug.Log($"[TurtleBotDataset] Starting generation: total={totalImages}, val={valCount}, out={outputRoot}");

            // Prepare clean output directories
            if (Directory.Exists(outputRoot))
            {
                Directory.Delete(outputRoot, true);
            }
            string imgTrainDir = Path.Combine(outputRoot, "images", "train");
            string imgValDir = Path.Combine(outputRoot, "images", "val");
            string lblTrainDir = Path.Combine(outputRoot, "labels", "train");
            string lblValDir = Path.Combine(outputRoot, "labels", "val");
            string previewDir = Path.Combine(outputRoot, "preview_overlays");
            Directory.CreateDirectory(imgTrainDir);
            Directory.CreateDirectory(imgValDir);
            Directory.CreateDirectory(lblTrainDir);
            Directory.CreateDirectory(lblValDir);
            Directory.CreateDirectory(previewDir);

            // Disable HUD canvas so UI never leaks into captures
            var hudCanvas = GameObject.Find("NuclearPlant_HUD_Canvas");
            if (hudCanvas != null) hudCanvas.SetActive(false);

            // Find directional light & hazard manager
            Light dirLight = FindMainDirectionalLight();
            var hazardManager = UnityEngine.Object.FindFirstObjectByType<NuclearPlantHazardManager>();
            List<GameObject> hazardVfxRoots = CollectHazardVfxRoots(hazardManager);
            SetAllHazardVfx(hazardVfxRoots, false);

            // Load skybox materials
            var skyboxes = LoadSkyboxes();

            // Load ID mask shader & materials
            Shader maskShader = AssetDatabase.LoadAssetAtPath<Shader>(MaskShaderPath);
            if (maskShader == null) maskShader = Shader.Find("Hidden/NuclearPlant/DatasetIdMask");
            if (maskShader == null)
                throw new Exception($"Could not load DatasetIdMask shader at {MaskShaderPath}");

            Material blackOccMat = new Material(maskShader);
            blackOccMat.SetVector("_IdColor", new Vector4(0f, 0f, 0f, 1f));

            // Build actor registry (existing 8 workers + existing scene humans + 9 Floreswa civilian prefabs)
            var rng = new System.Random(seed);
            List<ActorEntry> workers;
            List<ActorEntry> humans;
            List<ActorEntry> allActors;
            List<GameObject> spawnedTempObjects = new List<GameObject>();
            BuildActorPools(out workers, out humans, out allActors, spawnedTempObjects);

            Debug.Log($"[TurtleBotDataset] Actor pools ready: workers={workers.Count}, humans={humans.Count}");

            // Create per-actor ID materials (indexed by actor.Id)
            // Use SetVector (raw linear floats, NO sRGB->Linear gamma conversion!)
            Material[] actorIdMats = new Material[allActors.Count + 2];
            for (int i = 0; i < allActors.Count; i++)
            {
                var mat = new Material(maskShader);
                mat.SetVector("_IdColor", EncodeActorIdVector(allActors[i].Id));
                actorIdMats[allActors[i].Id] = mat;
            }

            // Collect static scene occluders (excluding actor renderers and transparent/particle renderers)
            HashSet<Renderer> actorRendererSet = new HashSet<Renderer>();
            foreach (var a in allActors)
            {
                foreach (var r in a.Root.GetComponentsInChildren<Renderer>(true))
                    actorRendererSet.Add(r);
            }
            List<OccluderEntry> occluders = CollectSceneOccluders(actorRendererSet);
            Mesh terrainOccMesh = BuildTerrainOccluderMesh();
            Debug.Log($"[TurtleBotDataset] Scene occluders={occluders.Count}, terrainMesh={(terrainOccMesh != null ? terrainOccMesh.vertexCount : 0)} verts");

            // Build NavMesh triangulation sampler
            List<NavTri> navTris = BuildNavMeshSampler(out float navTotalArea);
            Debug.Log($"[TurtleBotDataset] NavMesh triangles={navTris.Count}, totalArea={navTotalArea:F1} m^2");

            // Pre-sample valid outdoor nature/road points on Terrain
            List<Vector3> natureGroundPoints = BuildNatureGroundPoints(rng, 600);
            Debug.Log($"[TurtleBotDataset] Valid nature/road ground points={natureGroundPoints.Count}");

            // Create dedicated TurtleBot capture camera matching Main Camera's URP setup
            GameObject camGo = new GameObject("TurtleBotCaptureCamera");
            spawnedTempObjects.Add(camGo);
            Camera cam = camGo.AddComponent<Camera>();
            cam.clearFlags = CameraClearFlags.Skybox;
            cam.nearClipPlane = 0.08f;
            cam.farClipPlane = 350f;
            cam.allowHDR = false;
            cam.allowMSAA = false;

            var mainCam = Camera.main;
            if (mainCam != null)
            {
                cam.cullingMask = mainCam.cullingMask;
                cam.backgroundColor = mainCam.backgroundColor;
            }
            var urpCamData = camGo.AddComponent<UniversalAdditionalCameraData>();
            urpCamData.renderPostProcessing = true;
            urpCamData.antialiasing = AntialiasingMode.FastApproximateAntialiasing;

            // Allocate render targets & readback textures (reused every frame)
            var beautyRT = new RenderTexture(ImgWidth, ImgHeight, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
            beautyRT.antiAliasing = 1;
            beautyRT.Create();

            var maskRT = new RenderTexture(ImgWidth, ImgHeight, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.Linear);
            maskRT.antiAliasing = 1;
            maskRT.Create();

            var unoccRT = new RenderTexture(ImgWidth / 2, ImgHeight / 2, 0, RenderTextureFormat.ARGB32, RenderTextureReadWrite.Linear);
            unoccRT.antiAliasing = 1;
            unoccRT.Create();

            var beautyTex = new Texture2D(ImgWidth, ImgHeight, TextureFormat.RGB24, false, false);
            var maskTex = new Texture2D(ImgWidth, ImgHeight, TextureFormat.RGBA32, false, true);
            var unoccTex = new Texture2D(ImgWidth / 2, ImgHeight / 2, TextureFormat.RGBA32, false, true);
            var bakedMesh = new Mesh();
            bakedMesh.MarkDynamic();
            var cmd = new CommandBuffer { name = "DatasetIdMaskPass" };

            // Build stratified generation plan for train & val
            int trainCount = totalImages - valCount;
            var schedule = BuildSchedule(trainCount, valCount, rng);

            // Stats tracking
            int totalWorkerBoxes = 0;
            int totalHumanBoxes = 0;
            int totalEmptyFrames = 0;
            var poseCounts = new Dictionary<string, int>();
            var lightingCounts = new Dictionary<string, int>();
            var scenarioCounts = new Dictionary<string, int>();
            var metadataSb = new StringBuilder();
            metadataSb.AppendLine("filename,split,scenario,zone,lighting,primary_pose,distance_m,azimuth_deg,cam_height_m,hfov_deg,num_workers,num_humans,total_boxes");

            int previewInterval = Math.Max(1, totalImages / Math.Max(1, previewOverlayTarget));
            int previewsSaved = 0;

            try
            {
                for (int idx = 0; idx < schedule.Count; idx++)
                {
                    var item = schedule[idx];
                    bool isVal = item.IsVal;
                    string splitName = isVal ? "val" : "train";
                    string fileStem = $"{splitName}_{idx:D5}";

                    // Apply lighting every frame (fast trilight ambient + skybox + sun)
                    ApplyLighting(dirLight, skyboxes, item.Lighting, rng);

                    // Toggle hazard VFX on ~18% of nuclear plant shots
                    bool enableHazard = !item.UseNatureZone && item.Scenario != ScenarioType.BackgroundOnly
                        ? rng.NextDouble() < 0.18
                        : (!item.UseNatureZone && rng.NextDouble() < 0.25);
                    if (enableHazard && hazardVfxRoots.Count > 0)
                    {
                        SetAllHazardVfx(hazardVfxRoots, false);
                        int hIdx = rng.Next(hazardVfxRoots.Count);
                        ActivateHazardVfxAtRandomTime(hazardVfxRoots[hIdx], rng);
                    }
                    else
                    {
                        SetAllHazardVfx(hazardVfxRoots, false);
                    }

                    // Try up to 24 attempts to get a crisp, valid TurtleBot shot matching the scheduled scenario
                    List<BoundingBoxResult> validBoxes = null;
                    float usedDist = 0f;
                    float usedAzimuth = item.TargetAzimuthDeg;
                    float usedCamHeight = 0.22f;
                    float usedHfov = 68f;
                    string usedZone = item.UseNatureZone ? "nature" : "plant";
                    string usedPrimaryPose = item.PrimaryPose.ToString();

                    int maxAttempts = 28;
                    for (int attempt = 0; attempt < maxAttempts; attempt++)
                    {
                        bool useNature = item.UseNatureZone && natureGroundPoints.Count > 20 && attempt < 18;
                        usedZone = useNature ? "nature" : "plant";

                        ParkAllActors(allActors);

                        usedHfov = Lerp(62f, 75f, (float)rng.NextDouble());
                        cam.fieldOfView = HorizontalToVerticalFov(usedHfov, (float)ImgWidth / ImgHeight);
                        usedCamHeight = Lerp(0.17f, 0.32f, (float)rng.NextDouble());

                        bool placed = false;
                        int expectedMinBoxes = 0;
                        int expectedWorkerMin = 0;
                        int expectedHumanMin = 0;

                        if (item.Scenario == ScenarioType.BackgroundOnly)
                        {
                            placed = PlaceCameraForBackground(cam, navTris, navTotalArea, natureGroundPoints, useNature, usedCamHeight, rng);
                            expectedMinBoxes = 0;
                        }
                        else
                        {
                            List<ActorEntry> chosenActors = PickActorsForScenario(item.Scenario, workers, humans, rng);
                            ActorEntry primary = chosenActors[0];

                            Vector3 anchorPos;
                            if (!SampleGroundPoint(navTris, navTotalArea, natureGroundPoints, useNature, rng, out anchorPos, requireEdgeClearance: true))
                                continue;

                            float subjectYaw = (float)(rng.NextDouble() * 360.0);
                            ActorPose primaryPose = item.PrimaryPose;
                            PlaceAndPoseActor(primary, anchorPos, subjectYaw, primaryPose, rng, bakedMesh);

                            // Compute TurtleBot camera position around primary subject at stratified azimuth & distance
                            float azJitter = (float)((rng.NextDouble() - 0.5) * 44.0);
                            usedAzimuth = (item.TargetAzimuthDeg + azJitter + 360f) % 360f;
                            usedDist = SampleDistanceForBucket(item.DistBucket, primaryPose, rng);

                            // World direction from subject to camera relative to subject's forward (so 0° = front of person, 90° = right side, 180° = back, 270° = left side)
                            float worldCamAngleRad = (subjectYaw + usedAzimuth) * Mathf.Deg2Rad;
                            Vector3 offsetDir = new Vector3(Mathf.Sin(worldCamAngleRad), 0f, Mathf.Cos(worldCamAngleRad));
                            Vector3 desiredCamXZ = anchorPos + offsetDir * usedDist;

                            Vector3 camGround;
                            if (!ValidateCameraGround(desiredCamXZ, anchorPos, useNature, out camGround))
                                continue;

                            Vector3 camPos = camGround + Vector3.up * usedCamHeight;
                            if (Physics.CheckSphere(camPos, 0.16f))
                                continue;

                            // Aim from TurtleBot camera toward target with natural robot pitch & horizontal framing variety
                            bool isPrimaryDowned = (primaryPose == ActorPose.DownedBack || primaryPose == ActorPose.DownedSide);
                            float aimHeight = isPrimaryDowned
                                ? Lerp(0.12f, 0.38f, (float)rng.NextDouble())
                                : Lerp(0.58f, 1.08f, (float)rng.NextDouble());

                            Vector3 aimPoint = anchorPos + Vector3.up * aimHeight;
                            // Add horizontal framing offset so target isn't always dead center
                            Vector3 toTarget = aimPoint - camPos;
                            float actualDist = toTarget.magnitude;
                            if (actualDist < 1.15f) continue;

                            Vector3 rightAxis = Vector3.Cross(Vector3.up, toTarget.normalized).normalized;
                            float maxLateralShift = actualDist * 0.24f;
                            float lateralShift = (float)((rng.NextDouble() - 0.5) * 2.0) * maxLateralShift;
                            Vector3 finalAim = aimPoint + rightAxis * lateralShift;

                            Quaternion lookRot = Quaternion.LookRotation((finalAim - camPos).normalized, Vector3.up);
                            Vector3 euler = lookRot.eulerAngles;
                            float signedPitch = NormalizeAngle(euler.x);
                            // Clamp to realistic TurtleBot camera pitch (-24° upward tilt to +14° downward tilt; Unity x<0 looks up)
                            signedPitch = Mathf.Clamp(signedPitch, -24f, 14f);
                            float rollJitter = (float)((rng.NextDouble() - 0.5) * 5.0);
                            cam.transform.SetPositionAndRotation(camPos, Quaternion.Euler(signedPitch, euler.y, rollJitter));

                            // Place secondary actors for MultiMixed scenes inside the camera frustum at varied depths/sides
                            if (chosenActors.Count > 1)
                            {
                                Vector3 camFwd = cam.transform.forward;
                                camFwd.y = 0f;
                                if (camFwd.sqrMagnitude < 0.001f) camFwd = Vector3.forward;
                                camFwd.Normalize();
                                Vector3 camRight = Vector3.Cross(Vector3.up, camFwd).normalized;

                                List<Vector3> occupiedPositions = new List<Vector3> { anchorPos };
                                for (int s = 1; s < chosenActors.Count; s++)
                                {
                                    ActorEntry sec = chosenActors[s];
                                    for (int trySec = 0; trySec < 10; trySec++)
                                    {
                                        float secDist = Mathf.Clamp(actualDist + Lerp(-2.2f, 4.5f, (float)rng.NextDouble()), 1.8f, 12.5f);
                                        float halfSpan = Mathf.Tan(usedHfov * 0.42f * Mathf.Deg2Rad) * secDist;
                                        float secLat = Lerp(-halfSpan, halfSpan, (float)rng.NextDouble());
                                        Vector3 candXZ = camGround + camFwd * secDist + camRight * secLat;

                                        Vector3 secGround;
                                        if (!ValidateActorGround(candXZ, useNature, out secGround)) continue;

                                        bool tooClose = false;
                                        for (int o = 0; o < occupiedPositions.Count; o++)
                                        {
                                            if (Vector3.Distance(secGround, occupiedPositions[o]) < 1.15f)
                                            {
                                                tooClose = true;
                                                break;
                                            }
                                        }
                                        if (tooClose) continue;

                                        ActorPose secPose = SampleRandomPose(rng);
                                        float secYaw = (float)(rng.NextDouble() * 360.0);
                                        PlaceAndPoseActor(sec, secGround, secYaw, secPose, rng, bakedMesh);
                                        occupiedPositions.Add(secGround);
                                        break;
                                    }
                                }
                            }

                            placed = true;
                            expectedMinBoxes = item.Scenario == ScenarioType.MultiMixed ? 2 : 1;
                            if (item.Scenario == ScenarioType.SingleWorker) expectedWorkerMin = 1;
                            if (item.Scenario == ScenarioType.SingleHuman) expectedHumanMin = 1;
                        }

                        if (!placed) continue;

                        // Render beauty frame FIRST (ensures URP & skinning are fully up to date)
                        cam.targetTexture = beautyRT;
                        cam.Render();

                        // Render pixel-exact instance ID mask + visibility validation
                        var boxes = ComputePixelExactBoundingBoxes(
                            cam, allActors, occluders, terrainOccMesh, blackOccMat, actorIdMats,
                            maskRT, unoccRT, maskTex, unoccTex, bakedMesh, cmd,
                            out int totalSubjectPixels);

                        if (item.Scenario == ScenarioType.BackgroundOnly)
                        {
                            if (totalSubjectPixels == 0 && boxes.Count == 0)
                            {
                                validBoxes = boxes;
                                break;
                            }
                            continue;
                        }

                        int wCount = 0, hCount = 0;
                        foreach (var b in boxes)
                        {
                            if (b.ClassId == ClassWorker) wCount++;
                            else if (b.ClassId == ClassHuman) hCount++;
                        }

                        bool meetsCriteria = boxes.Count >= expectedMinBoxes
                            && wCount >= expectedWorkerMin
                            && hCount >= expectedHumanMin;

                        // On late fallback attempts for multi-person, accept 1+ valid box if needed
                        if (!meetsCriteria && attempt >= maxAttempts - 4 && boxes.Count >= 1
                            && wCount >= expectedWorkerMin && hCount >= expectedHumanMin)
                        {
                            meetsCriteria = true;
                        }

                        if (meetsCriteria)
                        {
                            validBoxes = boxes;
                            break;
                        }
                    }

                    if (validBoxes == null)
                    {
                        // Guaranteed fallback: place in open central plant courtyard so final image count stays exact
                        ParkAllActors(allActors);
                        usedZone = "plant";
                        usedHfov = 68f;
                        cam.fieldOfView = HorizontalToVerticalFov(usedHfov, (float)ImgWidth / ImgHeight);
                        usedCamHeight = 0.24f;
                        if (item.Scenario == ScenarioType.BackgroundOnly)
                        {
                            PlaceCameraForBackground(cam, navTris, navTotalArea, natureGroundPoints, false, usedCamHeight, rng);
                        }
                        else
                        {
                            var fallbackActors = PickActorsForScenario(item.Scenario, workers, humans, rng);
                            Vector3 center = new Vector3(-2.0f + Lerp(-3f, 3f, (float)rng.NextDouble()), 5.0f, 40.0f + Lerp(-2f, 2f, (float)rng.NextDouble()));
                            if (Physics.Raycast(center + Vector3.up * 2f, Vector3.down, out RaycastHit fh, 4f)) center.y = fh.point.y;
                            PlaceAndPoseActor(fallbackActors[0], center, (float)(rng.NextDouble() * 360.0), item.PrimaryPose, rng, bakedMesh);
                            Vector3 fCamPos = center + new Vector3(0f, usedCamHeight, -3.8f);
                            cam.transform.position = fCamPos;
                            cam.transform.LookAt(center + Vector3.up * 0.7f);
                            usedDist = 3.8f;
                        }
                        cam.targetTexture = beautyRT;
                        cam.Render();
                        validBoxes = ComputePixelExactBoundingBoxes(
                            cam, allActors, occluders, terrainOccMesh, blackOccMat, actorIdMats,
                            maskRT, unoccRT, maskTex, unoccTex, bakedMesh, cmd, out _);
                        if (item.Scenario == ScenarioType.BackgroundOnly) validBoxes.Clear();
                    }

                    // Read beauty pixels & encode JPG
                    RenderTexture.active = beautyRT;
                    beautyTex.ReadPixels(new Rect(0, 0, ImgWidth, ImgHeight), 0, 0);
                    beautyTex.Apply(false, false);
                    RenderTexture.active = null;

                    byte[] jpgBytes = beautyTex.EncodeToJPG(JpgQuality);
                    string imgPath = Path.Combine(isVal ? imgValDir : imgTrainDir, fileStem + ".jpg");
                    File.WriteAllBytes(imgPath, jpgBytes);

                    // Write YOLO .txt label file (empty file for negative frames)
                    string lblPath = Path.Combine(isVal ? lblValDir : lblTrainDir, fileStem + ".txt");
                    var lblSb = new StringBuilder();
                    int numW = 0, numH = 0;
                    foreach (var b in validBoxes)
                    {
                        if (b.ClassId == ClassWorker) numW++;
                        else numH++;
                        lblSb.AppendLine(string.Format(
                            CultureInfo.InvariantCulture,
                            "{0} {1:F6} {2:F6} {3:F6} {4:F6}",
                            b.ClassId, b.Cx, b.Cy, b.W, b.H));
                    }
                    File.WriteAllText(lblPath, lblSb.ToString());

                    // Stats & metadata
                    totalWorkerBoxes += numW;
                    totalHumanBoxes += numH;
                    if (validBoxes.Count == 0) totalEmptyFrames++;
                    IncrementDict(poseCounts, item.Scenario == ScenarioType.BackgroundOnly ? "None" : usedPrimaryPose);
                    IncrementDict(lightingCounts, item.Lighting.ToString());
                    IncrementDict(scenarioCounts, item.Scenario.ToString());

                    metadataSb.AppendLine(string.Format(
                        CultureInfo.InvariantCulture,
                        "{0}.jpg,{1},{2},{3},{4},{5},{6:F2},{7:F1},{8:F3},{9:F1},{10},{11},{12}",
                        fileStem, splitName, item.Scenario, usedZone, item.Lighting,
                        item.Scenario == ScenarioType.BackgroundOnly ? "None" : usedPrimaryPose,
                        usedDist, usedAzimuth, usedCamHeight, usedHfov, numW, numH, validBoxes.Count));

                    // Save visual QA bounding-box overlay samples evenly across dataset
                    if (previewsSaved < previewOverlayTarget && (idx % previewInterval == 0 || previewOverlayTarget >= totalImages))
                    {
                        SavePreviewOverlay(beautyTex, validBoxes, Path.Combine(previewDir, $"overlay_{fileStem}_{item.Scenario}_{usedPrimaryPose}.jpg"));
                        previewsSaved++;
                    }

                    if ((idx + 1) % 250 == 0 || idx + 1 == schedule.Count)
                    {
                        double elapsed = sw.Elapsed.TotalSeconds;
                        double fps = (idx + 1) / Math.Max(0.01, elapsed);
                        Debug.Log($"[TurtleBotDataset] Progress: {idx + 1}/{schedule.Count} ({fps:F1} img/s, elapsed {elapsed:F1}s) | workers={totalWorkerBoxes}, humans={totalHumanBoxes}, empty={totalEmptyFrames}");
                    }
                }

                // Write data.yaml, classes.txt, metadata.csv, dataset_summary.json
                string yamlPath = outputRoot.Replace('\\', '/');
                string dataYaml =
                    $"path: {yamlPath}\n" +
                    $"train: images/train\n" +
                    $"val: images/val\n\n" +
                    $"nc: 2\n" +
                    $"names:\n" +
                    $"  0: worker\n" +
                    $"  1: human\n";
                File.WriteAllText(Path.Combine(outputRoot, "data.yaml"), dataYaml);
                File.WriteAllText(Path.Combine(outputRoot, "classes.txt"), "worker\nhuman\n");
                File.WriteAllText(Path.Combine(outputRoot, "metadata.csv"), metadataSb.ToString());

                int actualTrainImgs = Directory.GetFiles(imgTrainDir, "*.jpg").Length;
                int actualValImgs = Directory.GetFiles(imgValDir, "*.jpg").Length;
                var summarySb = new StringBuilder();
                summarySb.AppendLine("{");
                summarySb.AppendLine($"  \"output_dir\": \"{yamlPath}\",");
                summarySb.AppendLine($"  \"resolution\": \"{ImgWidth}x{ImgHeight}\",");
                summarySb.AppendLine($"  \"format\": \"YOLO + JPG (q={JpgQuality})\",");
                summarySb.AppendLine($"  \"total_images\": {actualTrainImgs + actualValImgs},");
                summarySb.AppendLine($"  \"train_images\": {actualTrainImgs},");
                summarySb.AppendLine($"  \"val_images\": {actualValImgs},");
                summarySb.AppendLine($"  \"worker_boxes\": {totalWorkerBoxes},");
                summarySb.AppendLine($"  \"human_boxes\": {totalHumanBoxes},");
                summarySb.AppendLine($"  \"empty_background_images\": {totalEmptyFrames},");
                summarySb.AppendLine($"  \"preview_overlays\": {previewsSaved},");
                summarySb.AppendLine($"  \"duration_seconds\": {sw.Elapsed.TotalSeconds.ToString("F1", CultureInfo.InvariantCulture)},");
                summarySb.AppendLine($"  \"scenarios\": {DictToJson(scenarioCounts)},");
                summarySb.AppendLine($"  \"poses\": {DictToJson(poseCounts)},");
                summarySb.AppendLine($"  \"lighting\": {DictToJson(lightingCounts)}");
                summarySb.AppendLine("}");
                File.WriteAllText(Path.Combine(outputRoot, "dataset_summary.json"), summarySb.ToString());

                Debug.Log($"[TurtleBotDataset] COMPLETE in {sw.Elapsed.TotalSeconds:F1}s! Images={actualTrainImgs + actualValImgs} (train={actualTrainImgs}, val={actualValImgs}), workerBoxes={totalWorkerBoxes}, humanBoxes={totalHumanBoxes}, empty={totalEmptyFrames}");
            }
            finally
            {
                cam.targetTexture = null;
                RenderTexture.active = null;
                cmd.Dispose();
                UnityEngine.Object.DestroyImmediate(beautyRT);
                UnityEngine.Object.DestroyImmediate(maskRT);
                UnityEngine.Object.DestroyImmediate(unoccRT);
                UnityEngine.Object.DestroyImmediate(beautyTex);
                UnityEngine.Object.DestroyImmediate(maskTex);
                UnityEngine.Object.DestroyImmediate(unoccTex);
                UnityEngine.Object.DestroyImmediate(bakedMesh);
                if (terrainOccMesh != null) UnityEngine.Object.DestroyImmediate(terrainOccMesh);
                UnityEngine.Object.DestroyImmediate(blackOccMat);
                for (int i = 0; i < actorIdMats.Length; i++)
                {
                    if (actorIdMats[i] != null) UnityEngine.Object.DestroyImmediate(actorIdMats[i]);
                }
                foreach (var obj in spawnedTempObjects)
                {
                    if (obj != null) UnityEngine.Object.DestroyImmediate(obj);
                }
                // Reload original unmodified scene cleanly if running interactively in Editor
                if (!Application.isBatchMode)
                {
                    EditorSceneManager.OpenScene(ScenePath, OpenSceneMode.Single);
                }
            }
        }

        private struct ScheduleItem
        {
            public bool IsVal;
            public ScenarioType Scenario;
            public ActorPose PrimaryPose;
            public LightingProfile Lighting;
            public float TargetAzimuthDeg;
            public int DistBucket; // 0=close, 1=medium, 2=far
            public bool UseNatureZone;
        }

        private static List<ScheduleItem> BuildSchedule(int trainCount, int valCount, System.Random rng)
        {
            var list = new List<ScheduleItem>(trainCount + valCount);
            AppendSplitSchedule(list, trainCount, isVal: false, rng);
            AppendSplitSchedule(list, valCount, isVal: true, rng);
            return list;
        }

        private static void AppendSplitSchedule(List<ScheduleItem> list, int count, bool isVal, System.Random rng)
        {
            // Target distribution: 31% SingleWorker, 27% SingleHuman, 32% MultiMixed, 10% BackgroundOnly
            int nBg = Mathf.RoundToInt(count * 0.10f);
            int nSingleW = Mathf.RoundToInt(count * 0.31f);
            int nSingleH = Mathf.RoundToInt(count * 0.27f);
            int nMulti = Math.Max(0, count - nBg - nSingleW - nSingleH);

            var temp = new List<ScheduleItem>(count);
            AddScenarioItems(temp, nSingleW, isVal, ScenarioType.SingleWorker, natureProb: 0.14, rng);
            AddScenarioItems(temp, nSingleH, isVal, ScenarioType.SingleHuman, natureProb: 0.34, rng);
            AddScenarioItems(temp, nMulti, isVal, ScenarioType.MultiMixed, natureProb: 0.18, rng);
            AddScenarioItems(temp, nBg, isVal, ScenarioType.BackgroundOnly, natureProb: 0.28, rng);

            // Deterministic Fisher-Yates shuffle within split so scenarios/lighting are well mixed
            for (int i = temp.Count - 1; i > 0; i--)
            {
                int j = rng.Next(i + 1);
                var t = temp[i];
                temp[i] = temp[j];
                temp[j] = t;
            }
            list.AddRange(temp);
        }

        private static void AddScenarioItems(List<ScheduleItem> dst, int n, bool isVal, ScenarioType sc, double natureProb, System.Random rng)
        {
            if (n <= 0) return;

            // Build exact proportional bins and shuffle each dimension independently so small & large runs stay fully balanced
            var poses = new ActorPose[n];
            var lightings = new LightingProfile[n];
            var dists = new int[n];
            var azimuths = new float[n];

            for (int i = 0; i < n; i++)
            {
                double frac = (i + 0.5) / n;

                // Azimuth: 8 uniform sectors (0..315 deg)
                azimuths[i] = (i % 8) * 45f;

                // Distance: 35% close, 45% medium, 20% far
                dists[i] = frac < 0.35 ? 0 : (frac < 0.80 ? 1 : 2);

                // Poses: 38% walking, 24% standing, 16% inspecting, 14% downedBack, 8% downedSide
                if (frac < 0.38) poses[i] = ActorPose.Walking;
                else if (frac < 0.62) poses[i] = ActorPose.Standing;
                else if (frac < 0.78) poses[i] = ActorPose.Inspecting;
                else if (frac < 0.92) poses[i] = ActorPose.DownedBack;
                else poses[i] = ActorPose.DownedSide;

                // Lighting: 40% DefaultNight, 30% Daylight, 15% Morning, 15% Sunset
                if (frac < 0.40) lightings[i] = LightingProfile.DefaultNight;
                else if (frac < 0.70) lightings[i] = LightingProfile.Daylight;
                else if (frac < 0.85) lightings[i] = LightingProfile.Morning;
                else lightings[i] = LightingProfile.Sunset;
            }

            ShuffleArray(poses, rng);
            ShuffleArray(lightings, rng);
            ShuffleArray(dists, rng);
            ShuffleArray(azimuths, rng);

            for (int i = 0; i < n; i++)
            {
                dst.Add(new ScheduleItem
                {
                    IsVal = isVal,
                    Scenario = sc,
                    PrimaryPose = poses[i],
                    Lighting = lightings[i],
                    TargetAzimuthDeg = azimuths[i],
                    DistBucket = dists[i],
                    UseNatureZone = rng.NextDouble() < natureProb
                });
            }
        }

        private static void ShuffleArray<T>(T[] arr, System.Random rng)
        {
            for (int i = arr.Length - 1; i > 0; i--)
            {
                int j = rng.Next(i + 1);
                T tmp = arr[i];
                arr[i] = arr[j];
                arr[j] = tmp;
            }
        }

        private static void BuildActorPools(
            out List<ActorEntry> workers,
            out List<ActorEntry> humans,
            out List<ActorEntry> allActors,
            List<GameObject> spawnedTemp)
        {
            workers = new List<ActorEntry>();
            humans = new List<ActorEntry>();
            allActors = new List<ActorEntry>();
            int nextId = 1;

            // 1. Existing Nuclear Plant Workers (Worker_01..Worker_08)
            var workerAIs = UnityEngine.Object.FindObjectsByType<WorkerAI>(FindObjectsSortMode.None);
            Array.Sort(workerAIs, (a, b) => string.CompareOrdinal(a.name, b.name));
            foreach (var w in workerAIs)
            {
                var navAgent = w.GetComponent<NavMeshAgent>();
                if (navAgent != null) navAgent.enabled = false;
                var anims = w.GetComponentsInChildren<Animator>(true);
                foreach (var a in anims) a.enabled = false;

                Transform vis = w.transform.Find("Visuals") ?? w.transform.GetChild(0);
                var rig = w.GetComponentInChildren<WorkerRigAnimator>();
                if (rig == null) rig = w.gameObject.AddComponent<WorkerRigAnimator>();
                rig.InitializeRig(null);

                Transform beaconT = w.transform.Find("DistressBeaconOrb");
                Light beaconLight = beaconT != null ? beaconT.GetComponentInChildren<Light>(true) : null;

                var entry = new ActorEntry
                {
                    Id = nextId++,
                    ClassId = ClassWorker,
                    Name = w.name,
                    Root = w.gameObject,
                    VisualRoot = vis,
                    DefaultVisualLocalPos = vis.localPosition,
                    DefaultVisualLocalRot = vis.localRotation,
                    RigAnimator = rig,
                    DistressBeaconObj = beaconT != null ? beaconT.gameObject : null,
                    DistressBeaconLight = beaconLight,
                    BaseScale = 1.0f,
                    GroundOffsetY = 0.05f,
                    IsSceneOriginal = true
                };
                CollectActorRenderers(entry);
                workers.Add(entry);
                allActors.Add(entry);
            }

            // 2. Hide existing static scene humans (male01_1, male01_3) by parking them as registered actors
            var sceneRoots = UnityEngine.SceneManagement.SceneManager.GetActiveScene().GetRootGameObjects();
            foreach (var r in sceneRoots)
            {
                if (r.name.StartsWith("male0", StringComparison.OrdinalIgnoreCase))
                {
                    Debug.Log($"[TurtleBotDataset] Found existing scene human: {r.name} scale={r.transform.localScale} pos={r.transform.position}");
                    // Park out of scene so our unified rigged pool controls all civilian humans cleanly
                    r.SetActive(false);
                }
            }

            // 3. Instantiate all 9 Floreswa civilian human prefabs (male01_1..male03_3) with uniform worker-matched scale
            string[] guids = AssetDatabase.FindAssets("t:Prefab", new[] { FloreswaPrefabsFolder });
            var prefabPaths = new List<string>();
            foreach (var g in guids)
            {
                string p = AssetDatabase.GUIDToAssetPath(g);
                string fn = Path.GetFileNameWithoutExtension(p);
                if (fn.StartsWith("male", StringComparison.OrdinalIgnoreCase))
                    prefabPaths.Add(p);
            }
            prefabPaths.Sort(StringComparer.Ordinal);

            foreach (string path in prefabPaths)
            {
                var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(path);
                if (prefab == null) continue;

                // Wrap in identical hierarchy as Workers: Root -> Visuals -> Model (scale 0.52)
                var rootGo = new GameObject("Civilian_" + prefab.name);
                spawnedTemp.Add(rootGo);
                var visualsGo = new GameObject("Visuals");
                visualsGo.transform.SetParent(rootGo.transform, false);

                var modelGo = UnityEngine.Object.Instantiate(prefab, visualsGo.transform);
                modelGo.name = prefab.name + "_Model";
                modelGo.transform.localPosition = Vector3.zero;
                modelGo.transform.localRotation = Quaternion.identity;
                // Match Worker model scale (0.52) with slight realistic height diversity (0.50..0.57)
                float modelScale = 0.52f + ((nextId % 5) - 2) * 0.015f;
                modelGo.transform.localScale = Vector3.one * modelScale;

                // Disable any Animator & compute exact foot minY so feet touch ground cleanly
                foreach (var anim in modelGo.GetComponentsInChildren<Animator>(true))
                    anim.enabled = false;

                var rig = rootGo.AddComponent<WorkerRigAnimator>();
                rig.InitializeRig(null);

                // Compute ground offset at rest pose
                float minLocalY = 0f;
                foreach (var r in modelGo.GetComponentsInChildren<Renderer>(true))
                {
                    if (r is SkinnedMeshRenderer smr) smr.updateWhenOffscreen = true;
                    minLocalY = Mathf.Min(minLocalY, r.bounds.min.y);
                }

                var entry = new ActorEntry
                {
                    Id = nextId++,
                    ClassId = ClassHuman,
                    Name = rootGo.name,
                    Root = rootGo,
                    VisualRoot = visualsGo.transform,
                    DefaultVisualLocalPos = visualsGo.transform.localPosition,
                    DefaultVisualLocalRot = visualsGo.transform.localRotation,
                    RigAnimator = rig,
                    BaseScale = modelScale,
                    GroundOffsetY = Mathf.Max(0f, -minLocalY),
                    IsSceneOriginal = false
                };
                CollectActorRenderers(entry);
                humans.Add(entry);
                allActors.Add(entry);
            }
        }

        private static void CollectActorRenderers(ActorEntry entry)
        {
            foreach (var smr in entry.Root.GetComponentsInChildren<SkinnedMeshRenderer>(true))
            {
                if (entry.DistressBeaconObj != null && smr.transform.IsChildOf(entry.DistressBeaconObj.transform))
                    continue;
                smr.updateWhenOffscreen = true;
                entry.SkinnedRenderers.Add(smr);
            }
            foreach (var mr in entry.Root.GetComponentsInChildren<MeshRenderer>(true))
            {
                if (entry.DistressBeaconObj != null && mr.transform.IsChildOf(entry.DistressBeaconObj.transform))
                    continue;
                if (mr.name.IndexOf("Beacon", StringComparison.OrdinalIgnoreCase) >= 0)
                    continue;
                entry.StaticRenderers.Add(mr);
            }
        }

        private static void ParkAllActors(List<ActorEntry> allActors)
        {
            for (int i = 0; i < allActors.Count; i++)
            {
                var a = allActors[i];
                a.IsActiveInFrame = false;
                a.Root.transform.position = new Vector3(0f, -200f, 0f);
                if (a.DistressBeaconObj != null) a.DistressBeaconObj.SetActive(false);
                if (a.DistressBeaconLight != null) a.DistressBeaconLight.enabled = false;
            }
        }

        private static void PlaceAndPoseActor(ActorEntry actor, Vector3 groundPos, float yawDeg, ActorPose pose, System.Random rng, Mesh tempBakeMesh)
        {
            actor.IsActiveInFrame = true;
            actor.CurrentPose = pose;
            actor.Root.transform.SetPositionAndRotation(
                new Vector3(groundPos.x, groundPos.y, groundPos.z),
                Quaternion.Euler(0f, yawDeg, 0f));

            // Restore default upright Visuals transform
            actor.VisualRoot.localPosition = actor.DefaultVisualLocalPos;
            actor.VisualRoot.localRotation = actor.DefaultVisualLocalRot;

            bool isDowned = (pose == ActorPose.DownedBack || pose == ActorPose.DownedSide);

            if (actor.RigAnimator != null)
            {
                if (isDowned)
                {
                    actor.RigAnimator.UpdateMotion(0f, false, true, 0.1f);
                }
                else if (pose == ActorPose.Walking)
                {
                    float speed = Lerp(1.6f, 4.2f, (float)rng.NextDouble());
                    float dt = Lerp(0.35f, 1.4f, (float)rng.NextDouble());
                    actor.RigAnimator.UpdateMotion(speed, false, false, 0.5f);
                    actor.RigAnimator.UpdateMotion(speed, false, false, dt);
                }
                else if (pose == ActorPose.Inspecting)
                {
                    actor.RigAnimator.UpdateMotion(0f, true, false, 1.5f);
                    actor.RigAnimator.UpdateMotion(0f, true, false, Lerp(0.2f, 2.8f, (float)rng.NextDouble()));
                }
                else // Standing
                {
                    actor.RigAnimator.UpdateMotion(0f, false, false, 2.0f);
                    actor.RigAnimator.UpdateMotion(0f, false, false, 1.0f);
                }
            }

            if (pose == ActorPose.DownedBack)
            {
                actor.VisualRoot.localPosition = actor.DefaultVisualLocalPos + new Vector3(0f, 0.12f, 0.62f);
                actor.VisualRoot.localRotation = actor.DefaultVisualLocalRot * Quaternion.Euler(-90f, 0f, 0f);
            }
            else if (pose == ActorPose.DownedSide)
            {
                float sideRoll = rng.NextDouble() < 0.5 ? 88f : -88f;
                actor.VisualRoot.localPosition = actor.DefaultVisualLocalPos + new Vector3(0f, 0.15f, 0.55f);
                actor.VisualRoot.localRotation = actor.DefaultVisualLocalRot * Quaternion.Euler(-90f, 0f, sideRoll);
            }

            // Snap lowest posed vertex flush onto groundPos.y (zero floating & zero floor clipping in all poses!)
            // Note: BakeMesh(m, false) already includes parent bone scale (0.52), so transform with unit scale TRS!
            float minWorldY = float.MaxValue;
            for (int k = 0; k < actor.SkinnedRenderers.Count; k++)
            {
                var smr = actor.SkinnedRenderers[k];
                if (smr == null || !smr.enabled) continue;
                smr.BakeMesh(tempBakeMesh, false);
                Matrix4x4 trs = Matrix4x4.TRS(smr.transform.position, smr.transform.rotation, Vector3.one);
                var verts = tempBakeMesh.vertices;
                for (int v = 0; v < verts.Length; v++)
                {
                    float wy = trs.MultiplyPoint3x4(verts[v]).y;
                    if (wy < minWorldY) minWorldY = wy;
                }
            }
            if (minWorldY < float.MaxValue * 0.5f)
            {
                // Sink downed poses ~0.04m into visual pad tolerance so body rests flush on concrete/asphalt
                float padBias = isDowned ? -0.05f : -0.01f;
                float deltaY = (groundPos.y + padBias) - minWorldY;
                actor.Root.transform.position += new Vector3(0f, deltaY, 0f);
            }

            // Show distress beacon on ~35% of downed workers (matching hazard simulation)
            if (actor.DistressBeaconObj != null)
            {
                bool showBeacon = isDowned && actor.ClassId == ClassWorker && rng.NextDouble() < 0.35;
                actor.DistressBeaconObj.SetActive(showBeacon);
                if (showBeacon)
                {
                    actor.DistressBeaconObj.transform.localPosition = new Vector3(0f, 0.92f, 0f);
                }
                if (actor.DistressBeaconLight != null)
                {
                    actor.DistressBeaconLight.enabled = showBeacon;
                }
            }
        }

        private static List<ActorEntry> PickActorsForScenario(
            ScenarioType sc,
            List<ActorEntry> workers,
            List<ActorEntry> humans,
            System.Random rng)
        {
            var picked = new List<ActorEntry>();
            if (sc == ScenarioType.SingleWorker)
            {
                picked.Add(workers[rng.Next(workers.Count)]);
            }
            else if (sc == ScenarioType.SingleHuman)
            {
                picked.Add(humans[rng.Next(humans.Count)]);
            }
            else if (sc == ScenarioType.MultiMixed)
            {
                int count = rng.Next(2, 5); // 2, 3, or 4 people in view
                double mode = rng.NextDouble();
                var used = new HashSet<int>();

                for (int i = 0; i < count; i++)
                {
                    bool pickWorker;
                    if (mode < 0.55)
                        pickWorker = (i % 2 == 0) ? (rng.NextDouble() < 0.7) : (rng.NextDouble() < 0.3); // Mixed workers + humans
                    else if (mode < 0.80)
                        pickWorker = true; // Group of workers
                    else
                        pickWorker = false; // Group of civilian humans

                    var pool = pickWorker ? workers : humans;
                    for (int t = 0; t < 12; t++)
                    {
                        var cand = pool[rng.Next(pool.Count)];
                        if (used.Add(cand.Id))
                        {
                            picked.Add(cand);
                            break;
                        }
                    }
                }
            }
            return picked;
        }

        private static ActorPose SampleRandomPose(System.Random rng)
        {
            double r = rng.NextDouble();
            if (r < 0.38) return ActorPose.Walking;
            if (r < 0.64) return ActorPose.Standing;
            if (r < 0.80) return ActorPose.Inspecting;
            if (r < 0.92) return ActorPose.DownedBack;
            return ActorPose.DownedSide;
        }

        private static float SampleDistanceForBucket(int bucket, ActorPose pose, System.Random rng)
        {
            bool isDowned = pose == ActorPose.DownedBack || pose == ActorPose.DownedSide;
            if (bucket == 0) // Close
                return isDowned ? Lerp(1.5f, 3.2f, (float)rng.NextDouble()) : Lerp(1.7f, 3.4f, (float)rng.NextDouble());
            if (bucket == 1) // Medium
                return Lerp(3.4f, 7.2f, (float)rng.NextDouble());
            // Far
            return isDowned ? Lerp(6.5f, 10.5f, (float)rng.NextDouble()) : Lerp(7.2f, 13.5f, (float)rng.NextDouble());
        }

        private static List<BoundingBoxResult> ComputePixelExactBoundingBoxes(
            Camera cam,
            List<ActorEntry> allActors,
            List<OccluderEntry> occluders,
            Mesh terrainOccMesh,
            Material blackOccMat,
            Material[] actorIdMats,
            RenderTexture maskRT,
            RenderTexture unoccRT,
            Texture2D maskTex,
            Texture2D unoccTex,
            Mesh bakedMesh,
            CommandBuffer cmd,
            out int totalSubjectPixels)
        {
            Matrix4x4 viewMat = cam.worldToCameraMatrix;
            // Pass cam.projectionMatrix directly: SetViewProjectionMatrices applies DX11 Reversed-Z once!
            Matrix4x4 projMat = cam.projectionMatrix;

            // Pass 1: Depth-tested full-scene occlusion + instance ID mask
            cmd.Clear();
            cmd.SetRenderTarget(maskRT);
            cmd.ClearRenderTarget(true, true, Color.black);
            cmd.SetViewProjectionMatrices(viewMat, projMat);

            if (terrainOccMesh != null)
            {
                cmd.DrawMesh(terrainOccMesh, Matrix4x4.identity, blackOccMat, 0, 0);
            }

            for (int i = 0; i < occluders.Count; i++)
            {
                var occ = occluders[i];
                if (occ.Renderer == null || !occ.Renderer.enabled || !occ.Renderer.gameObject.activeInHierarchy)
                    continue;
                for (int s = 0; s < occ.SubmeshCount; s++)
                    cmd.DrawRenderer(occ.Renderer, blackOccMat, s, 0);
            }

            // Draw active subjects via DrawRenderer (exact GPU-skinned match to beauty render!)
            for (int i = 0; i < allActors.Count; i++)
            {
                var a = allActors[i];
                if (!a.IsActiveInFrame) continue;
                Material idMat = actorIdMats[a.Id];

                for (int k = 0; k < a.SkinnedRenderers.Count; k++)
                {
                    var smr = a.SkinnedRenderers[k];
                    if (smr == null || !smr.enabled || !smr.gameObject.activeInHierarchy) continue;
                    int subs = smr.sharedMesh != null ? Math.Max(1, smr.sharedMesh.subMeshCount) : 1;
                    for (int s = 0; s < subs; s++)
                        cmd.DrawRenderer(smr, idMat, s, 0);
                }

                for (int k = 0; k < a.StaticRenderers.Count; k++)
                {
                    var mr = a.StaticRenderers[k];
                    if (mr == null || !mr.enabled || !mr.gameObject.activeInHierarchy) continue;
                    var mf = mr.GetComponent<MeshFilter>();
                    if (mf == null || mf.sharedMesh == null) continue;
                    int subs = Math.Max(1, mf.sharedMesh.subMeshCount);
                    for (int s = 0; s < subs; s++)
                        cmd.DrawRenderer(mr, idMat, s, 0);
                }
            }

            Graphics.ExecuteCommandBuffer(cmd);

            // Read back maskRT
            RenderTexture.active = maskRT;
            maskTex.ReadPixels(new Rect(0, 0, ImgWidth, ImgHeight), 0, 0);
            maskTex.Apply(false, false);
            RenderTexture.active = null;

            Color32[] pixels = maskTex.GetPixels32();
            int maxId = allActors.Count + 1;
            int[] minX = new int[maxId + 1];
            int[] maxX = new int[maxId + 1];
            int[] minY = new int[maxId + 1]; // bottom-up
            int[] maxY = new int[maxId + 1];
            int[] visCount = new int[maxId + 1];

            for (int id = 0; id <= maxId; id++)
            {
                minX[id] = ImgWidth;
                maxX[id] = -1;
                minY[id] = ImgHeight;
                maxY[id] = -1;
            }

            totalSubjectPixels = 0;
            for (int y = 0; y < ImgHeight; y++)
            {
                int rowOffset = y * ImgWidth;
                for (int x = 0; x < ImgWidth; x++)
                {
                    Color32 c = pixels[rowOffset + x];
                    if (c.b < 128) continue;
                    int id = DecodeActorId(c);
                    if (id <= 0 || id > maxId) continue;

                    totalSubjectPixels++;
                    visCount[id]++;
                    if (x < minX[id]) minX[id] = x;
                    if (x > maxX[id]) maxX[id] = x;
                    if (y < minY[id]) minY[id] = y;
                    if (y > maxY[id]) maxY[id] = y;
                }
            }

            // Build actor lookup by ID
            var results = new List<BoundingBoxResult>();
            var byId = new Dictionary<int, ActorEntry>(allActors.Count);
            foreach (var a in allActors) byId[a.Id] = a;

            // Compute unoccluded pixel count per visible actor (at half-res for speed) to filter heavy occlusion slivers
            for (int id = 1; id <= maxId; id++)
            {
                if (visCount[id] < 95) continue; // Ignore tiny distant/occluded specks
                if (!byId.TryGetValue(id, out ActorEntry actor)) continue;

                int boxW = maxX[id] - minX[id] + 1;
                int boxH = maxY[id] - minY[id] + 1;
                if (boxW < 11 || boxH < 13) continue;

                int unoccPx = ComputeUnoccludedPixels(cam, viewMat, projMat, actor, actorIdMats[id], unoccRT, unoccTex, bakedMesh, cmd);
                // Scale half-res unoccluded pixels by 4 to compare to full-res visible pixels
                int estFullUnocc = Math.Max(visCount[id], unoccPx * 4);
                float visRatio = estFullUnocc > 0 ? (float)visCount[id] / estFullUnocc : 1f;

                if (visRatio < 0.18f) continue; // More than 82% occluded behind wall/building

                // Convert bottom-up y (Unity ReadPixels) to top-down y (YOLO image space: y=0 at top)
                int topY = (ImgHeight - 1) - maxY[id];
                int botY = (ImgHeight - 1) - minY[id];

                float cx = ((minX[id] + maxX[id] + 1) * 0.5f) / ImgWidth;
                float cy = ((topY + botY + 1) * 0.5f) / ImgHeight;
                float nw = (float)boxW / ImgWidth;
                float nh = (float)boxH / ImgHeight;

                results.Add(new BoundingBoxResult
                {
                    ActorId = id,
                    ClassId = actor.ClassId,
                    Cx = Mathf.Clamp01(cx),
                    Cy = Mathf.Clamp01(cy),
                    W = Mathf.Clamp01(nw),
                    H = Mathf.Clamp01(nh),
                    MinX = minX[id],
                    MaxX = maxX[id],
                    MinY = topY,
                    MaxY = botY,
                    VisiblePixels = visCount[id],
                    UnoccludedPixels = estFullUnocc,
                    VisibilityRatio = visRatio
                });
            }

            return results;
        }

        private static int ComputeUnoccludedPixels(
            Camera cam,
            Matrix4x4 viewMat,
            Matrix4x4 projMat,
            ActorEntry actor,
            Material idMat,
            RenderTexture unoccRT,
            Texture2D unoccTex,
            Mesh bakedMesh,
            CommandBuffer cmd)
        {
            cmd.Clear();
            cmd.SetRenderTarget(unoccRT);
            cmd.ClearRenderTarget(false, true, Color.black);
            cmd.SetViewProjectionMatrices(viewMat, projMat);

            for (int k = 0; k < actor.SkinnedRenderers.Count; k++)
            {
                var smr = actor.SkinnedRenderers[k];
                if (smr == null || !smr.enabled || !smr.gameObject.activeInHierarchy) continue;
                int subs = smr.sharedMesh != null ? Math.Max(1, smr.sharedMesh.subMeshCount) : 1;
                for (int s = 0; s < subs; s++)
                    cmd.DrawRenderer(smr, idMat, s, 1); // Pass 1 = ZTest Always
            }

            for (int k = 0; k < actor.StaticRenderers.Count; k++)
            {
                var mr = actor.StaticRenderers[k];
                if (mr == null || !mr.enabled || !mr.gameObject.activeInHierarchy) continue;
                var mf = mr.GetComponent<MeshFilter>();
                if (mf == null || mf.sharedMesh == null) continue;
                int subs = Math.Max(1, mf.sharedMesh.subMeshCount);
                for (int s = 0; s < subs; s++)
                    cmd.DrawRenderer(mr, idMat, s, 1);
            }

            Graphics.ExecuteCommandBuffer(cmd);

            RenderTexture.active = unoccRT;
            unoccTex.ReadPixels(new Rect(0, 0, unoccRT.width, unoccRT.height), 0, 0);
            unoccTex.Apply(false, false);
            RenderTexture.active = null;

            Color32[] px = unoccTex.GetPixels32();
            int count = 0;
            for (int i = 0; i < px.Length; i++)
            {
                if (px[i].b >= 128) count++;
            }
            return count;
        }

        private static Vector4 EncodeActorIdVector(int id)
        {
            // Encodes IDs 1..63 as raw linear floats using wide 32-step quantization + B=1.0 sentinel
            int rBucket = id & 7;
            int gBucket = (id >> 3) & 7;
            float r = (rBucket * 32f + 16f) / 255f;
            float g = (gBucket * 32f + 16f) / 255f;
            return new Vector4(r, g, 1f, 1f);
        }

        private static int DecodeActorId(Color32 c)
        {
            int rBucket = c.r / 32;
            int gBucket = c.g / 32;
            return (gBucket << 3) | rBucket;
        }

        private static bool PlaceCameraForBackground(
            Camera cam,
            List<NavTri> navTris,
            float navTotalArea,
            List<Vector3> naturePoints,
            bool useNature,
            float camHeight,
            System.Random rng)
        {
            for (int t = 0; t < 12; t++)
            {
                if (!SampleGroundPoint(navTris, navTotalArea, naturePoints, useNature, rng, out Vector3 groundPos, requireEdgeClearance: false))
                    continue;
                Vector3 camPos = groundPos + Vector3.up * camHeight;
                if (Physics.CheckSphere(camPos, 0.22f)) continue;

                float yaw = (float)(rng.NextDouble() * 360.0);
                float pitch = Lerp(-14f, 6f, (float)rng.NextDouble());
                float roll = (float)((rng.NextDouble() - 0.5) * 4.0);
                Quaternion rot = Quaternion.Euler(pitch, yaw, roll);
                Vector3 fwd = rot * Vector3.forward;

                // Ensure camera has an open TurtleBot view (not staring point-blank at a wall/slope < 4m away)
                if (Physics.Raycast(camPos, fwd, 4.0f)) continue;

                cam.transform.SetPositionAndRotation(camPos, rot);
                return true;
            }
            return false;
        }

        private static bool SampleGroundPoint(
            List<NavTri> navTris,
            float navTotalArea,
            List<Vector3> naturePoints,
            bool useNature,
            System.Random rng,
            out Vector3 pos,
            bool requireEdgeClearance)
        {
            pos = Vector3.zero;
            if (useNature && naturePoints.Count > 0)
            {
                pos = naturePoints[rng.Next(naturePoints.Count)];
                return true;
            }

            if (navTris.Count == 0 || navTotalArea <= 0f) return false;

            for (int attempt = 0; attempt < 12; attempt++)
            {
                float targetArea = (float)(rng.NextDouble() * navTotalArea);
                int lo = 0, hi = navTris.Count - 1;
                while (lo < hi)
                {
                    int mid = (lo + hi) >> 1;
                    if (navTris[mid].CumulativeArea < targetArea) lo = mid + 1;
                    else hi = mid;
                }
                var tri = navTris[lo];
                float r1 = Mathf.Sqrt((float)rng.NextDouble());
                float r2 = (float)rng.NextDouble();
                Vector3 p = (1f - r1) * tri.A + (r1 * (1f - r2)) * tri.B + (r1 * r2) * tri.C;

                if (requireEdgeClearance && NavMesh.FindClosestEdge(p, out NavMeshHit edgeHit, NavMesh.AllAreas))
                {
                    if (edgeHit.distance < 0.55f) continue;
                }

                // Snap Y slightly to actual collider surface below if present
                if (Physics.Raycast(p + Vector3.up * 1.5f, Vector3.down, out RaycastHit hit, 3.0f))
                {
                    if (hit.normal.y > 0.88f && Mathf.Abs(hit.point.y - p.y) < 0.5f)
                        p.y = hit.point.y;
                }

                pos = p;
                return true;
            }
            return false;
        }

        private static bool ValidateCameraGround(Vector3 desiredXZ, Vector3 subjectPos, bool useNature, out Vector3 validGround)
        {
            validGround = desiredXZ;
            if (!useNature)
            {
                if (NavMesh.SamplePosition(desiredXZ, out NavMeshHit navHit, 1.2f, NavMesh.AllAreas))
                {
                    // Check actual ground height
                    validGround = navHit.position;
                    if (Physics.Raycast(validGround + Vector3.up * 1.5f, Vector3.down, out RaycastHit hit, 3.0f))
                    {
                        if (hit.normal.y > 0.85f && Mathf.Abs(hit.point.y - validGround.y) < 0.6f)
                            validGround.y = hit.point.y;
                    }
                    return true;
                }
            }

            // Fallback / nature zone: raycast down onto ground/terrain/road
            if (Physics.Raycast(new Vector3(desiredXZ.x, 28f, desiredXZ.z), Vector3.down, out RaycastHit gHit, 40f))
            {
                if (gHit.normal.y >= 0.88f && gHit.point.y >= 4.75f && Mathf.Abs(gHit.point.y - subjectPos.y) <= 1.6f)
                {
                    validGround = gHit.point;
                    return true;
                }
            }
            return false;
        }

        private static bool ValidateActorGround(Vector3 desiredXZ, bool useNature, out Vector3 validGround)
        {
            validGround = desiredXZ;
            if (!useNature)
            {
                if (NavMesh.SamplePosition(desiredXZ, out NavMeshHit navHit, 0.9f, NavMesh.AllAreas))
                {
                    if (NavMesh.FindClosestEdge(navHit.position, out NavMeshHit edgeHit, NavMesh.AllAreas) && edgeHit.distance < 0.5f)
                        return false;
                    validGround = navHit.position;
                    if (Physics.Raycast(validGround + Vector3.up * 1.5f, Vector3.down, out RaycastHit hit, 3.0f))
                    {
                        if (hit.normal.y > 0.88f && Mathf.Abs(hit.point.y - validGround.y) < 0.5f)
                            validGround.y = hit.point.y;
                    }
                    return true;
                }
                return false;
            }

            if (Physics.Raycast(new Vector3(desiredXZ.x, 28f, desiredXZ.z), Vector3.down, out RaycastHit gHit, 40f))
            {
                if (gHit.normal.y >= 0.90f && gHit.point.y >= 4.80f && gHit.point.y <= 7.5f)
                {
                    if (!Physics.CheckCapsule(gHit.point + Vector3.up * 0.45f, gHit.point + Vector3.up * 1.45f, 0.38f))
                    {
                        validGround = gHit.point;
                        return true;
                    }
                }
            }
            return false;
        }

        private static List<NavTri> BuildNavMeshSampler(out float totalArea)
        {
            var tri = NavMesh.CalculateTriangulation();
            var list = new List<NavTri>();
            totalArea = 0f;
            for (int i = 0; i + 2 < tri.indices.Length; i += 3)
            {
                Vector3 a = tri.vertices[tri.indices[i]];
                Vector3 b = tri.vertices[tri.indices[i + 1]];
                Vector3 c = tri.vertices[tri.indices[i + 2]];
                float area = Vector3.Cross(b - a, c - a).magnitude * 0.5f;
                if (area < 0.02f) continue;
                totalArea += area;
                list.Add(new NavTri { A = a, B = b, C = c, CumulativeArea = totalArea });
            }
            return list;
        }

        private static List<Vector3> BuildNatureGroundPoints(System.Random rng, int targetCount)
        {
            var pts = new List<Vector3>();
            int tries = 0;
            while (pts.Count < targetCount && tries < targetCount * 10)
            {
                tries++;
                float x = Lerp(-19f, 22f, (float)rng.NextDouble());
                float z = Lerp(-22f, 21f, (float)rng.NextDouble());
                if (Physics.Raycast(new Vector3(x, 30f, z), Vector3.down, out RaycastHit hit, 45f))
                {
                    if (hit.normal.y < 0.92f) continue;
                    if (hit.point.y < 4.82f || hit.point.y > 7.2f) continue;
                    // Reject trees, rocks, tents, bear, water
                    string hitName = hit.collider.name.ToLowerInvariant();
                    if (hitName.Contains("water") || hitName.Contains("tree") || hitName.Contains("rock") || hitName.Contains("tent") || hitName.Contains("bear"))
                        continue;
                    if (Physics.CheckCapsule(hit.point + Vector3.up * 0.45f, hit.point + Vector3.up * 1.55f, 0.42f))
                        continue;
                    pts.Add(hit.point);
                }
            }
            return pts;
        }

        private static List<OccluderEntry> CollectSceneOccluders(HashSet<Renderer> actorRenderers)
        {
            var list = new List<OccluderEntry>();
            var allRends = UnityEngine.Object.FindObjectsByType<Renderer>(FindObjectsSortMode.None);
            foreach (var r in allRends)
            {
                if (actorRenderers.Contains(r)) continue;
                if (r is ParticleSystemRenderer || r is TrailRenderer || r is LineRenderer || r is SpriteRenderer)
                    continue;
                if (!r.enabled || !r.gameObject.activeInHierarchy) continue;

                // Skip transparent glass / chain-link fence wire / hazard perimeter rings so people visible through them aren't falsely marked occluded
                var mats = r.sharedMaterials;
                bool isTransparentOrFence = false;
                if (mats != null && mats.Length > 0)
                {
                    bool allSkip = true;
                    foreach (var m in mats)
                    {
                        if (m == null) continue;
                        string mn = m.name.ToLowerInvariant();
                        // Skip only genuinely transparent materials (glass/water/puddle/hazardring). Keep solid perimeter fence panels!
                        bool skipMat = mn.Contains("glass") || mn.Contains("hazardring") || mn.Contains("puddle") || mn.Contains("water");
                        if (!skipMat && m.HasProperty("_Surface") && m.GetFloat("_Surface") > 0.5f)
                            skipMat = true;
                        if (!skipMat) { allSkip = false; break; }
                    }
                    isTransparentOrFence = allSkip;
                }
                if (isTransparentOrFence) continue;

                int subCount = 1;
                if (r is MeshRenderer)
                {
                    var mf = r.GetComponent<MeshFilter>();
                    if (mf == null || mf.sharedMesh == null) continue;
                    subCount = Math.Max(1, mf.sharedMesh.subMeshCount);
                }
                else if (r is SkinnedMeshRenderer smr)
                {
                    if (smr.sharedMesh == null) continue;
                    subCount = Math.Max(1, smr.sharedMesh.subMeshCount);
                }
                else
                {
                    continue;
                }

                list.Add(new OccluderEntry { Renderer = r, SubmeshCount = subCount });
            }
            return list;
        }

        private static Mesh BuildTerrainOccluderMesh()
        {
            var terrain = Terrain.activeTerrain;
            if (terrain == null || terrain.terrainData == null) return null;

            const int grid = 80;
            Vector3 tPos = terrain.transform.position;
            Vector3 tSize = terrain.terrainData.size;
            var verts = new Vector3[(grid + 1) * (grid + 1)];
            var tris = new int[grid * grid * 6];

            for (int gz = 0; gz <= grid; gz++)
            {
                float vz = (float)gz / grid;
                float wz = tPos.z + vz * tSize.z;
                for (int gx = 0; gx <= grid; gx++)
                {
                    float vx = (float)gx / grid;
                    float wx = tPos.x + vx * tSize.x;
                    float wy = terrain.SampleHeight(new Vector3(wx, 0f, wz)) + tPos.y;
                    verts[gz * (grid + 1) + gx] = new Vector3(wx, wy, wz);
                }
            }

            int ti = 0;
            for (int gz = 0; gz < grid; gz++)
            {
                for (int gx = 0; gx < grid; gx++)
                {
                    int i0 = gz * (grid + 1) + gx;
                    int i1 = i0 + 1;
                    int i2 = i0 + (grid + 1);
                    int i3 = i2 + 1;
                    tris[ti++] = i0; tris[ti++] = i2; tris[ti++] = i1;
                    tris[ti++] = i1; tris[ti++] = i2; tris[ti++] = i3;
                }
            }

            var mesh = new Mesh { name = "TerrainOccluderMesh" };
            mesh.indexFormat = IndexFormat.UInt32;
            mesh.vertices = verts;
            mesh.triangles = tris;
            mesh.RecalculateBounds();
            return mesh;
        }

        private static Dictionary<LightingProfile, List<Material>> LoadSkyboxes()
        {
            var dict = new Dictionary<LightingProfile, List<Material>>
            {
                { LightingProfile.DefaultNight, new List<Material>() },
                { LightingProfile.Daylight, new List<Material>() },
                { LightingProfile.Morning, new List<Material>() },
                { LightingProfile.Sunset, new List<Material>() }
            };

            string[] guids = AssetDatabase.FindAssets("t:Material", new[] { SkyboxFolder });
            foreach (var g in guids)
            {
                string path = AssetDatabase.GUIDToAssetPath(g);
                var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
                if (mat == null) continue;
                string n = mat.name;
                if (n.StartsWith("Night", StringComparison.OrdinalIgnoreCase)) dict[LightingProfile.DefaultNight].Add(mat);
                else if (n.StartsWith("Day", StringComparison.OrdinalIgnoreCase)) dict[LightingProfile.Daylight].Add(mat);
                else if (n.StartsWith("Morning", StringComparison.OrdinalIgnoreCase)) dict[LightingProfile.Morning].Add(mat);
                else if (n.StartsWith("Sunset", StringComparison.OrdinalIgnoreCase)) dict[LightingProfile.Sunset].Add(mat);
            }
            return dict;
        }

        private static void ApplyLighting(Light dirLight, Dictionary<LightingProfile, List<Material>> skyboxes, LightingProfile profile, System.Random rng)
        {
            if (skyboxes.TryGetValue(profile, out var list) && list.Count > 0)
            {
                RenderSettings.skybox = list[rng.Next(list.Count)];
            }

            RenderSettings.ambientMode = AmbientMode.Trilight;

            if (dirLight == null) return;
            float sunYaw = (float)(rng.NextDouble() * 360.0);

            switch (profile)
            {
                case LightingProfile.DefaultNight:
                    // Matches SampleScene's default Night2 lighting (DirLight rot ~50, intensity 2.0) with natural variation
                    dirLight.transform.rotation = Quaternion.Euler(Lerp(32f, 62f, (float)rng.NextDouble()), sunYaw, 0f);
                    dirLight.intensity = Lerp(1.35f, 2.25f, (float)rng.NextDouble());
                    dirLight.color = Color.Lerp(new Color(0.84f, 0.90f, 1.0f), Color.white, (float)rng.NextDouble());
                    RenderSettings.ambientSkyColor = new Color(0.28f, 0.34f, 0.46f);
                    RenderSettings.ambientEquatorColor = new Color(0.22f, 0.25f, 0.32f);
                    RenderSettings.ambientGroundColor = new Color(0.14f, 0.15f, 0.18f);
                    break;

                case LightingProfile.Daylight:
                    dirLight.transform.rotation = Quaternion.Euler(Lerp(38f, 75f, (float)rng.NextDouble()), sunYaw, 0f);
                    dirLight.intensity = Lerp(1.65f, 2.55f, (float)rng.NextDouble());
                    dirLight.color = Color.Lerp(new Color(1.0f, 0.97f, 0.92f), Color.white, (float)rng.NextDouble());
                    RenderSettings.ambientSkyColor = new Color(0.55f, 0.66f, 0.80f);
                    RenderSettings.ambientEquatorColor = new Color(0.45f, 0.48f, 0.52f);
                    RenderSettings.ambientGroundColor = new Color(0.24f, 0.23f, 0.22f);
                    break;

                case LightingProfile.Morning:
                    dirLight.transform.rotation = Quaternion.Euler(Lerp(18f, 38f, (float)rng.NextDouble()), sunYaw, 0f);
                    dirLight.intensity = Lerp(1.10f, 1.80f, (float)rng.NextDouble());
                    dirLight.color = new Color(1.0f, 0.93f, 0.84f);
                    RenderSettings.ambientSkyColor = new Color(0.46f, 0.54f, 0.66f);
                    RenderSettings.ambientEquatorColor = new Color(0.42f, 0.40f, 0.38f);
                    RenderSettings.ambientGroundColor = new Color(0.20f, 0.19f, 0.18f);
                    break;

                case LightingProfile.Sunset:
                    dirLight.transform.rotation = Quaternion.Euler(Lerp(12f, 28f, (float)rng.NextDouble()), sunYaw, 0f);
                    dirLight.intensity = Lerp(1.15f, 1.95f, (float)rng.NextDouble());
                    dirLight.color = Color.Lerp(new Color(1.0f, 0.70f, 0.46f), new Color(1.0f, 0.82f, 0.60f), (float)rng.NextDouble());
                    RenderSettings.ambientSkyColor = new Color(0.45f, 0.34f, 0.42f);
                    RenderSettings.ambientEquatorColor = new Color(0.48f, 0.34f, 0.28f);
                    RenderSettings.ambientGroundColor = new Color(0.18f, 0.15f, 0.15f);
                    break;
            }
        }

        private static Light FindMainDirectionalLight()
        {
            foreach (var l in UnityEngine.Object.FindObjectsByType<Light>(FindObjectsSortMode.None))
            {
                if (l.type == LightType.Directional && l.enabled) return l;
            }
            return null;
        }

        private static List<GameObject> CollectHazardVfxRoots(NuclearPlantHazardManager hm)
        {
            var roots = new List<GameObject>();
            if (hm != null && hm.HazardSites != null)
            {
                foreach (var s in hm.HazardSites)
                {
                    if (s != null && s.vfxRoot != null) roots.Add(s.vfxRoot);
                }
            }
            return roots;
        }

        private static void SetAllHazardVfx(List<GameObject> vfxRoots, bool active)
        {
            for (int i = 0; i < vfxRoots.Count; i++)
            {
                if (vfxRoots[i] != null) vfxRoots[i].SetActive(active);
            }
        }

        private static void ActivateHazardVfxAtRandomTime(GameObject root, System.Random rng)
        {
            if (root == null) return;
            root.SetActive(true);
            float simTime = Lerp(1.0f, 4.0f, (float)rng.NextDouble());
            foreach (var ps in root.GetComponentsInChildren<ParticleSystem>(true))
            {
                ps.Simulate(simTime, true, true, true);
            }
        }

        private static void SavePreviewOverlay(Texture2D src, List<BoundingBoxResult> boxes, string outPath)
        {
            var copy = new Texture2D(src.width, src.height, TextureFormat.RGB24, false);
            Color32[] px = src.GetPixels32();

            foreach (var b in boxes)
            {
                Color32 col = b.ClassId == ClassWorker
                    ? new Color32(40, 255, 70, 255)   // Bright green = worker
                    : new Color32(0, 220, 255, 255);  // Bright cyan = human

                // Convert top-down MinY/MaxY back to bottom-up Texture2D pixel coordinates
                int yBot = (src.height - 1) - b.MaxY;
                int yTop = (src.height - 1) - b.MinY;
                DrawRect(px, src.width, src.height, b.MinX, yBot, b.MaxX, yTop, col, thickness: 2);
            }

            copy.SetPixels32(px);
            copy.Apply(false, false);
            File.WriteAllBytes(outPath, copy.EncodeToJPG(92));
            UnityEngine.Object.DestroyImmediate(copy);
        }

        private static void DrawRect(Color32[] px, int w, int h, int x0, int y0, int x1, int y1, Color32 col, int thickness)
        {
            x0 = Mathf.Clamp(x0, 0, w - 1);
            x1 = Mathf.Clamp(x1, 0, w - 1);
            y0 = Mathf.Clamp(y0, 0, h - 1);
            y1 = Mathf.Clamp(y1, 0, h - 1);

            for (int t = 0; t < thickness; t++)
            {
                int ya = Mathf.Clamp(y0 + t, 0, h - 1);
                int yb = Mathf.Clamp(y1 - t, 0, h - 1);
                for (int x = x0; x <= x1; x++)
                {
                    px[ya * w + x] = col;
                    px[yb * w + x] = col;
                }
                int xa = Mathf.Clamp(x0 + t, 0, w - 1);
                int xb = Mathf.Clamp(x1 - t, 0, w - 1);
                for (int y = y0; y <= y1; y++)
                {
                    px[y * w + xa] = col;
                    px[y * w + xb] = col;
                }
            }
        }

        private static float HorizontalToVerticalFov(float hfovDeg, float aspect)
        {
            float hRad = hfovDeg * Mathf.Deg2Rad;
            float vRad = 2f * Mathf.Atan(Mathf.Tan(hRad * 0.5f) / aspect);
            return vRad * Mathf.Rad2Deg;
        }

        private static float NormalizeAngle(float deg)
        {
            deg %= 360f;
            if (deg > 180f) deg -= 360f;
            if (deg < -180f) deg += 360f;
            return deg;
        }

        private static float Lerp(float a, float b, float t) => a + (b - a) * t;

        private static void IncrementDict(Dictionary<string, int> dict, string key)
        {
            if (!dict.ContainsKey(key)) dict[key] = 0;
            dict[key]++;
        }

        private static string DictToJson(Dictionary<string, int> dict)
        {
            var sb = new StringBuilder("{ ");
            bool first = true;
            foreach (var kv in dict)
            {
                if (!first) sb.Append(", ");
                sb.Append($"\"{kv.Key}\": {kv.Value}");
                first = false;
            }
            sb.Append(" }");
            return sb.ToString();
        }
    }
}
