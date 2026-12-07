using System.Collections.Generic;
using System.Linq;
using TerrainNavigation.Tools;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace TerrainNavigation.EditorTools
{
    // Looks only: art fixes, lighting, robot styling and the demo camera. Nothing here adds a collider.
    static class PlantYardLook
    {
        static readonly Color[] RobotColours =
            { new Color(1f, 0.42f, 0.05f), new Color(0.05f, 0.55f, 1f), new Color(0.75f, 0.2f, 0.95f) };

        // The far-detail tree meshes came with Unity's default grey material.
        public static void FixTreeMaterials(GameObject site)
        {
            foreach (var group in site.GetComponentsInChildren<LODGroup>(true))
            {
                var renderers = group.GetLODs().SelectMany(l => l.renderers).Where(r => r != null).ToArray();
                var painted = renderers.FirstOrDefault(r => r.sharedMaterial != null && r.sharedMaterial.name != "Lit");
                if (painted == null) continue;
                foreach (var r in renderers.Where(r => r.sharedMaterial == null || r.sharedMaterial.name == "Lit"))
                    r.sharedMaterials = Enumerable.Repeat(painted.sharedMaterial, r.sharedMaterials.Length).ToArray();
            }
        }

        // Road pieces and markings share one height and flicker where they cross: lift each overlap by 4 mm.
        public static void UnstackFlatSurfaces(GameObject site)
        {
            var placed = new List<Renderer>();
            foreach (var r in site.GetComponentsInChildren<MeshRenderer>().Where(r => r.bounds.size.y <= 0.05f))
            {
                while (placed.Any(o => Overlaps(o.bounds, r.bounds) && Mathf.Abs(o.bounds.max.y - r.bounds.max.y) < 0.003f))
                    r.transform.position += Vector3.up * 0.004f;
                placed.Add(r);
            }
        }

        static bool Overlaps(Bounds a, Bounds b) =>
            a.min.x < b.max.x - 0.02f && b.min.x < a.max.x - 0.02f && a.min.z < b.max.z - 0.02f && b.min.z < a.max.z - 0.02f;

        // The landscape mesh bulges up through the concrete pad in places: push those vertices below it.
        public static void FlattenUnderPad(GameObject site)
        {
            var pad = site.GetComponentsInChildren<MeshRenderer>().FirstOrDefault(r => r.name == "SiteConcretePad");
            var land = site.GetComponentsInChildren<MeshFilter>().FirstOrDefault(f => f.name == "PlantLandscapeEmbankment");
            if (pad == null || land == null) return;
            var area = pad.bounds;
            var mesh = Object.Instantiate(land.sharedMesh);   // saved in the scene; the imported asset stays as it was
            var vertices = mesh.vertices;
            for (var i = 0; i < vertices.Length; i++)
            {
                var w = land.transform.TransformPoint(vertices[i]);
                if (w.x < area.min.x - 1.6f || w.x > area.max.x + 1.6f || w.z < area.min.z - 1.6f || w.z > area.max.z + 1.6f) continue;
                if (w.y > area.max.y - 0.1f) vertices[i] = land.transform.InverseTransformPoint(new Vector3(w.x, area.max.y - 0.1f, w.z));
            }
            mesh.vertices = vertices;
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            land.sharedMesh = mesh;
            if (land.TryGetComponent<MeshCollider>(out var collider)) collider.sharedMesh = mesh;
        }

        public static void Light(GameObject site)
        {
            PlayerSettings.colorSpace = ColorSpace.Linear;

            var sun = site.GetComponentsInChildren<Light>().First(l => l.type == LightType.Directional);
            sun.transform.rotation = Quaternion.Euler(42f, -35f, 0f);
            sun.color = new Color(1f, 0.93f, 0.82f);
            sun.intensity = 1.6f;
            sun.shadows = LightShadows.Soft;
            sun.shadowStrength = 0.75f;

            var sky = Asset("Assets/Settings/PlantSky.mat", () => new Material(Shader.Find("Skybox/Procedural")));
            sky.SetFloat("_AtmosphereThickness", 0.8f);
            sky.SetFloat("_Exposure", 1.1f);
            sky.SetColor("_GroundColor", new Color(0.55f, 0.65f, 0.75f));
            RenderSettings.skybox = sky;
            RenderSettings.sun = sun;
            RenderSettings.ambientMode = AmbientMode.Trilight;
            RenderSettings.ambientSkyColor = new Color(0.55f, 0.65f, 0.82f);
            RenderSettings.ambientEquatorColor = new Color(0.45f, 0.46f, 0.47f);
            RenderSettings.ambientGroundColor = new Color(0.2f, 0.18f, 0.15f);
            RenderSettings.fog = true;
            RenderSettings.fogMode = FogMode.Linear;
            RenderSettings.fogColor = new Color(0.65f, 0.74f, 0.85f);
            RenderSettings.fogStartDistance = 45f;
            RenderSettings.fogEndDistance = 180f;

            // Pure white concrete swallowed every detail.
            var concrete = Asset("Assets/Settings/Concrete.mat", () => new Material(Shader.Find("Universal Render Pipeline/Lit")));
            concrete.color = new Color(0.52f, 0.53f, 0.54f);
            concrete.SetFloat("_Smoothness", 0.1f);
            var pad = site.GetComponentsInChildren<MeshRenderer>().FirstOrDefault(r => r.name == "SiteConcretePad");
            if (pad != null) pad.sharedMaterial = concrete;

            foreach (var old in site.GetComponentsInChildren<Volume>()) Object.DestroyImmediate(old.gameObject);
            const string path = "Assets/Settings/PlantVolume.asset";
            AssetDatabase.DeleteAsset(path);
            var profile = ScriptableObject.CreateInstance<VolumeProfile>();
            AssetDatabase.CreateAsset(profile, path);
            T Add<T>() where T : VolumeComponent
            {
                var component = profile.Add<T>(true);
                component.name = typeof(T).Name;
                AssetDatabase.AddObjectToAsset(component, profile);
                return component;
            }
            Add<Tonemapping>().mode.value = TonemappingMode.Neutral;
            var bloom = Add<Bloom>();
            bloom.intensity.value = 0.4f;
            bloom.threshold.value = 1.1f;
            var colour = Add<ColorAdjustments>();
            colour.postExposure.value = 0.5f;
            colour.saturation.value = -8f;
            colour.contrast.value = 10f;
            Add<Vignette>().intensity.value = 0.22f;
            AssetDatabase.SaveAssets();
            new GameObject("PostProcessing").AddComponent<Volume>().sharedProfile = profile;
        }

        // A coloured deck, ground ring, beacon and name tag, so each robot reads from across the yard.
        public static Transform StyleRobot(GameObject robot, int k)
        {
            var body = robot.GetComponentsInChildren<Transform>().First(t => t.name == "base_link");
            var colour = RobotColours[k % RobotColours.Length];
            var paint = Asset($"Assets/Materials/Robot{k}.mat", () => new Material(Shader.Find("Universal Render Pipeline/Lit")));
            paint.color = colour;
            paint.SetFloat("_Smoothness", 0.6f);
            paint.EnableKeyword("_EMISSION");
            paint.SetColor("_EmissionColor", colour * 1.6f);

            var style = new GameObject("Style").transform;
            style.SetParent(body, false);
            Part(PrimitiveType.Cylinder, new Vector3(0f, 0.125f, -0.064f), new Vector3(0.3f, 0.012f, 0.3f));
            Part(PrimitiveType.Cylinder, new Vector3(0f, 0.3f, -0.17f), new Vector3(0.015f, 0.17f, 0.015f));
            Part(PrimitiveType.Sphere, new Vector3(0f, 0.49f, -0.17f), Vector3.one * 0.09f);

            var ring = new GameObject("Ring").AddComponent<LineRenderer>();
            ring.transform.SetParent(style, false);
            ring.transform.localRotation = Quaternion.Euler(90f, 0f, 0f);
            ring.useWorldSpace = false;
            ring.alignment = LineAlignment.TransformZ;
            ring.loop = true;
            ring.widthMultiplier = 0.06f;
            ring.sharedMaterial = paint;
            ring.shadowCastingMode = ShadowCastingMode.Off;
            ring.positionCount = 48;
            for (var i = 0; i < 48; i++)
            {
                var a = i * Mathf.PI * 2f / 48f;
                ring.SetPosition(i, new Vector3(Mathf.Cos(a) * 0.38f, Mathf.Sin(a) * 0.38f - 0.064f, -0.05f));
            }

            var label = new GameObject("Label").AddComponent<TextMesh>();
            label.transform.SetParent(style, false);
            label.transform.localPosition = new Vector3(0f, 0.72f, -0.064f);
            var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            label.font = font;
            label.GetComponent<MeshRenderer>().sharedMaterial = font.material;
            label.text = $"R{k}";
            label.fontSize = 64;
            label.characterSize = 0.03f;
            label.fontStyle = FontStyle.Bold;
            label.anchor = TextAnchor.MiddleCenter;
            label.color = colour;
            return label.transform;

            void Part(PrimitiveType type, Vector3 position, Vector3 scale)
            {
                var part = GameObject.CreatePrimitive(type);
                Object.DestroyImmediate(part.GetComponent<Collider>());
                part.transform.SetParent(style, false);
                part.transform.localPosition = position;
                part.transform.localScale = scale;
                part.GetComponent<Renderer>().sharedMaterial = paint;
            }
        }

        public static void AddCamera(Transform[] targets, Transform[] labels, Vector3 overview, Vector3 lookAt)
        {
            var camera = new GameObject("Main Camera") { tag = "MainCamera" }.AddComponent<Camera>();
            camera.transform.position = overview;
            camera.transform.LookAt(lookAt);
            camera.fieldOfView = 50f;
            camera.nearClipPlane = 0.1f;
            camera.farClipPlane = 400f;
            var data = camera.GetUniversalAdditionalCameraData();
            data.renderPostProcessing = true;
            data.antialiasing = AntialiasingMode.SubpixelMorphologicalAntiAliasing;
            var follow = camera.gameObject.AddComponent<FollowCamera>();
            follow.targets = targets;
            follow.labels = labels;
            follow.overviewPosition = overview;
            follow.overviewLookAt = lookAt;
        }

        static Material Asset(string path, System.Func<Material> create)
        {
            var material = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (material != null) return material;
            material = create();
            AssetDatabase.CreateAsset(material, path);
            return material;
        }
    }
}
