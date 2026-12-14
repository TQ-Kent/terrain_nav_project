using System;
using System.Collections.Generic;
using UnityEngine;

namespace NuclearPlant
{
    public enum PlantHazardType
    {
        None = 0,
        SteamPipeLeak = 1,
        RadiationHotspot = 2,
        TransformerArcFault = 3,
        ChemicalGasLeak = 4
    }

    [Serializable]
    public class HazardSiteEntry
    {
        public PlantHazardType hazardType;
        public string displayName;
        public string dangerLabel;
        public Transform siteTransform;
        public float hazardRadius = 5.5f;
        public int priority = 1;
        public GameObject vfxRoot;
        public Light hazardLight;
        public Renderer hazardRingRenderer;
        public Color pulseColor = new Color(1f, 0.25f, 0.1f, 1f);
        public bool collapseWorker = true;
        public Vector3 workerIncidentOffset = new Vector3(1.1f, 0f, -1.1f);

        [NonSerialized] public bool isActive;
        [NonSerialized] public List<WorkerAI> endangeredWorkers = new List<WorkerAI>();

        public Vector3 WorldPosition => siteTransform != null ? siteTransform.position : Vector3.zero;
    }

    /// <summary>
    /// Simulates selectable nuclear facility hazards (steam pipe leak, radiation hotspot,
    /// transformer arc-flash, chemical/gas leak, and SCRAM with trapped workers), drives
    /// 3D hazard VFX and worker distress states, and exposes clean queries for future robots.
    /// </summary>
    public class NuclearPlantHazardManager : MonoBehaviour
    {
        [Header("Core References")]
        [Tooltip("Live simulator used when triggering or clearing emergency SCRAM scenarios.")]
        [SerializeField] private NuclearPlantSimulator m_Simulator;

        [Tooltip("All facility workers available for hazard/danger assignment.")]
        [SerializeField] private WorkerAI[] m_Workers;

        [Header("Configured Hazard Scenarios")]
        [SerializeField] private HazardSiteEntry[] m_HazardSites;

        private static readonly int s_EmissionColorId = Shader.PropertyToID("_EmissionColor");
        private static readonly Vector3[] s_LocalScatterAnchors =
        {
            new Vector3(-18.8f, 0f, -5.8f),  // Emergency Assembly Yard (SW)
            new Vector3(-15.0f, 0f, -15.5f), // South Security Gate Apron
            new Vector3(-19.2f, 0f,  5.5f),  // West Perimeter North
            new Vector3(-18.5f, 0f, 13.5f),  // NW Corner behind Control Room
            new Vector3(-11.0f, 0f, 14.5f),  // North-West Lawn Edge
            new Vector3( 19.2f, 0f, 14.2f),  // NE Corner past Cooling Tower 2
            new Vector3( 19.0f, 0f,  4.8f),  // East Service Edge
            new Vector3( -3.5f, 0f, -16.0f), // South Perimeter West of Intake
            new Vector3(-19.5f, 0f, -12.5f), // Far SW Corner near Gatehouse
            new Vector3(  1.5f, 0f,  15.5f)  // Far North Walkway
        };

        private MaterialPropertyBlock m_RingMpb;

        public event Action<HazardSiteEntry> OnHazardTriggered;
        public event Action<HazardSiteEntry> OnHazardCleared;
        public event Action OnHazardsChanged;

        public HazardSiteEntry[] HazardSites => m_HazardSites;

        public int ActiveHazardCount
        {
            get
            {
                if (m_HazardSites == null) return 0;
                int count = 0;
                for (int i = 0; i < m_HazardSites.Length; i++)
                {
                    if (m_HazardSites[i] != null && m_HazardSites[i].isActive) count++;
                }
                return count;
            }
        }

        public int WorkersInDangerCount
        {
            get
            {
                if (m_Workers == null) return 0;
                int count = 0;
                for (int i = 0; i < m_Workers.Length; i++)
                {
                    if (m_Workers[i] != null && m_Workers[i].IsInDanger) count++;
                }
                return count;
            }
        }

        private void Awake()
        {
            m_RingMpb = new MaterialPropertyBlock();

            if (m_Simulator == null)
            {
                m_Simulator = FindFirstObjectByType<NuclearPlantSimulator>();
            }
            if (m_Workers == null || m_Workers.Length == 0)
            {
                m_Workers = FindObjectsByType<WorkerAI>(FindObjectsSortMode.None);
            }

            if (m_HazardSites != null)
            {
                for (int i = 0; i < m_HazardSites.Length; i++)
                {
                    var site = m_HazardSites[i];
                    if (site == null) continue;
                    site.isActive = false;
                    site.endangeredWorkers = new List<WorkerAI>();
                    SetSiteVfxActive(site, false);
                }
            }
        }

        private void Update()
        {
            if (m_HazardSites == null) return;

            for (int i = 0; i < m_HazardSites.Length; i++)
            {
                var site = m_HazardSites[i];
                if (site == null || !site.isActive) continue;

                float speed = site.hazardType == PlantHazardType.TransformerArcFault ? 18f : 4.5f;
                float pulse = site.hazardType == PlantHazardType.TransformerArcFault
                    ? (Mathf.PerlinNoise(Time.time * 19f, i * 3.1f) > 0.42f ? 1.0f : 0.15f)
                    : (0.35f + 0.65f * Mathf.Abs(Mathf.Sin(Time.time * speed + i)));

                if (site.hazardLight != null)
                {
                    site.hazardLight.color = site.pulseColor;
                    site.hazardLight.intensity = 6.5f * pulse;
                }

                if (site.hazardRingRenderer != null)
                {
                    site.hazardRingRenderer.GetPropertyBlock(m_RingMpb);
                    m_RingMpb.SetColor(s_EmissionColorId, site.pulseColor * (2.6f * pulse));
                    site.hazardRingRenderer.SetPropertyBlock(m_RingMpb);
                }
            }
        }

        public bool IsProblemActive(PlantHazardType type)
        {
            var site = FindSite(type);
            return site != null && site.isActive;
        }

        public void ToggleProblem(PlantHazardType type)
        {
            if (IsProblemActive(type))
            {
                ClearProblem(type);
            }
            else
            {
                TriggerProblem(type);
            }
        }

        public void TriggerProblem(PlantHazardType type)
        {
            var site = FindSite(type);
            if (site == null || site.isActive) return;

            site.isActive = true;
            site.endangeredWorkers.Clear();
            SetSiteVfxActive(site, true);

            Vector3 incidentPos = site.WorldPosition + site.workerIncidentOffset;
            AssignClosestWorkerToHazard(site, incidentPos, site.dangerLabel);

            // Make all unaffected workers scatter and run away from active hazard zones.
            ScatterUnaffectedWorkers();

            OnHazardTriggered?.Invoke(site);
            OnHazardsChanged?.Invoke();
        }

        public void ClearProblem(PlantHazardType type)
        {
            var site = FindSite(type);
            if (site == null || !site.isActive) return;

            site.isActive = false;
            SetSiteVfxActive(site, false);

            for (int i = 0; i < site.endangeredWorkers.Count; i++)
            {
                WorkerAI w = site.endangeredWorkers[i];
                if (w != null && w.ActiveHazardType == type)
                {
                    w.ClearDanger();
                }
            }
            site.endangeredWorkers.Clear();

            if (ActiveHazardCount == 0)
            {
                ResumeFleeingWorkers();
            }
            else
            {
                ScatterUnaffectedWorkers();
            }

            OnHazardCleared?.Invoke(site);
            OnHazardsChanged?.Invoke();
        }

        public void TriggerRandomProblem()
        {
            if (m_HazardSites == null || m_HazardSites.Length == 0) return;

            var inactive = new List<PlantHazardType>();
            for (int i = 0; i < m_HazardSites.Length; i++)
            {
                if (m_HazardSites[i] != null && !m_HazardSites[i].isActive)
                {
                    inactive.Add(m_HazardSites[i].hazardType);
                }
            }

            if (inactive.Count == 0) return;
            PlantHazardType pick = inactive[UnityEngine.Random.Range(0, inactive.Count)];
            TriggerProblem(pick);
        }

        public void ClearAllProblems()
        {
            if (m_HazardSites != null)
            {
                for (int i = 0; i < m_HazardSites.Length; i++)
                {
                    var site = m_HazardSites[i];
                    if (site == null) continue;
                    site.isActive = false;
                    SetSiteVfxActive(site, false);
                    site.endangeredWorkers.Clear();
                }
            }

            if (m_Workers != null)
            {
                for (int i = 0; i < m_Workers.Length; i++)
                {
                    if (m_Workers[i] == null) continue;
                    if (m_Workers[i].IsInDanger)
                    {
                        m_Workers[i].ClearDanger();
                    }
                    else if (m_Workers[i].IsFleeingOrScattered)
                    {
                        m_Workers[i].ResumePatrolFromFlee();
                    }
                }
            }

            OnHazardsChanged?.Invoke();
        }

        private void ScatterUnaffectedWorkers()
        {
            if (m_Workers == null || m_HazardSites == null) return;

            var activePositions = new List<Vector3>();
            for (int i = 0; i < m_HazardSites.Length; i++)
            {
                if (m_HazardSites[i] != null && m_HazardSites[i].isActive)
                {
                    activePositions.Add(m_HazardSites[i].WorldPosition);
                }
            }
            if (activePositions.Count == 0) return;

            // Convert local perimeter scatter anchors to world space and score them by minimum distance from all active hazards.
            var candidates = new List<Vector3>(s_LocalScatterAnchors.Length);
            for (int i = 0; i < s_LocalScatterAnchors.Length; i++)
            {
                candidates.Add(transform.TransformPoint(s_LocalScatterAnchors[i]));
            }

            int scatterSlot = 0;
            for (int wIdx = 0; wIdx < m_Workers.Length; wIdx++)
            {
                WorkerAI w = m_Workers[wIdx];
                if (w == null || w.IsInDanger) continue;

                // Score each safe perimeter point: maximize safety clearance from all active hazards and distribute workers across spots.
                Vector3 bestPoint = candidates[0];
                float bestScore = float.NegativeInfinity;
                Vector3 wPos = w.transform.position;

                for (int cIdx = 0; cIdx < candidates.Count; cIdx++)
                {
                    Vector3 cand = candidates[cIdx];
                    float minHazardDist = float.MaxValue;
                    for (int h = 0; h < activePositions.Count; h++)
                    {
                        float d = Vector3.Distance(cand, activePositions[h]);
                        if (d < minHazardDist) minHazardDist = d;
                    }

                    // Prefer anchors well outside hazard zones, spread workers deterministically across top safe points.
                    float spreadBonus = ((cIdx + scatterSlot * 3) % candidates.Count == 0) ? 4.5f : 0f;
                    float travelPenalty = Vector3.Distance(wPos, cand) * 0.14f;
                    float score = Mathf.Min(minHazardDist, 22f) * 1.6f + spreadBonus - travelPenalty;

                    if (score > bestScore)
                    {
                        bestScore = score;
                        bestPoint = cand;
                    }
                }

                // Small radial jitter so multiple fleeing workers don't stack on one spot.
                float angle = (scatterSlot * 137.5f) * Mathf.Deg2Rad;
                Vector3 spreadOffset = new Vector3(Mathf.Cos(angle) * 1.45f, 0f, Mathf.Sin(angle) * 1.45f);
                w.FleeToSafePoint(bestPoint + spreadOffset);
                scatterSlot++;
            }
        }

        private void ResumeFleeingWorkers()
        {
            if (m_Workers == null) return;
            for (int i = 0; i < m_Workers.Length; i++)
            {
                if (m_Workers[i] != null && m_Workers[i].IsFleeingOrScattered)
                {
                    m_Workers[i].ResumePatrolFromFlee();
                }
            }
        }

        public List<WorkerAI> GetWorkersInDanger()
        {
            var result = new List<WorkerAI>();
            if (m_Workers == null) return result;
            for (int i = 0; i < m_Workers.Length; i++)
            {
                if (m_Workers[i] != null && m_Workers[i].IsInDanger)
                {
                    result.Add(m_Workers[i]);
                }
            }
            return result;
        }

        /// <summary>
        /// Simulates an inverse-square radiation sensor reading (mSv/h) for future mobile robot inspection.
        /// </summary>
        public bool TrySampleRadiationDose(Vector3 worldPos, out float mSvPerHour)
        {
            mSvPerHour = 0.002f; // Normal background
            var radSite = FindSite(PlantHazardType.RadiationHotspot);
            if (radSite == null || !radSite.isActive) return false;

            float dist = Mathf.Max(0.6f, Vector3.Distance(worldPos, radSite.WorldPosition));
            mSvPerHour += 420f / (dist * dist);
            return dist <= radSite.hazardRadius * 2.2f;
        }

        public string GetActiveSummary()
        {
            if (m_HazardSites == null) return "NONE";
            var names = new List<string>();
            for (int i = 0; i < m_HazardSites.Length; i++)
            {
                if (m_HazardSites[i] != null && m_HazardSites[i].isActive)
                {
                    names.Add(m_HazardSites[i].displayName);
                }
            }
            return names.Count == 0 ? "NONE" : string.Join(", ", names);
        }

        public void Configure(NuclearPlantSimulator simulator, WorkerAI[] workers, HazardSiteEntry[] sites)
        {
            m_Simulator = simulator;
            m_Workers = workers;
            m_HazardSites = sites;
        }

        private HazardSiteEntry FindSite(PlantHazardType type)
        {
            if (m_HazardSites == null) return null;
            for (int i = 0; i < m_HazardSites.Length; i++)
            {
                if (m_HazardSites[i] != null && m_HazardSites[i].hazardType == type)
                {
                    return m_HazardSites[i];
                }
            }
            return null;
        }

        private void AssignClosestWorkerToHazard(HazardSiteEntry site, Vector3 incidentPos, string reason)
        {
            if (m_Workers == null || m_Workers.Length == 0) return;

            WorkerAI best = null;
            float bestDistSq = float.MaxValue;
            for (int i = 0; i < m_Workers.Length; i++)
            {
                WorkerAI w = m_Workers[i];
                if (w == null || w.IsInDanger) continue;
                float d2 = (w.transform.position - incidentPos).sqrMagnitude;
                if (d2 < bestDistSq)
                {
                    bestDistSq = d2;
                    best = w;
                }
            }

            if (best != null)
            {
                best.SetInDanger(site.hazardType, reason, incidentPos, site.collapseWorker);
                site.endangeredWorkers.Add(best);
            }
        }

        private static void SetSiteVfxActive(HazardSiteEntry site, bool active)
        {
            if (site.vfxRoot != null)
            {
                site.vfxRoot.SetActive(active);
                var systems = site.vfxRoot.GetComponentsInChildren<ParticleSystem>(true);
                for (int i = 0; i < systems.Length; i++)
                {
                    if (active) systems[i].Play(true);
                    else systems[i].Stop(true, ParticleSystemStopBehavior.StopEmittingAndClear);
                }
            }
            if (site.hazardLight != null)
            {
                site.hazardLight.enabled = active;
            }
        }
    }
}
