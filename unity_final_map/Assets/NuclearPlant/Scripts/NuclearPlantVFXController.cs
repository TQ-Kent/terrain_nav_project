using UnityEngine;

namespace NuclearPlant
{
    /// <summary>
    /// Drives cooling tower steam plumes, turbine hall pressure-relief steam vents,
    /// heat/flow-reactive emissive pipes (via MaterialPropertyBlock), and safety status beacons.
    /// </summary>
    public class NuclearPlantVFXController : MonoBehaviour
    {
        [Header("Core Reference")]
        [Tooltip("Live nuclear plant simulator providing cooling load, pressure, temperature, and safety state.")]
        [SerializeField] private NuclearPlantSimulator m_Simulator;

        [Header("Cooling Tower Plumes")]
        [Tooltip("Particle systems placed at the throat/top of each hyperboloid cooling tower.")]
        [SerializeField] private ParticleSystem[] m_CoolingTowerPlumes;

        [Tooltip("Plume emission rate at zero cooling load (particles/sec).")]
        [SerializeField] private float m_PlumeMinEmissionRate = 5f;

        [Tooltip("Plume emission rate at full cooling load (particles/sec).")]
        [SerializeField] private float m_PlumeMaxEmissionRate = 28f;

        [Tooltip("Plume upward launch speed at minimum load (m/s).")]
        [SerializeField] private float m_PlumeMinSpeed = 2.0f;

        [Tooltip("Plume upward launch speed at maximum load (m/s).")]
        [SerializeField] private float m_PlumeMaxSpeed = 6.2f;

        [Tooltip("Plume particle opacity at minimum load.")]
        [Range(0f, 1f)]
        [SerializeField] private float m_PlumeMinAlpha = 0.10f;

        [Tooltip("Plume particle opacity at maximum load.")]
        [Range(0f, 1f)]
        [SerializeField] private float m_PlumeMaxAlpha = 0.36f;

        [Header("Turbine Hall Steam Vents")]
        [Tooltip("Pressure-release steam vent particle systems near the turbine hall.")]
        [SerializeField] private ParticleSystem[] m_SteamVents;

        [Tooltip("Steam pressure (bar) above which periodic steam release bursts occur.")]
        [SerializeField] private float m_VentPressureThresholdBar = 55f;

        [Tooltip("Seconds between normal periodic pressure-relief puffs.")]
        [SerializeField] private float m_NormalVentInterval = 4.5f;

        [Header("Emissive Heat & Flow Pipes")]
        [Tooltip("Renderers for primary reactor coolant and steam header pipes.")]
        [SerializeField] private Renderer[] m_HotPipeRenderers;

        [Tooltip("Renderers for secondary cooling water return pipes.")]
        [SerializeField] private Renderer[] m_CoolPipeRenderers;

        [Tooltip("Emission color of hot pipes at low temperature.")]
        [SerializeField] private Color m_HotPipeCoolColor = new Color(0.10f, 0.35f, 0.55f, 1f);

        [Tooltip("Emission color of hot pipes at nominal operating temperature.")]
        [SerializeField] private Color m_HotPipeNominalColor = new Color(0.95f, 0.48f, 0.12f, 1f);

        [Tooltip("Emission color of hot pipes during high-temp warning or SCRAM.")]
        [SerializeField] private Color m_HotPipeOverheatColor = new Color(1.0f, 0.15f, 0.08f, 1f);

        [Tooltip("Emission color of cooling return pipes driven by flow rate.")]
        [SerializeField] private Color m_CoolPipeFlowColor = new Color(0.12f, 0.62f, 0.92f, 1f);

        [Header("Safety Status Beacons")]
        [Tooltip("Mesh renderers of the status beacon bulbs on the containment dome and control room.")]
        [SerializeField] private Renderer[] m_BeaconBulbRenderers;

        [Tooltip("Point lights paired with the status beacons.")]
        [SerializeField] private Light[] m_BeaconLights;

        [SerializeField] private Color m_NormalBeaconColor = new Color(0.13f, 0.85f, 0.36f, 1f);
        [SerializeField] private Color m_WarningBeaconColor = new Color(0.98f, 0.68f, 0.08f, 1f);
        [SerializeField] private Color m_ScramBeaconColor = new Color(0.98f, 0.16f, 0.16f, 1f);

        private static readonly int s_EmissionColorId = Shader.PropertyToID("_EmissionColor");
        private static readonly int s_BaseColorId = Shader.PropertyToID("_BaseColor");

        private MaterialPropertyBlock m_PipeBlock;
        private MaterialPropertyBlock m_BeaconBlock;
        private float m_VentTimer;

        private void Awake()
        {
            m_PipeBlock = new MaterialPropertyBlock();
            m_BeaconBlock = new MaterialPropertyBlock();
            if (m_Simulator == null)
            {
                m_Simulator = FindFirstObjectByType<NuclearPlantSimulator>();
            }
        }

        private void Update()
        {
            if (m_Simulator == null) return;

            UpdateCoolingTowerPlumes();
            UpdateSteamVents(Time.deltaTime);
            UpdatePipeEmission();
            UpdateStatusBeacons();
        }

        private void UpdateCoolingTowerPlumes()
        {
            if (m_CoolingTowerPlumes == null) return;

            float load = m_Simulator.CoolingLoadNormalized;
            float emissionRate = Mathf.Lerp(m_PlumeMinEmissionRate, m_PlumeMaxEmissionRate, load);
            float startSpeed = Mathf.Lerp(m_PlumeMinSpeed, m_PlumeMaxSpeed, load);
            float alpha = Mathf.Lerp(m_PlumeMinAlpha, m_PlumeMaxAlpha, load);
            Color plumeColor = new Color(0.94f, 0.96f, 0.98f, alpha);

            for (int i = 0; i < m_CoolingTowerPlumes.Length; i++)
            {
                ParticleSystem ps = m_CoolingTowerPlumes[i];
                if (ps == null) continue;

                var emission = ps.emission;
                emission.rateOverTime = emissionRate;

                var main = ps.main;
                main.startSpeed = startSpeed;
                main.startColor = plumeColor;

                if (!ps.isPlaying)
                {
                    ps.Play();
                }
            }
        }

        private void UpdateSteamVents(float dt)
        {
            if (m_SteamVents == null || m_SteamVents.Length == 0) return;

            bool highState = m_Simulator.SafetyState != PlantSafetyState.Normal;
            bool aboveThreshold = m_Simulator.SteamPressureBar >= m_VentPressureThresholdBar;

            if (!highState && !aboveThreshold)
            {
                for (int i = 0; i < m_SteamVents.Length; i++)
                {
                    if (m_SteamVents[i] != null && m_SteamVents[i].isEmitting)
                    {
                        m_SteamVents[i].Stop(false, ParticleSystemStopBehavior.StopEmitting);
                    }
                }
                return;
            }

            m_VentTimer -= dt;
            float interval = highState ? 1.4f : m_NormalVentInterval;
            if (m_VentTimer <= 0f)
            {
                m_VentTimer = interval;
                int burstCount = highState ? 28 : 14;
                for (int i = 0; i < m_SteamVents.Length; i++)
                {
                    ParticleSystem vent = m_SteamVents[i];
                    if (vent == null) continue;
                    vent.Emit(burstCount);
                }
            }
        }

        private void UpdatePipeEmission()
        {
            float tempNorm = Mathf.InverseLerp(80f, m_Simulator.ScramTempThresholdC, m_Simulator.CoreTemperatureC);
            float flowPulse = 0.85f + 0.15f * Mathf.Sin(Time.time * (2.5f + m_Simulator.CoolingLoadNormalized * 4f));

            Color hotColor = tempNorm < 0.72f
                ? Color.Lerp(m_HotPipeCoolColor, m_HotPipeNominalColor, tempNorm / 0.72f)
                : Color.Lerp(m_HotPipeNominalColor, m_HotPipeOverheatColor, (tempNorm - 0.72f) / 0.28f);

            float hotIntensity = Mathf.Lerp(0.35f, 2.4f, tempNorm) * flowPulse;
            ApplyEmission(m_HotPipeRenderers, hotColor * hotIntensity);

            float coolIntensity = Mathf.Lerp(0.15f, 1.35f, m_Simulator.CoolingLoadNormalized) * flowPulse;
            ApplyEmission(m_CoolPipeRenderers, m_CoolPipeFlowColor * coolIntensity);
        }

        private void ApplyEmission(Renderer[] renderers, Color emissionColor)
        {
            if (renderers == null) return;
            for (int i = 0; i < renderers.Length; i++)
            {
                Renderer r = renderers[i];
                if (r == null) continue;
                r.GetPropertyBlock(m_PipeBlock);
                m_PipeBlock.SetColor(s_EmissionColorId, emissionColor);
                r.SetPropertyBlock(m_PipeBlock);
            }
        }

        private void UpdateStatusBeacons()
        {
            Color baseColor;
            float pulse;

            switch (m_Simulator.SafetyState)
            {
                case PlantSafetyState.HighTempWarning:
                    baseColor = m_WarningBeaconColor;
                    pulse = 0.45f + 0.55f * Mathf.Abs(Mathf.Sin(Time.time * 3.8f));
                    break;
                case PlantSafetyState.Scram:
                    baseColor = m_ScramBeaconColor;
                    pulse = Mathf.Sin(Time.time * 10f) > 0f ? 1.0f : 0.15f;
                    break;
                default:
                    baseColor = m_NormalBeaconColor;
                    pulse = 0.88f + 0.12f * Mathf.Sin(Time.time * 1.5f);
                    break;
            }

            if (m_BeaconBulbRenderers != null)
            {
                for (int i = 0; i < m_BeaconBulbRenderers.Length; i++)
                {
                    Renderer r = m_BeaconBulbRenderers[i];
                    if (r == null) continue;
                    r.GetPropertyBlock(m_BeaconBlock);
                    m_BeaconBlock.SetColor(s_BaseColorId, baseColor);
                    m_BeaconBlock.SetColor(s_EmissionColorId, baseColor * (3.2f * pulse));
                    r.SetPropertyBlock(m_BeaconBlock);
                }
            }

            if (m_BeaconLights != null)
            {
                for (int i = 0; i < m_BeaconLights.Length; i++)
                {
                    Light l = m_BeaconLights[i];
                    if (l == null) continue;
                    l.color = baseColor;
                    l.intensity = 5.5f * pulse;
                }
            }
        }

        public void ConfigureReferences(
            NuclearPlantSimulator simulator,
            ParticleSystem[] coolingTowerPlumes,
            ParticleSystem[] steamVents,
            Renderer[] hotPipeRenderers,
            Renderer[] coolPipeRenderers,
            Renderer[] beaconBulbRenderers,
            Light[] beaconLights)
        {
            m_Simulator = simulator;
            m_CoolingTowerPlumes = coolingTowerPlumes;
            m_SteamVents = steamVents;
            m_HotPipeRenderers = hotPipeRenderers;
            m_CoolPipeRenderers = coolPipeRenderers;
            m_BeaconBulbRenderers = beaconBulbRenderers;
            m_BeaconLights = beaconLights;
        }
    }
}
