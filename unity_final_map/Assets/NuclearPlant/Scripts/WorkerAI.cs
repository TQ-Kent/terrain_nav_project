using UnityEngine;
using UnityEngine.AI;

namespace NuclearPlant
{
    public enum WorkerSpeedProfile
    {
        Custom = 0,
        SlowQ09 = 1,
        FastDynamic = 2
    }

    public enum WorkerState
    {
        Patrolling,
        Inspecting,
        Evacuating,
        Assembled,
        InDanger,
        Fleeing,
        ScatteredSafe
    }

    /// <summary>
    /// Autonomous NavMesh worker AI that patrols nuclear facility waypoints, pauses to inspect
    /// equipment, drives Animator hooks (Idle / Walk / Inspect), and evacuates to a designated
    /// assembly point during an emergency SCRAM event.
    /// </summary>
    [RequireComponent(typeof(NavMeshAgent))]
    public class WorkerAI : MonoBehaviour
    {
        [Header("Simulation & Navigation")]
        [Tooltip("Reference to the NuclearPlantSimulator for SCRAM emergency notifications.")]
        [SerializeField] private NuclearPlantSimulator m_Simulator;

        [Tooltip("Patrol waypoints around the facility (Reactor Entrance, Turbine Hall, Cooling Towers, Switchyard, Control Room).")]
        [SerializeField] private Transform[] m_PatrolWaypoints;

        [Tooltip("Designated emergency assembly point used during a SCRAM event.")]
        [SerializeField] private Transform m_AssemblyPoint;

        [Header("Behavior Settings")]
        [Tooltip("If enabled, workers choose random next waypoints; otherwise they patrol sequentially.")]
        [SerializeField] private bool m_RandomPatrol = true;

        [Tooltip("Minimum pause duration while inspecting equipment (seconds).")]
        [SerializeField] private float m_MinInspectSeconds = 3f;

        [Tooltip("Maximum pause duration while inspecting equipment (seconds).")]
        [SerializeField] private float m_MaxInspectSeconds = 8f;

        [Tooltip("Preset speed profile for obstacle avoidance testing (SlowQ09: 0.35/0.40 m/s; FastDynamic: 1.65/2.95 m/s; Custom: use serialized speeds below).")]
        [SerializeField] private WorkerSpeedProfile m_SpeedProfile = WorkerSpeedProfile.Custom;

        [Tooltip("Walking speed during normal patrol (m/s).")]
        [SerializeField] private float m_PatrolSpeed = 2.5f;

        [Tooltip("Brisk evacuation speed during SCRAM (m/s).")]
        [SerializeField] private float m_EvacuateSpeed = 4.5f;

        [Tooltip("Arrival distance threshold for waypoints (m).")]
        [SerializeField] private float m_ArrivalThreshold = 0.85f;

        [Tooltip("Radial muster spacing around the assembly point so workers do not stack on one spot (m).")]
        [SerializeField] private float m_AssemblySpreadRadius = 3.2f;

        [Header("Animation Hooks")]
        [Tooltip("Optional Animator with Speed (float), IsWalking (bool), and IsInspecting (bool) parameters.")]
        [SerializeField] private Animator m_Animator;

        [Tooltip("Optional procedural rig animator for rigged humanoid models (e.g., male01 metarig).")]
        [SerializeField] private WorkerRigAnimator m_RigAnimator;

        [SerializeField] private string m_SpeedParam = "Speed";
        [SerializeField] private string m_IsWalkingParam = "IsWalking";
        [SerializeField] private string m_IsInspectingParam = "IsInspecting";

        [Header("Danger / Distress Visuals")]
        [Tooltip("Visual mesh child tilted/lowered when this worker is incapacitated or in danger.")]
        [SerializeField] private Transform m_VisualRoot;

        [Tooltip("Optional SOS distress beacon sphere shown above the worker when in danger.")]
        [SerializeField] private Renderer m_DistressBeaconRenderer;

        [Tooltip("Optional pulsing red point light shown when this worker is in danger.")]
        [SerializeField] private Light m_DistressBeaconLight;

        private static readonly int s_EmissionColorId = Shader.PropertyToID("_EmissionColor");

        private NavMeshAgent m_Agent;
        private CapsuleCollider m_CapsuleCollider;
        private WorkerState m_CurrentState = WorkerState.Patrolling;
        private int m_CurrentWaypointIndex = -1;
        private float m_InspectTimer;
        private Vector3 m_MusterOffset;
        private Vector3 m_DefaultVisualLocalPos;
        private Quaternion m_DefaultVisualLocalRot = Quaternion.identity;
        private Vector3 m_DefaultBeaconLocalPos = new Vector3(0f, 1.72f, 0f);
        private bool m_CachedVisualDefaults;
        private PlantHazardType m_ActiveHazardType = PlantHazardType.None;
        private string m_DangerReason = string.Empty;
        private MaterialPropertyBlock m_BeaconMpb;

        private bool m_HasSpeedParam;
        private bool m_HasWalkingParam;
        private bool m_HasInspectingParam;

        public WorkerState CurrentState => m_CurrentState;
        public WorkerSpeedProfile SpeedProfile => m_SpeedProfile;
        public float PatrolSpeed => m_PatrolSpeed;
        public float EvacuateSpeed => m_EvacuateSpeed;
        public bool IsInDanger => m_CurrentState == WorkerState.InDanger;
        public bool IsFleeingOrScattered => m_CurrentState == WorkerState.Fleeing || m_CurrentState == WorkerState.ScatteredSafe;
        public PlantHazardType ActiveHazardType => m_ActiveHazardType;
        public string DangerReason => m_DangerReason;

        private void Awake()
        {
            m_Agent = GetComponent<NavMeshAgent>();
            m_CapsuleCollider = GetComponent<CapsuleCollider>();
            ApplySpeedProfile(m_SpeedProfile);
            if (m_Animator == null)
            {
                m_Animator = GetComponentInChildren<Animator>();
            }
            if (m_RigAnimator == null)
            {
                m_RigAnimator = GetComponent<WorkerRigAnimator>() ?? GetComponentInChildren<WorkerRigAnimator>();
            }
            if (m_Simulator == null)
            {
                m_Simulator = FindFirstObjectByType<NuclearPlantSimulator>();
            }

            CacheAnimatorParameters();
            CacheVisualDefaults();
            SetDistressVisualActive(false);

            // Deterministic per-worker offset at the emergency assembly area.
            float angle = (Mathf.Abs(GetInstanceID()) % 360) * Mathf.Deg2Rad;
            float radius = 1.1f + ((Mathf.Abs(GetInstanceID()) % 100) / 100f) * m_AssemblySpreadRadius;
            m_MusterOffset = new Vector3(Mathf.Cos(angle) * radius, 0f, Mathf.Sin(angle) * radius);
        }

        private void OnEnable()
        {
            if (m_Simulator != null)
            {
                m_Simulator.OnSafetyStateChanged += HandleSafetyStateChanged;
            }
        }

        private void OnDisable()
        {
            if (m_Simulator != null)
            {
                m_Simulator.OnSafetyStateChanged -= HandleSafetyStateChanged;
            }
        }

        private void Start()
        {
            EnsureOnNavMesh();

            if (m_Simulator != null && m_Simulator.SafetyState == PlantSafetyState.Scram)
            {
                BeginEvacuation();
            }
            else
            {
                BeginNextPatrolLeg();
            }
        }

        private void Update()
        {
            if (m_Agent == null || !m_Agent.isOnNavMesh) return;

            switch (m_CurrentState)
            {
                case WorkerState.Patrolling:
                    if (!m_Agent.pathPending && m_Agent.remainingDistance <= m_ArrivalThreshold)
                    {
                        BeginInspection();
                    }
                    break;

                case WorkerState.Inspecting:
                    m_InspectTimer -= Time.deltaTime;
                    if (m_InspectTimer <= 0f)
                    {
                        BeginNextPatrolLeg();
                    }
                    break;

                case WorkerState.Evacuating:
                    if (!m_Agent.pathPending && m_Agent.remainingDistance <= m_ArrivalThreshold + 0.4f)
                    {
                        m_CurrentState = WorkerState.Assembled;
                        m_Agent.isStopped = true;
                    }
                    break;

                case WorkerState.Assembled:
                    break;

                case WorkerState.InDanger:
                    UpdateDistressBeaconPulse();
                    break;

                case WorkerState.Fleeing:
                    if (!m_Agent.pathPending && m_Agent.remainingDistance <= m_ArrivalThreshold + 0.35f)
                    {
                        m_CurrentState = WorkerState.ScatteredSafe;
                        m_Agent.isStopped = true;
                    }
                    break;

                case WorkerState.ScatteredSafe:
                    break;
            }

            UpdateAnimator();
        }

        private void HandleSafetyStateChanged(PlantSafetyState state)
        {
            // Incapacitated or fallen workers remain in danger until cleared/rescued.
            if (m_CurrentState == WorkerState.InDanger) return;

            if (state == PlantSafetyState.Scram)
            {
                BeginEvacuation();
            }
            else if (m_CurrentState == WorkerState.Evacuating || m_CurrentState == WorkerState.Assembled)
            {
                BeginNextPatrolLeg();
            }
        }

        public void FleeToSafePoint(Vector3 safeTargetWorld)
        {
            if (m_CurrentState == WorkerState.InDanger || m_Agent == null) return;

            EnsureOnNavMesh();
            if (!m_Agent.isOnNavMesh) return;

            m_CurrentState = WorkerState.Fleeing;
            m_Agent.isStopped = false;
            m_Agent.speed = m_EvacuateSpeed * 1.15f;
            m_Agent.autoBraking = true;

            if (NavMesh.SamplePosition(safeTargetWorld, out NavMeshHit hit, 6f, m_Agent.areaMask))
            {
                m_Agent.SetDestination(hit.position);
            }
            else
            {
                m_Agent.SetDestination(safeTargetWorld);
            }
        }

        public void ResumePatrolFromFlee()
        {
            if (m_CurrentState != WorkerState.Fleeing && m_CurrentState != WorkerState.ScatteredSafe) return;

            if (m_Simulator != null && m_Simulator.SafetyState == PlantSafetyState.Scram)
            {
                BeginEvacuation();
            }
            else
            {
                BeginNextPatrolLeg();
            }
        }

        public void SetInDanger(PlantHazardType hazardType, string reason, Vector3? incidentPosition = null, bool collapsePose = true)
        {
            CacheVisualDefaults();
            m_ActiveHazardType = hazardType;
            m_DangerReason = reason ?? string.Empty;
            m_CurrentState = WorkerState.InDanger;

            if (m_Agent != null)
            {
                EnsureOnNavMesh();
                if (incidentPosition.HasValue && m_Agent.isOnNavMesh)
                {
                    if (NavMesh.SamplePosition(incidentPosition.Value, out NavMeshHit hit, 5f, m_Agent.areaMask))
                    {
                        m_Agent.Warp(hit.position);
                    }
                }
                if (m_Agent.isOnNavMesh)
                {
                    m_Agent.isStopped = true;
                    m_Agent.ResetPath();
                }
            }

            // Pause Animator so idle/walk clips never override the fallen horizontal posture.
            if (m_Animator != null)
            {
                m_Animator.enabled = false;
            }

            if (m_VisualRoot != null)
            {
                // Lie flat on back horizontally on the ground (face, hi-vis vest, and helmet clearly visible from above).
                m_VisualRoot.localPosition = m_DefaultVisualLocalPos + new Vector3(0f, 0.12f, 0.62f);
                m_VisualRoot.localRotation = m_DefaultVisualLocalRot * Quaternion.Euler(-90f, 0f, 0f);
            }

            if (m_CapsuleCollider != null)
            {
                // Re-orient collider horizontally to match fallen body for physical collision & 2D LiDAR detection.
                m_CapsuleCollider.direction = 2; // Z-axis
                m_CapsuleCollider.radius = 0.24f;
                m_CapsuleCollider.height = 1.40f;
                m_CapsuleCollider.center = new Vector3(0f, 0.22f, 0.55f);
            }

            if (m_RigAnimator != null)
            {
                m_RigAnimator.UpdateMotion(0f, false, true, 0f);
            }

            if (m_DistressBeaconRenderer != null)
            {
                m_DistressBeaconRenderer.transform.localPosition = new Vector3(0f, 0.92f, 0f);
            }

            SetDistressVisualActive(true);
        }

        public void ClearDanger()
        {
            if (m_CurrentState != WorkerState.InDanger) return;

            m_ActiveHazardType = PlantHazardType.None;
            m_DangerReason = string.Empty;

            if (m_VisualRoot != null && m_CachedVisualDefaults)
            {
                m_VisualRoot.localPosition = m_DefaultVisualLocalPos;
                m_VisualRoot.localRotation = m_DefaultVisualLocalRot;
            }

            if (m_CapsuleCollider != null)
            {
                m_CapsuleCollider.direction = 1; // Y-axis upright
                m_CapsuleCollider.radius = 0.30f;
                m_CapsuleCollider.height = 1.45f;
                m_CapsuleCollider.center = new Vector3(0f, 0.725f, 0f);
            }

            if (m_DistressBeaconRenderer != null)
            {
                m_DistressBeaconRenderer.transform.localPosition = m_DefaultBeaconLocalPos;
            }

            if (m_Animator != null)
            {
                m_Animator.enabled = true;
            }

            SetDistressVisualActive(false);

            if (m_Simulator != null && m_Simulator.SafetyState == PlantSafetyState.Scram)
            {
                BeginEvacuation();
            }
            else
            {
                BeginNextPatrolLeg();
            }
        }

        public void ConfigureDangerVisuals(Transform visualRoot, Renderer beaconRenderer, Light beaconLight)
        {
            m_VisualRoot = visualRoot;
            m_DistressBeaconRenderer = beaconRenderer;
            m_DistressBeaconLight = beaconLight;
            m_CachedVisualDefaults = false;
            CacheVisualDefaults();
            SetDistressVisualActive(false);
        }

        private void CacheVisualDefaults()
        {
            if (m_CachedVisualDefaults) return;
            if (m_VisualRoot == null && transform.childCount > 0)
            {
                m_VisualRoot = transform.Find("Visuals") ?? transform.Find("Visual") ?? transform.GetChild(0);
            }
            if (m_DistressBeaconRenderer != null)
            {
                m_DefaultBeaconLocalPos = m_DistressBeaconRenderer.transform.localPosition;
            }
            if (m_VisualRoot != null)
            {
                m_DefaultVisualLocalPos = m_VisualRoot.localPosition;
                m_DefaultVisualLocalRot = m_VisualRoot.localRotation;
                m_CachedVisualDefaults = true;
            }
        }

        private void SetDistressVisualActive(bool active)
        {
            if (m_DistressBeaconRenderer != null)
            {
                m_DistressBeaconRenderer.gameObject.SetActive(active);
            }
            if (m_DistressBeaconLight != null)
            {
                m_DistressBeaconLight.enabled = active;
            }
        }

        private void UpdateDistressBeaconPulse()
        {
            float pulse = 0.25f + 0.75f * Mathf.Abs(Mathf.Sin(Time.time * 6.5f));
            Color red = new Color(1f, 0.14f, 0.08f, 1f);

            if (m_DistressBeaconRenderer != null)
            {
                if (m_BeaconMpb == null) m_BeaconMpb = new MaterialPropertyBlock();
                m_DistressBeaconRenderer.GetPropertyBlock(m_BeaconMpb);
                m_BeaconMpb.SetColor(s_EmissionColorId, red * (4.2f * pulse));
                m_DistressBeaconRenderer.SetPropertyBlock(m_BeaconMpb);
            }

            if (m_DistressBeaconLight != null)
            {
                m_DistressBeaconLight.color = red;
                m_DistressBeaconLight.intensity = 4.5f * pulse;
            }
        }

        public void BeginEvacuation()
        {
            if (m_AssemblyPoint == null || m_Agent == null || !m_Agent.isOnNavMesh) return;

            m_CurrentState = WorkerState.Evacuating;
            m_Agent.isStopped = false;
            m_Agent.speed = m_EvacuateSpeed;
            m_Agent.autoBraking = true;

            Vector3 target = m_AssemblyPoint.position + m_MusterOffset;
            if (NavMesh.SamplePosition(target, out NavMeshHit hit, 5f, m_Agent.areaMask))
            {
                m_Agent.SetDestination(hit.position);
            }
            else
            {
                m_Agent.SetDestination(m_AssemblyPoint.position);
            }
        }

        private void BeginInspection()
        {
            m_CurrentState = WorkerState.Inspecting;
            m_Agent.isStopped = true;
            m_InspectTimer = Random.Range(m_MinInspectSeconds, m_MaxInspectSeconds);
        }

        private void BeginNextPatrolLeg()
        {
            if (m_PatrolWaypoints == null || m_PatrolWaypoints.Length == 0 || m_Agent == null || !m_Agent.isOnNavMesh)
            {
                m_CurrentState = WorkerState.Inspecting;
                m_InspectTimer = m_MinInspectSeconds;
                return;
            }

            int nextIndex;
            if (m_RandomPatrol && m_PatrolWaypoints.Length > 1)
            {
                nextIndex = Random.Range(0, m_PatrolWaypoints.Length);
                if (nextIndex == m_CurrentWaypointIndex)
                {
                    nextIndex = (nextIndex + 1) % m_PatrolWaypoints.Length;
                }
            }
            else
            {
                nextIndex = (m_CurrentWaypointIndex + 1) % m_PatrolWaypoints.Length;
            }

            m_CurrentWaypointIndex = nextIndex;
            Transform waypoint = m_PatrolWaypoints[m_CurrentWaypointIndex];
            if (waypoint == null) return;

            m_CurrentState = WorkerState.Patrolling;
            m_Agent.isStopped = false;
            m_Agent.speed = m_PatrolSpeed;
            m_Agent.autoBraking = true;

            if (NavMesh.SamplePosition(waypoint.position, out NavMeshHit hit, 4f, m_Agent.areaMask))
            {
                m_Agent.SetDestination(hit.position);
            }
            else
            {
                m_Agent.SetDestination(waypoint.position);
            }
        }

        private void EnsureOnNavMesh()
        {
            if (m_Agent == null || m_Agent.isOnNavMesh) return;
            if (NavMesh.SamplePosition(transform.position, out NavMeshHit hit, 10f, m_Agent.areaMask))
            {
                m_Agent.Warp(hit.position);
            }
        }

        private void CacheAnimatorParameters()
        {
            if (m_Animator == null || m_Animator.runtimeAnimatorController == null) return;
            foreach (AnimatorControllerParameter param in m_Animator.parameters)
            {
                if (param.name == m_SpeedParam && param.type == AnimatorControllerParameterType.Float)
                    m_HasSpeedParam = true;
                else if (param.name == m_IsWalkingParam && param.type == AnimatorControllerParameterType.Bool)
                    m_HasWalkingParam = true;
                else if (param.name == m_IsInspectingParam && param.type == AnimatorControllerParameterType.Bool)
                    m_HasInspectingParam = true;
            }
        }

        private void UpdateAnimator()
        {
            float speed = m_Agent != null ? m_Agent.velocity.magnitude : 0f;
            bool isWalking = speed > 0.15f && (m_CurrentState == WorkerState.Patrolling || m_CurrentState == WorkerState.Evacuating || m_CurrentState == WorkerState.Fleeing);
            bool isInspecting = m_CurrentState == WorkerState.Inspecting;
            bool isDowned = m_CurrentState == WorkerState.InDanger;

            if (m_RigAnimator != null)
            {
                m_RigAnimator.UpdateMotion(isWalking ? speed : 0f, isInspecting, isDowned, Time.deltaTime);
            }

            if (m_Animator == null || !m_Animator.enabled) return;

            if (m_HasSpeedParam) m_Animator.SetFloat(m_SpeedParam, speed);
            if (m_HasWalkingParam) m_Animator.SetBool(m_IsWalkingParam, isWalking);
            if (m_HasInspectingParam) m_Animator.SetBool(m_IsInspectingParam, isInspecting);
        }

        public void ApplySpeedProfile(WorkerSpeedProfile profile)
        {
            m_SpeedProfile = profile;
            switch (profile)
            {
                case WorkerSpeedProfile.SlowQ09:
                    m_PatrolSpeed = 0.35f;
                    m_EvacuateSpeed = 0.40f;
                    break;
                case WorkerSpeedProfile.FastDynamic:
                    m_PatrolSpeed = 1.65f;
                    m_EvacuateSpeed = 2.95f;
                    break;
            }

            if (m_Agent != null)
            {
                if (m_CurrentState == WorkerState.Evacuating)
                    m_Agent.speed = m_EvacuateSpeed;
                else if (m_CurrentState == WorkerState.Fleeing)
                    m_Agent.speed = m_EvacuateSpeed * 1.15f;
                else
                    m_Agent.speed = m_PatrolSpeed;
            }
        }

        public void Configure(
            NuclearPlantSimulator simulator,
            Transform[] patrolWaypoints,
            Transform assemblyPoint,
            int initialWaypointIndex,
            bool randomPatrol = true)
        {
            m_Simulator = simulator;
            m_PatrolWaypoints = patrolWaypoints;
            m_AssemblyPoint = assemblyPoint;
            m_CurrentWaypointIndex = initialWaypointIndex;
            m_RandomPatrol = randomPatrol;
        }
    }
}
