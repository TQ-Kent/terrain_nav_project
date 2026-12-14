using UnityEngine;

namespace NuclearPlant
{
    /// <summary>
    /// Deterministic kinematic moving obstacle for the phased navigation benchmark arena.
    /// Uses Rigidbody.MovePosition/MoveRotation in FixedUpdate so 3D physics collisions
    /// and 2D LiDAR raycasts stay synchronized with exact ground-truth velocity.
    /// </summary>
    [RequireComponent(typeof(CapsuleCollider))]
    [RequireComponent(typeof(Rigidbody))]
    public class BenchmarkDynamicObstacle : MonoBehaviour
    {
        [Header("Patrol Path (Local to Parent Phase Root)")]
        public Vector3 startLocalPos = new Vector3(0f, 0f, -2.5f);
        public Vector3 endLocalPos = new Vector3(0f, 0f, 2.5f);

        [Header("Motion Profile")]
        [Min(0f)] public float speed = 0.35f;
        [Range(0f, 1f)] public float initialT = 0.15f;
        public bool startMovingToEnd = true;
        public float colliderRadius = 0.30f;
        public string roleLabel = "SlowCrosser";

        public Vector3 CurrentVelocity { get; private set; }

        private Rigidbody m_Rb;
        private float m_Progress;
        private int m_Dir;
        private float m_PathLength;

        public Vector3 WorldStart => transform.parent != null
            ? transform.parent.TransformPoint(startLocalPos)
            : startLocalPos;

        public Vector3 WorldEnd => transform.parent != null
            ? transform.parent.TransformPoint(endLocalPos)
            : endLocalPos;

        public Vector3 InitialWorldPos => Vector3.Lerp(WorldStart, WorldEnd, Mathf.Clamp01(initialT));

        public Vector3 InitialVelocity
        {
            get
            {
                Vector3 delta = WorldEnd - WorldStart;
                float len = delta.magnitude;
                if (len < 1e-4f || speed <= 0f) return Vector3.zero;
                return (delta / len) * (startMovingToEnd ? speed : -speed);
            }
        }

        private void Awake()
        {
            m_Rb = GetComponent<Rigidbody>();
            m_Rb.isKinematic = true;
            m_Rb.useGravity = false;
            m_Rb.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
            m_Rb.interpolation = RigidbodyInterpolation.Interpolate;

            ResetMotion();
        }

        public void ResetMotion()
        {
            m_Progress = Mathf.Clamp01(initialT);
            m_Dir = startMovingToEnd ? 1 : -1;
            m_PathLength = Mathf.Max(0.01f, Vector3.Distance(WorldStart, WorldEnd));
            Vector3 wp = Vector3.Lerp(WorldStart, WorldEnd, m_Progress);
            transform.position = wp;
            CurrentVelocity = InitialVelocity;
            if (CurrentVelocity.sqrMagnitude > 1e-4f)
                transform.rotation = Quaternion.LookRotation(CurrentVelocity.normalized, Vector3.up);
        }

        private void FixedUpdate()
        {
            if (speed <= 0f || m_PathLength < 0.02f)
            {
                CurrentVelocity = Vector3.zero;
                return;
            }

            Vector3 ws = WorldStart;
            Vector3 we = WorldEnd;
            m_PathLength = Mathf.Max(0.01f, Vector3.Distance(ws, we));

            float step = (speed * Time.fixedDeltaTime) / m_PathLength;
            m_Progress += m_Dir * step;

            if (m_Progress >= 1f)
            {
                m_Progress = 1f - (m_Progress - 1f);
                m_Dir = -1;
            }
            else if (m_Progress <= 0f)
            {
                m_Progress = -m_Progress;
                m_Dir = 1;
            }

            m_Progress = Mathf.Clamp01(m_Progress);
            Vector3 nextPos = Vector3.Lerp(ws, we, m_Progress);
            Vector3 dirVec = ((we - ws) / m_PathLength) * m_Dir;
            CurrentVelocity = dirVec * speed;

            m_Rb.MovePosition(nextPos);
            if (dirVec.sqrMagnitude > 1e-4f)
            {
                m_Rb.MoveRotation(Quaternion.LookRotation(dirVec, Vector3.up));
            }
        }

        private void OnDrawGizmosSelected()
        {
            Vector3 ws = WorldStart + Vector3.up * 0.25f;
            Vector3 we = WorldEnd + Vector3.up * 0.25f;
            Gizmos.color = speed > 0.8f ? new Color(1f, 0.25f, 0.2f) : new Color(1f, 0.8f, 0.1f);
            Gizmos.DrawLine(ws, we);
            Gizmos.DrawSphere(ws, 0.12f);
            Gizmos.DrawSphere(we, 0.12f);
        }
    }
}
