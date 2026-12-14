using UnityEngine;

namespace NuclearPlant
{
    /// <summary>
    /// Axis-safe procedural humanoid bone animation for rigged worker models (e.g., Floreswa male01 metarig).
    /// Relaxes A-pose arms naturally, drives leg/arm stride while walking or fleeing, turns head when inspecting,
    /// and relaxes limbs smoothly when a worker lies downed in danger.
    /// </summary>
    public class WorkerRigAnimator : MonoBehaviour
    {
        [SerializeField] private Transform m_RigRoot;
        [SerializeField] private float m_ArmRelaxAngleDeg = 32f;
        [SerializeField] private float m_StrideFrequency = 3.2f;
        [SerializeField] private float m_MaxLegSwingDeg = 32f;
        [SerializeField] private float m_MaxArmSwingDeg = 26f;

        private Transform m_Spine;
        private Transform m_Head;
        private Transform m_ThighL;
        private Transform m_ThighR;
        private Transform m_ShinL;
        private Transform m_ShinR;
        private Transform m_UpperArmL;
        private Transform m_UpperArmR;
        private Transform m_ForearmL;
        private Transform m_ForearmR;

        private Quaternion m_RestSpine, m_RestHead;
        private Quaternion m_RestThighL, m_RestThighR, m_RestShinL, m_RestShinR;
        private Quaternion m_RestArmL, m_RestArmR, m_RestForearmL, m_RestForearmR;

        private Vector3 m_ThighLAxisX, m_ThighRAxisX, m_ShinLAxisX, m_ShinRAxisX;
        private Vector3 m_ArmLAxisX, m_ArmRAxisX, m_ArmLAxisZ, m_ArmRAxisZ;
        private Vector3 m_ForearmLAxisX, m_ForearmRAxisX;
        private Vector3 m_HeadAxisY, m_HeadAxisX;

        private Vector3 m_RestSpineLocalPos;
        private bool m_Initialized;
        private float m_WalkPhase;
        private float m_InspectPhase;
        private float m_SmoothedSpeed;

        public void InitializeRig(Transform rigRoot)
        {
            m_RigRoot = rigRoot;
            m_Initialized = false;
            TryCacheBones();
        }

        private void Awake()
        {
            TryCacheBones();
        }

        public void UpdateMotion(float speed, bool isInspecting, bool isDowned, float dt)
        {
            if (!m_Initialized)
            {
                TryCacheBones();
                if (!m_Initialized) return;
            }

            if (isDowned)
            {
                ApplyDownedPose();
                return;
            }

            m_SmoothedSpeed = Mathf.Lerp(m_SmoothedSpeed, speed, 1f - Mathf.Exp(-dt * 10f));
            float strideNorm = Mathf.Clamp01(m_SmoothedSpeed / 2.6f);

            if (strideNorm > 0.04f)
            {
                float freq = Mathf.Lerp(m_StrideFrequency * 0.75f, m_StrideFrequency * 1.45f, strideNorm);
                m_WalkPhase += dt * freq * Mathf.PI * 2f;
            }
            else
            {
                // Settle smoothly back to neutral stance when stopped.
                m_WalkPhase = Mathf.MoveTowardsAngle(m_WalkPhase * Mathf.Rad2Deg, 0f, dt * 360f) * Mathf.Deg2Rad;
            }

            float sin = Mathf.Sin(m_WalkPhase);
            float legSwing = sin * m_MaxLegSwingDeg * strideNorm;
            float armSwing = sin * m_MaxArmSwingDeg * strideNorm;

            // Legs swing cleanly forward/backward around character right axis.
            if (m_ThighL != null)
                m_ThighL.localRotation = m_RestThighL * Quaternion.AngleAxis(-legSwing, m_ThighLAxisX);
            if (m_ThighR != null)
                m_ThighR.localRotation = m_RestThighR * Quaternion.AngleAxis(legSwing, m_ThighRAxisX);

            // Subtle knee bend on trailing leg.
            float kneeL = Mathf.Max(0f, -sin) * 28f * strideNorm;
            float kneeR = Mathf.Max(0f, sin) * 28f * strideNorm;
            if (m_ShinL != null)
                m_ShinL.localRotation = m_RestShinL * Quaternion.AngleAxis(kneeL, m_ShinLAxisX);
            if (m_ShinR != null)
                m_ShinR.localRotation = m_RestShinR * Quaternion.AngleAxis(kneeR, m_ShinRAxisX);

            // Arms relax naturally down from A-pose and swing opposite the legs.
            if (m_UpperArmL != null)
            {
                m_UpperArmL.localRotation = m_RestArmL
                    * Quaternion.AngleAxis(m_ArmRelaxAngleDeg, m_ArmLAxisZ)
                    * Quaternion.AngleAxis(armSwing, m_ArmLAxisX);
            }
            if (m_UpperArmR != null)
            {
                m_UpperArmR.localRotation = m_RestArmR
                    * Quaternion.AngleAxis(-m_ArmRelaxAngleDeg, m_ArmRAxisZ)
                    * Quaternion.AngleAxis(-armSwing, m_ArmRAxisX);
            }

            float elbowBendL = 12f + Mathf.Max(0f, -sin) * 18f * strideNorm;
            float elbowBendR = 12f + Mathf.Max(0f, sin) * 18f * strideNorm;
            if (m_ForearmL != null)
                m_ForearmL.localRotation = m_RestForearmL * Quaternion.AngleAxis(-elbowBendL, m_ForearmLAxisX);
            if (m_ForearmR != null)
                m_ForearmR.localRotation = m_RestForearmR * Quaternion.AngleAxis(-elbowBendR, m_ForearmRAxisX);

            // Subtle walk bob on pelvis/spine.
            if (m_Spine != null)
            {
                float bob = Mathf.Abs(Mathf.Sin(m_WalkPhase)) * 0.045f * strideNorm;
                m_Spine.localPosition = m_RestSpineLocalPos + new Vector3(0f, bob, 0f);
                m_Spine.localRotation = m_RestSpine;
            }

            // Head gently scans left/right while inspecting equipment.
            if (m_Head != null)
            {
                if (isInspecting)
                {
                    m_InspectPhase += dt * 1.6f;
                    float yaw = Mathf.Sin(m_InspectPhase) * 24f;
                    float pitch = Mathf.Sin(m_InspectPhase * 0.65f) * 8f;
                    m_Head.localRotation = m_RestHead
                        * Quaternion.AngleAxis(yaw, m_HeadAxisY)
                        * Quaternion.AngleAxis(pitch, m_HeadAxisX);
                }
                else
                {
                    m_Head.localRotation = Quaternion.Slerp(m_Head.localRotation, m_RestHead, 1f - Mathf.Exp(-dt * 8f));
                }
            }
        }

        private void ApplyDownedPose()
        {
            // Limp relaxed arms/legs while lying flat on the ground.
            if (m_ThighL != null) m_ThighL.localRotation = m_RestThighL * Quaternion.AngleAxis(6f, m_ThighLAxisX);
            if (m_ThighR != null) m_ThighR.localRotation = m_RestThighR * Quaternion.AngleAxis(-4f, m_ThighRAxisX);
            if (m_ShinL != null) m_ShinL.localRotation = m_RestShinL * Quaternion.AngleAxis(10f, m_ShinLAxisX);
            if (m_ShinR != null) m_ShinR.localRotation = m_RestShinR * Quaternion.AngleAxis(4f, m_ShinRAxisX);
            if (m_UpperArmL != null) m_UpperArmL.localRotation = m_RestArmL * Quaternion.AngleAxis(m_ArmRelaxAngleDeg * 0.45f, m_ArmLAxisZ);
            if (m_UpperArmR != null) m_UpperArmR.localRotation = m_RestArmR * Quaternion.AngleAxis(-m_ArmRelaxAngleDeg * 0.55f, m_ArmRAxisZ);
            if (m_ForearmL != null) m_ForearmL.localRotation = m_RestForearmL;
            if (m_ForearmR != null) m_ForearmR.localRotation = m_RestForearmR;
            if (m_Spine != null)
            {
                m_Spine.localPosition = m_RestSpineLocalPos;
                m_Spine.localRotation = m_RestSpine;
            }
            if (m_Head != null)
            {
                m_Head.localRotation = m_RestHead * Quaternion.AngleAxis(18f, m_HeadAxisY);
            }
        }

        private void TryCacheBones()
        {
            if (m_RigRoot == null)
            {
                m_RigRoot = FindChildRecursive(transform, "metarig");
            }
            if (m_RigRoot == null) return;

            m_Spine = FindChildRecursive(m_RigRoot, "spine");
            m_Head = FindChildRecursive(m_RigRoot, "spine.006");
            m_ThighL = FindChildRecursive(m_RigRoot, "thigh.L");
            m_ThighR = FindChildRecursive(m_RigRoot, "thigh.R");
            m_ShinL = FindChildRecursive(m_RigRoot, "shin.L");
            m_ShinR = FindChildRecursive(m_RigRoot, "shin.R");
            m_UpperArmL = FindChildRecursive(m_RigRoot, "upper_arm.L");
            m_UpperArmR = FindChildRecursive(m_RigRoot, "upper_arm.R");
            m_ForearmL = FindChildRecursive(m_RigRoot, "forearm.L");
            m_ForearmR = FindChildRecursive(m_RigRoot, "forearm.R");

            if (m_Spine == null || m_ThighL == null || m_ThighR == null) return;

            Transform rootRef = transform;
            Vector3 wRight = rootRef.right;
            Vector3 wUp = rootRef.up;
            Vector3 wFwd = rootRef.forward;

            m_RestSpine = m_Spine.localRotation;
            m_RestSpineLocalPos = m_Spine.localPosition;
            if (m_Head != null)
            {
                m_RestHead = m_Head.localRotation;
                m_HeadAxisY = m_Head.InverseTransformDirection(wUp).normalized;
                m_HeadAxisX = m_Head.InverseTransformDirection(wRight).normalized;
            }
            if (m_ThighL != null) { m_RestThighL = m_ThighL.localRotation; m_ThighLAxisX = m_ThighL.InverseTransformDirection(wRight).normalized; }
            if (m_ThighR != null) { m_RestThighR = m_ThighR.localRotation; m_ThighRAxisX = m_ThighR.InverseTransformDirection(wRight).normalized; }
            if (m_ShinL != null) { m_RestShinL = m_ShinL.localRotation; m_ShinLAxisX = m_ShinL.InverseTransformDirection(wRight).normalized; }
            if (m_ShinR != null) { m_RestShinR = m_ShinR.localRotation; m_ShinRAxisX = m_ShinR.InverseTransformDirection(wRight).normalized; }
            if (m_UpperArmL != null)
            {
                m_RestArmL = m_UpperArmL.localRotation;
                m_ArmLAxisX = m_UpperArmL.InverseTransformDirection(wRight).normalized;
                m_ArmLAxisZ = m_UpperArmL.InverseTransformDirection(wFwd).normalized;
            }
            if (m_UpperArmR != null)
            {
                m_RestArmR = m_UpperArmR.localRotation;
                m_ArmRAxisX = m_UpperArmR.InverseTransformDirection(wRight).normalized;
                m_ArmRAxisZ = m_UpperArmR.InverseTransformDirection(wFwd).normalized;
            }
            if (m_ForearmL != null) { m_RestForearmL = m_ForearmL.localRotation; m_ForearmLAxisX = m_ForearmL.InverseTransformDirection(wRight).normalized; }
            if (m_ForearmR != null) { m_RestForearmR = m_ForearmR.localRotation; m_ForearmRAxisX = m_ForearmR.InverseTransformDirection(wRight).normalized; }

            m_Initialized = true;
        }

        private static Transform FindChildRecursive(Transform parent, string targetName)
        {
            if (parent.name == targetName) return parent;
            for (int i = 0; i < parent.childCount; i++)
            {
                Transform found = FindChildRecursive(parent.GetChild(i), targetName);
                if (found != null) return found;
            }
            return null;
        }
    }
}
