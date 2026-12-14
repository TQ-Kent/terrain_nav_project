using UnityEngine;

namespace NuclearPlant
{
    /// <summary>
    /// Metadata component attached to each phase arena root in AlgorithmBenchmarkArena.unity.
    /// Provides exact start/goal poses, bounds, and phase descriptors for Unity runners or ROS 2 bridges.
    /// </summary>
    public class BenchmarkPhaseDefinition : MonoBehaviour
    {
        public int phaseIndex = 1;
        public string phaseId = "P1_OpenField";
        public string phaseTitle = "Phase 1: Open Free Field";
        public string difficultyTier = "Easy";
        public Vector2 arenaSize = new Vector2(20f, 12f);
        public Vector3 startLocalPos = new Vector3(-8f, 0f, 0f);
        public Vector3 goalLocalPos = new Vector3(8f, 0f, 0f);
        public float startYawDeg = 0f;
        public float maxTimeSec = 45f;
        [TextArea(2, 4)]
        public string description = "";

        public Vector3 WorldStart => transform.TransformPoint(startLocalPos);
        public Vector3 WorldGoal => transform.TransformPoint(goalLocalPos);

        private void OnDrawGizmos()
        {
            Vector3 c = transform.position + Vector3.up * 0.05f;
            Gizmos.color = new Color(0.2f, 0.7f, 1f, 0.6f);
            Gizmos.DrawWireCube(c, new Vector3(arenaSize.x, 0.1f, arenaSize.y));

            Gizmos.color = new Color(0.15f, 0.85f, 0.35f, 0.9f);
            Gizmos.DrawWireSphere(WorldStart + Vector3.up * 0.15f, 0.30f);

            Gizmos.color = new Color(0.95f, 0.25f, 0.2f, 0.9f);
            Gizmos.DrawWireSphere(WorldGoal + Vector3.up * 0.15f, 0.30f);
        }
    }
}
