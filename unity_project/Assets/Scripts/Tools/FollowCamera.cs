using UnityEngine;

namespace TerrainNavigation.Tools
{
    /// <summary>
    /// Demo camera. Tours the robots by default; keys 1-9 hold one robot, 0 shows the whole yard,
    /// T resumes the tour. It looks down more steeply when a building is in the way.
    /// </summary>
    public class FollowCamera : MonoBehaviour
    {
        public Transform[] targets;
        public Transform[] labels;
        public Vector3 overviewPosition;
        public Vector3 overviewLookAt;
        public float distance = 4.5f;
        public float tourSeconds = 10f;
        public float smoothing = 4f;

        static readonly float[] Pitches = { 35f, 50f, 65f, 80f };
        int m_Target;
        bool m_Tour = true, m_Overview;
        float m_NextSwitch;
        Vector3 m_LookAt;

        void Start()
        {
            m_NextSwitch = Time.time + tourSeconds;
            m_LookAt = targets.Length > 0 ? targets[0].position : overviewLookAt;
        }

        void Update()
        {
            for (var k = 0; k < targets.Length && k < 9; k++)
                if (Input.GetKeyDown(KeyCode.Alpha1 + k)) { m_Target = k; m_Tour = m_Overview = false; }
            if (Input.GetKeyDown(KeyCode.Alpha0)) { m_Overview = true; m_Tour = false; }
            if (Input.GetKeyDown(KeyCode.T)) { m_Tour = true; m_Overview = false; }
            if (m_Tour && targets.Length > 0 && Time.time > m_NextSwitch)
            {
                m_Target = (m_Target + 1) % targets.Length;
                m_NextSwitch = Time.time + tourSeconds;
            }
        }

        void LateUpdate()
        {
            var lookAt = overviewLookAt;
            var position = overviewPosition;
            if (!m_Overview && targets.Length > 0)
            {
                lookAt = targets[m_Target].position + Vector3.up * 0.2f;
                foreach (var pitch in Pitches)
                {
                    position = lookAt + Quaternion.Euler(pitch, 0f, 0f) * Vector3.back * distance;
                    // start above the robot so its own colliders do not count
                    if (!Physics.Linecast(lookAt + (position - lookAt).normalized * 0.6f, position)) break;
                }
            }
            var t = 1f - Mathf.Exp(-smoothing * Time.deltaTime);
            transform.position = Vector3.Lerp(transform.position, position, t);
            m_LookAt = Vector3.Lerp(m_LookAt, lookAt, t);
            transform.LookAt(m_LookAt);
            foreach (var label in labels) label.rotation = transform.rotation;
        }
    }
}
