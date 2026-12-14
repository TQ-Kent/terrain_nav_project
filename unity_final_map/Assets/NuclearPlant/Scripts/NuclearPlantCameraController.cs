using System;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.InputSystem;

namespace NuclearPlant
{
    [Serializable]
    public struct CameraPreset
    {
        public string label;
        public Vector3 focusPoint;
        public float yaw;
        public float pitch;
        public float distance;
    }

    /// <summary>
    /// Free-roam orbit, pan, and zoom camera controller using Unity's Input System,
    /// with smooth hotkey presets (1: Overview, 2: Reactor, 3: Turbine Hall, 4: Cooling Towers).
    /// </summary>
    public class NuclearPlantCameraController : MonoBehaviour
    {
        [Header("Player Follow Mode (Bear Camera)")]
        [Tooltip("When enabled, Play Mode starts attached to the player character (Bear) so WASD controls the character directly.")]
        [SerializeField] private bool m_StartInBearFollowMode = true;

        [Tooltip("Player movement script (e.g., BearController) enabled in Bear Cam and paused while inspecting free-roam plant views.")]
        [SerializeField] private Behaviour m_PlayerController;

        [Tooltip("Original local offset of Main Camera behind the player character.")]
        [SerializeField] private Vector3 m_BearCamLocalPosition = new Vector3(-0.29f, 2.13f, -3.23f);

        [Tooltip("Original local Euler angles of Main Camera behind the player character.")]
        [SerializeField] private Vector3 m_BearCamLocalEuler = new Vector3(0f, -4.07f, 0f);

        [Header("Orbit, Pan & Zoom")]
        [Tooltip("Initial focal point that the camera orbits around.")]
        [SerializeField] private Vector3 m_FocusPoint = new Vector3(76f, 8f, -18f);

        [Tooltip("Initial horizontal orbit angle in degrees.")]
        [SerializeField] private float m_Yaw = -38f;

        [Tooltip("Initial vertical orbit pitch angle in degrees.")]
        [SerializeField] private float m_Pitch = 30f;

        [Tooltip("Initial distance from focal point (m).")]
        [SerializeField] private float m_Distance = 78f;

        [Tooltip("Orbit sensitivity for right-mouse drag.")]
        [SerializeField] private float m_OrbitSensitivity = 0.22f;

        [Tooltip("Pan speed for middle-mouse drag.")]
        [SerializeField] private float m_MousePanSpeed = 0.06f;

        [Tooltip("Keyboard pan speed (WASD / Arrow keys) in m/s.")]
        [SerializeField] private float m_KeyboardPanSpeed = 28f;

        [Tooltip("Mouse wheel zoom sensitivity.")]
        [SerializeField] private float m_ZoomSensitivity = 0.06f;

        [SerializeField] private float m_MinPitch = 8f;
        [SerializeField] private float m_MaxPitch = 82f;
        [SerializeField] private float m_MinDistance = 12f;
        [SerializeField] private float m_MaxDistance = 180f;

        [Tooltip("Smoothing rate for camera transitions and zoom.")]
        [SerializeField] private float m_SmoothSpeed = 9f;

        [Header("Camera Presets (Keys 1–4)")]
        [Tooltip("Ordered presets mapped to number keys 1..4.")]
        [SerializeField] private CameraPreset[] m_Presets = new CameraPreset[]
        {
            new CameraPreset { label = "Overview", focusPoint = new Vector3(76f, 8f, -18f), yaw = -36f, pitch = 30f, distance = 82f },
            new CameraPreset { label = "Reactor", focusPoint = new Vector3(60f, 12f, -20f), yaw = -25f, pitch = 24f, distance = 34f },
            new CameraPreset { label = "Turbine Hall", focusPoint = new Vector3(84f, 9f, -22f), yaw = 148f, pitch = 20f, distance = 30f },
            new CameraPreset { label = "Cooling Towers", focusPoint = new Vector3(92f, 17f, 2f), yaw = -52f, pitch = 22f, distance = 52f }
        };

        private Vector3 m_TargetFocus;
        private float m_TargetYaw;
        private float m_TargetPitch;
        private float m_TargetDistance;
        private bool m_FollowBearMode;

        public CameraPreset[] Presets => m_Presets;
        public bool IsFollowBearMode => m_FollowBearMode;

        private void Awake()
        {
            ResolvePlayerController();

            m_TargetFocus = m_FocusPoint;
            m_TargetYaw = m_Yaw;
            m_TargetPitch = Mathf.Clamp(m_Pitch, m_MinPitch, m_MaxPitch);
            m_TargetDistance = Mathf.Clamp(m_Distance, m_MinDistance, m_MaxDistance);

            if (m_StartInBearFollowMode && transform.parent != null)
            {
                EnableBearFollowMode();
            }
            else
            {
                m_FollowBearMode = false;
                ApplyTransformImmediate();
            }
        }

        private void LateUpdate()
        {
            HandlePresetHotkeys();

            if (m_FollowBearMode)
            {
                return;
            }

            HandleKeyboardPan(Time.unscaledDeltaTime);
            HandleMouseOrbitPanZoom();

            float t = 1f - Mathf.Exp(-m_SmoothSpeed * Time.unscaledDeltaTime);
            m_FocusPoint = Vector3.Lerp(m_FocusPoint, m_TargetFocus, t);
            m_Yaw = Mathf.LerpAngle(m_Yaw, m_TargetYaw, t);
            m_Pitch = Mathf.Lerp(m_Pitch, m_TargetPitch, t);
            m_Distance = Mathf.Lerp(m_Distance, m_TargetDistance, t);

            ApplyTransformImmediate();
        }

        public void EnableBearFollowMode()
        {
            ResolvePlayerController();
            m_FollowBearMode = true;

            if (transform.parent != null)
            {
                transform.localPosition = m_BearCamLocalPosition;
                transform.localRotation = Quaternion.Euler(m_BearCamLocalEuler);
            }

            if (m_PlayerController != null)
            {
                m_PlayerController.enabled = true;
            }
        }

        public void MoveToPreset(int index)
        {
            if (m_Presets == null || index < 0 || index >= m_Presets.Length) return;
            bool wasFollowing = m_FollowBearMode;
            m_FollowBearMode = false;

            ResolvePlayerController();
            if (m_PlayerController != null)
            {
                m_PlayerController.enabled = false;
            }

            CameraPreset p = m_Presets[index];
            m_TargetFocus = p.focusPoint;
            m_TargetYaw = p.yaw;
            m_TargetPitch = Mathf.Clamp(p.pitch, m_MinPitch, m_MaxPitch);
            m_TargetDistance = Mathf.Clamp(p.distance, m_MinDistance, m_MaxDistance);

            if (wasFollowing)
            {
                m_FocusPoint = m_TargetFocus;
                m_Yaw = m_TargetYaw;
                m_Pitch = m_TargetPitch;
                m_Distance = m_TargetDistance;
                ApplyTransformImmediate();
            }
        }

        public void SnapToPreset(int index)
        {
            MoveToPreset(index);
            m_FocusPoint = m_TargetFocus;
            m_Yaw = m_TargetYaw;
            m_Pitch = m_TargetPitch;
            m_Distance = m_TargetDistance;
            ApplyTransformImmediate();
        }

        public void ConfigurePresets(CameraPreset[] presets)
        {
            m_Presets = presets;
            if (m_StartInBearFollowMode && transform.parent != null && !Application.isPlaying)
            {
                transform.localPosition = m_BearCamLocalPosition;
                transform.localRotation = Quaternion.Euler(m_BearCamLocalEuler);
            }
            else if (presets != null && presets.Length > 0)
            {
                SnapToPreset(0);
            }
        }

        public void ConfigureBearFollow(Behaviour playerController, Vector3 localPos, Vector3 localEuler, bool startInBearFollow = true)
        {
            m_PlayerController = playerController;
            m_BearCamLocalPosition = localPos;
            m_BearCamLocalEuler = localEuler;
            m_StartInBearFollowMode = startInBearFollow;
            if (startInBearFollow && transform.parent != null)
            {
                transform.localPosition = m_BearCamLocalPosition;
                transform.localRotation = Quaternion.Euler(m_BearCamLocalEuler);
            }
        }

        private void ResolvePlayerController()
        {
            if (m_PlayerController == null && transform.parent != null)
            {
                m_PlayerController = transform.parent.GetComponent("BearController") as Behaviour;
            }
        }

        private void HandlePresetHotkeys()
        {
            Keyboard kb = Keyboard.current;
            if (kb == null) return;

            if (kb.digit0Key.wasPressedThisFrame || kb.numpad0Key.wasPressedThisFrame ||
                kb.bKey.wasPressedThisFrame || kb.tabKey.wasPressedThisFrame)
            {
                if (m_FollowBearMode && kb.tabKey.wasPressedThisFrame)
                {
                    MoveToPreset(0);
                }
                else
                {
                    EnableBearFollowMode();
                }
            }
            else if (kb.digit1Key.wasPressedThisFrame || kb.numpad1Key.wasPressedThisFrame) MoveToPreset(0);
            else if (kb.digit2Key.wasPressedThisFrame || kb.numpad2Key.wasPressedThisFrame) MoveToPreset(1);
            else if (kb.digit3Key.wasPressedThisFrame || kb.numpad3Key.wasPressedThisFrame) MoveToPreset(2);
            else if (kb.digit4Key.wasPressedThisFrame || kb.numpad4Key.wasPressedThisFrame) MoveToPreset(3);
            else if (kb.digit5Key.wasPressedThisFrame || kb.numpad5Key.wasPressedThisFrame) MoveToPreset(4);
        }

        private void HandleKeyboardPan(float dt)
        {
            Keyboard kb = Keyboard.current;
            if (kb == null) return;

            float moveX = 0f;
            float moveZ = 0f;
            float moveY = 0f;

            if (kb.aKey.isPressed || kb.leftArrowKey.isPressed) moveX -= 1f;
            if (kb.dKey.isPressed || kb.rightArrowKey.isPressed) moveX += 1f;
            if (kb.wKey.isPressed || kb.upArrowKey.isPressed) moveZ += 1f;
            if (kb.sKey.isPressed || kb.downArrowKey.isPressed) moveZ -= 1f;
            if (kb.eKey.isPressed) moveY += 1f;
            if (kb.qKey.isPressed) moveY -= 1f;

            if (moveX == 0f && moveZ == 0f && moveY == 0f) return;

            float speed = m_KeyboardPanSpeed * (kb.leftShiftKey.isPressed || kb.rightShiftKey.isPressed ? 2.2f : 1f);
            Quaternion flatYaw = Quaternion.Euler(0f, m_TargetYaw, 0f);
            Vector3 right = flatYaw * Vector3.right;
            Vector3 forward = flatYaw * Vector3.forward;

            m_TargetFocus += (right * moveX + forward * moveZ + Vector3.up * moveY) * (speed * dt);
            m_TargetFocus.y = Mathf.Clamp(m_TargetFocus.y, 4f, 65f);
        }

        private void HandleMouseOrbitPanZoom()
        {
            Mouse mouse = Mouse.current;
            if (mouse == null) return;
            if (EventSystem.current != null && EventSystem.current.IsPointerOverGameObject()) return;

            Vector2 delta = mouse.delta.ReadValue();

            // Right-mouse drag orbits camera.
            if (mouse.rightButton.isPressed)
            {
                m_TargetYaw += delta.x * m_OrbitSensitivity;
                m_TargetPitch = Mathf.Clamp(m_TargetPitch - delta.y * m_OrbitSensitivity, m_MinPitch, m_MaxPitch);
            }

            // Middle-mouse drag pans focal point.
            if (mouse.middleButton.isPressed)
            {
                Quaternion rot = Quaternion.Euler(m_TargetPitch, m_TargetYaw, 0f);
                float panScale = m_MousePanSpeed * (m_TargetDistance / 45f);
                m_TargetFocus -= (rot * Vector3.right) * (delta.x * panScale);
                m_TargetFocus -= (rot * Vector3.up) * (delta.y * panScale);
                m_TargetFocus.y = Mathf.Clamp(m_TargetFocus.y, 4f, 65f);
            }

            // Scroll wheel zooms.
            float scrollY = mouse.scroll.ReadValue().y;
            if (Mathf.Abs(scrollY) > 0.01f)
            {
                m_TargetDistance = Mathf.Clamp(
                    m_TargetDistance - scrollY * m_ZoomSensitivity * (m_TargetDistance / 35f),
                    m_MinDistance,
                    m_MaxDistance);
            }
        }

        private void ApplyTransformImmediate()
        {
            Quaternion rotation = Quaternion.Euler(m_Pitch, m_Yaw, 0f);
            Vector3 offset = rotation * new Vector3(0f, 0f, -m_Distance);
            transform.SetPositionAndRotation(m_FocusPoint + offset, rotation);
        }
    }
}
