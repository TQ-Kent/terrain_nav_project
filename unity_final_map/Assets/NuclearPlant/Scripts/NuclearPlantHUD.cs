using TMPro;
using UnityEngine;

namespace NuclearPlant
{
    /// <summary>
    /// Live control-room HUD displaying real-time nuclear plant telemetry, Auto/Manual control rod
    /// override, emergency SCRAM/reset controls, and camera preset shortcuts.
    /// </summary>
    public class NuclearPlantHUD : MonoBehaviour
    {
        [Header("Core References")]
        [Tooltip("Live NuclearPlantSimulator driving telemetry readouts and receiving operator commands.")]
        [SerializeField] private NuclearPlantSimulator m_Simulator;

        [Tooltip("Camera controller linked to HUD preset buttons.")]
        [SerializeField] private NuclearPlantCameraController m_CameraController;

        [Tooltip("Hazard manager handling selectable nuclear site problem scenarios.")]
        [SerializeField] private NuclearPlantHazardManager m_HazardManager;

        [Header("Telemetry Readouts (TextMeshPro)")]
        [SerializeField] private TMP_Text m_StatusBadgeText;
        [SerializeField] private UnityEngine.UI.Image m_StatusBadgeBackground;
        [SerializeField] private TMP_Text m_ReactorTempText;
        [SerializeField] private TMP_Text m_ControlRodText;
        [SerializeField] private TMP_Text m_SteamPressureText;
        [SerializeField] private TMP_Text m_TurbineRpmText;
        [SerializeField] private TMP_Text m_PowerOutputText;
        [SerializeField] private TMP_Text m_CoolingLoadText;

        [Header("Operator Controls")]
        [Tooltip("Toggle button switching between Auto PID Mode and Manual Override.")]
        [SerializeField] private UnityEngine.UI.Button m_ModeToggleButton;
        [SerializeField] private TMP_Text m_ModeToggleLabel;
        [SerializeField] private UnityEngine.UI.Image m_ModeToggleBackground;

        [Tooltip("Control rod insertion slider (0–100%), interactive in Manual Override.")]
        [SerializeField] private UnityEngine.UI.Slider m_ControlRodSlider;
        [SerializeField] private TMP_Text m_RodSliderHintText;

        [Tooltip("Emergency SCRAM button triggering immediate reactor shutdown and worker evacuation.")]
        [SerializeField] private UnityEngine.UI.Button m_ScramButton;

        [Tooltip("Reset SCRAM button re-enabling Auto Mode after an emergency shutdown.")]
        [SerializeField] private UnityEngine.UI.Button m_ResetScramButton;

        [Header("Camera Preset Buttons (0: Bear Cam, 1-5: Plant Views)")]
        [SerializeField] private UnityEngine.UI.Button m_BearCamButton;
        [SerializeField] private UnityEngine.UI.Image m_BearCamButtonBackground;
        [SerializeField] private UnityEngine.UI.Button[] m_CameraPresetButtons;

        [Header("Site Problem Simulation Menu")]
        [SerializeField] private UnityEngine.UI.Button m_ProblemMenuToggleButton;
        [SerializeField] private TMP_Text m_ProblemMenuToggleLabel;
        [SerializeField] private UnityEngine.UI.Image m_ProblemMenuToggleBackground;
        [SerializeField] private GameObject m_ProblemMenuPanel;
        [SerializeField] private UnityEngine.UI.Button m_ProblemMenuCloseButton;
        [SerializeField] private TMP_Text m_ProblemMenuStatusText;
        [SerializeField] private UnityEngine.UI.Button[] m_ProblemChoiceButtons;
        [SerializeField] private UnityEngine.UI.Image[] m_ProblemChoiceBackgrounds;
        [SerializeField] private TMP_Text[] m_ProblemChoiceStatusTexts;
        [SerializeField] private UnityEngine.UI.Button m_TriggerRandomProblemButton;
        [SerializeField] private UnityEngine.UI.Button m_ClearAllProblemsButton;
        [SerializeField] private GameObject m_TopHazardAlertBanner;
        [SerializeField] private TMP_Text m_TopHazardAlertText;

        [Header("Optional UI Audio Feedback")]
        [Tooltip("Optional AudioSource for operator button clicks.")]
        [SerializeField] private AudioSource m_UiAudioSource;
        [Tooltip("Optional click sound played when pressing HUD controls.")]
        [SerializeField] private AudioClip m_ButtonClickClip;

        private static readonly Color s_NormalColor = new Color(0.08f, 0.56f, 0.30f, 1f);
        private static readonly Color s_WarningColor = new Color(0.82f, 0.52f, 0.05f, 1f);
        private static readonly Color s_ScramColor = new Color(0.80f, 0.14f, 0.14f, 1f);
        private static readonly Color s_AutoModeColor = new Color(0.10f, 0.45f, 0.68f, 1f);
        private static readonly Color s_ManualModeColor = new Color(0.72f, 0.42f, 0.08f, 1f);
        private static readonly Color s_BearCamActiveColor = new Color(0.10f, 0.56f, 0.36f, 1f);
        private static readonly Color s_GeneralCamActiveColor = new Color(0.14f, 0.48f, 0.74f, 1f);
        private static readonly Color s_CamInactiveColor = new Color(0.14f, 0.22f, 0.34f, 0.96f);
        private static readonly Color s_ProblemIdleBtnColor = new Color(0.76f, 0.44f, 0.08f, 1f);
        private static readonly Color s_ProblemActiveBtnColor = new Color(0.84f, 0.16f, 0.12f, 1f);
        private static readonly Color s_ChoiceIdleBg = new Color(0.10f, 0.16f, 0.26f, 0.96f);
        private static readonly Color s_ChoiceActiveBg = new Color(0.56f, 0.13f, 0.12f, 0.98f);

        private static readonly PlantHazardType[] s_ProblemOrder =
        {
            PlantHazardType.SteamPipeLeak,
            PlantHazardType.RadiationHotspot,
            PlantHazardType.TransformerArcFault,
            PlantHazardType.ChemicalGasLeak
        };

        private bool m_UpdatingSliderFromSim;
        private bool m_ProblemMenuOpen;

        private void Awake()
        {
            if (m_Simulator == null)
            {
                m_Simulator = FindFirstObjectByType<NuclearPlantSimulator>();
            }
            if (m_CameraController == null)
            {
                m_CameraController = FindFirstObjectByType<NuclearPlantCameraController>();
            }
            if (m_HazardManager == null)
            {
                m_HazardManager = FindFirstObjectByType<NuclearPlantHazardManager>();
            }

            if (m_ProblemMenuPanel != null)
            {
                m_ProblemMenuPanel.SetActive(false);
                m_ProblemMenuOpen = false;
            }
            if (m_TopHazardAlertBanner != null)
            {
                m_TopHazardAlertBanner.SetActive(false);
            }

            WireButtonEvents();
        }

        private void Start()
        {
            RefreshModeControls();
            RefreshTelemetry();
            RefreshProblemUI();
        }

        private void Update()
        {
            if (m_Simulator == null) return;
            RefreshTelemetry();
            RefreshModeControls();
            RefreshProblemUI();
        }

        private void WireButtonEvents()
        {
            if (m_ModeToggleButton != null)
            {
                m_ModeToggleButton.onClick.RemoveAllListeners();
                m_ModeToggleButton.onClick.AddListener(ToggleAutoManualMode);
            }

            if (m_ControlRodSlider != null)
            {
                m_ControlRodSlider.minValue = 0f;
                m_ControlRodSlider.maxValue = 100f;
                m_ControlRodSlider.onValueChanged.RemoveAllListeners();
                m_ControlRodSlider.onValueChanged.AddListener(OnControlRodSliderChanged);
            }

            if (m_ScramButton != null)
            {
                m_ScramButton.onClick.RemoveAllListeners();
                m_ScramButton.onClick.AddListener(TriggerManualScram);
            }

            if (m_ResetScramButton != null)
            {
                m_ResetScramButton.onClick.RemoveAllListeners();
                m_ResetScramButton.onClick.AddListener(ResetScram);
            }

            if (m_BearCamButton != null)
            {
                m_BearCamButton.onClick.RemoveAllListeners();
                m_BearCamButton.onClick.AddListener(SelectBearCamera);
            }

            if (m_CameraPresetButtons != null)
            {
                for (int i = 0; i < m_CameraPresetButtons.Length; i++)
                {
                    int presetIndex = i;
                    UnityEngine.UI.Button btn = m_CameraPresetButtons[i];
                    if (btn == null) continue;
                    btn.onClick.RemoveAllListeners();
                    btn.onClick.AddListener(() => SelectCameraPreset(presetIndex));
                }
            }

            if (m_ProblemMenuToggleButton != null)
            {
                m_ProblemMenuToggleButton.onClick.RemoveAllListeners();
                m_ProblemMenuToggleButton.onClick.AddListener(ToggleProblemMenu);
            }

            if (m_ProblemMenuCloseButton != null)
            {
                m_ProblemMenuCloseButton.onClick.RemoveAllListeners();
                m_ProblemMenuCloseButton.onClick.AddListener(() => SetProblemMenuOpen(false));
            }

            if (m_ProblemChoiceButtons != null)
            {
                for (int i = 0; i < m_ProblemChoiceButtons.Length; i++)
                {
                    int choiceIdx = i;
                    UnityEngine.UI.Button btn = m_ProblemChoiceButtons[i];
                    if (btn == null) continue;
                    btn.onClick.RemoveAllListeners();
                    btn.onClick.AddListener(() => ToggleHazardChoice(choiceIdx));
                }
            }

            if (m_TriggerRandomProblemButton != null)
            {
                m_TriggerRandomProblemButton.onClick.RemoveAllListeners();
                m_TriggerRandomProblemButton.onClick.AddListener(TriggerRandomProblem);
            }

            if (m_ClearAllProblemsButton != null)
            {
                m_ClearAllProblemsButton.onClick.RemoveAllListeners();
                m_ClearAllProblemsButton.onClick.AddListener(ClearAllProblems);
            }
        }

        public void ToggleAutoManualMode()
        {
            if (m_Simulator == null || m_Simulator.IsScramActive) return;
            PlayClickSound();
            m_Simulator.SetAutoMode(!m_Simulator.AutoMode);
            RefreshModeControls();
        }

        public void SetAutoMode(bool autoEnabled)
        {
            if (m_Simulator == null) return;
            m_Simulator.SetAutoMode(autoEnabled);
            RefreshModeControls();
        }

        public void TriggerManualScram()
        {
            if (m_Simulator == null) return;
            PlayClickSound();
            m_Simulator.TriggerScram();
            RefreshModeControls();
            RefreshTelemetry();
        }

        public void ResetScram()
        {
            if (m_Simulator == null) return;
            PlayClickSound();
            m_Simulator.ResetScram();
            RefreshModeControls();
            RefreshTelemetry();
        }

        public void SelectBearCamera()
        {
            PlayClickSound();
            if (m_CameraController != null)
            {
                m_CameraController.EnableBearFollowMode();
            }
        }

        public void SelectCameraPreset(int index)
        {
            PlayClickSound();
            if (m_CameraController != null)
            {
                m_CameraController.MoveToPreset(index);
            }
        }

        public void ToggleProblemMenu()
        {
            PlayClickSound();
            SetProblemMenuOpen(!m_ProblemMenuOpen);
        }

        public void SetProblemMenuOpen(bool open)
        {
            m_ProblemMenuOpen = open;
            if (m_ProblemMenuPanel != null)
            {
                m_ProblemMenuPanel.SetActive(open);
            }
            RefreshProblemUI();
        }

        public void ToggleHazardChoice(int index)
        {
            if (m_HazardManager == null || index < 0 || index >= s_ProblemOrder.Length) return;
            PlayClickSound();
            m_HazardManager.ToggleProblem(s_ProblemOrder[index]);
            RefreshProblemUI();
        }

        public void TriggerRandomProblem()
        {
            if (m_HazardManager == null) return;
            PlayClickSound();
            m_HazardManager.TriggerRandomProblem();
            RefreshProblemUI();
        }

        public void ClearAllProblems()
        {
            if (m_HazardManager == null) return;
            PlayClickSound();
            m_HazardManager.ClearAllProblems();
            RefreshProblemUI();
        }

        public void ConfigureProblemUI(
            NuclearPlantHazardManager hazardManager,
            UnityEngine.UI.Button toggleBtn,
            TMP_Text toggleLabel,
            UnityEngine.UI.Image toggleBg,
            GameObject menuPanel,
            UnityEngine.UI.Button closeBtn,
            TMP_Text statusText,
            UnityEngine.UI.Button[] choiceBtns,
            UnityEngine.UI.Image[] choiceBgs,
            TMP_Text[] choiceStatusTexts,
            UnityEngine.UI.Button randomBtn,
            UnityEngine.UI.Button clearAllBtn,
            GameObject topAlertBanner,
            TMP_Text topAlertText)
        {
            m_HazardManager = hazardManager;
            m_ProblemMenuToggleButton = toggleBtn;
            m_ProblemMenuToggleLabel = toggleLabel;
            m_ProblemMenuToggleBackground = toggleBg;
            m_ProblemMenuPanel = menuPanel;
            m_ProblemMenuCloseButton = closeBtn;
            m_ProblemMenuStatusText = statusText;
            m_ProblemChoiceButtons = choiceBtns;
            m_ProblemChoiceBackgrounds = choiceBgs;
            m_ProblemChoiceStatusTexts = choiceStatusTexts;
            m_TriggerRandomProblemButton = randomBtn;
            m_ClearAllProblemsButton = clearAllBtn;
            m_TopHazardAlertBanner = topAlertBanner;
            m_TopHazardAlertText = topAlertText;
        }

        private void RefreshProblemUI()
        {
            if (m_HazardManager == null) return;

            int activeCount = m_HazardManager.ActiveHazardCount;
            int dangerWorkers = m_HazardManager.WorkersInDangerCount;

            if (m_ProblemMenuToggleLabel != null)
            {
                string arrow = m_ProblemMenuOpen ? " [-]" : " [+]";
                m_ProblemMenuToggleLabel.text = activeCount > 0
                    ? $"PROBLEMS ({activeCount} ACTIVE){arrow}"
                    : $"PROBLEMS{arrow}";
            }

            if (m_ProblemMenuToggleBackground != null)
            {
                m_ProblemMenuToggleBackground.color = activeCount > 0
                    ? s_ProblemActiveBtnColor
                    : s_ProblemIdleBtnColor;
            }

            if (m_ProblemMenuStatusText != null)
            {
                m_ProblemMenuStatusText.text = activeCount > 0
                    ? $"ACTIVE HAZARDS: {activeCount}   |   WORKERS IN DANGER: {dangerWorkers}"
                    : "SELECT A SITE PROBLEM TO SIMULATE";
                m_ProblemMenuStatusText.color = activeCount > 0
                    ? new Color(1f, 0.56f, 0.38f, 1f)
                    : new Color(0.80f, 0.88f, 0.96f, 1f);
            }

            if (m_ProblemChoiceBackgrounds != null)
            {
                for (int i = 0; i < s_ProblemOrder.Length && i < m_ProblemChoiceBackgrounds.Length; i++)
                {
                    bool active = m_HazardManager.IsProblemActive(s_ProblemOrder[i]);
                    if (m_ProblemChoiceBackgrounds[i] != null)
                    {
                        m_ProblemChoiceBackgrounds[i].color = active ? s_ChoiceActiveBg : s_ChoiceIdleBg;
                    }
                    if (m_ProblemChoiceStatusTexts != null && i < m_ProblemChoiceStatusTexts.Length && m_ProblemChoiceStatusTexts[i] != null)
                    {
                        m_ProblemChoiceStatusTexts[i].text = active ? "ACTIVE" : "SIMULATE";
                        m_ProblemChoiceStatusTexts[i].color = active
                            ? new Color(1f, 0.42f, 0.32f, 1f)
                            : new Color(0.45f, 0.84f, 1f, 1f);
                    }
                }
            }

            if (m_ClearAllProblemsButton != null)
            {
                m_ClearAllProblemsButton.interactable = activeCount > 0 || dangerWorkers > 0;
            }

            if (m_TopHazardAlertBanner != null)
            {
                bool showBanner = activeCount > 0 || dangerWorkers > 0;
                if (m_TopHazardAlertBanner.activeSelf != showBanner)
                {
                    m_TopHazardAlertBanner.SetActive(showBanner);
                }
                if (showBanner && m_TopHazardAlertText != null)
                {
                    m_TopHazardAlertText.text = activeCount > 2
                        ? $"SITE ALERT: {activeCount} ACTIVE HAZARDS  |  WORKERS IN DANGER: {dangerWorkers}"
                        : $"SITE ALERT: {m_HazardManager.GetActiveSummary().ToUpperInvariant()}  |  WORKERS IN DANGER: {dangerWorkers}";
                }
            }
        }

        private void OnControlRodSliderChanged(float value)
        {
            if (m_UpdatingSliderFromSim || m_Simulator == null) return;
            if (!m_Simulator.AutoMode && !m_Simulator.IsScramActive)
            {
                m_Simulator.SetManualRodTarget(value);
            }
        }

        private void RefreshModeControls()
        {
            if (m_Simulator == null) return;

            bool isScram = m_Simulator.IsScramActive;
            bool isAuto = m_Simulator.AutoMode;

            if (m_ModeToggleButton != null)
            {
                m_ModeToggleButton.interactable = !isScram;
            }
            if (m_ModeToggleLabel != null)
            {
                m_ModeToggleLabel.text = isScram
                    ? "MODE: SCRAM LOCKED"
                    : (isAuto ? "MODE: AUTO (PID)" : "MODE: MANUAL OVERRIDE");
            }
            if (m_ModeToggleBackground != null)
            {
                m_ModeToggleBackground.color = isScram ? s_ScramColor : (isAuto ? s_AutoModeColor : s_ManualModeColor);
            }

            if (m_ControlRodSlider != null)
            {
                bool allowManual = !isAuto && !isScram;
                m_ControlRodSlider.interactable = allowManual;
                if (!allowManual)
                {
                    m_UpdatingSliderFromSim = true;
                    m_ControlRodSlider.SetValueWithoutNotify(m_Simulator.ControlRodInsertion);
                    m_UpdatingSliderFromSim = false;
                }
            }

            if (m_RodSliderHintText != null)
            {
                m_RodSliderHintText.text = isScram
                    ? "SCRAM ACTIVE - RODS AT 100%"
                    : (isAuto
                        ? $"PID REGULATING ({m_Simulator.ControlRodInsertion:F1}%)"
                        : $"MANUAL TARGET: {m_Simulator.ManualRodTarget:F0}% (ACTUAL {m_Simulator.ControlRodInsertion:F1}%)");
            }

            if (m_ScramButton != null)
            {
                m_ScramButton.interactable = !isScram;
            }
            if (m_ResetScramButton != null)
            {
                m_ResetScramButton.interactable = isScram;
            }

            if (m_BearCamButtonBackground != null && m_CameraController != null)
            {
                m_BearCamButtonBackground.color = m_CameraController.IsFollowBearMode
                    ? s_BearCamActiveColor
                    : s_CamInactiveColor;
            }

            if (m_CameraPresetButtons != null && m_CameraPresetButtons.Length > 0 && m_CameraPresetButtons[0] != null && m_CameraController != null)
            {
                var genImg = m_CameraPresetButtons[0].GetComponent<UnityEngine.UI.Image>();
                if (genImg != null)
                {
                    genImg.color = m_CameraController.IsFollowBearMode
                        ? s_CamInactiveColor
                        : s_GeneralCamActiveColor;
                }
            }
        }

        private void RefreshTelemetry()
        {
            if (m_ReactorTempText != null)
                m_ReactorTempText.text = $"{m_Simulator.CoreTemperatureC:F1} °C";

            if (m_ControlRodText != null)
                m_ControlRodText.text = $"{m_Simulator.ControlRodInsertion:F1} %";

            if (m_SteamPressureText != null)
                m_SteamPressureText.text = $"{m_Simulator.SteamPressureBar:F1} bar";

            if (m_TurbineRpmText != null)
                m_TurbineRpmText.text = $"{m_Simulator.TurbineRpm:F0} RPM";

            if (m_PowerOutputText != null)
                m_PowerOutputText.text = $"{m_Simulator.ElectricalOutputMWe:F0} MWe";

            if (m_CoolingLoadText != null)
                m_CoolingLoadText.text = $"{m_Simulator.CoolingLoadNormalized * 100f:F0}% ({m_Simulator.CoolingRejectionMWt:F0} MWt)";

            Color badgeColor;
            string statusLabel;
            switch (m_Simulator.SafetyState)
            {
                case PlantSafetyState.HighTempWarning:
                    badgeColor = s_WarningColor;
                    statusLabel = "HIGH TEMP WARNING";
                    break;
                case PlantSafetyState.Scram:
                    badgeColor = s_ScramColor;
                    statusLabel = "AUTOMATIC SCRAM";
                    break;
                default:
                    badgeColor = s_NormalColor;
                    statusLabel = "NORMAL OPERATION";
                    break;
            }

            if (m_StatusBadgeText != null) m_StatusBadgeText.text = statusLabel;
            if (m_StatusBadgeBackground != null) m_StatusBadgeBackground.color = badgeColor;
        }

        private void PlayClickSound()
        {
            if (m_UiAudioSource != null && m_ButtonClickClip != null)
            {
                m_UiAudioSource.PlayOneShot(m_ButtonClickClip);
            }
        }

        public void ConfigureReferences(
            NuclearPlantSimulator simulator,
            NuclearPlantCameraController cameraController,
            TMP_Text statusBadgeText,
            UnityEngine.UI.Image statusBadgeBg,
            TMP_Text reactorTempText,
            TMP_Text controlRodText,
            TMP_Text steamPressureText,
            TMP_Text turbineRpmText,
            TMP_Text powerOutputText,
            TMP_Text coolingLoadText,
            UnityEngine.UI.Button modeToggleButton,
            TMP_Text modeToggleLabel,
            UnityEngine.UI.Image modeToggleBg,
            UnityEngine.UI.Slider controlRodSlider,
            TMP_Text rodSliderHintText,
            UnityEngine.UI.Button scramButton,
            UnityEngine.UI.Button resetScramButton,
            UnityEngine.UI.Button[] cameraPresetButtons,
            UnityEngine.UI.Button bearCamButton = null,
            UnityEngine.UI.Image bearCamButtonBg = null)
        {
            m_Simulator = simulator;
            m_CameraController = cameraController;
            m_StatusBadgeText = statusBadgeText;
            m_StatusBadgeBackground = statusBadgeBg;
            m_ReactorTempText = reactorTempText;
            m_ControlRodText = controlRodText;
            m_SteamPressureText = steamPressureText;
            m_TurbineRpmText = turbineRpmText;
            m_PowerOutputText = powerOutputText;
            m_CoolingLoadText = coolingLoadText;
            m_ModeToggleButton = modeToggleButton;
            m_ModeToggleLabel = modeToggleLabel;
            m_ModeToggleBackground = modeToggleBg;
            m_ControlRodSlider = controlRodSlider;
            m_RodSliderHintText = rodSliderHintText;
            m_ScramButton = scramButton;
            m_ResetScramButton = resetScramButton;
            m_CameraPresetButtons = cameraPresetButtons;
            m_BearCamButton = bearCamButton;
            m_BearCamButtonBackground = bearCamButtonBg;
        }
    }
}
