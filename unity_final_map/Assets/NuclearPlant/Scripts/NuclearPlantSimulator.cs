using System;
using UnityEngine;

namespace NuclearPlant
{
    public enum PlantSafetyState
    {
        Normal = 0,
        HighTempWarning = 1,
        Scram = 2
    }

    /// <summary>
    /// Real-time thermal-hydraulic and electrical simulation for a pressurized water nuclear power plant.
    /// Drives reactor core temperature via PID-controlled control rods, steam generation, turbine RPM,
    /// electrical output, cooling tower load, and automatic SCRAM protection.
    /// </summary>
    public class NuclearPlantSimulator : MonoBehaviour
    {
        [Header("Operating Mode")]
        [Tooltip("When enabled, the PID regulator automatically adjusts control rods to hold the target core temperature.")]
        [SerializeField] private bool m_AutoMode = true;

        [Tooltip("Manual control rod insertion target (0% = fully withdrawn / max power, 100% = fully inserted / shutdown).")]
        [Range(0f, 100f)]
        [SerializeField] private float m_ManualRodTarget = 42f;

        [Header("Reactor Core Parameters")]
        [Tooltip("Nominal target core coolant temperature in degrees Celsius.")]
        [SerializeField] private float m_TargetCoreTempC = 315f;

        [Tooltip("Ambient baseline temperature when shut down (°C).")]
        [SerializeField] private float m_AmbientTempC = 55f;

        [Tooltip("Maximum thermal power at 0% control rod insertion (MWt).")]
        [SerializeField] private float m_MaxThermalOutputMWt = 4800f;

        [Tooltip("Core temperature threshold that triggers High Temp Warning (°C).")]
        [SerializeField] private float m_WarningTempThresholdC = 350f;

        [Tooltip("Core temperature threshold that triggers Automatic SCRAM (°C).")]
        [SerializeField] private float m_ScramTempThresholdC = 385f;

        [Tooltip("Normal control rod actuator speed (% per second).")]
        [SerializeField] private float m_RodActuatorSpeed = 12f;

        [Tooltip("Emergency SCRAM control rod drop speed (% per second).")]
        [SerializeField] private float m_ScramRodSpeed = 95f;

        [Header("PID Auto-Regulator")]
        [Tooltip("Proportional gain for automatic rod regulation.")]
        [SerializeField] private float m_PidKp = 0.65f;

        [Tooltip("Integral gain for eliminating steady-state temperature offset.")]
        [SerializeField] private float m_PidKi = 0.12f;

        [Tooltip("Derivative gain for damping temperature overshoot.")]
        [SerializeField] private float m_PidKd = 0.35f;

        [Tooltip("Baseline rod insertion near nominal thermal equilibrium (%).")]
        [SerializeField] private float m_NominalRodBias = 37.5f;

        [Header("Primary, Secondary & Cooling Loops")]
        [Tooltip("Nominal primary coolant mass flow rate (kg/s).")]
        [SerializeField] private float m_NominalPrimaryFlowKgPerSec = 17500f;

        [Tooltip("Maximum secondary steam generator pressure (bar).")]
        [SerializeField] private float m_MaxSteamPressureBar = 85f;

        [Tooltip("Thermal-to-electrical conversion efficiency (typical PWR ~0.33).")]
        [Range(0.2f, 0.45f)]
        [SerializeField] private float m_ThermalEfficiency = 0.335f;

        [Tooltip("Synchronous nominal turbine speed (RPM).")]
        [SerializeField] private float m_NominalTurbineRpm = 1800f;

        [Tooltip("Steam pressure required for nominal turbine speed (bar).")]
        [SerializeField] private float m_NominalSteamPressureBar = 68f;

        [Header("Visual Turbine Link")]
        [Tooltip("Transform of the steam turbine and generator rotor shaft to rotate visually.")]
        [SerializeField] private Transform m_TurbineShaftTransform;

        [Tooltip("Local rotation axis of the turbine shaft.")]
        [SerializeField] private Vector3 m_TurbineRotationAxis = Vector3.forward;

        [Tooltip("Visual rotation speed multiplier so RPM reads smoothly at 60 FPS without aliasing.")]
        [SerializeField] private float m_VisualRpmScale = 0.15f;

        [Header("Live Telemetry (Read-Only)")]
        [SerializeField] private PlantSafetyState m_SafetyState = PlantSafetyState.Normal;
        [SerializeField] private float m_ControlRodInsertion = 38f;
        [SerializeField] private float m_CoreTemperatureC = 312f;
        [SerializeField] private float m_ThermalOutputMWt = 2980f;
        [SerializeField] private float m_PrimaryCoolantFlowKgPerSec = 17500f;
        [SerializeField] private float m_SteamPressureBar = 67.5f;
        [SerializeField] private float m_SecondaryFlowKgPerSec = 1620f;
        [SerializeField] private float m_TurbineRpm = 1785f;
        [SerializeField] private float m_ElectricalOutputMWe = 998f;
        [SerializeField] private float m_CoolingLoadNormalized = 0.68f;
        [SerializeField] private float m_CoolingRejectionMWt = 1982f;

        private float m_PidIntegral;
        private float m_PreviousError;
        private bool m_ScramLatched;

        public event Action<PlantSafetyState> OnSafetyStateChanged;
        public event Action OnScramTriggered;
        public event Action OnScramReset;

        public bool AutoMode => m_AutoMode;
        public float ManualRodTarget => m_ManualRodTarget;
        public PlantSafetyState SafetyState => m_SafetyState;
        public float ControlRodInsertion => m_ControlRodInsertion;
        public float CoreTemperatureC => m_CoreTemperatureC;
        public float TargetCoreTempC => m_TargetCoreTempC;
        public float WarningTempThresholdC => m_WarningTempThresholdC;
        public float ScramTempThresholdC => m_ScramTempThresholdC;
        public float ThermalOutputMWt => m_ThermalOutputMWt;
        public float PrimaryCoolantFlowKgPerSec => m_PrimaryCoolantFlowKgPerSec;
        public float SteamPressureBar => m_SteamPressureBar;
        public float SecondaryFlowKgPerSec => m_SecondaryFlowKgPerSec;
        public float TurbineRpm => m_TurbineRpm;
        public float ElectricalOutputMWe => m_ElectricalOutputMWe;
        public float CoolingLoadNormalized => m_CoolingLoadNormalized;
        public float CoolingRejectionMWt => m_CoolingRejectionMWt;
        public bool IsScramActive => m_ScramLatched;

        private void Awake()
        {
            m_ControlRodInsertion = Mathf.Clamp(m_ControlRodInsertion, 0f, 100f);
            m_ManualRodTarget = m_ControlRodInsertion;
            m_SafetyState = PlantSafetyState.Normal;
        }

        private void Update()
        {
            float dt = Mathf.Min(Time.deltaTime, 0.1f);
            if (dt <= 0f) return;

            StepControlRods(dt);
            StepThermalHydraulics(dt);
            StepTurbineAndCooling(dt);
            EvaluateSafetyState();
            RotateTurbineVisual(dt);
        }

        public void SetAutoMode(bool enabled)
        {
            if (m_AutoMode == enabled) return;
            m_AutoMode = enabled;
            if (!enabled)
            {
                m_ManualRodTarget = m_ControlRodInsertion;
            }
            else
            {
                m_PidIntegral = 0f;
                m_PreviousError = m_TargetCoreTempC - m_CoreTemperatureC;
            }
        }

        public void SetManualRodTarget(float insertionPercent)
        {
            m_ManualRodTarget = Mathf.Clamp(insertionPercent, 0f, 100f);
        }

        public void TriggerScram()
        {
            if (m_ScramLatched) return;
            m_ScramLatched = true;
            m_AutoMode = false;
            m_ManualRodTarget = 100f;
            SetSafetyState(PlantSafetyState.Scram);
            OnScramTriggered?.Invoke();
        }

        public void ResetScram()
        {
            if (!m_ScramLatched) return;
            m_ScramLatched = false;
            m_AutoMode = true;
            m_PidIntegral = 0f;
            m_PreviousError = m_TargetCoreTempC - m_CoreTemperatureC;
            m_ManualRodTarget = m_NominalRodBias;
            EvaluateSafetyState();
            OnScramReset?.Invoke();
        }

        public void SetTurbineShaft(Transform shaftTransform)
        {
            m_TurbineShaftTransform = shaftTransform;
        }

        private void StepControlRods(float dt)
        {
            float targetRod;
            float maxSpeed = m_RodActuatorSpeed;

            if (m_ScramLatched)
            {
                targetRod = 100f;
                maxSpeed = m_ScramRodSpeed;
            }
            else if (m_AutoMode)
            {
                // Positive error means core is cooler than target -> withdraw rods (lower insertion %).
                float error = m_TargetCoreTempC - m_CoreTemperatureC;
                m_PidIntegral = Mathf.Clamp(m_PidIntegral + error * dt, -120f, 120f);
                float derivative = (error - m_PreviousError) / dt;
                m_PreviousError = error;

                float pidControl = (m_PidKp * error) + (m_PidKi * m_PidIntegral) + (m_PidKd * derivative);
                targetRod = Mathf.Clamp(m_NominalRodBias - pidControl, 5f, 95f);
            }
            else
            {
                targetRod = Mathf.Clamp(m_ManualRodTarget, 0f, 100f);
            }

            m_ControlRodInsertion = Mathf.MoveTowards(m_ControlRodInsertion, targetRod, maxSpeed * dt);
        }

        private void StepThermalHydraulics(float dt)
        {
            // Reactivity fraction drops smoothly as rods insert toward 100%.
            float withdrawal = Mathf.Clamp01(1f - (m_ControlRodInsertion / 100f));
            float decayHeatMWt = m_ScramLatched ? 85f : 25f;
            float targetThermalMWt = decayHeatMWt + (m_MaxThermalOutputMWt * Mathf.Pow(withdrawal, 1.15f));

            // Reactor thermal inertia.
            m_ThermalOutputMWt = Mathf.Lerp(m_ThermalOutputMWt, targetThermalMWt, 1f - Mathf.Exp(-dt * 1.1f));

            // Primary coolant loop maintains high circulation even in SCRAM for decay-heat removal.
            float targetPrimaryFlow = m_ScramLatched ? m_NominalPrimaryFlowKgPerSec * 0.72f : m_NominalPrimaryFlowKgPerSec;
            m_PrimaryCoolantFlowKgPerSec = Mathf.Lerp(m_PrimaryCoolantFlowKgPerSec, targetPrimaryFlow, 1f - Mathf.Exp(-dt * 0.8f));

            // Equilibrium core temperature rises with thermal output and is moderated by primary coolant flow.
            float flowFactor = Mathf.Max(0.35f, m_PrimaryCoolantFlowKgPerSec / m_NominalPrimaryFlowKgPerSec);
            float equilibriumTempC = m_AmbientTempC + (m_ThermalOutputMWt / (11.55f * flowFactor));
            m_CoreTemperatureC = Mathf.Lerp(m_CoreTemperatureC, equilibriumTempC, 1f - Mathf.Exp(-dt * 0.42f));

            // Steam generator converts primary heat above boiling point (~100°C) into secondary steam pressure.
            float effectiveTempDelta = Mathf.Max(0f, m_CoreTemperatureC - 110f);
            float rawPressureBar = (effectiveTempDelta / (m_TargetCoreTempC - 110f)) * m_NominalSteamPressureBar;
            float targetPressureBar = m_ScramLatched
                ? Mathf.Min(rawPressureBar * 0.35f, 18f)
                : Mathf.Clamp(rawPressureBar, 0f, m_MaxSteamPressureBar);

            m_SteamPressureBar = Mathf.Lerp(m_SteamPressureBar, targetPressureBar, 1f - Mathf.Exp(-dt * 0.9f));
            m_SecondaryFlowKgPerSec = (m_SteamPressureBar / m_NominalSteamPressureBar) * 1650f;
        }

        private void StepTurbineAndCooling(float dt)
        {
            // Turbine trips offline during SCRAM and coasts down.
            float pressureRatio = Mathf.Clamp01(m_SteamPressureBar / m_NominalSteamPressureBar);
            float targetRpm = m_ScramLatched ? 0f : (pressureRatio * m_NominalTurbineRpm);
            float rpmRate = m_ScramLatched ? 0.55f : 1.0f;
            m_TurbineRpm = Mathf.Lerp(m_TurbineRpm, targetRpm, 1f - Mathf.Exp(-dt * rpmRate));

            float speedFactor = Mathf.Clamp01(m_TurbineRpm / m_NominalTurbineRpm);
            m_ElectricalOutputMWe = m_ScramLatched
                ? 0f
                : Mathf.Max(0f, m_ThermalOutputMWt * m_ThermalEfficiency * speedFactor);

            // Exhaust steam condensation rejects remaining thermal power through the cooling towers.
            m_CoolingRejectionMWt = Mathf.Max(0f, m_ThermalOutputMWt - m_ElectricalOutputMWe);
            float nominalRejection = 3000f * (1f - m_ThermalEfficiency);
            float targetCoolingLoad = Mathf.Clamp01(m_CoolingRejectionMWt / (nominalRejection * 1.35f));
            m_CoolingLoadNormalized = Mathf.Lerp(m_CoolingLoadNormalized, targetCoolingLoad, 1f - Mathf.Exp(-dt * 0.75f));
        }

        private void EvaluateSafetyState()
        {
            if (m_ScramLatched)
            {
                SetSafetyState(PlantSafetyState.Scram);
                return;
            }

            if (m_CoreTemperatureC >= m_ScramTempThresholdC)
            {
                TriggerScram();
                return;
            }

            PlantSafetyState next = m_CoreTemperatureC >= m_WarningTempThresholdC
                ? PlantSafetyState.HighTempWarning
                : PlantSafetyState.Normal;
            SetSafetyState(next);
        }

        private void SetSafetyState(PlantSafetyState newState)
        {
            if (m_SafetyState == newState) return;
            m_SafetyState = newState;
            OnSafetyStateChanged?.Invoke(m_SafetyState);
        }

        private void RotateTurbineVisual(float dt)
        {
            if (m_TurbineShaftTransform == null) return;
            float degreesPerSecond = (m_TurbineRpm / 60f) * 360f * m_VisualRpmScale;
            m_TurbineShaftTransform.Rotate(m_TurbineRotationAxis, degreesPerSecond * dt, Space.Self);
        }
    }
}
