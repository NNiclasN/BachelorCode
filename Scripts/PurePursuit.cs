using UnityEngine;
using VehiclePhysics;

/// <summary>
/// Pure-Pursuit-Regler (Bezugspunkt Hinterachse) mit kruemmungsbasierter Laengsregelung
/// und Kamm'schem Kraftschlusskreis (ohne Kenntnis des Fahrbahnreibwerts).
/// </summary>
[DefaultExecutionOrder(0)]
[RequireComponent(typeof(CrashRecovery))]
public class PurePursuit : MonoBehaviour, IVehicleInput {
    // Fallback-Geometrie, falls keine VPWheelCollider gefunden werden (aus VPPJPickupAI-Prefab)
    private const float DefaultWheelbaseMeters = 2.865f;
    private const float DefaultRearAxleOffsetZ = -1.257f;

    // Numerische Sicherheitsgrenzen
    private const float MinLookAheadDistanceMeters = 0.1f;
    private const float MinGripAcceleration = 0.1f;
    private const float StraightTrackRadiusMeters = 10000f;
    private const float MinCurvatureThreshold = 0.001f;
    private const int MinHorizonSamples = 5;

    [Header("Abhängigkeiten")]
    [SerializeField] private PathTracker pathTracker;
    [SerializeField] private SimulationManager simulationManager;

    [Header("Querregelung (Pure Pursuit)")]
    [Tooltip("Minimaler Lookahead in m (ca. 1,2x Radstand fuer enge Spitzkehren).")]
    [SerializeField] private float minLookAhead = 3.5f;
    [Tooltip("Geschwindigkeitsabhaengige Vorausschauzeit in s (Lookahead = v * kvScaling). Empirisch aus messreihe siehe CSV")]
    [SerializeField] private float kvScaling = 0.65f;
    [Tooltip("Muss zu VP Vehicle Controller > Steering > Max Steer Angle passen.")]
    [SerializeField] private float maxSteerAngle = 40.0f;

    [Header("Längsregelung (P-Regler & Physik)")]
    [Tooltip("Anteil von g, der als Querbeschleunigung in Kurven zugelassen wird. Messreihe siehe CSV")]
    [SerializeField] private float corneringSafetyMargin = 0.55f;

    // Nur lesend, fuer den TelemetryExporter (Dateiname + Summary)
    public float KvScaling => kvScaling;
    public float CorneringSafetyMargin => corneringSafetyMargin;
    [Tooltip("Totzone (m/s) fuer Geschwindigkeitsfehler, verhindert Mikro-Regelschwingungen.")]
    [SerializeField] private float speedErrorDeadband = 0.05f;
    [Tooltip("Minimale Zielgeschwindigkeit (m/s), damit das Fahrzeug in Spitzkehren nicht stehenbleibt.")]
    [SerializeField] private float minTargetSpeedMs = 0.5f;

    [Header("Horizont-Abtastung & Taktung")]
    [Tooltip("Abstand (m) der Stuetzpunkte entlang des Bremsweg-Horizonts.")]
    [SerializeField] private float curvatureSampleStepMeters = 3.0f;
    [Tooltip("Regelperiode in Physikschritten (5 bei 50 Hz = 10 Hz, identisch zu PPO DecisionPeriod).")]
    [SerializeField, Min(1)] private int controlPeriod = 5;

    private Rigidbody m_rb;
    private CrashRecovery m_recovery;
    private float m_maxTheoreticalSpeed;
    private float m_wheelbase;
    private float m_rearAxleZ;
    private float m_currentLookAhead;
    private int m_stepCounter;

    private float m_steeringInput;
    private float m_throttleInput;
    private float m_brakeInput;

    private float m_maxLookAhead;

    private void Awake() {
        m_rb = GetComponent<Rigidbody>();
        m_recovery = GetComponent<CrashRecovery>();
        if (m_recovery == null) Debug.LogError("[PP] CrashRecovery fehlt auf dem Fahrzeug.");

        MeasureAxles();
        m_maxTheoreticalSpeed = VehicleUtils.MaxTheoreticalSpeed(GetComponent<VPVehicleController>(), this);

        m_maxLookAhead = Mathf.Max(minLookAhead, m_maxTheoreticalSpeed * kvScaling);

        Debug.Log($"[PP] Radstand: {m_wheelbase:F2} m | V_max theoretisch: {m_maxTheoreticalSpeed:F2} m/s ({m_maxTheoreticalSpeed * 3.6f:F1} km/h)");
    }

    private void MeasureAxles() {
        VPWheelCollider[] wheels = GetComponentsInChildren<VPWheelCollider>();
        if (wheels.Length < 2) {
            m_wheelbase = DefaultWheelbaseMeters;
            m_rearAxleZ = DefaultRearAxleOffsetZ;
            Debug.Log("[PP] Fallback-Achsgeometrie aus Fahrzeugdaten verwendet.");
            return;
        }

        float maxZ = float.MinValue;
        float minZ = float.MaxValue;
        foreach (VPWheelCollider wheel in wheels) {
            float localZ = transform.InverseTransformPoint(wheel.transform.position).z;
            if (localZ > maxZ) maxZ = localZ;
            if (localZ < minZ) minZ = localZ;
        }
        m_rearAxleZ = minZ;
        m_wheelbase = maxZ - minZ;
    }

    private void FixedUpdate() {
        if (pathTracker == null || m_rb == null || m_recovery == null) return;
        if (simulationManager != null && !simulationManager.isPhysicsReady) return;

        if (m_recovery.IsRecovering) {
            m_steeringInput = m_throttleInput = m_brakeInput = 0f;
            m_stepCounter = 0;
            return;
        }

        float forwardSpeed = Vector3.Dot(m_rb.linearVelocity, transform.forward);

        // 10-Hz-Taktung (controlPeriod = 5) fuer faire Vergleichbarkeit mit PPO
        if (m_stepCounter++ % controlPeriod == 0) {
            UpdateSteering(forwardSpeed);
            UpdatePedals(forwardSpeed);
        }

        if (m_recovery.CheckAndRecover("PP")) {
            m_steeringInput = m_throttleInput = m_brakeInput = 0f;
        }
    }

    private void UpdateSteering(float forwardSpeed) {
        m_currentLookAhead = Mathf.Clamp(forwardSpeed * kvScaling, minLookAhead, m_maxLookAhead);

        Vector3 target = transform.InverseTransformPoint(pathTracker.GetLookAheadPoint(m_currentLookAhead));
        target.z -= m_rearAxleZ; // Bezugspunkt: Hinterachse
        float alpha = Mathf.Atan2(target.x, target.z);
        float targetDistance = Mathf.Max(MinLookAheadDistanceMeters, new Vector2(target.x, target.z).magnitude);

        float steerDeg = Mathf.Atan2(2.0f * m_wheelbase * Mathf.Sin(alpha), targetDistance) * Mathf.Rad2Deg;
        m_steeringInput = Mathf.Clamp(steerDeg / maxSteerAngle, -1f, 1f);
    }

    private void UpdatePedals(float forwardSpeed) {
        float targetSpeed = CalculateTargetSpeed(forwardSpeed);

        float speedError = targetSpeed - forwardSpeed;
        float throttle = speedError > speedErrorDeadband ? Mathf.Clamp01(speedError) : 0f;
        float brake = speedError < -speedErrorDeadband ? Mathf.Clamp01(-speedError) : 0f;

        // Kamm'scher Kreis: verbleibende Laengsbeschleunigung bei aktueller Querbeschleunigung
        float lateralAccel = Mathf.Abs(forwardSpeed * m_rb.angularVelocity.y);
        float maxGripAccel = Mathf.Max(MinGripAcceleration, VehicleUtils.Gravity);
        float utilization = Mathf.Clamp01(lateralAccel / maxGripAccel);
        float longitudinalFactor = Mathf.Sqrt(1.0f - utilization * utilization);

        m_throttleInput = throttle * longitudinalFactor;
        m_brakeInput = brake * longitudinalFactor;
    }

    /// <summary>
    /// Erlaubte Geschwindigkeit, rueckgerechnet aus den Kurven im Bremsweg-Horizont:
    /// v_jetzt = sqrt(v_kurve^2 + 2 * a_brems * s)
    /// </summary>
    private float CalculateTargetSpeed(float forwardSpeed) {
        float speed = Mathf.Max(minTargetSpeedMs, forwardSpeed);
        float maxDeceleration = VehicleUtils.MaxBrakingDeceleration();
        float maxLateralAccel = VehicleUtils.Gravity * corneringSafetyMargin;

        float horizon = VehicleUtils.PreviewHorizon(speed);
        int samples = Mathf.Max(MinHorizonSamples, Mathf.CeilToInt(horizon / curvatureSampleStepMeters));

        float allowedSpeed = m_maxTheoreticalSpeed;
        for (int i = 0; i <= samples; i++) {
            float distanceAhead = horizon * i / samples;
            float curvature = pathTracker.GetCurvatureAhead(distanceAhead).magnitude;
            float radius = curvature > MinCurvatureThreshold ? 1f / curvature : StraightTrackRadiusMeters;

            float cornerSpeedSqr = maxLateralAccel * radius;
            float speedNow = Mathf.Sqrt(cornerSpeedSqr + 2.0f * maxDeceleration * distanceAhead);
            if (speedNow < allowedSpeed) allowedSpeed = speedNow;
        }

        // Haltesichtweite: begrenzt die Hoechstgeschwindigkeit auf den maximal einsehbaren Bremsweg
        float sightLimit = Mathf.Sqrt(2.0f * maxDeceleration * VehicleUtils.MaxPreviewDistance);
        allowedSpeed = Mathf.Min(allowedSpeed, sightLimit);

        return Mathf.Clamp(allowedSpeed, minTargetSpeedMs, m_maxTheoreticalSpeed);
    }

    public void ApplyTuning(float kv, float margin) {
        kvScaling = kv;
        corneringSafetyMargin = margin;
        m_maxLookAhead = Mathf.Max(minLookAhead, m_maxTheoreticalSpeed * kvScaling);
        m_stepCounter = 0;
        m_steeringInput = m_throttleInput = m_brakeInput = 0f;
    }

    public float GetSteeringInput() => m_steeringInput;
    public float GetThrottleInput() => m_throttleInput;
    public float GetBrakeInput() => m_brakeInput;

    private void OnDrawGizmos() {
        if (pathTracker == null) return;
        Vector3 targetPoint = pathTracker.GetLookAheadPoint(m_currentLookAhead > MinLookAheadDistanceMeters ? m_currentLookAhead : minLookAhead);
        Gizmos.color = Color.yellow;
        Gizmos.DrawWireSphere(targetPoint, 0.5f);
        Gizmos.color = Color.green;
        Gizmos.DrawLine(transform.position + Vector3.up * 0.5f, targetPoint);
    }
}
