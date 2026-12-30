using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using VehiclePhysics;
using UnityEngine.InputSystem;

/// <summary>
/// PPO-Agent zur Pfadverfolgung.
///
/// Reward-Idee in einem Satz:
///   Belohnt wird NEU gefahrene Strecke, gewichtet mit der Naehe zum Pfad und dem Tempo.
/// Dazu eine einzige Strafe, wenn der Versuch scheitert (Crash oder Stillstand).
///
/// Training: Episode wird bei Fehlschlag beendet.
/// Messung (SimulationManager.isValidationMode): Teleport ueber CrashRecovery.
///
/// Inspector: Behavior Parameters -> Space Size = 34, Continuous Actions = 2.
///            DecisionRequester   -> Take Actions Between Decisions = AN.
/// </summary>
[RequireComponent(typeof(CrashRecovery))]
public class PPOController : Agent, IVehicleInput {
    // Anzahl der Beobachtungen, Aufschluesselung siehe CollectObservations.
    private const int ObservationSize = 33;
    private const int CurvatureSections = 8;           // Abschnitte des Kruemmungsprofils
    private const float CurvatureSampleSpacing = 3f;   // Abtastabstand in m

    [Header("Referenzen")]
    [SerializeField] private SimulationManager simulationManager;
    [SerializeField] private PathTracker pathTracker;
    [SerializeField] private MyCustomGripManager gripManager;

    [Header("Reward")]
    [Tooltip("Breite der Gausskurve in m. Bei 1 sigma Querablage bleiben ca. 61 % des Rewards, bei 2 sigma ca. 14 %.")]
    [SerializeField] private float cteSigma = 1.6f;

    [Tooltip("Reward pro Meter auf dem Pfad. Reine Skalierung.")]
    [SerializeField] private float progressRewardWeight = 0.09f;

    [Tooltip("Untergrenze des Tempo-Faktors beim Stillstand. Der Faktor waechst mit Softsign(v_laengs, longitudinalSpeedBeta) " +
             "bis 1 (gleiche Skala wie die Observation, keine eigene Referenzgeschwindigkeit). " +
             "Der Fortschritt in Metern enthaelt das Tempo bereits (Meter = v*dt), daher nur ein milder Zusatz.")]
    [Range(0f, 1f)]
    [SerializeField] private float minSpeedFactor = 0.5f;

    [SerializeField] private float failurePenalty = 15f;

    [Header("Abbruchkriterien")]
    [Tooltip("Wer langsamer als dieser Wert neue Strecke gewinnt, macht keinen Fortschritt.")]
    [SerializeField] private float minProgressSpeedMs = 0.5f;

    [Tooltip("Physikschritte ohne Fortschritt bis zum Abbruch. 300 bei 50 Hz = 6 s.")]
    [SerializeField] private int maxStagnationSteps = 300;

    [Tooltip("Groessere Spruenge pro Schritt sind Fehler der Naechster-Punkt-Suche. " +
             "5 m in 0,02 s waeren 250 m/s.")]
    [SerializeField] private float maxProgressJumpMeters = 5f;

    [Header("Normierung der Beobachtungen (Werte etwa im Bereich -1 bis 1)")]
    [Tooltip("Laengsgeschwindigkeit (m/s), bei der der Softsign 0.5 liefert. Deckt den Fahrbereich 5-25 m/s gut auf.")]
    [SerializeField] private float longitudinalSpeedBeta = 20f;
    [Tooltip("Quergeschwindigkeit (m/s), bei der der Softsign 0.5 liefert. Schwimmwinkel 5-10 Grad bei 20 m/s = 1,7-3,5 m/s.")]
    [SerializeField] private float lateralSpeedBeta = 3f;
    [Tooltip("combinedTireSlip, bei dem die Beobachtung 1 erreicht (Reifenmodell: Gleiten ab ca. 6). Per Logfahrt pruefen.")]
    [SerializeField] private float slipNormalizationFactor = 6.5f;
    [Tooltip("Referenzradius (m) der Kruemmungs-Beobachtung. Softsign: R = R0 ergibt 0.5.")]
    [SerializeField] private float curvatureNormRadius = 30f;
    [Tooltip("Gierrate (rad/s), bei der die Beobachtung +-1 erreicht. An der Haftgrenze in der engsten Kurve ca. 0,9 rad/s.")]
    [SerializeField] private float yawRateNorm = 1.2f;

    [HideInInspector] public float maxTheoreticalSpeed;

    private VPVehicleController m_vehicle;
    private Rigidbody m_rb;
    private CrashRecovery m_recovery;

    // Fortschritt: weitester bisher erreichter Punkt auf der Spline (0..1)
    private float m_maxSplineT;
    private int m_stepsWithoutProgress;
    private bool m_needsProgressReset = true;
    private int m_jumpSteps;

    // Letzte Aktionen (der Agent bekommt sie als Beobachtung)
    private float m_lastSteerAction;
    private float m_lastGasBrakeAction;

    // Ausgaben an die VehicleInterfaceBridge
    private float m_steeringInput;
    private float m_throttleInput;
    private float m_brakeInput;

    // Ein Schalter: AUS = Training, AN = Messung
    private bool IsEvaluationMode => simulationManager != null && simulationManager.isValidationMode;

    private bool IsPhysicsReady => simulationManager == null || simulationManager.isPhysicsReady;

    // =======================================================================================
    // Lebenszyklus
    // =======================================================================================

    /// <summary>Wird einmal beim Start aufgerufen: Referenzen holen.</summary>
    public override void Initialize() {
        m_rb = GetComponent<Rigidbody>();
        m_vehicle = GetComponent<VPVehicleController>();
        m_recovery = GetComponent<CrashRecovery>();
        maxTheoreticalSpeed = VehicleUtils.MaxTheoreticalSpeed(m_vehicle, this);

        if (simulationManager == null) simulationManager = FindFirstObjectByType<SimulationManager>();
        if (pathTracker == null) pathTracker = FindFirstObjectByType<PathTracker>();
        if (gripManager == null) gripManager = FindFirstObjectByType<MyCustomGripManager>();

        // Nach einem Teleport muss der Fortschritt neu gesetzt werden
        m_recovery.Recovered -= OnRecovered;
        m_recovery.Recovered += OnRecovered;

        // Im Inspector gesetzte Werte ueberschreiben den Code, daher zur Kontrolle ausgeben
        Debug.Log($"[PPO] sigma={cteSigma} progress={progressRewardWeight} " +
                  $"failure={failurePenalty} minSpeedFactor={minSpeedFactor} | norm: vLong={longitudinalSpeedBeta} " +
                  $"vLat={lateralSpeedBeta} slip={slipNormalizationFactor} yaw={yawRateNorm} R0={curvatureNormRadius}");
    }

    /// <summary>Start jeder Episode: alles zuruecksetzen und neue Strecke bauen.</summary>
    public override void OnEpisodeBegin() {
        m_recovery.ResetState(!IsEvaluationMode);   // Crash-Zaehler in der Messung behalten
        m_steeringInput = m_throttleInput = m_brakeInput = 0f;
        ResetHistory();

        // Der Reset laeuft ueber mehrere Physikschritte, den Startpunkt merken wir erst danach
        m_needsProgressReset = true;
        if (simulationManager != null) simulationManager.ResetSimulation();
    }

    // =======================================================================================
    // Beobachtungen (was der Agent "sieht")
    // =======================================================================================

    public override void CollectObservations(VectorSensor sensor) {
        // Solange die Physik nicht bereit ist: nur Nullen
        if (pathTracker == null || !IsPhysicsReady) {
            sensor.AddObservation(new float[ObservationSize]);
            return;
        }

        pathTracker.UpdateTrackingData();
        Vector3 localVelocity = transform.InverseTransformDirection(m_rb.linearVelocity);
        //float currentMu = gripManager != null ? gripManager.CurrentGrip : 0.95f;

        // (1) Querablage zum Pfad: 0,5 bei 1 m, flacht weiter aussen ab
        float cte = pathTracker.crossTrackError;
        sensor.AddObservation(cte / (1f + Mathf.Abs(cte)));

        // (2) Seitliche und laengs gerichtete Geschwindigkeit, je mit eigener Skala
        sensor.AddObservation(new Vector2(
            Softsign(localVelocity.x, lateralSpeedBeta),
            Softsign(localVelocity.z, longitudinalSpeedBeta)));


        // (1) Reifenschlupf
        sensor.AddObservation(Mathf.Clamp01(
            VehicleUtils.AverageTireSlip(m_vehicle) / slipNormalizationFactor));

        // (1) Gierrate
        float yawRate = transform.InverseTransformDirection(m_rb.angularVelocity).y;
        sensor.AddObservation(Mathf.Clamp(yawRate / yawRateNorm, -1f, 1f));

        // (2) Richtung des Pfads relativ zum Fahrzeug
        Vector3 trackForward = transform.InverseTransformDirection(pathTracker.currentSplineForward).normalized;
        sensor.AddObservation(new Vector2(trackForward.x, trackForward.z));

        // (15) Drei gestaffelte Vorausschaupunkte entlang des physikalischen Bremsweg-Horizonts:
        //      nah (unmittelbare Spurführung), mittel (Kurveneingang), fern (voller Bremsweg).
        float speedMs = Mathf.Max(0.1f, localVelocity.z);
        float dFar = VehicleUtils.PreviewHorizon(speedMs); // Voller Bremsweg-Horizont wie beim Pure Pursuit
        float dMid = Mathf.Max(7.0f, 0.25f * dFar);                   // Viertel Bremsweg-Horizont (~26-29 m bei 20 m/s)
        float dNear = Mathf.Max(3.5f, 0.08f * dFar);                  // Nahbereich (min. 3,5 m wie PP, ~9 m bei 20 m/s)

        AddLookAhead(sensor, dNear);
        AddLookAhead(sensor, dMid);
        AddLookAhead(sensor, dFar);




        // (8) Staerkste Kruemmung je Abschnitt bis zum fernen Horizont
        float sectionLength = dFar / CurvatureSections;
        for (int i = 0; i < CurvatureSections; i++) {
            float curvature = GetStrongestCurvature(i * sectionLength, sectionLength);
            sensor.AddObservation(NormalizeCurvature(curvature));
        }

        // (1) Laenge des Horizonts, sonst weiss der Agent nicht, wie lang die Abschnitte sind
        sensor.AddObservation(dFar / VehicleUtils.MaxPreviewDistance);

        // (2) Letzte Aktionen
        sensor.AddObservation(m_lastSteerAction);
        sensor.AddObservation(m_lastGasBrakeAction);
    }

    private void AddLookAhead(VectorSensor sensor, float distance) {
        Vector3 point = transform.InverseTransformPoint(pathTracker.GetLookAheadPoint(distance));
        sensor.AddObservation(new Vector2(
            Mathf.Clamp(point.x / distance, -1f, 1f),
            Mathf.Clamp(point.z / distance, -1f, 1f)));

        Vector3 forward = transform.InverseTransformDirection(
            pathTracker.GetLookAheadForwardDirection(distance));
        sensor.AddObservation(new Vector2(forward.x, forward.z));

        // y-Anteil: positiv = Rechtskurve
        sensor.AddObservation(NormalizeCurvature(pathTracker.GetCurvatureAhead(distance).y));
    }

    /// <summary>Staerkste Kruemmung (mit Vorzeichen) ab 'start' Metern voraus.</summary>
    private float GetStrongestCurvature(float start, float length) {
        int steps = Mathf.Max(1, Mathf.CeilToInt(length / CurvatureSampleSpacing));
        float strongest = 0f;

        for (int i = 0; i <= steps; i++) {
            float curvature = pathTracker.GetCurvatureAhead(start + length * i / steps).y;
            if (Mathf.Abs(curvature) > Mathf.Abs(strongest)) strongest = curvature;
        }
        return strongest;
    }

    /// <summary>
    /// Softsign statt Clamp: Die Reihenfolge der Radien bleibt erhalten, nichts saettigt.
    /// R = 11 m ergibt 0,73, R = 30 m 0,5, R = 100 m 0,23 (bei R0 = 30 m).
    /// </summary>
    private float NormalizeCurvature(float curvature) {
        float x = curvature * curvatureNormRadius;
        return x / (1f + Mathf.Abs(x));
    }

    private static float Softsign(float value, float beta) => value / (beta + Mathf.Abs(value));

    // =======================================================================================
    // Aktionen und Reward (laeuft in jedem Physikschritt)
    // =======================================================================================

    public override void OnActionReceived(ActionBuffers actions) {
        if (pathTracker == null || !IsPhysicsReady) return;

        // Waehrend des Teleports passiert nichts
        if (m_recovery.IsRecovering) return;

        // Erster Schritt nach dem Reset: Startpunkt merken
        if (m_needsProgressReset) {
            pathTracker.ForceUpdate();
            m_maxSplineT = pathTracker.currentT;
            m_needsProgressReset = false;
        }

        // --- 1. Aktionen ausfuehren -------------------------------------------------------
        float steer = actions.ContinuousActions[0];
        float gasBrake = actions.ContinuousActions[1];
        ApplyInputs(steer, gasBrake);
        m_lastSteerAction = steer;
        m_lastGasBrakeAction = gasBrake;

        // --- 2. Neu gewonnene Strecke bestimmen -------------------------------------------
        // Nur Strecke jenseits des bisherigen Rekords zaehlt.
        // Vor- und Zuruecksetzen bringt dadurch keinen Reward.
        float newMeters = (pathTracker.currentT - m_maxSplineT) * pathTracker.totalLength;
        if (newMeters > maxProgressJumpMeters) {
            if (++m_jumpSteps > 10) {               // Sprung bleibt bestehen -> neu synchronisieren
                m_maxSplineT = pathTracker.currentT;
                m_stepsWithoutProgress = 0;
                m_jumpSteps = 0;
            }
            newMeters = 0f;
        } else {
            m_jumpSteps = 0;
            if (newMeters > 0f) m_maxSplineT = pathTracker.currentT;
            else newMeters = 0f;
}

// --- 3. Reward: neue Strecke x Tempo x Naehe zum Pfad -----------------------------
// Gausskurve: 1 auf dem Pfad, ca. 0,61 bei 1 sigma, ca. 0,14 bei 2 sigma, mit kleiner Untergrenze.
// Tempo nur in Laengsrichtung: Rutschen und Rueckwaertsfahren zaehlen nicht.
float cte = pathTracker.crossTrackError;
        float closeness = Mathf.Exp(-(cte * cte) / (2f * cteSigma * cteSigma));
        float forwardSpeed = Vector3.Dot(m_rb.linearVelocity, transform.forward);
        float speedNorm = Mathf.Max(0f, Softsign(forwardSpeed, longitudinalSpeedBeta));
        float speedFactor = minSpeedFactor + (1f - minSpeedFactor) * speedNorm;
        AddReward(newMeters * speedFactor * closeness * progressRewardWeight);


        // --- 4. Messmodus: nur zuruecksetzen, nicht abbrechen -----------------------------
        if (IsEvaluationMode) {
            if (m_recovery.CheckAndRecover("PPO")) ApplyInputs(0f, 0f);
            return;   // Rundenende und Zeitlimit regelt der TelemetryExporter
        }

        // --- 5. Training: Fehlschlag ------------------------------------------------------
        if (newMeters > minProgressSpeedMs * Time.fixedDeltaTime) {
            m_stepsWithoutProgress = 0;
        } else {
            m_stepsWithoutProgress++;
        }

        // Stillstand muss wie ein Crash bestraft werden, sonst waere "gar nicht fahren" sicher
        bool crashed = m_recovery.IsCrashed();
        if (crashed || m_stepsWithoutProgress > maxStagnationSteps) {
            int gear = m_vehicle.data.Get(Channel.Vehicle, VehicleData.GearboxGear);
            float mu = gripManager != null ? gripManager.CurrentGrip : 0f;

            Debug.Log($"[PPO] Ende: {(crashed ? "CRASH" : "STILLSTAND")} | Schritte {StepCount} | " +
                      $"v {m_rb.linearVelocity.magnitude:F1} | Gang {gear} | gas {m_lastGasBrakeAction:F2} | " +
                      $"CTE {pathTracker.crossTrackError:F1} | mu {mu:F2} | t {m_maxSplineT:F3}");

            Academy.Instance.StatsRecorder.Add("Fahren/Crashrate", crashed ? 1f : 0f);
            AddReward(-failurePenalty);
            EndEpisode();
            return;
        }

        // --- 6. Training: Streckenende ----------------------------------------------------
        // EpisodeInterrupted statt EndEpisode: Das Ende ist nur eine Grenze der Simulation.
        // PPO schaetzt den weiteren Reward, als ginge die Fahrt weiter.
        if (simulationManager != null && pathTracker.currentT >= simulationManager.lapEndT) {
            Academy.Instance.StatsRecorder.Add("Fahren/Crashrate", 0f);
            EpisodeInterrupted();
        }
    }

    private void ResetHistory() {
        m_stepsWithoutProgress = 0;
        m_lastSteerAction = 0f;
        m_lastGasBrakeAction = 0f;
    }

    private void OnRecovered() {
        ResetHistory();
        m_needsProgressReset = true;
    }

    // =======================================================================================
    // Eingaben
    // =======================================================================================

    /// <summary>Eine Achse fuer Gas und Bremse: positiv = Gas, negativ = Bremse.</summary>
    private void ApplyInputs(float steer, float gasBrake) {
        m_steeringInput = Mathf.Clamp(steer, -1f, 1f);
        m_throttleInput = Mathf.Clamp01(gasBrake);
        m_brakeInput = Mathf.Clamp01(-gasBrake);
    }

    /// <summary>Manuelles Fahren zum Testen (Behavior Type = Heuristic Only).</summary>
    public override void Heuristic(in ActionBuffers actionsOut) {
        float steer = 0f;
        float gasBrake = 0f;

        Keyboard kb = Keyboard.current;
        if (kb != null) {
            if (kb.aKey.isPressed || kb.leftArrowKey.isPressed) steer = -1f;
            if (kb.dKey.isPressed || kb.rightArrowKey.isPressed) steer = 1f;
            if (kb.wKey.isPressed || kb.upArrowKey.isPressed) gasBrake = 1f;
            if (kb.sKey.isPressed || kb.downArrowKey.isPressed) gasBrake = -1f;
        }

        var continuous = actionsOut.ContinuousActions;
        continuous[0] = steer;
        continuous[1] = gasBrake;
    }

    public float GetSteeringInput() => m_steeringInput;
    public float GetThrottleInput() => m_throttleInput;
    public float GetBrakeInput() => m_brakeInput;
}