using UnityEngine;
using VehiclePhysics;
using UnityEngine.InputSystem;
using Unity.MLAgents;
using System.Collections;
using UnityEngine.Splines;

public class SimulationManager : MonoBehaviour {
    [Header("Komponenten")]
    public TrackGenerator trackGenerator;
    public VehicleBase vppVehicle;
    public PathTracker pathTracker;
    public MyCustomGripManager gripManager;

    [Header("Strecken-Einstellungen")]
    [Range(0f, 1f)] public float trackComplexity = 0.5f;

    [Tooltip("Rundenende bei diesem Spline-Fortschritt (gilt fuer Agent und Telemetrie).")]
    [Range(0.5f, 1f)] public float lapEndT = 0.98f;

    // Status-Flag, ob die Physik bereit ist
    [HideInInspector] public bool isPhysicsReady = false;

    [Header("Evaluierungs-Prüfstand")]
    [Tooltip("Aktiviert den Validierungsmodus auf den F1TENTH-Referenzstrecken. Deaktiviert das Training.")]
    public bool isValidationMode = false;
    [Tooltip("Ziehen Sie hier Ihr selbst gebautes Spline-GameObject hinein.")]
    public SplineContainer validationSplineContainer;
    [Header("Reproduzierbarkeit")]
    [Tooltip("Wird verwendet, wenn kein Seed ueber ML-Agents uebergeben wird.")]
    public int fallbackSeed = 1;
    private bool m_trainerSeedApplied;


    void Start() {
        if (!Academy.Instance.IsCommunicatorOn) Time.timeScale = 1.0f;
        InitializeTrainingSeed();
        ResetSimulation();
    }

    private void InitializeTrainingSeed() {
        if (!isValidationMode) ApplySeed(fallbackSeed, "Fallback");
    }

    private void TryApplyTrainerSeed() {
        if (m_trainerSeedApplied || !Academy.Instance.IsCommunicatorOn) return;

        float value = Academy.Instance.EnvironmentParameters.GetWithDefault("seed", float.NaN);
        if (float.IsNaN(value)) return;   // noch nicht angekommen oder fehlt in der YAML

        m_trainerSeedApplied = true;
        ApplySeed(Mathf.RoundToInt(value), "Trainer");
    }

    private void ApplySeed(int baseSeed, string source) {
        int offset = GetWorkerPortOffset();
        int finalSeed = baseSeed * 1000 + offset;
        UnityEngine.Random.InitState(finalSeed);
        Debug.Log($"[SimulationManager] Seed {finalSeed} | Quelle: {source} | Basis: {baseSeed} | Offset: {offset}");
    }

    private int GetWorkerPortOffset() {
        string[] args = System.Environment.GetCommandLineArgs();
        for (int i = 0; i < args.Length - 1; i++) {
            if (args[i] == "--mlagents-port" && int.TryParse(args[i + 1], out int port)) {
                return port % 100;
            }
        }
        return 0;
    }

    public void ResetSimulation() {
        if (vppVehicle == null) return;
        isPhysicsReady = false;

        SplineContainer activeContainer;

        if (isValidationMode) {
            if (validationSplineContainer == null) {
                Debug.LogError("[SimulationManager] Validation Spline Container fehlt!");
                return;
            }
            activeContainer = validationSplineContainer;

            if (gripManager != null) {
                gripManager.CurrentGrip = gripManager.targetGripValue;
                Debug.Log($"[Prüfstand] Grip fest auf Validierungs-Wert gesetzt: {gripManager.CurrentGrip}");
            }
        }
        else {
            if (trackGenerator == null) return;
            // Curriculum Learning: Komplexitaet aus der Trainer-YAML, falls verbunden
            if (Academy.Instance.IsCommunicatorOn) {
                trackComplexity = Academy.Instance.EnvironmentParameters.GetWithDefault("trackComplexity", trackComplexity);
                TryApplyTrainerSeed();
            }

            // Baut die Strecke und setzt den zufaelligen Grip
            trackGenerator.GenerateTrack(trackComplexity);
            activeContainer = trackGenerator.splineContainer;
        }

        if (activeContainer == null) return;
        if (pathTracker != null) pathTracker.splineContainer = activeContainer;

        if (activeContainer.Spline.Count > 0) {
            StopAllCoroutines();
            StartCoroutine(DeferredPhysicsReset(activeContainer));
        }
    }

    private IEnumerator DeferredPhysicsReset(SplineContainer track) {
        if (pathTracker != null) pathTracker.ResetTracker();
        Rigidbody rb = vppVehicle.GetComponent<Rigidbody>();

        Vector3 firstKnot = track.transform.TransformPoint((Vector3)track.Spline[0].Position);
        Vector3 startPosition = firstKnot + Vector3.up * 0.3f;   // verhindert Aufprall auf die Strecke

        Vector3 startForward = track.EvaluateTangent(0f);
        
        if (startForward.sqrMagnitude < 0.01f) startForward = vppVehicle.transform.forward;

        startForward.y = 0f;
        Quaternion startRotation = Quaternion.LookRotation(startForward, Vector3.up);

        // Physik einfrieren, teleportieren und einpendeln lassen
        if (rb != null) rb.isKinematic = true;
        vppVehicle.HardReposition(startPosition, startRotation, true);

        for (int i = 0; i < 3; i++) yield return new WaitForFixedUpdate();

        if (rb != null) {
            rb.isKinematic = false;
            rb.linearVelocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
            rb.WakeUp();
        }
        vppVehicle.HardReposition(startPosition, startRotation, true);

        if (pathTracker != null) {
            pathTracker.ResetTracker();
            pathTracker.UpdateTrackingData();
        }

        // Schutzzeit fuer die Federung
        for (int i = 0; i < 3; i++) yield return new WaitForFixedUpdate();
        isPhysicsReady = true;
    }

    /// <summary>Setzt den Validierungs-Reibwert fuer den naechsten Benchmark-Lauf.</summary>
    public void SetValidationGrip(float mu) {
        if (gripManager != null) {
            gripManager.targetGripValue = mu;
            gripManager.CurrentGrip = mu;
        }
    }

}
