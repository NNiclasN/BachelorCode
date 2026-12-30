using System.Collections;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Automatisiert alle 4 Reibwerte (jeweils n Wiederholungen) fuer den aktuell
/// in der VehicleInterfaceBridge aktiven Regler (Pure Pursuit oder PPO-Seed).
/// </summary>
public class BenchmarkRunner : MonoBehaviour {
    [Header("Aktivierung & Zeitraffer")]
    [Tooltip("Wenn aktiv, werden beim Play-Start alle Reibwerte x Wiederholungen automatisch abgefahren.")]
    [SerializeField] private bool runAutomatedBenchmark = true;
    [Tooltip("Zeitraffer fuer die Messreihe (1 = Echtzeit, 5..8 = schneller Durchlauf).")]
    [SerializeField, Range(1f, 15f)] private float benchmarkTimeScale = 1f;

    [Header("Referenzen")]
    [SerializeField] private SimulationManager simulationManager;
    [SerializeField] private TelemetryExporter telemetryExporter;
    [SerializeField] private CrashRecovery crashRecovery;

    [Header("Versuchsmatrix")]
    [SerializeField] private float[] muValues = { 0.95f, 0.50f, 0.25f, 0.10f };
    [SerializeField] private int runsPerMu = 3;

    private struct RunJob {
        public float mu;
        public int runIndex;
    }

    private readonly Queue<RunJob> m_jobs = new Queue<RunJob>();
    private int m_totalJobs;
    private int m_doneJobs;
    private bool m_waitingForFinish;

    private void Start() {
        if (!runAutomatedBenchmark) return;

        if (simulationManager == null) simulationManager = FindFirstObjectByType<SimulationManager>();
        if (telemetryExporter == null) telemetryExporter = FindFirstObjectByType<TelemetryExporter>();
        if (crashRecovery == null) crashRecovery = FindFirstObjectByType<CrashRecovery>();

        if (simulationManager == null || telemetryExporter == null) {
            Debug.LogError("[BenchmarkRunner] SimulationManager oder TelemetryExporter fehlt!");
            return;
        }

        simulationManager.isValidationMode = true;
        telemetryExporter.freezeTimeOnFinish = false; // Runner steuert den Ablauf selbst
        telemetryExporter.RunCompleted += OnRunCompleted;

        // Warteschlange aufbauen: 4 Reibwerte x 3 Wiederholungen = 12 Laeufe
        m_jobs.Clear();
        foreach (float mu in muValues) {
            for (int r = 1; r <= runsPerMu; r++) {
                m_jobs.Enqueue(new RunJob { mu = mu, runIndex = r });
            }
        }
        m_totalJobs = m_jobs.Count;
        m_doneJobs = 0;

        Debug.Log($"[BenchmarkRunner] Starte automatische Messreihe ({m_totalJobs} Laeufe).");
        StartNextJob();
    }

    private void OnDestroy() {
        if (telemetryExporter != null) {
            telemetryExporter.RunCompleted -= OnRunCompleted;
            telemetryExporter.freezeTimeOnFinish = true;
        }
        Time.timeScale = 1f;
    }

    private void OnRunCompleted() {
        if (!m_waitingForFinish) return;
        m_waitingForFinish = false;
        m_doneJobs++;
        StartCoroutine(AdvanceAfterDelay());
    }

    private IEnumerator AdvanceAfterDelay() {
        yield return new WaitForSecondsRealtime(0.5f); // kurze Pause nach CSV-Export

        if (m_jobs.Count == 0) {
            Time.timeScale = 1f;
            Debug.Log($"[BenchmarkRunner] FERTIG! Alle {m_totalJobs} Messlaeufe abgeschlossen.");
#if UNITY_EDITOR
            UnityEditor.EditorApplication.isPlaying = false;
#else
            Application.Quit();
#endif
            yield break;
        }

        StartNextJob();
    }

    private void StartNextJob() {
        RunJob job = m_jobs.Dequeue();
        Debug.Log($"[BenchmarkRunner] Lauf {m_doneJobs + 1}/{m_totalJobs}: mu = {job.mu:F2}, Run {job.runIndex}/{runsPerMu}");

        Time.timeScale = benchmarkTimeScale;
        if (crashRecovery != null) crashRecovery.ResetState(true);
        simulationManager.SetValidationGrip(job.mu);
        telemetryExporter.PrepareNextRun(job.runIndex);

        string scenarioNote = job.mu >= 0.8f ? "Trocken" :
                      job.mu >= 0.4f ? "Nass" :
                      job.mu >= 0.2f ? "Schnee" :
                      job.mu <= 0.1f ? "Eis" : "KeinMu";
        telemetryExporter.PrepareNextRun(job.runIndex, $"AutoBenchmark_{scenarioNote}");

        m_waitingForFinish = true;
        simulationManager.ResetSimulation();
    }
}
