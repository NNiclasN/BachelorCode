using System.Collections;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Automatisiertes Tuning fuer den Pure Pursuit: faehrt alle Kombinationen aus
/// Margin x kv x Reibwert x Wiederholungen nacheinander ab.
/// Ergebnisse landen wie gewohnt ueber den TelemetryExporter in CSVDateien/summary.csv,
/// erkennbar an der note "PPTune".
/// Nicht gleichzeitig mit dem BenchmarkRunner aktivieren.
/// </summary>
public class PPTuningRunner : MonoBehaviour {
    [Header("Aktivierung & Zeitlimit")]
    [SerializeField] private bool runTuning = true;
    [Tooltip("Zeitlimit pro Lauf in Simulationssekunden. Danach end_reason = timeout.")]
    [SerializeField] private float maxRunTimeS = 600f;

    [Header("Referenzen")]
    [SerializeField] private SimulationManager simulationManager;
    [SerializeField] private TelemetryExporter telemetryExporter;
    [SerializeField] private CrashRecovery crashRecovery;
    [SerializeField] private PurePursuit purePursuit;
    [SerializeField] private VehicleInterfaceBridge bridge;

    [Header("Versuchsmatrix (alle Kombinationen)")]
    [SerializeField] private float[] margins = { 0.25f, 0.35f, 0.45f, 0.55f };
    [SerializeField] private float[] kvValues = { 0.50f, 0.65f };
    [SerializeField] private float[] muValues = { 0.25f, 0.50f, 0.95f };
    [SerializeField, Min(1)] private int runsPerConfig = 1;

    private struct Job {
        public float margin, kv, mu;
        public int run;
    }

    private readonly Queue<Job> m_jobs = new Queue<Job>();
    private int m_total;
    private int m_done;
    private bool m_waitingForFinish;

    private void Start() {
        if (!runTuning) return;

        if (simulationManager == null) simulationManager = FindFirstObjectByType<SimulationManager>();
        if (telemetryExporter == null) telemetryExporter = FindFirstObjectByType<TelemetryExporter>();
        if (crashRecovery == null) crashRecovery = FindFirstObjectByType<CrashRecovery>();
        if (purePursuit == null) purePursuit = FindFirstObjectByType<PurePursuit>();
        if (bridge == null) bridge = FindFirstObjectByType<VehicleInterfaceBridge>();

        if (simulationManager == null || telemetryExporter == null || purePursuit == null || bridge == null) {
            Debug.LogError("[PPTuning] SimulationManager, TelemetryExporter, PurePursuit oder Bridge fehlt!");
            return;
        }
        if (bridge.activeController != purePursuit) {
            Debug.LogError("[PPTuning] In der VehicleInterfaceBridge ist nicht PurePursuit als Active Controller gesetzt!");
            return;
        }
        if (!simulationManager.isValidationMode) {
            Debug.LogError("[PPTuning] Bitte 'Is Validation Mode' im SimulationManager VOR dem Play aktivieren.");
            return;
        }

        foreach (float margin in margins)
            foreach (float kv in kvValues)
                foreach (float mu in muValues)
                    for (int r = 1; r <= runsPerConfig; r++)
                        m_jobs.Enqueue(new Job { margin = margin, kv = kv, mu = mu, run = r });

        m_total = m_jobs.Count;
        if (m_total == 0) {
            Debug.LogError("[PPTuning] Versuchsmatrix ist leer.");
            return;
        }

        telemetryExporter.freezeTimeOnFinish = false;
        telemetryExporter.maxRunTimeS = maxRunTimeS;
        telemetryExporter.RunCompleted += OnRunCompleted;

        Debug.Log($"[PPTuning] Starte {m_total} Laeufe.");
        StartNextJob();
    }

    private void OnDestroy() {
        if (telemetryExporter != null) {
            telemetryExporter.RunCompleted -= OnRunCompleted;
            telemetryExporter.freezeTimeOnFinish = true;
        }
    }

    private void OnRunCompleted() {
        if (!m_waitingForFinish) return;
        m_waitingForFinish = false;
        m_done++;
        StartCoroutine(AdvanceAfterDelay());
    }

    private IEnumerator AdvanceAfterDelay() {
        yield return new WaitForSecondsRealtime(0.5f);

        if (m_jobs.Count == 0) {
            Debug.Log($"[PPTuning] FERTIG! Alle {m_total} Laeufe abgeschlossen.");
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
        Job job = m_jobs.Dequeue();
        Debug.Log($"[PPTuning] Lauf {m_done + 1}/{m_total}: margin={job.margin:F2} | kv={job.kv:F2} | " +
                  $"mu={job.mu:F2} | Run {job.run}/{runsPerConfig}");

        if (crashRecovery != null) crashRecovery.ResetState(true);
        purePursuit.ApplyTuning(job.kv, job.margin);
        simulationManager.SetValidationGrip(job.mu);
        telemetryExporter.PrepareNextRun(job.run, "PPTune_muScaled");

        m_waitingForFinish = true;
        simulationManager.ResetSimulation();
    }
}
