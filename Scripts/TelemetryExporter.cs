using UnityEngine;
using System.IO;
using System.Text;
using System.Collections.Generic;
using System.Globalization;
using VehiclePhysics;
using Unity.MLAgents.Policies;

/// <summary>
/// Messstand fuer einen Testlauf (Pure Pursuit oder PPO-Agent), Version 3 mit Haftgrenzen-Kennzahlen.
/// Eigene Klasse und eigene Summary (summary.csv), damit der Exporter des PP-Tunings unveraendert bleibt.
/// Nur eine der Exporter-Komponenten darf aktiv sein (beide frieren am Lauf-Ende die Zeit ein).
/// - liest den aktiven Regler aus der VehicleInterfaceBridge
/// - startet, sobald die Physik bereit ist
/// - endet bei Rundenende (SimulationManager.lapEndT) oder Zeitlimit; die Simulation wird dann eingefroren
/// - schliesst Teleport-Erholungsphasen aus den Fehlermetriken aus
/// - schreibt eine Zeitreihen-CSV und haengt eine Zeile an CSVDateien/summary.csv an
/// - erzeugt den Namen automatisch: PP_{Strecke}_mu{mu}_kv{kv}_m{margin}_r{run}
///   bzw. PPO_Seed{seed}_{Strecke}_mu{mu}_r{run}; PP-Parameter nur bei PP, Seed/Modell nur bei PPO
/// - arbeitet nur im Messmodus (SimulationManager.isValidationMode), damit das Training nie eingefroren wird
/// Wird der Play-Modus vorher beendet, wird der Lauf als nicht beendet (completed = 0) gespeichert.
/// </summary>
[DefaultExecutionOrder(100)]
public class TelemetryExporter : MonoBehaviour {
    [Header("Referenzen")]
    public Rigidbody vehicleRigidbody;
    public PathTracker pathTracker;
    public VPVehicleController vpVehicleController;
    public SimulationManager simulationManager;
    public MyCustomGripManager gripManager;
    public VehicleInterfaceBridge bridge;

    [Header("Lauf-Einstellungen")]
    [Tooltip("Leer = Name wird automatisch erzeugt. Nur ausfuellen, um den Namen komplett zu ueberschreiben.")]
    public string testNameOverride = "";
    [Tooltip("Nur PPO: Seed des Trainingslaufs. Aus dem Modell nicht ableitbar, daher von Hand setzen.")]
    public int ppoSeed = 1;
    [Tooltip("Laufnummer bei Wiederholungen mit gleicher Konfiguration (steht im Namen als _r1, _r2 ...).")]
    public int runIndex = 1;
    [Tooltip("Freitext fuer die Summary, z.B. 'penalty20' oder 'Checkpoint 2M'. Keine Kommas.")]
    public string note = "";
    [Tooltip("Streckenname fuer die Summary. Leer = Name des Validierungs-Splines.")]
    public string trackName = "";
    [Tooltip("Zeitlimit in Sekunden, gilt fuer beide Regler. Danach end_reason = timeout.")]
    public float maxRunTimeS = 600f;

    private struct TelemetryRow {
        public float time, speedMs, cte, steer, progressT, slip, cumIae, cumIse, latAcc, longAcc, gripUtil;
    }

    private readonly List<TelemetryRow> m_rows = new List<TelemetryRow>();
    private CrashRecovery m_recovery;
    private bool m_isRecording;
    private bool m_runFinished;
    private float m_startTime;

    // Konfigurations-Schnappschuss, wird bei Lauf-Start erfasst
    private string m_testName = "Test";
    private string m_controllerName = "unknown";
    private string m_track = "unknown";
    private float m_mu = float.NaN;
    private bool m_isPP;
    private float m_kv = float.NaN, m_margin = float.NaN;
    private string m_modelName = "", m_behaviorType = "", m_deterministic = "";
    private bool m_disabledForTraining;

    // Akkumulatoren (nur ausserhalb von Erholungsphasen)
    private float m_validTime, m_recoveryTime;
    private float m_iae, m_ise, m_maxAbsCte;
    private float m_speedSum, m_maxSpeed, m_steerChangeSum;
    private float m_lastSteer;
    private bool m_hasLastSteer;

    // Grenzbereich: Beschleunigung aus der Geschwindigkeitsaenderung, leicht geglaettet (Federungsrauschen)
    private const float AccFilterAlpha = 0.2f;   // bei 50 Hz ca. 0,1 s Zeitkonstante
    private const float GripUtilHighThreshold = 0.8f;
    private Vector3 m_prevVel;
    private bool m_hasPrevVel;
    private float m_latAccFilt, m_longAccFilt;

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    [HideInInspector] public bool freezeTimeOnFinish = true;
    public event System.Action RunCompleted;

    private void Start() {
        if (vehicleRigidbody == null) vehicleRigidbody = GetComponent<Rigidbody>();
        if (vpVehicleController == null) vpVehicleController = GetComponent<VPVehicleController>();
        if (bridge == null) bridge = GetComponent<VehicleInterfaceBridge>();
        if (simulationManager == null) simulationManager = FindFirstObjectByType<SimulationManager>();
        if (gripManager == null) gripManager = FindFirstObjectByType<MyCustomGripManager>();

        if (simulationManager != null && !simulationManager.isValidationMode) {
            Debug.LogWarning("[Telemetry] isValidationMode ist aus -> Exporter deaktiviert " +
                             "(sonst wuerde Time.timeScale=0 das Training einfrieren).");
            m_disabledForTraining = true;
        }

        m_recovery = GetComponent<CrashRecovery>();
        if (m_recovery == null) Debug.LogError("[Telemetry] CrashRecovery fehlt auf dem Fahrzeug.");

        var pp = GetComponent<PurePursuit>();
        var agent = GetComponent<PPOController>();
        if (pp != null && agent != null && pp.enabled && agent.enabled) {
            Debug.LogWarning("[Telemetry] Pure Pursuit UND PPO-Agent sind beide aktiviert. " +
                             "Deaktiviere die nicht benutzte Komponente im Inspector.");
        }
    }

    // --- Zugriff auf den aktiven Regler ---------------------------------------------------

    private MonoBehaviour ActiveController() => bridge != null ? bridge.activeController : null;

    private string ActiveControllerName() {
        var c = ActiveController();
        return c != null ? c.GetType().Name : "unknown";
    }

    private int Crashes => m_recovery != null ? m_recovery.crashCounter : 0;

    private bool IsRecovering => m_recovery != null && m_recovery.IsRecovering;

    private float LapEndT => simulationManager != null ? simulationManager.lapEndT : 0.98f;

    private float ActiveSteering() {
        var c = ActiveController();
        return (c is IVehicleInput input) ? input.GetSteeringInput() : 0f;
    }

    private bool PhysicsReady() => simulationManager == null || simulationManager.isPhysicsReady;

    // --- Aufzeichnung ---------------------------------------------------------------------

    private void StartRecording() {
        m_startTime = Time.fixedTime;
        CaptureConfig();
        m_isRecording = true;
        Debug.Log($"[Telemetry] Lauf gestartet: {m_testName} | Regler: {m_controllerName}");
    }

    /// <summary>Liest Regler-Parameter, Strecke und Grip einmalig bei Lauf-Start und erzeugt den Namen.</summary>
    private void CaptureConfig() {
        var c = ActiveController();
        m_controllerName = ActiveControllerName();
        m_mu = gripManager != null ? gripManager.CurrentGrip : float.NaN;
        m_track = !string.IsNullOrEmpty(trackName) ? trackName
            : (simulationManager != null && simulationManager.validationSplineContainer != null
                ? simulationManager.validationSplineContainer.name : "unknown");

        m_kv = m_margin = float.NaN;
        m_modelName = m_behaviorType = m_deterministic = "";

        var pp = c as PurePursuit;
        m_isPP = pp != null;
        if (m_isPP) {
            m_kv = pp.KvScaling;
            m_margin = pp.CorneringSafetyMargin;
        } else if (c is PPOController) {
            // Namen der Properties ggf. an die ML-Agents-Version anpassen (bei Compilefehler hier pruefen)
            var bp = c.GetComponent<BehaviorParameters>();
            if (bp != null) {
                m_behaviorType = bp.BehaviorType.ToString();
                m_deterministic = bp.DeterministicInference ? "1" : "0";
                m_modelName = bp.Model != null ? bp.Model.name : "none";
            }
        }

        m_testName = !string.IsNullOrWhiteSpace(testNameOverride) ? Sanitize(testNameOverride) : BuildName();
    }

    private string BuildName() {
        string mu = float.IsNaN(m_mu) ? "NA" : m_mu.ToString("0.##", Inv);
        string track = Sanitize(m_track);
        if (m_isPP) {
            return $"PP_{track}_mu{mu}_kv{m_kv.ToString("0.###", Inv)}_m{m_margin.ToString("0.###", Inv)}_r{runIndex}";
        }
        return $"PPO_Seed{ppoSeed}_{track}_mu{mu}_r{runIndex}";
    }

    private static string Sanitize(string s) {
        var sb = new StringBuilder();
        foreach (char ch in s) sb.Append(char.IsLetterOrDigit(ch) || ch == '.' || ch == '-' || ch == '_' ? ch : '_');
        return sb.ToString();
    }

    private void FixedUpdate() {
        if (m_runFinished || m_disabledForTraining) return;

        if (!m_isRecording) {
            if (PhysicsReady() && pathTracker != null) StartRecording();
            return;
        }
        if (vehicleRigidbody == null || pathTracker == null) return;

        // Zuruecksetzen von aussen (z.B. R-Taste): Lauf ungueltig beenden
        if (!PhysicsReady()) { FinishRun("episode_reset"); return; }

        if (pathTracker.currentT >= LapEndT) { FinishRun("lap_end"); return; }

        if (Time.fixedTime - m_startTime >= maxRunTimeS) { FinishRun("timeout"); return; }

        float dt = Time.fixedDeltaTime;

        if (IsRecovering) {
            m_recoveryTime += dt;
            m_hasLastSteer = false;
            m_hasPrevVel = false;
            return;
        }

        float speed = Vector3.Dot(vehicleRigidbody.linearVelocity, vehicleRigidbody.transform.forward);
        float cte = pathTracker.crossTrackError;
        float absCte = Mathf.Abs(cte);
        float steer = ActiveSteering();

        m_validTime += dt;
        m_iae += absCte * dt;
        m_ise += absCte * absCte * dt;
        if (absCte > m_maxAbsCte) m_maxAbsCte = absCte;
        m_speedSum += speed * dt;
        if (speed > m_maxSpeed) m_maxSpeed = speed;
        if (m_hasLastSteer) m_steerChangeSum += Mathf.Abs(steer - m_lastSteer);
        m_lastSteer = steer;
        m_hasLastSteer = true;

        float slip = VehicleUtils.AverageTireSlip(vpVehicleController);

        // Haftgrenzen-Ausnutzung: sqrt(a_quer^2 + a_laengs^2) / (mu * g)  (Kammscher Kreis)
        Vector3 vel = vehicleRigidbody.linearVelocity;
        float latAcc = 0f, longAcc = 0f, gripUtil = 0f;
        if (m_hasPrevVel) {
            Vector3 acc = (vel - m_prevVel) / dt;
            var tr = vehicleRigidbody.transform;
            m_latAccFilt += AccFilterAlpha * (Vector3.Dot(acc, tr.right) - m_latAccFilt);
            m_longAccFilt += AccFilterAlpha * (Vector3.Dot(acc, tr.forward) - m_longAccFilt);
            latAcc = m_latAccFilt;
            longAcc = m_longAccFilt;
            float muNow = gripManager != null ? gripManager.CurrentGrip : float.NaN;
            if (!float.IsNaN(muNow) && muNow > 0.01f)
                gripUtil = Mathf.Sqrt(latAcc * latAcc + longAcc * longAcc) / (muNow * VehicleUtils.Gravity);
        } else {
            m_latAccFilt = m_longAccFilt = 0f;
        }
        m_prevVel = vel;
        m_hasPrevVel = true;

        m_rows.Add(new TelemetryRow {
            time = Time.fixedTime - m_startTime,
            speedMs = speed,
            cte = cte,
            steer = steer,
            progressT = pathTracker.currentT,
            slip = slip,
            cumIae = m_iae,
            cumIse = m_ise,
            latAcc = latAcc,
            longAcc = longAcc,
            gripUtil = gripUtil
        });
    }

    private void FinishRun(string reason) {
        if (!m_isRecording) return;
        m_isRecording = false;
        m_runFinished = true;
        ExportRun(reason);
        if (freezeTimeOnFinish && (reason == "lap_end" || reason == "timeout")) Time.timeScale = 0f;
        RunCompleted?.Invoke();
    }

    private void OnApplicationQuit() {
        if (m_isRecording) FinishRun("quit");
    }

    // --- Export ---------------------------------------------------------------------------

    private void ExportRun(string reason) {
        if (m_rows.Count == 0) {
            Debug.LogWarning("[Telemetry] Keine Daten zum Exportieren.");
            return;
        }

        string baseFolder = Path.Combine(Application.dataPath, "..", "CSVDateien");
        if (!Directory.Exists(baseFolder)) Directory.CreateDirectory(baseFolder);
       

        // Unterordner fuer Zeitreihen: CSVDateien/{Strecke}/{Controller}/ (z. B. CSVDateien/AUT/PurePursuit/)
        string controllerFolder = m_isPP ? "PurePursuit" : $"PPO_Seed{ppoSeed}";
        string timeSeriesFolder = Path.Combine(baseFolder, Sanitize(m_track), controllerFolder);
        if (!Directory.Exists(timeSeriesFolder)) Directory.CreateDirectory(timeSeriesFolder);

        string stamp = System.DateTime.Now.ToString("yyyyMMdd_HHmmss");
        string timeSeriesPath = Path.Combine(timeSeriesFolder, $"{m_testName}_{stamp}.csv");

        var sb = new StringBuilder();
        sb.AppendLine("time_s,speed_ms,cross_track_error_m,steering_input,progress_t,combined_slip,cumulative_iae,cumulative_ise,lat_accel_ms2,long_accel_ms2,grip_utilization");
        foreach (var r in m_rows) {
            sb.AppendLine(string.Join(",", new[] {
                F(r.time, "F3"), F(r.speedMs, "F3"), F(r.cte, "F4"), F(r.steer, "F3"),
                F(r.progressT, "F4"), F(r.slip, "F4"), F(r.cumIae, "F4"), F(r.cumIse, "F4"),
                F(r.latAcc, "F3"), F(r.longAcc, "F3"), F(r.gripUtil, "F3")
            }));
        }
        File.WriteAllText(timeSeriesPath, sb.ToString(), new UTF8Encoding(false));

        // Kennzahlen (normiert auf die gueltige Fahrzeit, ohne Teleport-Phasen)
        float lapTime = Time.fixedTime - m_startTime;
        float validTime = Mathf.Max(m_validTime, 1e-3f);
        int crashes = Crashes;
        bool completed = reason == "lap_end";
        bool clean = completed && crashes == 0;
        float meanAbsCte = m_iae / validTime;
        float rmsCte = Mathf.Sqrt(m_ise / validTime);
        float meanSpeed = m_speedSum / validTime;
        float steerRate = m_steerChangeSum / validTime;
        float mu = m_mu;
        string track = m_track;
        string ctrl = m_controllerName;
        string kvStr = m_isPP ? F(m_kv, "F3") : "";
        string marginStr = m_isPP ? F(m_margin, "F3") : "";
        string seedStr = (!m_isPP && ctrl == nameof(PPOController)) ? ppoSeed.ToString(Inv) : "";
        string safeNote = (note ?? "").Replace(',', ';').Replace('\n', ' ');

        // Kennzahlen zur Haftgrenzen-Ausnutzung (nur Zeilen mit gueltiger Beschleunigung)
        var utils = new List<float>(m_rows.Count);
        foreach (var r in m_rows) if (r.gripUtil > 0f) utils.Add(r.gripUtil);
        float utilMean = 0f, utilP95 = 0f, utilHigh = 0f;
        if (utils.Count > 0) {
            utils.Sort();
            float sum = 0f; int high = 0;
            foreach (var u in utils) { sum += u; if (u >= GripUtilHighThreshold) high++; }
            utilMean = sum / utils.Count;
            utilP95 = utils[Mathf.Min(utils.Count - 1, (int)(0.95f * utils.Count))];
            utilHigh = (float)high / utils.Count;
        }

        const string header =
            "timestamp,test_name,controller,track,mu,run,kv_scaling,cornering_margin,ppo_seed,model_name,behavior_type,deterministic,note," +
            "end_reason,completed,clean_lap,lap_time_s,valid_time_s,recovery_time_s,crashes," +
            "mean_abs_cte_m,rms_cte_m,max_abs_cte_m,iae_m_s,ise_m2_s,mean_speed_ms,max_speed_ms,mean_steer_change_per_s,lap_end_t,mean_grip_util,p95_grip_util,share_grip_util_ge_0.8";

        string summaryPath = Path.Combine(baseFolder, "summary.csv");
        bool exists = File.Exists(summaryPath);
        using (var w = new StreamWriter(summaryPath, true, new UTF8Encoding(false))) {
            if (!exists) w.WriteLine(header);
            w.WriteLine(string.Join(",", new[] {
                stamp, m_testName, ctrl, track, F(mu, "F3"), runIndex.ToString(Inv),
                kvStr, marginStr, seedStr, m_modelName, m_behaviorType, m_deterministic, safeNote,
                reason,
                completed ? "1" : "0", clean ? "1" : "0",
                F(lapTime, "F2"), F(m_validTime, "F2"), F(m_recoveryTime, "F2"), crashes.ToString(Inv),
                F(meanAbsCte, "F4"), F(rmsCte, "F4"), F(m_maxAbsCte, "F3"), F(m_iae, "F3"), F(m_ise, "F3"),
                F(meanSpeed, "F3"), F(m_maxSpeed, "F3"), F(steerRate, "F5"), F(LapEndT, "F3"),
                F(utilMean, "F3"), F(utilP95, "F3"), F(utilHigh, "F3")
            }));
        }

        Debug.Log($"[Telemetry] {m_testName} ({ctrl}, {track}, mu={mu:F2}) beendet: {reason} | " +
                  $"Zeit {lapTime:F1}s | Crashes {crashes} | mean|CTE| {meanAbsCte:F3} m | RMS {rmsCte:F3} m | max {m_maxAbsCte:F2} m | v_mean {meanSpeed:F1} m/s");
        Debug.Log($"[Telemetry] Zeitreihe: {timeSeriesPath}");
    }

    private static string F(float v, string fmt) => v.ToString(fmt, Inv);

    /// <summary>Setzt alle Messwerte und Zaehler fuer den naechsten Lauf einer Messreihe zurueck.</summary>
    public void PrepareNextRun(int newRunIndex, string runNote = "") {
        testNameOverride = ""; // stellt sicher, dass BuildName() den Namen frisch aus mu + runIndex baut
        runIndex = newRunIndex;
        if (!string.IsNullOrEmpty(runNote)) note = runNote;

        m_rows.Clear();
        m_validTime = 0f;
        m_recoveryTime = 0f;
        m_iae = 0f;
        m_ise = 0f;
        m_maxAbsCte = 0f;
        m_speedSum = 0f;
        m_maxSpeed = 0f;
        m_steerChangeSum = 0f;
        m_hasLastSteer = false;
        m_hasPrevVel = false;
        m_latAccFilt = 0f;
        m_longAccFilt = 0f;
        m_isRecording = false;
        m_runFinished = false;
    }



}