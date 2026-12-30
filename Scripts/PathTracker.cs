using UnityEngine;
using UnityEngine.Splines;
using Unity.Mathematics;

/// <summary>
/// Misst Querablage (CTE) und Fortschritt relativ zur Spline und liefert Vorausschauwerte.
/// </summary>
[DefaultExecutionOrder(-200)]
public class PathTracker : MonoBehaviour {
    [Header("Referenzen")]
    public SplineContainer splineContainer;
    public Transform vehicleTransform;

    [Header("Ausgabe-Werte (Telemetrie)")]
    public float crossTrackError;
    public float currentT;
    public Vector3 currentSplineForward;
    public float totalLength;

    [Header("Naechster-Punkt-Suche")]
    [Tooltip("Globale Suche (nur nach Reset/Teleport oder als Rueckfall): Stuetzpunkte ueber die ganze Spline.")]
    [SerializeField] private int nearestResolution = 32;
    [SerializeField] private int nearestIterations = 2;

    [Tooltip("Lokale Suche im normalen Betrieb: nur ein Fenster um den letzten Fortschritt. " +
             "Verhindert Spruenge auf einen anderen Streckenteil, der geometrisch nah liegt.")]
    [SerializeField] private bool useLocalSearch = true;
    [Tooltip("Fenster rueckwaerts in m. Pro Physikschritt (0,02 s) sind bei 60 m/s nur 1,2 m Weg moeglich, 15 m sind reichlich.")]
    [SerializeField] private float localSearchBackMeters = 15f;
    [Tooltip("Fenster vorwaerts in m.")]
    [SerializeField] private float localSearchForwardMeters = 40f;
    [Tooltip("Abstand der Stuetzpunkte im Fenster in m (danach Verfeinerung).")]
    [SerializeField] private float localSearchStepMeters = 2f;
    [Tooltip("Liegt der lokale Treffer weiter weg als dieser Wert (m), wird global neu gesucht (z. B. nach einem Teleport).")]
    [SerializeField] private float localSearchMaxDistance = 25f;

    [Header("Debug")]
    [SerializeField] private bool logLengthOnReset = false;
    [Tooltip("Warnt, wenn der Fortschritt ohne Reset/Teleport um mehr als diese Meter springt. 0 = aus.")]
    [SerializeField] private float warnOnProgressJumpMeters = 5f;

    private SplineContainer m_lengthContainer;
    private double m_lastUpdateFixedTime = -1.0;
    private bool m_forceNextUpdate = true;
    private bool m_hasLastT;

    private void Start() {
        RecalculateLength();
    }

    // Läuft vor Agent und Pure Pursuit (Execution Order -200), damit beide frische Werte sehen.
    private void FixedUpdate() {
        UpdateTrackingData();
    }

    /// <summary>
    /// Berechnet die Streckenlänge neu und setzt öffentliche totalLength.
    /// </summary>
    public void RecalculateLength() {
        if (splineContainer == null || splineContainer.Spline == null || splineContainer.Spline.Count == 0) {
            totalLength = 0f;
            m_lengthContainer = splineContainer;
            return;
        }
        totalLength = splineContainer.CalculateLength();
        m_lengthContainer = splineContainer;
    }

    /// <summary>
    /// Aktualisiert currentT, crossTrackError und currentSplineForward.
    /// Hoechstens einmal pro Physikschritt, ausser nach ResetTracker()/ForceUpdate().
    /// </summary>
    public void UpdateTrackingData() {
        if (!m_forceNextUpdate && Time.fixedTimeAsDouble == m_lastUpdateFixedTime) return;

        if (splineContainer == null || vehicleTransform == null || splineContainer.Spline.Count == 0) return;

        // Container gewechselt (z. B. Trainingsstrecke -> Validierungsstrecke): Laenge neu bestimmen.
        if (splineContainer != m_lengthContainer || totalLength <= 0.1f) {
            RecalculateLength();
        }

        bool forceGlobal = m_forceNextUpdate || !m_hasLastT || !useLocalSearch;
        m_forceNextUpdate = false;
        m_lastUpdateFixedTime = Time.fixedTimeAsDouble;

        float3 localVehiclePos = splineContainer.transform.InverseTransformPoint(vehicleTransform.position);

        float3 nearestLocalPoint;
        float t;
        bool usedGlobal = true;

        if (!forceGlobal) {
            t = FindNearestLocal(localVehiclePos, currentT, out nearestLocalPoint, out float localDist);
            usedGlobal = localDist > localSearchMaxDistance;   // zu weit weg: Teleport oder Fenster verfehlt
            if (usedGlobal) {
                SplineUtility.GetNearestPoint(splineContainer.Spline, localVehiclePos,
                    out nearestLocalPoint, out t, nearestResolution, nearestIterations);
            }
        } else {
            SplineUtility.GetNearestPoint(splineContainer.Spline, localVehiclePos,
                out nearestLocalPoint, out t, nearestResolution, nearestIterations);
        }

        // Diagnose: Spruenge im Fortschritt ohne bekannten Grund (Reset/Teleport) sichtbar machen
        if (warnOnProgressJumpMeters > 0f && m_hasLastT && !forceGlobal) {
            float dMeters = Mathf.Abs(t - currentT) * totalLength;
            if (splineContainer.Spline.Closed) dMeters = Mathf.Min(dMeters, totalLength - dMeters);
        }

        currentT = t;
        m_hasLastT = true;

        Vector3 nearestWorldPoint = splineContainer.transform.TransformPoint(nearestLocalPoint);
        Vector3 splineForward = Vector3.Normalize(splineContainer.EvaluateTangent(t));
        currentSplineForward = splineForward;

        Vector3 toVehicle = vehicleTransform.position - nearestWorldPoint;
        Vector3 splineRight = Vector3.Cross(Vector3.up, splineForward).normalized;
        crossTrackError = Vector3.Dot(toVehicle, splineRight);
    }

    /// <summary>
    /// Naechster Punkt nur in einem Fenster [centerT - back, centerT + forward] (in m umgerechnet auf t).
    /// Grobe Abtastung, dann Verfeinerung per Intervallteilung. Liefert t und den Abstand in lokalen Einheiten.
    /// </summary>
    private float FindNearestLocal(float3 localPos, float centerT, out float3 nearestPoint, out float distance) {
        Spline spline = splineContainer.Spline;
        bool closed = spline.Closed;
        float len = Mathf.Max(totalLength, 0.1f);
        float back = Mathf.Max(0f, localSearchBackMeters);
        float forward = Mathf.Max(0f, localSearchForwardMeters);
        float window = Mathf.Max(0.1f, back + forward);
        int n = Mathf.Max(2, Mathf.CeilToInt(window / Mathf.Max(0.25f, localSearchStepMeters)));
        float du = window / n;

        float bestU = -back;
        float bestSq = float.MaxValue;
        for (int i = 0; i <= n; i++) {
            float u = -back + du * i;
            float sq = math.distancesq(localPos, spline.EvaluatePosition(WrapT(centerT + u / len, closed)));
            if (sq < bestSq) { bestSq = sq; bestU = u; }
        }

        // Verfeinerung im Intervall um den besten Stuetzpunkt (Abstandsfunktion ist dort unimodal)
        float lo = Mathf.Max(-back, bestU - du);
        float hi = Mathf.Min(forward, bestU + du);
        for (int k = 0; k < 12; k++) {
            float m1 = lo + (hi - lo) / 3f;
            float m2 = hi - (hi - lo) / 3f;
            float d1 = math.distancesq(localPos, spline.EvaluatePosition(WrapT(centerT + m1 / len, closed)));
            float d2 = math.distancesq(localPos, spline.EvaluatePosition(WrapT(centerT + m2 / len, closed)));
            if (d1 < d2) hi = m2; else lo = m1;
        }

        float bestT = WrapT(centerT + 0.5f * (lo + hi) / len, closed);
        nearestPoint = spline.EvaluatePosition(bestT);
        distance = math.distance(localPos, nearestPoint);
        return bestT;
    }

    private static float WrapT(float t, bool closed) => closed ? Mathf.Repeat(t, 1f) : Mathf.Clamp01(t);

    /// <summary>
    /// Erzwingt eine Neuberechnung im aktuellen Physikschritt (z. B. direkt nach einem Teleport).
    /// </summary>
    public void ForceUpdate() {
        m_forceNextUpdate = true;
        UpdateTrackingData();
    }

    /// <summary>
    /// Vorausschaupunkt: Delta in Metern ab dem aktuellen Fortschritt.
    /// </summary>
    public Vector3 GetLookAheadPoint(float lookAheadDistance) {
        UpdateTrackingData();

        if (splineContainer == null || splineContainer.Spline == null || splineContainer.Spline.Count == 0) {
            return vehicleTransform != null ? vehicleTransform.position + vehicleTransform.forward * 2f : Vector3.zero;
        }
        if (totalLength <= 0.1f) {
            return vehicleTransform != null ? vehicleTransform.position : Vector3.zero;
        }

        float targetT = GetTAhead(lookAheadDistance);

        float3 localLookAheadPos = splineContainer.Spline.EvaluatePosition(targetT);
        return splineContainer.transform.TransformPoint((Vector3)localLookAheadPos);
    }

    /// <summary>
    /// Richtungsvektor (Tangente) der Spline am Vorausschaupunkt.
    /// </summary>
    public Vector3 GetLookAheadForwardDirection(float lookAheadDistance) {
        UpdateTrackingData();

        if (splineContainer == null || splineContainer.Spline == null || splineContainer.Spline.Count == 0) {
            return vehicleTransform != null ? vehicleTransform.forward : Vector3.forward;
        }
        if (totalLength <= 0.1f) {
            return vehicleTransform != null ? vehicleTransform.forward : Vector3.forward;
        }

        float targetT = GetTAhead(lookAheadDistance);
        return Vector3.Normalize(splineContainer.EvaluateTangent(targetT));
    }

    /// <summary>
    /// Kruemmungsvektor (1/m) in distanceAhead Metern.
    /// magnitude = Betrag der Kruemmung, y = vorzeichenbehaftet (positiv = Rechtskurve).
    /// </summary>
    public Vector3 GetCurvatureAhead(float distanceAhead) {
        if (splineContainer == null || totalLength <= 0.1f) return Vector3.zero;

        float t = GetTAhead(distanceAhead);
        Vector3 tangent = splineContainer.EvaluateTangent(t);
        Vector3 acceleration = splineContainer.EvaluateAcceleration(t);
        float magnitude = tangent.magnitude;
        if (magnitude < 0.001f) return Vector3.zero;

        return Vector3.Cross(tangent, acceleration) / (magnitude * magnitude * magnitude);
    }

    /// <summary>Spline-Parameter t in distanceAhead Metern ab dem aktuellen Fortschritt.</summary>
    private float GetTAhead(float distanceAhead) {
        float distance = currentT * totalLength + distanceAhead;
        distance = splineContainer.Spline.Closed
            ? Mathf.Repeat(distance, totalLength)
            : Mathf.Clamp(distance, 0f, totalLength);
        return distance / totalLength;
    }

    public void ResetTracker() {
        currentT = 0f;
        crossTrackError = 0f;
        RecalculateLength();
        m_forceNextUpdate = true;
        m_hasLastT = false;
        if (logLengthOnReset) {
            Debug.Log($"[PathTracker] Reset. Streckenlänge: {totalLength:F1} m");
        }
    }

    /// <summary>
    /// Diagnose: Ist t proportional zur Bogenlaenge? Rechtsklick auf die Komponente -> Menuepunkt.
    /// Vergleicht t * totalLength mit der tatsaechlich entlang der Spline gemessenen Strecke.
    /// </summary>
    [ContextMenu("Diagnose: t gegen Bogenlänge")]
    private void DiagnoseTParametrization() {
        if (splineContainer == null || splineContainer.Spline == null || splineContainer.Spline.Count < 2) {
            Debug.LogWarning("[PathTracker-Diagnose] Keine gültige Spline zugewiesen.");
            return;
        }

        RecalculateLength();

        const int n = 2000;
        float[] cumulative = new float[n + 1];
        float3 p = splineContainer.Spline.EvaluatePosition(0f);
        Vector3 prev = splineContainer.transform.TransformPoint((Vector3)p);

        for (int i = 1; i <= n; i++) {
            p = splineContainer.Spline.EvaluatePosition((float)i / n);
            Vector3 cur = splineContainer.transform.TransformPoint((Vector3)p);
            cumulative[i] = cumulative[i - 1] + Vector3.Distance(prev, cur);
            prev = cur;
        }

        float polyLength = cumulative[n];
        float maxDev = 0f;
        float tAtMax = 0f;
        for (int i = 0; i <= n; i++) {
            float t = (float)i / n;
            float dev = Mathf.Abs(cumulative[i] - t * polyLength);
            if (dev > maxDev) { maxDev = dev; tAtMax = t; }
        }

        Debug.Log($"[PathTracker-Diagnose] CalculateLength: {totalLength:F1} m | gemessen: {polyLength:F1} m | " +
                  $"max. Abweichung t*L gegen echte Distanz: {maxDev:F2} m bei t={tAtMax:F3}");
    }

    private void OnDrawGizmos() {
        if (vehicleTransform == null || splineContainer == null || splineContainer.Spline.Count == 0) return;

        float3 localPos;
        SplineUtility.GetNearestPoint(splineContainer.Spline, splineContainer.transform.InverseTransformPoint(vehicleTransform.position), out localPos, out _, nearestResolution, nearestIterations);
        Vector3 worldOnSpline = splineContainer.transform.TransformPoint(localPos);

        Gizmos.color = Color.red;
        Gizmos.DrawLine(vehicleTransform.position, worldOnSpline);
        Gizmos.DrawWireSphere(worldOnSpline, 0.3f);
    }
}