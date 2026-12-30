using UnityEngine;
using UnityEngine.Splines;
using Unity.Mathematics;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

public class TrackGenerator : MonoBehaviour {
    public SplineContainer splineContainer;
    public Transform groundPlane;

    [SerializeField] private MyCustomGripManager gripManager;

    [Header("Wissenschaftliche Standardisierung")]
    [Tooltip("Die prozentuale Länge ist jetzt STARR fixiert für exakt reproduzierbare Fortschritts-Rewards.")]
    public float targetLengthPercent = 0.35f;

    [Header("Diagnose (Rechtsklick auf die Komponente)")]
    [Tooltip("Optional: Referenzstrecke (z.B. Spielberg-Spline) zum Vergleich der Streckenstatistik.")]
    public SplineContainer referenceSpline;
    [SerializeField] private int diagnoseTracksPerLevel = 100;
    [Tooltip("Abstand der Messpunkte entlang der Spline in Metern.")]
    [SerializeField] private float diagnoseSpacing = 8f;
    [SerializeField] private float maxRadialDeviationFactor = 0.60f;

    public float GenerateTrack(float complexity) {
        if (groundPlane == null || splineContainer == null) return 0;

        TriggerRandomGrip();

        // --- 1. PROPORTIONALE WELTMETER-MESSUNG MIT ABSICHERUNG ---
        float worldWidth = groundPlane.localScale.x * 10f;
        float worldLength = groundPlane.localScale.z * 10f;

        float safeRadius = (worldWidth * 0.5f) * targetLengthPercent * 0.65f;

        List<Vector3> worldPoint = new List<Vector3>();
        int numPoints = 12;

        float circleDirection = (UnityEngine.Random.value > 0.5f) ? 1f : -1f;

        // --- 2. DIE F1TENTH-KREIS-TRANSFORMATION  ---

        int apexIndex = UnityEngine.Random.Range(2, numPoints - 3); // zufaellige Position fuer eine enge Kehre

        for (int i = 0; i < numPoints; i++) {
            float t = (float)i / numPoints;
            float winkelRad = t * Mathf.PI * 2f * circleDirection;

            float maxAmplitude = Mathf.Lerp(2f, safeRadius * maxRadialDeviationFactor, complexity);
            float radialOffset = UnityEngine.Random.Range(-maxAmplitude, maxAmplitude);

            // Ab Lektion 3 gezielt eine enge Haarnadelkurve (R ~ 11-12 m) garantieren:
            if (complexity > 0.7f) {
                if (i == apexIndex) radialOffset = -maxAmplitude * 0.85f;
                else if (i == apexIndex - 1 || i == apexIndex + 1) radialOffset = maxAmplitude * 0.45f;
            }

            float progressiverRadius = safeRadius + radialOffset;
            float x = groundPlane.position.x + Mathf.Cos(winkelRad) * progressiverRadius;
            float z = groundPlane.position.z + Mathf.Sin(winkelRad) * progressiverRadius;

            worldPoint.Add(new Vector3(x, groundPlane.position.y + 0.05f, z));
        }

        // Ab Lektion 2 gezielt eine lange Vollgas-Gerade (220-320 m) vor einer Kurve erzeugen,
        // damit der Agent das Anbremsen aus Hoechstgeschwindigkeit (30-35 m/s) lernt:
        if (complexity > 0.5f && worldPoint.Count >= 8) {
            int straightStart = (apexIndex + 3) % (numPoints - 3);
            Vector3 p0 = worldPoint[straightStart];
            Vector3 dir = (worldPoint[straightStart + 1] - p0);
            dir.y = 0f;
            if (dir.sqrMagnitude > 0.01f) {
                dir.Normalize();
                float straightLen = Mathf.Lerp(200f, 320f, complexity);
                worldPoint[straightStart + 1] = p0 + dir * (straightLen * 0.5f);
                worldPoint[straightStart + 2] = p0 + dir * straightLen;
            }
        }


        // --- 3. NATIVEN SPLINE-FIX AUSFÜHREN ---
        UnityEngine.Splines.Spline nativeSpline = splineContainer.Spline;
        nativeSpline.Clear();

        foreach (var pkt in worldPoint) {
            float3 localPos = splineContainer.transform.InverseTransformPoint(pkt);
            BezierKnot knoten = new BezierKnot();
            knoten.Position = localPos;
            nativeSpline.Add(knoten, TangentMode.AutoSmooth);
        }

        // Starr offen halten
        nativeSpline.Closed = false;

        for (int i = 0; i < nativeSpline.Count; i++) {
            nativeSpline.SetTangentMode(i, TangentMode.AutoSmooth);
        }

        // Jetzt sind alle Knoten AutoSmooth,
        

        splineContainer.Spline = nativeSpline;
        return splineContainer.CalculateLength();
    }

    public void TriggerRandomGrip() {
        if (gripManager == null) gripManager = Object.FindFirstObjectByType<MyCustomGripManager>();
        if (gripManager != null) {
            float randomMu = UnityEngine.Random.Range(0.25f, 0.95f);
            gripManager.CurrentGrip = randomMu;
        }
    }

    // DIAGNOSE: Streckenstatistik (Training gegen Tuningstrecke des PP)
    // Rechtsklick auf die Komponente -> "Diagnose: Streckenstatistik".
    // Erzeugt je complexity-Stufe N Strecken, misst sie wie die Referenzspline und schreibt
    
    private struct PathStats {
        public float length;
        public float minRadius;
        public float directionChanges;
        public float shareLt30, share30to60, share60to100, shareGt100;   // Anteile der Streckenlaenge (0..1)

        public void Add(PathStats o) {
            length += o.length; minRadius += o.minRadius; directionChanges += o.directionChanges;
            shareLt30 += o.shareLt30; share30to60 += o.share30to60;
            share60to100 += o.share60to100; shareGt100 += o.shareGt100;
        }

        public PathStats Scaled(float f) {
            return new PathStats {
                length = length * f,
                minRadius = minRadius * f,
                directionChanges = directionChanges * f,
                shareLt30 = shareLt30 * f,
                share30to60 = share30to60 * f,
                share60to100 = share60to100 * f,
                shareGt100 = shareGt100 * f
            };
        }
    }

    // Tastet die Spline in gleichen Bogenlängen-Abständen ab.
    private static List<Vector2> ResampleSpline(SplineContainer sc, float spacing) {
        const int n = 2000;
        var dense = new Vector2[n + 1];
        var cum = new float[n + 1];
        for (int i = 0; i <= n; i++) {
            float3 p = sc.EvaluatePosition((float)i / n);
            dense[i] = new Vector2(p.x, p.z);
            if (i > 0) cum[i] = cum[i - 1] + Vector2.Distance(dense[i - 1], dense[i]);
        }

        var result = new List<Vector2>();
        float total = cum[n];
        int j = 0;
        for (float s = 0f; s <= total; s += spacing) {
            while (j < n - 1 && cum[j + 1] < s) j++;
            float segLen = cum[j + 1] - cum[j];
            float f = segLen > 1e-6f ? (s - cum[j]) / segLen : 0f;
            result.Add(Vector2.Lerp(dense[j], dense[j + 1], Mathf.Clamp01(f)));
        }
        return result;
    }

    private static PathStats ComputeStats(List<Vector2> p) {
        var st = new PathStats { minRadius = float.MaxValue };
        float total = 0f, a30 = 0f, a60 = 0f, a100 = 0f, aFar = 0f;
        int lastSign = 0;

        for (int i = 1; i < p.Count; i++) st.length += Vector2.Distance(p[i - 1], p[i]);

        for (int i = 1; i < p.Count - 1; i++) {
            Vector2 a = p[i] - p[i - 1];
            Vector2 b = p[i + 1] - p[i];
            float ds = 0.5f * (a.magnitude + b.magnitude);
            if (ds < 1e-4f) continue;

            float k = Vector2.SignedAngle(a, b) * Mathf.Deg2Rad / ds;   // positiv = Linkskurve in der XZ-Draufsicht
            float absK = Mathf.Abs(k);
            float r = absK > 1e-5f ? 1f / absK : 99999f;

            total += ds;
            if (r < 30f) a30 += ds;
            else if (r < 60f) a60 += ds;
            else if (r < 100f) a100 += ds;
            else aFar += ds;

            if (r < st.minRadius) st.minRadius = r;

            // Richtungswechsel nur zwischen echten Kurven (Radius < 150 m), Rauschen auf Geraden ignorieren
            if (r < 150f) {
                int sign = k > 0f ? 1 : -1;
                if (lastSign != 0 && sign != lastSign) st.directionChanges++;
                lastSign = sign;
            }
        }

        if (total > 0f) {
            st.shareLt30 = a30 / total; st.share30to60 = a60 / total;
            st.share60to100 = a100 / total; st.shareGt100 = aFar / total;
        }
        if (st.minRadius == float.MaxValue) st.minRadius = 99999f;
        return st;
    }

    private static string Row(string source, float complexity, int n, PathStats s) {
        CultureInfo inv = CultureInfo.InvariantCulture;
        return string.Join(",", new[] {
            source, complexity.ToString("F2", inv), n.ToString(inv),
            s.length.ToString("F1", inv), s.minRadius.ToString("F1", inv), s.directionChanges.ToString("F2", inv),
            s.shareLt30.ToString("F3", inv), s.share30to60.ToString("F3", inv),
            s.share60to100.ToString("F3", inv), s.shareGt100.ToString("F3", inv)
        });
    }

    private static string Describe(string label, PathStats s) {
        return $"[TrackGenerator-Diagnose] {label}: Laenge {s.length:F0} m | kleinster Radius {s.minRadius:F0} m | " +
               $"Richtungswechsel {s.directionChanges:F1} | Radius-Anteile: <30 m {s.shareLt30:P0}, 30-60 m {s.share30to60:P0}, " +
               $"60-100 m {s.share60to100:P0}, >100 m {s.shareGt100:P0}";
    }

    [ContextMenu("Diagnose: Streckenstatistik")]
    private void DiagnoseTracks() {
        if (groundPlane == null || splineContainer == null) {
            Debug.LogError("[TrackGenerator-Diagnose] groundPlane oder splineContainer fehlt.");
            return;
        }

        int n = Mathf.Max(1, diagnoseTracksPerLevel);
        float spacing = Mathf.Max(2f, diagnoseSpacing);

        var sb = new StringBuilder();
        sb.AppendLine("source,complexity,n,length_m,min_radius_m,direction_changes,share_R_lt30,share_R_30_60,share_R_60_100,share_R_gt100");

        float[] levels = { 0.25f, 0.6f, 1f };
        foreach (float c in levels) {
            var sum = new PathStats();
            for (int i = 0; i < n; i++) {
                GenerateTrack(c);
                sum.Add(ComputeStats(ResampleSpline(splineContainer, spacing)));
            }
            PathStats mean = sum.Scaled(1f / n);
            Debug.Log(Describe($"Training complexity {c:F2} (Mittel aus {n})", mean));
            sb.AppendLine(Row("training", c, n, mean));
        }

        if (referenceSpline != null) {
            PathStats reference = ComputeStats(ResampleSpline(referenceSpline, spacing));
            Debug.Log(Describe($"Referenz '{referenceSpline.name}'", reference));
            sb.AppendLine(Row("reference_" + referenceSpline.name, -1f, 1, reference));
        } else {
            Debug.Log("[TrackGenerator-Diagnose] Keine Referenzspline zugewiesen (Feld 'Reference Spline').");
        }

        string folder = Path.Combine(Application.dataPath, "..", "CSVDateien");
        if (!Directory.Exists(folder)) Directory.CreateDirectory(folder);
        string path = Path.Combine(folder, "track_stats.csv");
        File.WriteAllText(path, sb.ToString(), new UTF8Encoding(false));
        Debug.Log($"[TrackGenerator-Diagnose] Tabelle gespeichert: {path}");
    }

    [ContextMenu("Export: Beispiel-Spline Lektion 3")]
    private void ExportSampleTrack() {
        if (groundPlane == null || splineContainer == null) return;
        GenerateTrack(1.0f); // Lektion 3 (volle Komplexitaet)
        var pts = ResampleSpline(splineContainer, 2.0f);
        var sb = new StringBuilder();
        sb.AppendLine("x_m,y_m");
        foreach (var p in pts) {
            sb.AppendLine($"{p.x.ToString("F3", CultureInfo.InvariantCulture)},{p.y.ToString("F3", CultureInfo.InvariantCulture)}");
        }
        string folder = Path.Combine(Application.dataPath, "..", "CSVDateien");
        if (!Directory.Exists(folder)) Directory.CreateDirectory(folder);
        string path = Path.Combine(folder, "procedural_lesson3.csv");
        File.WriteAllText(path, sb.ToString(), new UTF8Encoding(false));
        Debug.Log($"Beispiel-Spline gespeichert: {path}");
    }

}