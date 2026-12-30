using System.Globalization;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Splines;

#if UNITY_EDITOR
using UnityEditor;
#endif

[RequireComponent(typeof(SplineContainer))]
public class TrackImporter : MonoBehaviour {
    [Header("Datei-Einstellungen")]
    [Tooltip("Ziehen Sie hier Ihre CSV-Datei direkt per Drag-and-Drop hinein.")]
    public TextAsset csvFileAsset;

    [Header("Skalierung")]
    [Tooltip("Multiplikator für die Koordinaten. Da das TUM/F1TENTH-Modell im Original sehr klein ist, passen 10.0f bis 100.0f optimal für ein 1:1 Auto.")]
    public float scaleFactor = 10.0f;

    private SplineContainer splineContainer;

    [ContextMenu("Spline jetzt generieren")]
    public void LoadAndGenerateTrack() {
        if (splineContainer == null) splineContainer = GetComponent<SplineContainer>();

#if UNITY_EDITOR
        Undo.RecordObject(splineContainer, "Generate TUM Spline");
#endif
        if (csvFileAsset == null) {
            Debug.LogError("[SplineImport] Es wurde kein CSV-TextAsset im Inspector zugewiesen!");
            return;
        }

        // Aufspalten in einzelne Zeilen
        string[] lines = csvFileAsset.text.Split(new[] { "\r\n", "\r", "\n" }, System.StringSplitOptions.RemoveEmptyEntries);
        List<Vector3> bekanntePunkte = new List<Vector3>();

        Vector3 offset = Vector3.zero;
        bool firstPoint = true;

        foreach (string line in lines) {
            string trimmedLine = line.Trim();

            // Überspringe nur die reine Metadaten-Kopfzeile, falls sie Text enthält
            if (string.IsNullOrWhiteSpace(trimmedLine) || trimmedLine.Contains("x_m"))
                continue;

            // Deine Datei trennt strikt mit Komma
            string[] tokens = trimmedLine.Split(',');

            // Unbestechlicher Index-Zugriff: X liegt auf Index 0, Y liegt auf Index 1
            if (tokens.Length >= 2) {
                if (float.TryParse(tokens[0].Trim(), NumberStyles.Any, CultureInfo.InvariantCulture, out float x) &&
                    float.TryParse(tokens[1].Trim(), NumberStyles.Any, CultureInfo.InvariantCulture, out float y)) {

                    // Einlesen: X bleibt X, Y der Datei wandert im Unity-3D-Raum auf die Z-Achse (Tiefenachse)
                    Vector3 rawPosition = new Vector3(x, 0, y) * scaleFactor;

                    // Mathematischer Offset-Fix zur Vermeidung von Floating-Point-Fehlern
                    if (firstPoint) {
                        offset = rawPosition;
                        firstPoint = false;
                    }

                    Vector3 lokalerPunkt = rawPosition - offset;
                    bekanntePunkte.Add(lokalerPunkt);
                }
            }
        }

        if (bekanntePunkte.Count == 0) {
            Debug.LogError("[SplineImport] Es wurden keine gültigen Koordinaten geladen! Prüfen Sie die Trennzeichen.");
            return;
        }

        CreateSplineFromPoints(bekanntePunkte);
        Debug.Log($"[SplineImport] GRÜNES LICHT: {bekanntePunkte.Count} Punkte erfolgreich aus '{csvFileAsset.name}' importiert!");
    }

    void CreateSplineFromPoints(List<Vector3> punkte) {
        // 1. Zugriff auf die native Spline-Struktur innerhalb des Containers
        var nativeSpline = splineContainer.Spline;
        nativeSpline.Clear(); // Alte Punkte loeschen

        // ====================================================================================
        // DER SPIELBERG-GAP-FIX:
        // Wir loeschen die letzten 3 Punkte der Liste, um künstlich eine kleine Lücke (Abstand)
        // zwischen dem Rundenende und dem Rundenstart zu erzeugen. Das verhindert das Feststecken!
        // ====================================================================================
        if (punkte.Count > 5) {
            punkte.RemoveRange(punkte.Count - 3, 3);
        }

        // 2. Knoten iterativ hinzufügen (Exakt wie in deinem Original!)
        foreach (Vector3 punkt in punkte) {
            BezierKnot knoten = new BezierKnot();
            knoten.Position = punkt;

            // Fuegt den Knoten hinzu und initialisiert die mathematische Basis
            nativeSpline.Add(knoten, TangentMode.AutoSmooth);
        }

        // 3. Kein Rundkurs
        nativeSpline.Closed = false;

        // 4. WISSENSCHAFTLICHER TANGENTEN-FIX:
        for (int i = 0; i < nativeSpline.Count; i++) {
            nativeSpline.SetTangentMode(i, TangentMode.AutoSmooth);
        }

        // 5. Die bereinigte native Spline an den Container zurueckgeben
        splineContainer.Spline = nativeSpline;

#if UNITY_EDITOR
        EditorUtility.SetDirty(splineContainer);
        SceneView.RepaintAll();
#endif
    }


}