using System;
using System.Collections;
using UnityEngine;
using VehiclePhysics;

/// <summary>
/// Gemeinsame Crash-Erkennung und Teleport-Recovery fuer PP und PPO.
/// Muss auf demselben GameObject wie der Regler liegen.
/// Der aktive Regler ruft die Methoden aus seinem eigenen Regelzyklus auf.
/// </summary>
public class CrashRecovery : MonoBehaviour {
    [SerializeField] private PathTracker pathTracker;

    [Header("Grenzwerte (gelten fuer beide Regler)")]
    [Tooltip("Ab dieser Querablage (m) gilt das Fahrzeug als von der Strecke abgekommen.")]
    [SerializeField] private float maxAllowedDeviation = 11f;
    [Tooltip("Unterhalb dieser Ausrichtung zur Strecke gilt das Fahrzeug als ausgebrochen.")]
    [SerializeField] private float spinAlignment = 0.15f;
    [Tooltip("Ab dieser Ausrichtung wird ein sicherer Ruecksetzpunkt gespeichert.")]
    [SerializeField] private float safeAlignment = 0.85f;

    [Header("Recovery")]
    [SerializeField] private float holdTime = 0.4f;
    [SerializeField] private float graceTime = 2.0f;
    [SerializeField] private float spawnHeight = 0.3f;

    [Header("Telemetrie")]
    public int crashCounter;

    public bool IsRecovering { get; private set; }
    public float MaxAllowedDeviation => maxAllowedDeviation;

    /// <summary>Wird nach Abschluss eines Teleports ausgelöst.</summary>
    public event Action Recovered;

    private VPVehicleController m_vehicle;
    private Rigidbody m_rb;
    private float m_lastSafeT;
    private float m_graceEndTime;

    private bool EnsureReferences() {
        if (m_vehicle == null) m_vehicle = GetComponent<VPVehicleController>();
        if (m_rb == null) m_rb = GetComponent<Rigidbody>();
        if (pathTracker == null) pathTracker = FindFirstObjectByType<PathTracker>();
        return m_vehicle != null && m_rb != null && pathTracker != null && pathTracker.splineContainer != null;
    }

    private float HeadingAlignment => Vector3.Dot(transform.forward, pathTracker.currentSplineForward);
    private float AbsCte => Mathf.Abs(pathTracker.crossTrackError);

    /// <summary>Abgekommen oder ausgebrochen (ohne Schonzeit).</summary>
    public bool IsCrashed() {
        if (!EnsureReferences()) return false;
        return AbsCte > maxAllowedDeviation || HeadingAlignment < spinAlignment;
    }

    /// <summary>
    /// Für die Messung: pflegt den Rücksetzpunkt und startet bei einem Crash den Teleport.
    /// Gibt true zurück, wenn in diesem Aufruf ein Teleport gestartet wurde.
    /// </summary>
    public bool CheckAndRecover(string logTag) {
        if (!EnsureReferences() || IsRecovering || Time.time <= m_graceEndTime) return false;

        float alignment = HeadingAlignment;
        if (AbsCte <= maxAllowedDeviation && alignment > safeAlignment) {
            m_lastSafeT = pathTracker.currentT;
        }

        if (!IsCrashed()) return false;

        crashCounter++;
        Debug.LogWarning($"[{logTag}] Crash/Spin #{crashCounter} bei T={pathTracker.currentT:F3} " +
                         $"(CTE: {AbsCte:F1}m, Align: {alignment:F2})");
        StartCoroutine(TeleportToSafety(logTag));
        return true;
    }

    /// <summary>Verwirft den Zustand der vorherigen Strecke bzw. Episode.</summary>
    public void ResetState(bool resetCounter) {
        StopAllCoroutines();
        EnsureReferences();
        if (m_rb != null) m_rb.isKinematic = false;
        IsRecovering = false;
        m_lastSafeT = 0f;
        m_graceEndTime = 0f;
        if (resetCounter) crashCounter = 0;
    }

    private IEnumerator TeleportToSafety(string logTag) {
        IsRecovering = true;

        float safeT = m_lastSafeT;
        Vector3 position = (Vector3)pathTracker.splineContainer.EvaluatePosition(safeT) + Vector3.up * spawnHeight;
        Vector3 forward = (Vector3)pathTracker.splineContainer.EvaluateTangent(safeT);
        forward.y = 0f;
        Quaternion rotation = Quaternion.LookRotation(forward.normalized, Vector3.up);

        // Gleiches Vorgehen wie beim Start im SimulationManager
        m_rb.linearVelocity = Vector3.zero;
        m_rb.angularVelocity = Vector3.zero;
        m_rb.isKinematic = true;
        m_vehicle.HardReposition(position, rotation, true);

        yield return new WaitForSeconds(holdTime);

        m_rb.isKinematic = false;
        m_rb.linearVelocity = Vector3.zero;
        m_rb.angularVelocity = Vector3.zero;
        m_vehicle.HardReposition(position, rotation, true);

        pathTracker.ForceUpdate();
        IsRecovering = false;
        m_graceEndTime = Time.time + graceTime;
        Recovered?.Invoke();
        Debug.Log($"[{logTag}] Fahrzeug restabilisiert bei T: {safeT:F3}");
    }

}


