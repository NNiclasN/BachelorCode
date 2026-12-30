using UnityEngine;
using VehiclePhysics;

[DefaultExecutionOrder(-50)]
public class MyCustomGripManager : MonoBehaviour {
    public float targetGripValue = 0.95f;

    [SerializeField] private VPVehicleController vehicle;
    [Tooltip("Peak-Reibwert der Reifenkurve, siehe VPVehicleController > Tires. VPP-Default: 1.1")]
    [SerializeField] private float tirePeakFriction = 1.1f;

    private float m_currentGrip = 0.95f;
    private float m_appliedGrip = -1f;

    public float CurrentGrip {
        get => m_currentGrip;
        set => m_currentGrip = Mathf.Clamp(value, 0.1f, 0.95f);
    }

    private void Awake() {
        CurrentGrip = targetGripValue;
        if (vehicle == null) vehicle = FindFirstObjectByType<VPVehicleController>();
    }

    private void FixedUpdate() {
        if (vehicle == null || Mathf.Approximately(m_appliedGrip, m_currentGrip)) return;

        vehicle.tireFriction.frictionMultiplier = m_currentGrip / tirePeakFriction;
        vehicle.tireFriction.SetupFrictionCurves();
        m_appliedGrip = m_currentGrip;

        Debug.Log($"[Grip] mu={m_currentGrip:F2} -> frictionMultiplier={vehicle.tireFriction.frictionMultiplier:F3}");
    }
}