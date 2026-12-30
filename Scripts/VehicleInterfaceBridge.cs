using UnityEngine;
using VehiclePhysics;

/// <summary>
/// Uebertraegt die Eingaben des gewaehlten Reglers auf den VPP-Datenbus.
/// </summary>
[DefaultExecutionOrder(50)]
public class VehicleInterfaceBridge : MonoBehaviour {
    private const int FullScale = 10000;   // VPP erwartet Integer 0..10000
    private const int GearNeutral = 3;
    private const int GearDrive = 4;

    [Header("Regler-Auswahl")]
    [Tooltip("Das steuernde Skript (Agent oder Pure Pursuit).")]
    public MonoBehaviour activeController;

    private VPVehicleController m_vehicle;
    private SimulationManager m_simulationManager;
    private bool m_wasLocked;

    private void Awake() {
        m_vehicle = GetComponent<VPVehicleController>();
    }

    private void Start() {
        VPStandardInput standardInput = GetComponent<VPStandardInput>();
        if (standardInput != null) standardInput.enabled = false;

        m_simulationManager = FindFirstObjectByType<SimulationManager>();
    }

    private void OnValidate() {
        if (activeController != null && !(activeController is IVehicleInput)) {
            Debug.LogError($"'{activeController.name}' implementiert nicht IVehicleInput!");
            activeController = null;
        }
    }

    private void FixedUpdate() {
        if (m_vehicle == null) return;

        // Ladephase: Neutral und Handbremse, bis die Physik bereit ist
        if (m_simulationManager != null && !m_simulationManager.isPhysicsReady) {
            m_vehicle.data.Set(Channel.Input, InputData.Steer, 0);
            m_vehicle.data.Set(Channel.Input, InputData.Throttle, 0);
            m_vehicle.data.Set(Channel.Input, InputData.Brake, 0);
            m_vehicle.data.Set(Channel.Input, InputData.Handbrake, FullScale);
            m_vehicle.data.Set(Channel.Input, InputData.AutomaticGear, GearNeutral);
            m_wasLocked = true;
            return;
        }

        if (!(activeController is IVehicleInput input)) return;

        // Ein Schaltschritt mit Bremse, damit VPP von N nach D schaltet
        if (m_wasLocked) {
            m_vehicle.data.Set(Channel.Input, InputData.Handbrake, 0);
            m_vehicle.data.Set(Channel.Input, InputData.Brake, FullScale);
            m_vehicle.data.Set(Channel.Input, InputData.Throttle, 0);
            m_vehicle.data.Set(Channel.Input, InputData.AutomaticGear, GearDrive);
            m_wasLocked = false;
            return;
        }

        float steer = Mathf.Clamp(input.GetSteeringInput(), -1f, 1f);
        float throttle = Mathf.Clamp01(input.GetThrottleInput());
        float brake = Mathf.Clamp01(input.GetBrakeInput());
        if (brake > 0.01f) throttle = 0f;   // nie Gas und Bremse gleichzeitig

        m_vehicle.data.Set(Channel.Input, InputData.Steer, (int)(steer * FullScale));
        m_vehicle.data.Set(Channel.Input, InputData.Throttle, (int)(throttle * FullScale));
        m_vehicle.data.Set(Channel.Input, InputData.Brake, (int)(brake * FullScale));
        m_vehicle.data.Set(Channel.Input, InputData.Handbrake, 0);
        m_vehicle.data.Set(Channel.Input, InputData.AutomaticGear, GearDrive);

        // Automatischer Anlasser
        int isStalled = m_vehicle.data.Get(Channel.Vehicle, VehicleData.EngineStalled);
        m_vehicle.data.Set(Channel.Input, InputData.Key, isStalled != 0 ? 1 : 0);
    }
}
