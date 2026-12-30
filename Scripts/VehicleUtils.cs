using UnityEngine;
using VehiclePhysics;

/// <summary>
/// Fahrzeug-Hilfsfunktionen, die PP, PPO und Telemetrie gemeinsam nutzen.
/// </summary>
public static class VehicleUtils {
    public const float Gravity = 9.81f;

    /// <summary>Anteil von g, der fuer die Bremswegplanung angesetzt wird.
    /// Gilt fuer PP (Zielgeschwindigkeit, Haltesichtweite) und PPO (Observation dFar).</summary>
    public const float BrakingEfficiency = 0.68f;

    /// <summary>Feste Sichtweite des Fahrzeugs in m (1:10-Skalierung der F1TENTH-Sensorreichweite).</summary>
    public const float MaxPreviewDistance = 300f;

    public static float MaxBrakingDeceleration() =>
        Mathf.Max(0.5f, Gravity * BrakingEfficiency);

    /// <summary>
    /// Gemeinsame Vorausschau in der Laengsregelung (ohne Grip-Kenntnis).
    /// </summary>
    public static float PreviewHorizon(float speed) {
        float decel = MaxBrakingDeceleration();
        float brakingDistance = speed * speed / (2f * decel);
        return Mathf.Clamp(Mathf.Max(12f + 2.5f * speed, brakingDistance), 12f, MaxPreviewDistance);
    }

    /// <summary>
    /// Theoretische Hoechstgeschwindigkeit (m/s) aus Drehzahl, hoechstem Gang, Achsuebersetzung und Reifenradius. Nicht erreichbar Limiter bei 6000.
    /// </summary>
    public static float MaxTheoreticalSpeed(VPVehicleController controller, Component vehicle) {
        const float fallbackSpeed = 50f;
        const float fallbackRadius = 0.33f;
        if (controller == null) return fallbackSpeed;

        float topGearRatio = 1.0f;
        float[] gearRatios = controller.gearbox.forwardGearRatios;
        if (gearRatios != null) {
            float smallest = Mathf.Infinity;
            foreach (float ratio in gearRatios) {
                if (ratio > 0.001f && ratio < smallest) smallest = ratio;
            }
            if (smallest < Mathf.Infinity) topGearRatio = smallest;
        }

        float tireRadius = fallbackRadius;
        VPWheelCollider wheel = vehicle.GetComponentInChildren<VPWheelCollider>();
        if (wheel != null) tireRadius = wheel.radius;
        if (tireRadius <= 0.05f) tireRadius = fallbackRadius;

        float totalReduction = topGearRatio * controller.differential.gearRatio;
        if (totalReduction <= 0.001f) return fallbackSpeed;

        return (controller.engine.maxRpm / 60f) / totalReduction * (2f * Mathf.PI * tireRadius);
    }

    /// <summary>
    /// Mittlerer combinedTireSlip ueber alle Raeder (unnormiert).
    /// </summary>
    public static float AverageTireSlip(VPVehicleController controller) {
        if (controller == null || controller.wheelState == null || controller.wheelState.Length == 0) return 0f;

        float total = 0f;
        for (int i = 0; i < controller.wheelState.Length; i++) {
            total += controller.wheelState[i].combinedTireSlip;
        }
        return total / controller.wheelState.Length;
    }
}
