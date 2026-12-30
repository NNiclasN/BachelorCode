// IVehicleInput.cs
public interface IVehicleInput {
    // -1 (voll links) bis +1 (voll rechts)
    float GetSteeringInput();

    // 0 (kein Gas) bis 1 (Vollgas)
    float GetThrottleInput();

    // 0 (keine Bremse) bis 1 (Vollbremsung)
    float GetBrakeInput();
}
