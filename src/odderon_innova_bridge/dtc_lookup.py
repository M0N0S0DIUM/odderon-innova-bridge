"""Offline SAE J2012 OBD-II & UDS DTC description lookup (zero network required)."""

from __future__ import annotations

COMMON_DTCS: dict[str, str] = {
    "P0100": "Mass or Volume Air Flow Circuit Malfunction",
    "P0101": "Mass or Volume Air Flow Circuit Range/Performance",
    "P0113": "Intake Air Temperature Sensor 1 Circuit High",
    "P0115": "Engine Coolant Temperature Circuit Malfunction",
    "P0117": "Engine Coolant Temperature Sensor 1 Circuit Low",
    "P0118": "Engine Coolant Temperature Sensor 1 Circuit High",
    "P0121": "Throttle/Pedal Position Sensor A Range/Performance",
    "P0128": "Coolant Thermostat (Coolant Temp Below Regulating Temp)",
    "P0130": "O2 Sensor Circuit (Bank 1 Sensor 1)",
    "P0131": "O2 Sensor Circuit Low Voltage (Bank 1 Sensor 1)",
    "P0133": "O2 Sensor Circuit Slow Response (Bank 1 Sensor 1)",
    "P0135": "O2 Sensor Heater Circuit (Bank 1 Sensor 1)",
    "P0171": "System Too Lean (Bank 1)",
    "P0172": "System Too Rich (Bank 1)",
    "P0174": "System Too Lean (Bank 2)",
    "P0175": "System Too Rich (Bank 2)",
    "P0300": "Random/Multiple Cylinder Misfire Detected",
    "P0301": "Cylinder 1 Misfire Detected",
    "P0302": "Cylinder 2 Misfire Detected",
    "P0303": "Cylinder 3 Misfire Detected",
    "P0304": "Cylinder 4 Misfire Detected",
    "P0305": "Cylinder 5 Misfire Detected",
    "P0306": "Cylinder 6 Misfire Detected",
    "P0325": "Knock Sensor 1 Circuit (Bank 1)",
    "P0335": "Crankshaft Position Sensor A Circuit",
    "P0340": "Camshaft Position Sensor A Circuit (Bank 1)",
    "P0401": "Exhaust Gas Recirculation Flow Insufficient",
    "P0420": "Catalyst System Efficiency Below Threshold (Bank 1)",
    "P0430": "Catalyst System Efficiency Below Threshold (Bank 2)",
    "P0440": "Evaporative Emission System",
    "P0442": "Evaporative Emission System Leak Detected (Small Leak)",
    "P0455": "Evaporative Emission System Leak Detected (Large Leak)",
    "P0456": "Evaporative Emission System Leak Detected (Very Small Leak)",
    "P0500": "Vehicle Speed Sensor A",
    "P0505": "Idle Air Control System",
    "P0562": "System Voltage Low",
    "P0563": "System Voltage High",
    "P0606": "ECM/PCM Processor Fault",
    "P0700": "Transmission Control System (MIL Request)",
    "P0A0F": "Hybrid/EV Engine Failed to Start",
    "P0A7F": "Hybrid/EV Battery Pack Deterioration",
    "P0A80": "Replace Hybrid/EV Battery Pack",
    "P0A94": "DC/DC Converter Performance",
    "P219A": "Bank 1 Air-Fuel Ratio Imbalance",
    "C0031": "Right Front Wheel Speed Sensor",
    "C0034": "Right Front Wheel Speed Sensor",
    "C0035": "Left Front Wheel Speed Sensor Circuit",
    "C0040": "Right Front Wheel Speed Sensor Circuit",
    "C0045": "Left Rear Wheel Speed Sensor Circuit",
    "C0050": "Right Rear Wheel Speed Sensor Circuit",
    "C0051": "Steering Wheel Position Sensor",
    "B0001": "Driver Frontal Stage 1 Deployment Control (SRS)",
    "B0010": "Passenger Frontal Stage 1 Deployment Control (SRS)",
    "B0100": "Electronic Frontal Sensor 1 (SRS)",
    "U0001": "High Speed CAN Communication Bus",
    "U0073": "Control Module Communication Bus A Off",
    "U0100": "Lost Communication With ECM/PCM A",
    "U0101": "Lost Communication With TCM",
    "U0121": "Lost Communication With ABS/VSA Control Module",
    "U0122": "Lost Communication With Vehicle Dynamics Control Module",
    "U0131": "Lost Communication With Power Steering Control Module",
    "U0140": "Lost Communication With Body Control Module",
    "U0151": "Lost Communication With Restraints Control Module (SRS)",
    "U0155": "Lost Communication With Instrument Panel Cluster",
    "U0401": "Invalid Data Received From ECM/PCM A",
    "U0416": "Invalid Data Received From Vehicle Dynamics Control Module",
}


def describe_dtc(code: str) -> str:
    """Return a concise human-readable description for any SAE J2012 OBD-II/UDS DTC."""
    base = code.upper().split("-")[0]
    if base in COMMON_DTCS:
        return COMMON_DTCS[base]
    if len(base) >= 5:
        sys_map = {
            "P": "Powertrain",
            "C": "Chassis / ABS / VSA / EPS",
            "B": "Body / SRS / Cabin",
            "U": "Network / CAN Communication",
        }
        origin = "Generic SAE" if base[1] in ("0", "2") else "Manufacturer-Specific OEM"
        return f"{origin} {sys_map.get(base[0], 'Diagnostic')} Fault ({code.upper()})"
    return f"Diagnostic Trouble Code ({code.upper()})"
