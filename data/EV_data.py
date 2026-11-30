from dataclasses import asdict, dataclass

# Inherent (fixed) parameters of the MO-EVDRP energy and cost model.
# Scenario values (temperature, humidity, wind speed/direction, traffic) come from the instance files.
# Sources:
#   [Zhang]    Zhang et al. (2026), Table 1
#   [B&L]      Bektas & Laporte (2011), Section 3.1, p. 1236
#   [G&S]      Goeke & Schneider (2015), Table 4
#   [Stol]     Stolaroff et al. (2018), Supplementary Table 1 (octocopter)
#   [App B/C]  derived in Appendix B (temperature) / Appendix C (humidity)


@dataclass
class Truckdata:
    # Average travel speed of electric vehicle (s^v) [Zhang]
    average_ev_speed: float = 55.0  # km/h
    # Battery energy capacity of electric vehicle (B_max^v) [Zhang]
    ev_battery_capacity: float = 60.0  # kWh
    # Load capacity of electric vehicle (L_max^v) [Zhang]
    ev_load_capacity: float = 1000.0  # kg
    # Curb mass of electric vehicle (m_0^v) [Zhang]
    ev_curb_mass: float = 2000.0  # kg

    # Rolling resistance coefficient (sigma^v) [B&L]
    ev_rolling_resistance_coef: float = 0.01  # -
    # Air drag coefficient (xi^v) [B&L]
    ev_drag_coef: float = 0.70  # -
    # Windward area (A^v) [B&L]
    ev_windward_area: float = 5.0  # m^2

    # Reference efficiency at optimal temperature (eta^v) [G&S]: 1 / (motor factor * battery factor)
    ev_reference_efficiency: float = 1 / (1.184692 * 1.112434)  # - (about 0.76)
    # Optimal operating temperature (T_opt^v) [App B, Geotab]
    ev_optimal_temp: float = 21.5  # deg C
    # Temperature sensitivity, climate control on (alpha^v) [App B, Geotab/AAA]
    ev_temp_sensitivity: float = 5.7e-4  # K^-2

    # Battery recharging rate (r) [Zhang]
    ev_recharging_rate: float = 300.0  # kW
    # Fixed cost of using an electric vehicle (c_f^v) [Zhang]
    ev_fixed_cost: float = 400.0  # monetary units
    # Operating cost per unit distance (c^v) [Zhang]
    ev_operating_cost: float = 20.0  # monetary units/km
    # Recharging cost per unit energy (c_r^v) [Zhang]
    ev_recharging_cost: float = 5.0  # monetary units/kWh


@dataclass
class DroneData:
    # Average flight speed of drone (s^d) [Zhang]
    average_drone_speed: float = 60.0  # km/h
    # Battery energy capacity of drone (B_max^d) [Zhang]
    drone_battery_capacity: float = 2.0  # kWh
    # Load capacity of drone (L_max^d) [Zhang]
    drone_load_capacity: float = 15.0  # kg
    # Curb mass of drone (m_0^d) [Zhang]
    drone_curb_mass: float = 7.5  # kg

    # Additional energy coefficient per unit mass and distance (alpha_tilde^d) [Zhang]
    additional_energy_coefficient: float = 0.0036  # kWh/(kg*km)
    # Altitude-related energy coefficient (beta_tilde^d): not activated, no elevation data [Zhang]
    altitude_energy_coefficient: float = 0.0  # kWh/(kg*m)

    # Air drag coefficient of the body (xi^d) [Stol]
    drone_drag_coef: float = 1.49  # -
    # Effective windward area, body + battery: (1.49*0.224 + 1.0*0.015) / 1.49 [Stol]
    drone_windward_area: float = (1.49 * 0.224 + 1.0 * 0.015) / 1.49  # m^2 (about 0.234)

    # Reference efficiency (eta^d), overall power efficiency [Stol]
    drone_reference_efficiency: float = 0.7  # -
    # Optimal operating temperature (T_opt^d), same as EV [App B]
    drone_optimal_temp: float = 21.5  # deg C
    # Temperature sensitivity, no climate control (alpha^d) [App B, AAA]
    drone_temp_sensitivity: float = 1.4e-4  # K^-2

    # Fixed cost of each delivery of a drone (c_f^d) [Zhang]
    drone_fixed_cost: float = 400.0  # monetary units
    # Operating cost per unit distance (c^d) [Zhang]
    drone_operating_cost: float = 1.0  # monetary units/km


@dataclass
class EnvParams:
    # Standard air density, dry air at 20 deg C and 1013.25 hPa (rho_0) [B&L]
    rho0: float = 1.2041  # kg/m^3
    # Coefficient of humidity effect on air density at 20 deg C (psi) [App C]
    humidity_coef: float = 0.0087  # - (humidity as fraction; instance humidity in % must be divided by 100)
    # Reference humidity, dry air (H_0) [App C]
    humidity_ref: float = 0.0  # - (fraction)
    # Gravitational acceleration (g) [B&L]
    g: float = 9.81  # m/s^2


def to_dict(*objs):
    return {type(o).__name__: asdict(o) for o in objs}