#include "tire_model_v4.h"
#include <cmath>

void TireModelV4::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_ambient_temperature", "value"), &TireModelV4::set_ambient_temperature);
	ClassDB::bind_method(D_METHOD("get_ambient_temperature"), &TireModelV4::get_ambient_temperature);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "ambient_temperature"), "set_ambient_temperature", "get_ambient_temperature");

	ClassDB::bind_method(D_METHOD("get_temperature"), &TireModelV4::get_temperature);
	ClassDB::bind_method(D_METHOD("set_temperature", "value"), &TireModelV4::set_temperature);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "temperature"), "set_temperature", "get_temperature");

	ClassDB::bind_method(D_METHOD("set_heating_rate", "value"), &TireModelV4::set_heating_rate);
    ClassDB::bind_method(D_METHOD("get_heating_rate"), &TireModelV4::get_heating_rate);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "heating_rate"), "set_heating_rate", "get_heating_rate");

    ClassDB::bind_method(D_METHOD("set_cooling_rate", "value"), &TireModelV4::set_cooling_rate);
    ClassDB::bind_method(D_METHOD("get_cooling_rate"), &TireModelV4::get_cooling_rate);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cooling_rate"), "set_cooling_rate", "get_cooling_rate");

	ClassDB::bind_method(D_METHOD("get_grip_multiplier"), &TireModelV4::get_grip_multiplier);
}


void TireModelV4::set_ambient_temperature(float p_val) {
    m_ambient_temp = Math::clamp(p_val, -30.0f, 60.0f);
    // We Do NOT reset m_temperature here. We let the physics integration
    // drift it toward the new ambient naturally — that's what the
    // cooling term is for. (Setting ambient to 50°C means "the air
    // is hot" — the tire warms up over the next few seconds, not
    // instantly.)
}
float TireModelV4::get_ambient_temperature() const {
	return m_ambient_temp;
}

float TireModelV4::get_temperature() const {
	return m_temperature;
}

void TireModelV4::set_temperature(float p_val) {
    m_temperature = Math::clamp(p_val, 0.0f, 150.0f);
}

void TireModelV4::set_heating_rate(float p_val) {
	m_heating_rate = p_val > 0.0f ? p_val : 0.0f;
}
float TireModelV4::get_heating_rate() const { return m_heating_rate; }
void TireModelV4::set_cooling_rate(float p_val) {
	m_cooling_rate = p_val > 0.0f ? p_val : 0.0f;
}
float TireModelV4::get_cooling_rate() const { return m_cooling_rate; }

//
// idle_step — thermal cooling only, no slip means no heating
//
// Called by tiers that have a rest regime (currently T2c) so a parked
// hot tire cools toward ambient instead of freezing at its last
// temperature. Matches the cooling term in step(), minus heating (zero
// without slip) and minus the speed factor (no airflow at rest:
// 1 + 0*0.1 = 1). Without this, T2c's rest regime leaves V4 thermal
// state permanently stuck.
//
void TireModelV4::idle_step(float p_dt) {
	if (!std::isfinite(p_dt) || p_dt <= 0.0f) return;
	const float heat_lost = (m_temperature - m_ambient_temp) * m_cooling_rate * p_dt;
	m_temperature = Math::clamp(m_temperature - heat_lost, 0.0f, 150.0f);
}
void TireModelV4::reset() {
	TireModelV3::reset(); // Clear relaxation state
	m_temperature = m_ambient_temp; // Tire cools down to ambient
}

// 
// The Grip Multiplier
// 
float TireModelV4::get_grip_multiplier() const {
    const float cold_temp      = m_optimal_temp - 40.0f;
    const float cold_floor     = cold_temp - 30.0f;
    const float overheat_temp  = m_optimal_temp + 20.0f;
    const float overheated_floor = overheat_temp + 20.0f;

    float grip;
    if (m_temperature < cold_temp) {
        grip = 0.7f + 0.3f * ((m_temperature - cold_floor) / (cold_temp - cold_floor));
    } else if (m_temperature > overheat_temp) {
        grip = 1.0f - 0.2f * ((m_temperature - overheat_temp) / (overheated_floor - overheat_temp));
    } else {
        grip = 1.0f;
    }
    // Floor at 0.3 so a cold/overheated tire still has SOME grip.
    // Real tires don't go to zero — they degrade to "greasy" (~30-40% of peak),
    // not to zero (or worse, negative). Silent force-reversal is the worst bug.
    return Math::clamp(grip, 0.3f, 1.0f);
}
// 
// Override effective_mu to scale grip
// 
float TireModelV4::effective_mu(float p_load, float p_friction) const {
    float base_mu = TireModelV2::effective_mu(p_load, p_friction);
    // Clamp again — V2's clamp is on the pre-temperature value.
    // Multiplying by grip_multiplier can re-introduce invalid values.
    return Math::clamp(base_mu * get_grip_multiplier(), 0.05f, 2.0f);
}

// 
// Override step() to update temperature
// 
WheelOutput TireModelV4::step(const WheelInput &p_input) {
    // NaN guard for thermal state. V2's step (which V3 inherits) already
    // guards the force path, but the thermal update below reads p_input
    // directly. A NaN velocity_lateral or dt writes NaN into
    // m_temperature, which is integrated state — the cooling term cannot
    // recover a NaN temperature (NaN - x = NaN), so the tire is
    // permanently poisoned with NaN grip multiplier. Freeze thermal
    // state and let V3's safe force path run instead.
    if (std::isnan(p_input.velocity_longitudinal) ||
            std::isnan(p_input.velocity_lateral) ||
            std::isnan(p_input.angular_velocity) ||
            std::isnan(p_input.wheel_radius) ||
            std::isnan(p_input.dt)) {
        return WheelOutput();
    }

    WheelOutput output = TireModelV3::step(p_input);

    // Slip power = |F| * |slip_velocity|, summed over both axes.
    const float slip_vel_x = std::fabs(
        p_input.angular_velocity * p_input.wheel_radius - p_input.velocity_longitudinal);
    const float slip_vel_y = std::fabs(p_input.velocity_lateral);

    const float power_x = std::fabs(output.force_x) * slip_vel_x;
    const float power_y = std::fabs(output.force_y) * slip_vel_y;
    const float total_slip_power = power_x + power_y;

    // Airflow = total vehicle speed (tire sees airflow from any direction).
    // A car drifting at 40 m/s sideways has near-zero longitudinal velocity
    // but maximum cooling — this is why the tire doesn't overheat during
    // sustained drifts in the sim.
    const float total_speed = std::sqrt(
        p_input.velocity_longitudinal * p_input.velocity_longitudinal +
        p_input.velocity_lateral * p_input.velocity_lateral);
    const float cooling_speed_factor = 1.0f + total_speed * 0.1f;

    const float heat_gained = total_slip_power * m_heating_rate * (float)p_input.dt;
    const float heat_lost = (m_temperature - m_ambient_temp) * m_cooling_rate
                          * cooling_speed_factor * (float)p_input.dt;

    m_temperature += heat_gained - heat_lost;

    // Absolute bounds only — do NOT clamp to ambient here.
    // Natural integration drifts temperature toward ambient via the cooling
    // term. If ambient suddenly rises to 50°C, the tire warms over seconds
    // (realistic) instead of teleporting to 50°C in one frame (surprising).
    m_temperature = Math::clamp(m_temperature, 0.0f, 150.0f);

    return output;
}