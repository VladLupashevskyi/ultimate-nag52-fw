#include "torque_converter.h"
#include "canbus/can_defines.h"
#include "canbus/can_hal.h"
#include "esp_log.h"
#include "nvs/eeprom_config.h"
#include "nvs/module_settings.h"
#include "solenoids/solenoids.h"
#include "stored_map.h"
#include "tcu_maths.h"
#include "tcu_maths_impl.h"
#include "nvs/eeprom_impl.h"
#include "nvs/all_keys.h"
#include "adapt_maps.h"
#include "maps.h"
#include "common_structs_ops.h"
#include "egs_calibration/calibration_structs.h"
#include <cstdint>

#define LOAD_SIZE TCC_SLIP_ADAPT_MAP_SIZE/5

const int16_t rpm_map_x_headers[11] = {0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 100}; // Load %
const int16_t rpm_map_y_headers[8] = {1000, 1200, 1400, 1600, 1800, 2000, 4000, 6000}; // RPM
const uint16_t MAX_TCC_P_SAMPLE_COUNT = 20; // 400ms
const int16_t SLIP_V_WHEN_OPEN = 100; // 100RPM is the threshold for when we start to activate the converter clutch
const int16_t TCC_PEDAL_PRESSURE_MAX_SLIP = 100; // Measured slip limit for the pedal-rate pressure correction
const int16_t SLIP_V_WHEN_LOCKED = 10; // 10RPM for locking (Means we can monitor for over locking)
const int16_t SLIP_V_OVERLOCKED = SLIP_V_WHEN_LOCKED/2;
const int16_t SLIP_V_UNDERLOCKED = SLIP_V_WHEN_LOCKED*2;
const uint8_t SLIP_SAMPLES_AVG = 25; // 500ms
const int MAX_TCC_COMMAND_PRESSURE = 15000;

const uint16_t SLIP_X_COAST[5] = {1000, 1500, 3500, 4000, 6000};
const uint16_t SLIP_Z_COAST[5] = {  70,   40,   40,   10,   10};

const uint16_t TCC_P_ADDER_X[5] = {600, 750,  990, 1500, 6000};
const uint16_t TCC_P_ADDER_Z[5] = {  0,  50,  100,  200,  200};
const uint16_t TCC_P_ADDER_FIRST_GEAR = 150;

// A034 ms3h nominal pressure on Ultimate's PWM lookup scale (5x BA0P).
const bool TCC_USE_MS3H_TEST_SEED = true;
const int16_t TCC_MS3H_SEED_TEMP_C[4] = {20, 40, 70, 115};
const int16_t TCC_MS3H_SEED_BASE_PRESSURE[4] = {800, 1100, 1400, 1700};
const uint16_t TCC_MS3H_TORQUE_NM[7] = {10,  40,   80,  130,  200,  310,  550};
const uint16_t TCC_MS3H_PRESSURE_INCREASE[7] = {0, 750, 1550, 2400, 4050, 6000, 9250};
const uint16_t TCC_MS3H_COAST_TORQUE_NM[5] = {0, 25, 50, 75, 100};
const uint16_t TCC_MS3H_COAST_PRESSURE[5] = {0, 150, 275, 350, 375};
// Turbine RPM and pressure with stock B's 3x factor and the 5x test scaling applied.
const uint16_t TCC_MS3H_SPEED_RPM[5] = {450, 600, 750, 3000, 6500};
const uint16_t TCC_MS3H_SPEED_PRESSURE[5] = {0, 750, 1000, 1200, 1500};

// Switch the engagement test independently of the MS3H pressure calibration.
const bool TCC_USE_MS3H_ENGAGEMENT_CURVES = true;

struct TccOutputSpeedCurve {
    uint8_t pedal_percent[9];
    uint8_t speed_steps[9];
};

// A034 selector 0x0A = 01, in D1 through D5 order. Stock interpolates the
// byte ordinates before converting them to output rpm with these factors.
const uint8_t TCC_MS3H_OUTPUT_RPM_PER_STEP[5] = {15, 15, 25, 25, 25};
const TccOutputSpeedCurve TCC_MS3H_APPLY_SPEED[5] = {
    {{0, 25, 35, 45, 56, 85, 90, 95, 100}, {30, 30, 37,  45,  45,  45,  45,  45,  45}},
    {{0, 25, 35, 45, 56, 85, 90, 95, 100}, {48, 48, 60,  73,  73,  73,  73,  73,  73}},
    {{0, 26, 35, 45, 56, 85, 90, 95, 100}, {43, 43, 59,  77,  89,  89,  89,  89,  89}},
    {{0, 21, 34, 45, 56, 85, 90, 95, 100}, {52, 52, 82,  95, 107, 107, 107, 107, 107}},
    {{0, 21, 34, 45, 56, 85, 90, 95, 100}, {63, 63, 99, 114, 129, 129, 129, 129, 129}},
};
const TccOutputSpeedCurve TCC_MS3H_RELEASE_SPEED[5] = {
    {{0, 25, 35, 45, 56, 85, 90, 95, 100}, {18, 18, 23, 28,  28,  28,  28,  28,  28}},
    {{0, 25, 35, 45, 56, 85, 90, 95, 100}, {30, 30, 37, 45,  45,  45,  45,  45,  45}},
    {{0, 25, 35, 45, 56, 85, 90, 95, 100}, {29, 29, 36, 44,  44,  44,  44,  44,  44}},
    {{0, 26, 35, 45, 56, 85, 90, 95, 100}, {43, 43, 59, 77,  89,  89,  89,  89,  89}},
    {{0, 21, 34, 45, 56, 85, 90, 95, 100}, {52, 52, 82, 95, 107, 107, 107, 107, 107}},
};

static uint16_t get_tcc_output_speed(const TccOutputSpeedCurve& curve, uint8_t pedal_percent, uint8_t rpm_per_step) {
    uint16_t lower = 0;
    uint16_t upper = 0;
    search_value(pedal_percent, curve.pedal_percent, 9, &lower, &upper);
    int speed_steps = curve.speed_steps[lower];
    if (lower != upper) {
        const int step_delta = curve.speed_steps[upper] - speed_steps;
        speed_steps += step_delta * (pedal_percent - curve.pedal_percent[lower])
                     / (curve.pedal_percent[upper] - curve.pedal_percent[lower]);
    }
    return speed_steps * rpm_per_step;
}

const int16_t TCC_PID_X[5] = {-20, 0, 100, 250, 500};
const int16_t TCC_PID_PZ_PULL[5] = {20, 10, 0, 0, 0};
const int16_t TCC_PID_IZ_PULL[5] = {300, 200, 100, 30, 3};

const int16_t TCC_PID_PZ_PUSH[5] = {50, 50, 75, 100, 125};
const int16_t TCC_PID_IZ_PUSH[5] = {300, 20, 5, 2, 2};
const int TCC_COAST_I_DIVISOR = 500; // 100 * 100 / 20 ms

TorqueConverter::TorqueConverter(uint16_t max_gb_rating)  {
    if (0 == TCC_CURRENT_SETTINGS.tcc_max_trq_override) {
        this->rated_max_torque = max_gb_rating;
    } else {
        this->rated_max_torque = TCC_CURRENT_SETTINGS.tcc_max_trq_override;
    }

    const int16_t* default_adapt_map = TCC_ADAPT_MAP_Z;
    const int16_t* default_adapt_map_d1 = TCC_ADAPT_MAP_Z;
    if (TCC_USE_MS3H_TEST_SEED) {
        // Seed the nominal pressure table; the stock speed contribution is applied at runtime.
        for (uint8_t y = 0; y < 6; ++y) {
            const int16_t base_pressure = interpolate_linear_array(TCC_ADAPT_MAP_Y[y], 4, TCC_MS3H_SEED_TEMP_C, TCC_MS3H_SEED_BASE_PRESSURE);
            for (uint8_t x = 0; x < 6; ++x) {
                const uint16_t torque_nm = this->rated_max_torque * TCC_ADAPT_MAP_X[x] / 100;
                const int16_t pressure_increase = interpolate_linear_array(torque_nm, 7, TCC_MS3H_TORQUE_NM, TCC_MS3H_PRESSURE_INCREASE);
                const int16_t map_pressure = base_pressure + pressure_increase;
                this->ms3h_default_map[y * 6 + x] = map_pressure;
                this->ms3h_default_map_d1[y * 6 + x] = map_pressure - TCC_P_ADDER_FIRST_GEAR;
            }
        }
        default_adapt_map = this->ms3h_default_map;
        default_adapt_map_d1 = this->ms3h_default_map_d1;
    }

    this->tcc_adapt_map_d1 = new StoredMap(NVS_KEY_TCC_ADAPT_MAP_1, TCC_ADAPT_MAP_Z_SIZE, TCC_ADAPT_MAP_X, TCC_ADAPT_MAP_Y, 6, 6, default_adapt_map_d1);
    if (this->tcc_adapt_map_d1->init_status() != ESP_OK) {
        delete this->tcc_adapt_map_d1;
        this->tcc_adapt_map_d1 = nullptr;
    }

    this->tcc_adapt_map_d2 = new StoredMap(NVS_KEY_TCC_ADAPT_MAP_2, TCC_ADAPT_MAP_Z_SIZE, TCC_ADAPT_MAP_X, TCC_ADAPT_MAP_Y, 6, 6, default_adapt_map);
    if (this->tcc_adapt_map_d2->init_status() != ESP_OK) {
        delete this->tcc_adapt_map_d2;
        this->tcc_adapt_map_d2 = nullptr;
    }

    this->tcc_adapt_map_d3 = new StoredMap(NVS_KEY_TCC_ADAPT_MAP_3, TCC_ADAPT_MAP_Z_SIZE, TCC_ADAPT_MAP_X, TCC_ADAPT_MAP_Y, 6, 6, default_adapt_map);
    if (this->tcc_adapt_map_d3->init_status() != ESP_OK) {
        delete this->tcc_adapt_map_d3;
        this->tcc_adapt_map_d3 = nullptr;
    }

    this->tcc_adapt_map_d4 = new StoredMap(NVS_KEY_TCC_ADAPT_MAP_4, TCC_ADAPT_MAP_Z_SIZE, TCC_ADAPT_MAP_X, TCC_ADAPT_MAP_Y, 6, 6, default_adapt_map);
    if (this->tcc_adapt_map_d4->init_status() != ESP_OK) {
        delete this->tcc_adapt_map_d4;
        this->tcc_adapt_map_d4 = nullptr;
    }

    this->tcc_adapt_map_d5 = new StoredMap(NVS_KEY_TCC_ADAPT_MAP_5, TCC_ADAPT_MAP_Z_SIZE, TCC_ADAPT_MAP_X, TCC_ADAPT_MAP_Y, 6, 6, default_adapt_map);
    if (this->tcc_adapt_map_d5->init_status() != ESP_OK) {
        delete this->tcc_adapt_map_d5;
        this->tcc_adapt_map_d5 = nullptr;
    }

    this->slip_rpm_target_map = new StoredMap(NVS_KEY_TCC_SLIP_TARGET_MAP, TCC_RPM_TARGET_MAP_SIZE, rpm_map_x_headers, rpm_map_y_headers, 11, 8, TCC_RPM_TARGET_MAP);
    if (this->slip_rpm_target_map->init_status() != ESP_OK) {
        delete this->slip_rpm_target_map;
        this->slip_rpm_target_map = nullptr;
    }

    this->init_tables_ok =
        (this->tcc_adapt_map_d1 != nullptr) &&
        (this->tcc_adapt_map_d2 != nullptr) &&
        (this->tcc_adapt_map_d3 != nullptr) &&
        (this->tcc_adapt_map_d4 != nullptr) &&
        (this->tcc_adapt_map_d5 != nullptr) &&
        (this->slip_rpm_target_map != nullptr);
    if (!init_tables_ok) {
        ESP_LOGE("TCC", "Some table(s) for TCC failed to load. TCC will be non functional");
    }
}

void TorqueConverter::diag_toggle_tcc_sol(bool en) {
    ESP_LOGI("TCC", "Diag request to set TCC control to %d", en);
    this->tcc_solenoid_enabled = en;
}

void TorqueConverter::record_fill_exit(TccFillExitReason reason) {
    if (this->fill_exit_reason == TccFillExitReason::None) {
        this->fill_exit_reason = reason;
    }
}

void TorqueConverter::fill_analysis_snapshot(TccAnalysisSnapshot& snapshot) const {
    snapshot.fill_exit_reason = this->fill_exit_reason;
    if (!snapshot.controller_updated) {
        if (snapshot.fill_exit_reason == TccFillExitReason::None &&
            this->fill_stage >= TccFillStage::Pulse && this->fill_stage <= TccFillStage::Hold) {
            snapshot.fill_exit_reason = TccFillExitReason::ControlUnavailable;
        }
        return;
    }
    snapshot.slip_rpm = this->actual_slip_abs;
    snapshot.slip_target_rpm = this->slip_target;
    snapshot.map_pressure_mbar = this->map_pressure;
    snapshot.pi_pressure_mbar = this->pid_pressure;
    snapshot.load_percent = this->engine_load_percent;
    snapshot.estimated_clutch_torque_nm = this->clutch_torque;
    snapshot.current_state = static_cast<uint8_t>(this->current_tcc_state);
    snapshot.target_state = static_cast<uint8_t>(this->target_tcc_state);
    snapshot.adaptation_holdoff_ticks = this->timer_till_adapt;
    snapshot.pi_holdoff_ticks = this->timer_till_pid;
    snapshot.fill_stage = this->fill_stage;
    snapshot.fill_timer_ticks = this->fill_stage_ticks;
}

void TorqueConverter::fill_tcc(GearboxGear g, SensorData* sd) {
    this->map_pressure = this->get_tcc_adapt_map_pressure(g, sd);
    int end = MAX(this->map_pressure, 0);
    if (0 == this->command_p_stage) {
        // Init
        this->tcc_shift_pressure = TCC_CURRENT_SETTINGS.prefill_pressure + this->min_tcc_pressure;
        this->timer_command_p = TCC_CURRENT_SETTINGS.prefill_cycles/2;
        this->command_p_stage = 1;
        this->observed_fill_time = 0;
        this->fill_exit_reason = TccFillExitReason::None;
    }
    if (this->command_p_stage <= 3) {
        // Report the phase producing pressure on this update, before it advances.
        this->fill_stage = static_cast<TccFillStage>(this->command_p_stage);
        this->fill_stage_ticks = this->timer_command_p;
    }
    if (1 == this->command_p_stage) {
        this->tcc_shift_pressure = TCC_CURRENT_SETTINGS.prefill_pressure + this->min_tcc_pressure;
        if (0 == this->timer_command_p) {
            this->command_p_stage = 2;
            this->timer_command_p = TCC_CURRENT_SETTINGS.prefill_cycles/2;
        }
    } else if (2 == this->command_p_stage) {
        this->tcc_shift_pressure = linear_ramp_with_timer(this->tcc_shift_pressure, end + this->min_tcc_pressure, this->timer_command_p);
        if (0 == this->timer_command_p) {
            this->command_p_stage = 3;
            this->timer_command_p = 10;
        }
    } else if (3 == this->command_p_stage) {
        this->tcc_shift_pressure = end + this->min_tcc_pressure;
        if (0 == this->timer_command_p) {
            this->command_p_stage = 4;
            this->record_fill_exit(TccFillExitReason::HoldElapsed);
            ESP_LOGI("TCC", "Fill end without application");
        }
    } else {
        // Exit
        this->timer_command_p = 0;
        this->command_p_stage = 0;
        this->timer_till_adapt = 150; // Block adaptation for 3 seconds
        this->timer_till_pid = 25; // Block PID for 1/2 second
        this->current_tcc_state = InternalTccState::Slipping;
        this->tcc_shift_pressure = end;
    }
    // Adaptation (TODO)
    this->observed_fill_time += 1;
    if (this->clutch_torque > VEHICLE_CONFIG.engine_drag_torque/8.0) { // 1.2x drag torque = slip
      ESP_LOGI("TCC", "Fill completed after %d cycles", this->observed_fill_time);
      this->command_p_stage = 4;
      this->record_fill_exit(TccFillExitReason::TorqueDetected);
    }

}

uint16_t TorqueConverter::calculate_slip_target(SensorData* sensors, TccReqState engine_request) {
    int target = SLIP_V_WHEN_OPEN;
    int inc = 0;
    if (this->pulling) {
        int pedal_as_percent = (sensors->pedal_pos*100)/250;
        target = this->slip_rpm_target_map->get_value(pedal_as_percent, sensors->input_rpm);
    } else {
        target = (int)interpolate_linear_array(sensors->input_rpm, 5, SLIP_X_COAST, SLIP_Z_COAST);
    }

    if (TCC_CURRENT_SETTINGS.react_on_engine_slip_request && engine_request == TccReqState::Slipping) {
        target += 10;
    }
    if (this->upshifting) {
        target += 10;
    }

    if (sensors->pedal_delta_per_second >= 20) {
        inc = linear_ramp_with_timer(10, 0, this->timer_inc_slip);
    } else {
        this->timer_inc_slip = 150;
    }
    return MAX(target + inc, SLIP_V_WHEN_LOCKED);
}

void TorqueConverter::calculate_min_pressure(SensorData* sensors, GearboxGear current_g) {
    int min = 0;
    min = (int)interpolate_linear_array(sensors->input_rpm, 5, TCC_P_ADDER_X, TCC_P_ADDER_Z);
    if (GearboxGear::First == current_g) {
        min += TCC_P_ADDER_FIRST_GEAR;
    }
    this->min_tcc_pressure = min;
}

bool TorqueConverter::check_if_pulling(SensorData* sensors) {
    // Use last known value
    bool ret = this->pulling;
    if (ret) {
        bool torque_low = sensors->converted_torque <= 0;
        bool pedal_low = sensors->pedal_pos < 50;
        // Todo if cruise control is active, pedal_low is ALWAYS true
        if (torque_low && pedal_low) {
            ret = false;
            this->timer_till_adapt = 150; // 3 seconds
            this->timer_till_pid = 50;
            this->pid_i_val = 0;
            this->pid_i_val_old = 0;
            this->coast_i_remainder = 0;
        }
    } else {
        // Pushing, check if we are pulling now
        bool torque_high = sensors->converted_torque > VEHICLE_CONFIG.engine_drag_torque / 20.0; // 1/2 drag torque
        bool pedal_high = sensors->pedal_pos > 50;
        // Todo if cruise control is active, pedal_high is ALWAYS false
        if (torque_high || pedal_high) {
            ret = true;
            this->timer_till_adapt = 150; // 3 seconds
            this->pid_i_val = 0;
            this->pid_i_val_old = 0;
            this->coast_i_remainder = 0;
            this->timer_till_pid = 50;
        }
    }
    if (abs(sensors->pedal_delta_per_second) > 50) {
        this->timer_till_adapt = 150; // 3 seconds
    }
    return ret;
}

void TorqueConverter::calculate_torque_correction(SensorData* sensors) {
    const uint8_t FILTER_SIZE = 5;
    this->filtered_engine_trq = first_order_filter(FILTER_SIZE, sensors->converted_torque*100, this->filtered_engine_trq);
    this->filtered_pump_trq = first_order_filter(FILTER_SIZE, sensors->pump_torque*100, this->filtered_pump_trq);
    if (sensors->brake_pressed && 0 == sensors->input_rpm && sensors->pedal_pos == 0) {
        if (0 == this->torque_correction_adapt) {
            this->torque_correction_adapt = (this->filtered_engine_trq - this->filtered_pump_trq);
        } else {
            this->torque_correction_adapt = first_order_filter(FILTER_SIZE, (this->filtered_engine_trq-this->filtered_pump_trq), this->torque_correction_adapt);
        }
    }
    int corr_torque = (this->torque_correction_adapt/100);

    int engine_trq = sensors->converted_torque - corr_torque;

    const int signed_slip_target = this->pulling ? this->slip_target : -(int)this->slip_target;
    const int target_engine_rpm = sensors->input_rpm + signed_slip_target;
    int pump_trq_targ = 0;
    if (target_engine_rpm > 0) {
        const uint16_t speed_ratio = MIN(UINT16_MAX, ((int)sensors->input_rpm * 1000) / target_engine_rpm);
        const int pump_coefficient = interpolate_linear_array(speed_ratio, 11, TCC_CFG_PTR->pump_map_x, TCC_CFG_PTR->pump_map_z);
        const int64_t rpm_squared = (int64_t)target_engine_rpm * target_engine_rpm;
        pump_trq_targ = (pump_coefficient * (rpm_squared / 10000)) / 10000;
    }


    int pedal_spd_abs = abs(sensors->pedal_delta_per_second);
    if (pedal_spd_abs > 50) {
        if (sensors->pedal_delta_per_second < 1) {
            float adder = -0.2 * (float)pedal_spd_abs;
            adder = MAX(adder, -50);
            engine_trq += adder;
        } else {
            float adder = 0.1 * (float)pedal_spd_abs;
            adder = MIN(50, adder);
            engine_trq += adder;
        }
    }

    int tcc_input_torque = MAX(0, engine_trq - (this->filtered_pump_trq/100));
    this->clutch_torque = tcc_input_torque;
    
    if (engine_trq <= 0) {
        engine_trq += pump_trq_targ;
        if (engine_trq > 0) {
            engine_trq = 0;
        }
    } else {
        engine_trq -= pump_trq_targ;
        if (engine_trq < 0) {
            engine_trq = 0;
        }
    }
    this->tcc_engine_trq = MAX(0, engine_trq);
    this->coast_torque_nm = MAX(0, -engine_trq);

    
}

void TorqueConverter::process_open_or_slip_state(SensorData* sd, GearboxGear current_g, bool engine_requests_open, uint16_t previous_pressure) {
    const bool was_open = this->current_tcc_state == InternalTccState::Open;
    this->calculate_min_pressure(sd, current_g);
    bool should_open = engine_requests_open;
    const bool gear_disabled = (current_g == GearboxGear::First && !TCC_CURRENT_SETTINGS.enable_d1)
                            || (current_g == GearboxGear::Second && !TCC_CURRENT_SETTINGS.enable_d2)
                            || (current_g == GearboxGear::Third && !TCC_CURRENT_SETTINGS.enable_d3)
                            || (current_g == GearboxGear::Fourth && !TCC_CURRENT_SETTINGS.enable_d4)
                            || (current_g == GearboxGear::Fifth && !TCC_CURRENT_SETTINGS.enable_d5);
    const bool use_ms3h_curves = TCC_USE_MS3H_TEST_SEED && TCC_USE_MS3H_ENGAGEMENT_CURVES;
    bool apply_allowed = false;
    bool release_requested = false;
    if (use_ms3h_curves) {
        if (gear_disabled || current_g < GearboxGear::First || current_g > GearboxGear::Fifth) {
            should_open = true;
        } else {
            const uint8_t gear_index = (uint8_t)current_g - (uint8_t)GearboxGear::First;
            const uint8_t pedal_percent = (sd->pedal_pos * 100) / 250;
            const uint8_t rpm_per_step = TCC_MS3H_OUTPUT_RPM_PER_STEP[gear_index];
            apply_allowed = sd->output_rpm > get_tcc_output_speed(TCC_MS3H_APPLY_SPEED[gear_index], pedal_percent, rpm_per_step);
            release_requested = sd->output_rpm < get_tcc_output_speed(TCC_MS3H_RELEASE_SPEED[gear_index], pedal_percent, rpm_per_step);
        }
    } else {
        if (gear_disabled) {
            this->slip_target = SLIP_V_WHEN_OPEN * 2;
        }
        apply_allowed = this->slip_target < SLIP_V_WHEN_OPEN;
        release_requested = this->slip_target > SLIP_V_WHEN_OPEN * 1.1;
    }
    // Temperature processing
    if (InternalTccState::Open == this->current_tcc_state) {
        if (sd->atf_temp < -10 || sd->atf_temp > 200) {
            should_open = true;
        }
    } else {
        // Hyst. , So we don't keep transitioning between Open/Slip if temperatures are close
        if (sd->atf_temp < -15 || sd->atf_temp > 205) {
            should_open = true;
        }
    }
    if (sd->input_rpm < rpm_map_y_headers[0]) {
        should_open = true;
        this->tcc_commanded_pressure = 0; // Just in case
    }

    // Open on very low torque
    if (InternalTccState::Open == this->current_tcc_state && sd->converted_torque <= VEHICLE_CONFIG.engine_drag_torque/10.0) {
        should_open = true;
    }
    // Todo friction wattage calc (unsure of relevance)

    // Now process pressures
    if (this->current_tcc_state == InternalTccState::Open && this->target_tcc_state == InternalTccState::Open) {
        // Open
        this->pid_i_val = 0;
        this->command_p_stage = 0;
        if (apply_allowed && !should_open && !is_shifting && this->timer_block_slipping == 0) {
            this->target_tcc_state = InternalTccState::Slipping;
            // Start filling!
            this->fill_tcc(current_g, sd);
        }
    } else if (this->current_tcc_state == InternalTccState::Open && this->target_tcc_state == InternalTccState::Slipping) {
        // Open -> Slipping
        if (release_requested || should_open || is_shifting) {
            if (is_shifting) {
                this->record_fill_exit(TccFillExitReason::ShiftStarted);
            } else if (should_open || use_ms3h_curves) {
                this->record_fill_exit(TccFillExitReason::OpenCondition);
            } else {
                this->record_fill_exit(TccFillExitReason::SlipTarget);
            }
            this->target_tcc_state = InternalTccState::Open;
            this->timer_block_slipping = 10;
        } else {
            this->fill_tcc(current_g, sd);
        }
    } else if (this->current_tcc_state == InternalTccState::Slipping && this->target_tcc_state == InternalTccState::Slipping) {
        // Slipping
        if (release_requested || should_open) {
            this->target_tcc_state = InternalTccState::Open;
            this->timer_block_slipping = 10;
        }
    }

    if (this->is_shifting && this->shift_prefill_adapt_en) {
      this->current_tcc_state = InternalTccState::Open;
      this->timer_block_slipping = 10;
    }

    const bool regulating_slip = this->current_tcc_state == InternalTccState::Slipping && this->target_tcc_state == InternalTccState::Slipping;
    if (!regulating_slip || !TCC_CURRENT_SETTINGS.pid_enable) {
        this->coast_i_remainder = 0;
    }
    if ((this->timer_fill_handoff > 0) && (!regulating_slip || this->is_shifting || !TCC_CURRENT_SETTINGS.pid_enable)) {
        // Discard the temporary fill correction before leaving the handoff.
        this->timer_fill_handoff = 0;
        this->pid_i_val = 0;
    }

    // Now process output pressures
    if (this->current_tcc_state == InternalTccState::Open && this->target_tcc_state == InternalTccState::Open) {
        // Open
        this->map_pressure = 0;
        this->pid_pressure = 0;
        this->tcc_commanded_pressure = 0;
    } else if (this->current_tcc_state == InternalTccState::Open && this->target_tcc_state == InternalTccState::Slipping) {
        // Open -> Slipping
        // PID and MAP pressure set by fill_tcc()
        this->tcc_commanded_pressure = this->tcc_shift_pressure;
    } else if (regulating_slip) {
        // Slipping (Steady)
        this->tcc_shift_pressure = 0;
        this->map_pressure = this->get_tcc_adapt_map_pressure(current_g, sd);
        int min_pressure = this->min_tcc_pressure;
        if (TCC_USE_MS3H_TEST_SEED) {
            min_pressure = interpolate_linear_array(sd->input_rpm, 5, TCC_MS3H_SPEED_RPM, TCC_MS3H_SPEED_PRESSURE);
            if (current_g == GearboxGear::First) {
                min_pressure += TCC_P_ADDER_FIRST_GEAR;
            }
        }
        int coast_pressure = 0;
        if (TCC_USE_MS3H_TEST_SEED && !this->pulling) {
            coast_pressure = interpolate_linear_array(this->coast_torque_nm, 5, TCC_MS3H_COAST_TORQUE_NM, TCC_MS3H_COAST_PRESSURE);
            const uint32_t now = esp_log_timestamp();
            if (now - this->last_coast_log_ms >= 500) {
                ESP_LOGI("TCC", "Coast torque %u Nm, pressure addition %d mbar, speed pressure %d mbar",
                         (unsigned)this->coast_torque_nm, coast_pressure, min_pressure);
                this->last_coast_log_ms = now;
            }
        }
        const int base_pressure = min_pressure + this->map_pressure + coast_pressure;
        const int previous_coast_i_remainder = this->coast_i_remainder;

        bool is_adaptable = TCC_CURRENT_SETTINGS.adapt_enable && !is_shifting;
        if (TCC_CURRENT_SETTINGS.pid_enable) {
            // Do PID
            if (was_open) {
                this->timer_fill_handoff = this->timer_till_pid;
            }
            const bool fill_handoff = this->timer_fill_handoff > 0;
            this->pid_i_val_old = this->pid_i_val;
            int16_t slip_delta = (int)this->actual_slip_abs - (int)this->slip_target;
            if (this->pulling) {
                this->pid_p_weight = (int)interpolate_linear_array(slip_delta, 5, TCC_PID_X, TCC_PID_PZ_PULL);
                if (0 == this->timer_till_pid) {
                    this->pid_i_weight = (int)interpolate_linear_array(slip_delta, 5, TCC_PID_X, TCC_PID_IZ_PULL);
                } else if (!fill_handoff) {
                    this->pid_i_val = ((this->pid_p_weight * slip_delta) / 1000) * -10;
                }
            } else {
                pid_p_weight = (int)interpolate_linear_array(slip_delta, 5, TCC_PID_X, TCC_PID_PZ_PUSH);
                pid_i_weight = (int)interpolate_linear_array(slip_delta, 5, TCC_PID_X, TCC_PID_IZ_PUSH);
            }
            // PID handling when shifting
            if (this->is_shifting) {
              if (this->upshifting) {
                this->pid_i_val = this->pid_i_val_old;
              } else if (!this->upshifting && this->release_shifting) {
                this->pid_i_val = MIN(0, this->pid_i_val);
                this->coast_i_remainder = 0;
              }
            } else if (!fill_handoff && (!this->pulling || 0 == this->timer_till_pid)) {
                if (this->pulling) {
                    const int i_adder = (((this->pid_i_weight * slip_delta) / 100) * 20) / 100;
                    this->pid_i_val += i_adder;
                } else {
                    const int coast_i_step = this->pid_i_weight * slip_delta + this->coast_i_remainder;
                    this->pid_i_val += coast_i_step / TCC_COAST_I_DIVISOR;
                    this->coast_i_remainder = coast_i_step % TCC_COAST_I_DIVISOR;
                }
            }
            // Dynamic PID modifier
            if (this->actual_slip_abs < TCC_PEDAL_PRESSURE_MAX_SLIP) {
                if (sd->pedal_delta_per_second > 20) {
                    if (!fill_handoff) {
                        this->pid_i_val -= sd->pedal_delta_per_second;
                    }
                    this->timer_till_adapt = 150;
                }
                if (sd->pedal_delta_per_second < -10) {
                    if (!fill_handoff) {
                        this->pid_i_val -= abs(sd->pedal_delta_per_second/10);
                    }
                    this->timer_till_adapt = 150;
                }
            }

            int p = (this->pid_p_weight * slip_delta) / 1000;
            if (fill_handoff) {
                this->fill_stage = TccFillStage::Handoff;
                this->fill_stage_ticks = this->timer_fill_handoff;
                // Match the last fill command first, then approach the normal base pressure.
                int handoff_pressure = previous_pressure;
                if (!was_open) {
                    const int bounded_base = MIN(MAX_TCC_COMMAND_PRESSURE, MAX(0, base_pressure));
                    handoff_pressure = linear_ramp_with_timer(previous_pressure, bounded_base, this->timer_fill_handoff);
                    this->timer_fill_handoff -= 1;
                }
                this->pid_i_val = (handoff_pressure - base_pressure - p) * 10;
                this->coast_i_remainder = 0;
            }
            this->pid_pressure = p + (this->pid_i_val/10);
        } else {
            this->pid_pressure = 0;
            this->pid_i_val = 0;
            this->pid_i_val_old = 0;
        }
        this->tcc_commanded_pressure = this->pid_pressure + base_pressure;

        if (this->tcc_commanded_pressure > MAX_TCC_COMMAND_PRESSURE || this->tcc_commanded_pressure < 0) {
            is_adaptable = false;
            this->pid_i_val = this->pid_i_val_old;
            this->coast_i_remainder = previous_coast_i_remainder;
            this->tcc_commanded_pressure = MIN(MAX_TCC_COMMAND_PRESSURE, MAX(0, this->tcc_commanded_pressure));
        }

        if (0 == this->timer_till_adapt && is_adaptable && TCC_CURRENT_SETTINGS.adapt_enable) {
            // Write the adapt value
            if (abs(sd->pedal_delta_per_second) > 50 || sd->input_rpm > 3500) {
                this->timer_till_adapt = 150;
            } else {
                StoredMap* map = this->get_tcc_adapt_map(current_g);
                if (nullptr != map) {
                    // Correction pressure to reduce reliance on PID
                    int new_value = MAX(0, this->tcc_commanded_pressure - min_pressure - coast_pressure);
                    int x_idx = 0;
                    int y_idx = 0;
                    for (int i = 1; i < 6; i++) {
                        if (TCC_ADAPT_MAP_X[i] > engine_load_percent) {
                            break;
                        }
                        x_idx = i;
                    }
                    for (int i = 1; i < 6; i++) {
                        if (TCC_ADAPT_MAP_Y[i] > sd->atf_temp) {
                            break;
                        }
                        y_idx = i;
                    }
                    int previous_map_pressure = map->get_value(engine_load_percent, sd->atf_temp);
                    map->add_value(new_value, engine_load_percent, sd->atf_temp, 10.0);
                    if (new_value > previous_map_pressure) {
                        // Increase upper cells
                        for (int x = x_idx; x < 6; x++) {
                            for (int y = y_idx; y < 6; y++) {
                                const int adapt_pressure = map->get_value(TCC_ADAPT_MAP_X[x], TCC_ADAPT_MAP_Y[y]);
                                map->add_value(MAX(new_value, adapt_pressure), TCC_ADAPT_MAP_X[x], TCC_ADAPT_MAP_Y[y], 10.0);
                            }
                        }
                    } else if (new_value < previous_map_pressure) {
                        // Decrease lower cells
                        for (int x = 0; x < x_idx; x++) {
                            for (int y = 0; y < y_idx; y++) {
                                const int adapt_pressure = map->get_value(TCC_ADAPT_MAP_X[x], TCC_ADAPT_MAP_Y[y]);
                                map->add_value(MIN(new_value, adapt_pressure), TCC_ADAPT_MAP_X[x], TCC_ADAPT_MAP_Y[y], 10.0);
                            }
                        }
                    }
                    const int updated_map_pressure = map->get_value(engine_load_percent, sd->atf_temp);
                    const int map_pressure_change = updated_map_pressure - previous_map_pressure;
                    if (map_pressure_change != 0) {
                        this->pid_i_val = (this->pid_i_val / 10 - map_pressure_change) * 10;
                    }
                }
                this->timer_till_adapt = 25; // 500ms till the next write is allowed
            }
        }
    } else {
        // Slipping -> Open
        this->pid_pressure = 0;
        this->map_pressure = 0;
        if (this->tcc_commanded_pressure > 100) {
            this->tcc_commanded_pressure -= 100;
        } else {
            this->tcc_commanded_pressure = 0;
            this->current_tcc_state = InternalTccState::Open;
        }
    }

}

void TorqueConverter::set_shift_prefill_adapting(bool adapting) {
    this->shift_prefill_adapt_en = adapting && this->is_shifting;
}

void TorqueConverter::update(GearboxGear curr_gear, GearboxGear targ_gear, PressureManager* pm, AbstractProfile* profile, SensorData* sensors) {
    this->fill_stage = TccFillStage::Inactive;
    this->fill_stage_ticks = 0;
    // Timers
    if (this->timer_inc_slip > 0) {
        this->timer_inc_slip -= 1;
    }
    if (this->timer_till_adapt > 0) {
        this->timer_till_adapt -= 1;
    }
    if (this->timer_command_p > 0) {
        this->timer_command_p -= 1;
    }
    if (this->timer_till_pid > 0) {
        this->timer_till_pid -= 1;
    }
    if (this->timer_block_slipping > 0) {
        this->timer_block_slipping -= 1;
    }
    // Pulling / Pushing check
    this->pulling = this->check_if_pulling(sensors);

    this->calculate_torque_correction(sensors);
    int load_as_percent = abs(((int)this->tcc_engine_trq*100) / this->rated_max_torque);
    this->engine_load_percent = load_as_percent;

    this->filtered_engine_rpm = first_order_filter(3, (int)sensors->engine_rpm*100, this->filtered_engine_rpm);
    this->filtered_input_rpm = first_order_filter(3, (int)sensors->input_rpm*100, this->filtered_input_rpm);
    this->old_actual_slip_abs = this->actual_slip_abs;
    this->actual_slip_abs = abs(this->filtered_engine_rpm - this->filtered_input_rpm) / 100;

    // Conditions for no TCC
    if (
        !this->tcc_solenoid_enabled || // Diagnostic request
        !init_tables_ok || // Some data was not initialized or invalid
        sol_tcc->is_disabled() // ISR of the TCC solenoid is disabled
    ) {
        if (this->current_tcc_state == InternalTccState::Open && this->target_tcc_state == InternalTccState::Slipping) {
            this->record_fill_exit(TccFillExitReason::ControlUnavailable);
        }
        this->tcc_commanded_pressure = 0;
        this->pid_pressure = 0;
        this->map_pressure = 0;
        this->tcc_shift_pressure = 0;
        pm->set_target_tcc_pressure(this->tcc_commanded_pressure);
        this->current_tcc_state = InternalTccState::Open;
        this->target_tcc_state = InternalTccState::Open;
        this->slip_target = SLIP_V_WHEN_OPEN*2; // 200RPM = Way out of open range
        this->timer_command_p = 0;
        this->timer_till_adapt = 10;
        this->timer_till_pid = 10;
        this->timer_fill_handoff = 0;
        this->coast_i_remainder = 0;
        return;
    }

    const TccReqState engine_request = egs_can_hal->get_engine_tcc_override_request(100);
    const bool engine_requests_open = TCC_CURRENT_SETTINGS.react_on_engine_open_request &&
                                      engine_request == TccReqState::Open;
    this->slip_target = this->calculate_slip_target(sensors, engine_request);
    this->process_open_or_slip_state(sensors, curr_gear, engine_requests_open, pm->get_targ_tcc_pressure());

    if (is_shifting) {
        this->timer_till_pid = 50;
        this->timer_till_adapt = 150;
    }
    pm->set_target_tcc_pressure(this->tcc_commanded_pressure);
}

InternalTccState TorqueConverter::__get_internal_state(void) {
    return this->current_tcc_state;
}

TccClutchStatus TorqueConverter::get_clutch_state(void) {
    TccClutchStatus ret = TccClutchStatus::Open;
    InternalTccState targ = this->target_tcc_state;
    // Reduction or equal state (EG: Closed -> Slipping)
    // Just return the target state
    if (this->current_tcc_state >= targ) {
        switch (this->current_tcc_state) {
            case InternalTccState::Slipping:
                ret = TccClutchStatus::Slipping;
                break;
            case InternalTccState::Open: // Already set
            default:
                ret = TccClutchStatus::Open;
                break;
        }
    }
    // Increasing state (EG: Open -> Slipping)
    else {
        ret = TccClutchStatus::OpenToSlipping;
    }
    return ret;
}

void TorqueConverter::set_stationary() {
    this->was_stationary = true;
}


uint8_t TorqueConverter::get_current_state() {
    return (uint8_t)this->current_tcc_state;
}

uint8_t TorqueConverter::get_target_state() {
    return (uint8_t)this->target_tcc_state;
}

uint16_t TorqueConverter::get_slip_now() {
    return this->actual_slip_abs;
}

uint16_t TorqueConverter::get_command_pressure() {
    return this->tcc_commanded_pressure;
}

uint16_t TorqueConverter::get_map_pressure() {
    return this->map_pressure;
}

int16_t TorqueConverter::get_pid_pressure() {
    return this->pid_pressure;
}

uint8_t TorqueConverter::get_adapt_timer() {
    return this->timer_till_adapt;
}

uint8_t TorqueConverter::get_pid_timer() {
    return this->timer_till_pid;
}

void TorqueConverter::shift_start(bool upshift, bool release_shifting) {
    this->is_shifting = true;
    this->was_shifting = true;
    this->release_shifting = release_shifting;
    this->upshifting = upshift;
}
void TorqueConverter::shift_end() {
    this->is_shifting = false;
    this->upshifting = false;
    this->release_shifting = false;
    this->shift_prefill_adapt_en = false;
}
