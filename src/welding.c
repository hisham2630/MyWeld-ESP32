/**
 * Welding Module — Core Logic + State Machine + ADC
 * 
 * State Machine (runs on Core 1, highest priority):
 *   IDLE → ARMED → PRE_FIRE → FIRING_P1 → PAUSE_1 → FIRING_P2 → PAUSE_2 →
 *          FIRING_P3 → PAUSE_3 → FIRING_P4 → COOLDOWN → IDLE
 *        → BLOCKED (low voltage or protection fault)
 *        → ERROR (hardware fault)
 * 
 * ADC Task (runs on Core 1):
 *   Samples supercap voltage, protection rail, and contact pin.
 *   Feeds data to UI (via thread-safe updates) and welding state machine.
 * 
 * Safety:
 *   - OUTPUT_PIN defaults LOW (set in main.c before this module loads)
 *   - CHARGER_EN defaults ON (charger enabled — polarity via CHARGER_CTRL_SSR)
 *   - Weld only fires when physical START button pressed (MAN)
 *     or electrode contact held for S seconds (AUTO)
 *   - Protection checks run every cycle
 */

#include "welding.h"
#include "settings.h"
#include "audio.h"
#include "ui.h"
#include "ble_serial.h"
#include "ota.h"
#include "status_led.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <rom/ets_sys.h>

static const char *TAG = "Welding";

// ============================================================================
// Global State
// ============================================================================

volatile weld_status_t g_weld_status = {0};
volatile weld_state_t  g_weld_state  = WELD_STATE_IDLE;
portMUX_TYPE           g_weld_status_mux = portMUX_INITIALIZER_UNLOCKED;

// ADC handles
static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_adc_cali = NULL;

// Timing
static int64_t s_contact_start_us = 0;
static int64_t s_low_v_start_us = 0;
static int64_t s_weak_v_start_us = 0;
static int64_t s_protect_start_us = 0;
static bool s_start_btn_prev = false; // For edge detection
static uint8_t s_debounce_count = 0;  // Button debounce counter

// AUTO mode: one-shot flag — prevents re-firing while contact is held
// Set TRUE after weld fires, cleared only when contact is RELEASED
static bool s_auto_fired = false;

// MAN mode: one-shot flag — prevents re-firing while trigger button is held
// Set TRUE after weld fires, cleared only when button is RELEASED
static bool s_man_fired = false;

// Post-weld retrigger lockout: blocks new MAN triggers for MAN_RETRIGGER_LOCKOUT_MS
// after firing, to prevent EMI from the weld pulse causing false re-triggers
static int64_t s_man_lockout_us = 0;

// Post-pulse charger hold-off: charger stays disabled for POST_PULSE_CHARGE_DELAY_MS
// This is INDEPENDENT of the weld state — welding is allowed during hold-off
static int64_t s_cooldown_start_us = 0;
static bool s_charger_holdoff = false;

// Hold last pre-pulse supercap voltage through the pulse and a short recovery
// window. A strong weld sags the bus (ESR / wiring), which is not a real
// undervoltage — feeding that dip into the EMA would trip the low-V / weak-weld voice.
static int64_t s_v_blank_until_us = 0;

static bool supercap_v_blanking(void)
{
    weld_state_t st = g_weld_state;
    if (st >= WELD_STATE_PRE_FIRE && st <= WELD_STATE_COOLDOWN) {
        return true;
    }
    return s_v_blank_until_us != 0 &&
           esp_timer_get_time() < s_v_blank_until_us;
}

// Voltage-based charge cutoff (overcharge protection)
// Charger disabled at SUPERCAP_MAX_V, re-enabled at SUPERCAP_FULL_V (hysteresis)
static bool s_charger_cutoff = false;

// Was caps charged on last check?
static bool s_was_ready = false;
static bool s_low_charge_announced = false;
static bool s_weak_weld_announced = false;

// Debug / diagnosis modes (controlled via BLE from Android debug builds)
static bool s_continuous_pulse = false;
static bool s_mosfet_hold = false;
static int64_t s_cont_next_fire_us = 0;

// ============================================================================
// Reset Trigger State (called on preset/parameter changes)
// ============================================================================

void welding_reset_state(void)
{
    s_auto_fired      = false;
    s_man_fired       = false;
    s_man_lockout_us  = 0;
    s_contact_start_us = 0;
    s_debounce_count  = 0;

    // If we were armed (waiting for S delay), drop back to IDLE
    if (g_weld_state == WELD_STATE_ARMED) {
        g_weld_state = WELD_STATE_IDLE;
        ui_update_weld_state(WELD_STATE_IDLE);
    }
    ESP_LOGI(TAG, "Welding state reset (parameter change)");
}

// ============================================================================
// ADC Initialization
// ============================================================================

static void adc_hw_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };

    // Configure all ADC channels
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_4, &chan_cfg)); // GPIO5 = voltage
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_5, &chan_cfg)); // GPIO6 = protection
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_6, &chan_cfg)); // GPIO7 = contact

    // Calibration (curve fitting for ESP32-S3)
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .chan = ADC_CHANNEL_4,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_adc_cali) == ESP_OK) {
        ESP_LOGI(TAG, "ADC calibration initialized");
    } else {
        ESP_LOGW(TAG, "ADC calibration not available, using raw values");
        s_adc_cali = NULL;
    }

    ESP_LOGI(TAG, "ADC initialized (CH4=voltage, CH5=protection, CH6=contact)");
}

/**
 * Read ADC channel with multi-sample averaging, then convert to voltage.
 * Takes ADC_NUM_SAMPLES readings and averages for noise reduction.
 */
static float adc_read_voltage(adc_channel_t channel, float multiplier, float cal_factor)
{
    int32_t sum = 0;
    int valid = 0;

    for (int i = 0; i < ADC_NUM_SAMPLES; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc_handle, channel, &raw) == ESP_OK) {
            sum += raw;
            valid++;
        }
    }

    if (valid == 0) return 0.0f;
    int avg_raw = (int)(sum / valid);

    float voltage;
    if (s_adc_cali) {
        int mv = 0;
        adc_cali_raw_to_voltage(s_adc_cali, avg_raw, &mv);
        voltage = (float)mv / 1000.0f;
    } else {
        voltage = (float)avg_raw * ADC_VREF / ADC_MAX_VALUE;
    }

    return voltage * multiplier * cal_factor;
}

// ============================================================================
// Welding Pulse Generation
// ============================================================================

/**
 * Fire the configured pulse sequence.
 * @param count_as_weld  If true, increment weld counters and play audio feedback.
 *                       Diagnostic continuous mode passes false to avoid spam.
 */
static void welding_fire_pulse_internal(bool count_as_weld)
{
    // Safety: refuse to fire if P1 is effectively zero (< 1ms)
    // PULSE_MIN_MS / PULSE_HW_MIN_MS are both 1ms.
    if (g_settings.p1 < 1.0f) {
        ESP_LOGW(TAG, "FIRE aborted: P1=%.1fms is below 1ms minimum", g_settings.p1);
        return;
    }

    // Never fire while MOSFET hold has the output latched high
    if (s_mosfet_hold) {
        ESP_LOGW(TAG, "FIRE aborted: MOSFET hold active");
        return;
    }

    ESP_LOGI(TAG, "⚡ FIRING: P1=%.1f T=%.1f P2=%.1f P3=%.1f P4=%.1f ms%s",
             g_settings.p1, g_settings.t, g_settings.p2,
             g_settings.p3, g_settings.p4,
             count_as_weld ? "" : " [diag]");

    // Snapshot parameters to prevent mid-pulse changes via BLE
    float snap_p1 = g_settings.p1;
    float snap_t  = g_settings.t;
    float snap_p2 = g_settings.p2;
    float snap_p3 = g_settings.p3;
    float snap_p4 = g_settings.p4;

    g_weld_state = WELD_STATE_PRE_FIRE;

    // 1. Disable charger (SSR OFF or KEY pulled low via 2N2222)
    charger_gpio_disable();
    ets_delay_us(CHARGER_SETTLE_US);

    // 2. Fire Pulse 1 (always active — interrupts disabled for timing accuracy)
    //
    //    ⚠️ WDT CONSTRAINT: Each pulse disables interrupts for up to PULSE_MAX_MS (50ms).
    //    Worst case with all 4 pulses: 4×50ms = 200ms of ISR blackout on Core 1.
    //    The ESP32-S3 Interrupt WDT default is 300ms, so margin is 100ms.
    //    Pause phases (ets_delay_us with interrupts ENABLED) give the WDT time to run.
    //    Do NOT increase PULSE_MAX_MS beyond ~70ms without adjusting WDT timeout.
    g_weld_state = WELD_STATE_FIRING_P1;
    portDISABLE_INTERRUPTS();
    gpio_set_level(PIN_OUTPUT, 1);
    ets_delay_us((uint32_t)(snap_p1 * 1000.0f));
    gpio_set_level(PIN_OUTPUT, 0);
    portENABLE_INTERRUPTS();

    // 3. Pulse 2 (if P2 > 0 and T > 0)
    if (snap_p2 > 0.0f && snap_t > 0.0f) {
        g_weld_state = WELD_STATE_PAUSE_1;
        ets_delay_us((uint32_t)(snap_t * 1000.0f));

        g_weld_state = WELD_STATE_FIRING_P2;
        portDISABLE_INTERRUPTS();
        gpio_set_level(PIN_OUTPUT, 1);
        ets_delay_us((uint32_t)(snap_p2 * 1000.0f));
        gpio_set_level(PIN_OUTPUT, 0);
        portENABLE_INTERRUPTS();

        // 4. Pulse 3 (if P3 > 0)
        if (snap_p3 > 0.0f) {
            g_weld_state = WELD_STATE_PAUSE_2;
            ets_delay_us((uint32_t)(snap_t * 1000.0f));

            g_weld_state = WELD_STATE_FIRING_P3;
            portDISABLE_INTERRUPTS();
            gpio_set_level(PIN_OUTPUT, 1);
            ets_delay_us((uint32_t)(snap_p3 * 1000.0f));
            gpio_set_level(PIN_OUTPUT, 0);
            portENABLE_INTERRUPTS();

            // 5. Pulse 4 (if P4 > 0)
            if (snap_p4 > 0.0f) {
                g_weld_state = WELD_STATE_PAUSE_3;
                ets_delay_us((uint32_t)(snap_t * 1000.0f));

                g_weld_state = WELD_STATE_FIRING_P4;
                portDISABLE_INTERRUPTS();
                gpio_set_level(PIN_OUTPUT, 1);
                ets_delay_us((uint32_t)(snap_p4 * 1000.0f));
                gpio_set_level(PIN_OUTPUT, 0);
                portENABLE_INTERRUPTS();
            }
        }
    }

    // 6. Start charger hold-off timer (charger stays DISABLED)
    //    The welding_task loop will re-enable it after POST_PULSE_CHARGE_DELAY_MS
    //    This does NOT block new welds — the state goes to IDLE immediately
    s_cooldown_start_us = esp_timer_get_time();
    s_charger_holdoff = true;
    s_v_blank_until_us = s_cooldown_start_us + (int64_t)POST_PULSE_V_BLANK_MS * 1000;
    g_weld_state = WELD_STATE_IDLE;

    // 7. Post-pulse: update counters and feedback (normal welds only)
    if (count_as_weld) {
        settings_increment_weld_count();
        audio_play_weld_fire();
        status_led_set_event(LED_EVT_WELD_FIRE);
        ui_update_weld_state(WELD_STATE_IDLE);
        ui_update_weld_count(g_settings.session_welds, g_settings.total_welds);

        ESP_LOGI(TAG, "⚡ Pulse complete, charger hold-off %dms. Welds: %lu / %lu",
                 POST_PULSE_CHARGE_DELAY_MS,
                 (unsigned long)g_settings.session_welds,
                 (unsigned long)g_settings.total_welds);
    } else {
        ui_update_weld_state(WELD_STATE_IDLE);
    }
}

void welding_fire_pulse(void)
{
    welding_fire_pulse_internal(true);
}

// ============================================================================
// Debug / Diagnosis Modes
// ============================================================================

void welding_set_mosfet_hold(bool enable)
{
    if (enable) {
        // Mutual exclusion with continuous pulse
        if (s_continuous_pulse) {
            s_continuous_pulse = false;
            s_cont_next_fire_us = 0;
        }

        // Abort any armed contact wait
        if (g_weld_state == WELD_STATE_ARMED) {
            g_weld_state = WELD_STATE_IDLE;
            ui_update_weld_state(WELD_STATE_IDLE);
        }

        s_mosfet_hold = true;
        s_charger_holdoff = false;  // hold takes over charger control
        charger_gpio_disable();
        ets_delay_us(CHARGER_SETTLE_US);
        gpio_set_level(PIN_OUTPUT, 1);
        ESP_LOGW(TAG, "DIAG: MOSFET driver GPIO HELD ON (PIN_OUTPUT=HIGH)");
    } else {
        gpio_set_level(PIN_OUTPUT, 0);
        s_mosfet_hold = false;
        // Re-enable charger unless voltage cutoff is active
        if (!s_charger_cutoff) {
            charger_gpio_enable();
        }
        ESP_LOGI(TAG, "DIAG: MOSFET driver GPIO released (PIN_OUTPUT=LOW)");
    }
}

bool welding_is_mosfet_hold(void)
{
    return s_mosfet_hold;
}

void welding_set_continuous_pulse(bool enable)
{
    if (enable) {
        // Mutual exclusion with MOSFET hold
        if (s_mosfet_hold) {
            welding_set_mosfet_hold(false);
        }
        s_continuous_pulse = true;
        s_cont_next_fire_us = 0;  // fire immediately on next idle cycle
        ESP_LOGW(TAG, "DIAG: Continuous pulse ENABLED (P1=%.1f T=%.1f P2=%.1f P3=%.1f P4=%.1f)",
                 g_settings.p1, g_settings.t, g_settings.p2, g_settings.p3, g_settings.p4);
    } else {
        s_continuous_pulse = false;
        s_cont_next_fire_us = 0;
        ESP_LOGI(TAG, "DIAG: Continuous pulse disabled");
    }
}

bool welding_is_continuous_pulse(void)
{
    return s_continuous_pulse;
}

void welding_diag_stop_all(void)
{
    if (s_continuous_pulse || s_mosfet_hold) {
        ESP_LOGW(TAG, "DIAG: Stopping all diagnostic modes (safety)");
    }
    if (s_mosfet_hold) {
        welding_set_mosfet_hold(false);
    }
    if (s_continuous_pulse) {
        welding_set_continuous_pulse(false);
    }
}

// ============================================================================
// Welding State Machine Task
// ============================================================================

void welding_init(void)
{
    // GPIOs already configured in gpio_init_safe_defaults()
    g_weld_state = WELD_STATE_IDLE;
    ESP_LOGI(TAG, "Welding state machine initialized");
}

void welding_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Welding task started on Core %d", xPortGetCoreID());

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        // ==============================================
        // Protection Check (runs every cycle)
        // ==============================================

        // Check gate drive rail.
        // Guard: only start the fault timer if the reading is in a plausible
        // "hardware connected" range (> PROTECT_RAIL_PLAUSIBLE_V).
        //
        // A floating GPIO6 with a 100k+15k divider (no gate-drive connected)
        // reads 0.5–4V of resistive/capacitive noise. A real 13.5V rail through
        // the divider reads ~1.76V at the ADC pin → ~13.5V after the ×(115/15)
        // multiplier. So any reading below PROTECT_RAIL_PLAUSIBLE_V is treated
        // as "not connected / bench mode".
        float prot_v = weld_status_snapshot().protection_voltage;
        if (prot_v > PROTECT_RAIL_PLAUSIBLE_V &&
            (prot_v < PROTECT_RAIL_MIN_V || prot_v > PROTECT_RAIL_MAX_V)) {
            if (s_protect_start_us == 0) {
                s_protect_start_us = esp_timer_get_time();
            } else if ((esp_timer_get_time() - s_protect_start_us) > (PROTECT_CONFIRM_MS * 1000LL)) {
                if (g_weld_state != WELD_STATE_BLOCKED) {
                    taskENTER_CRITICAL(&g_weld_status_mux);
                    g_weld_status.protection_fault = true;
                    taskEXIT_CRITICAL(&g_weld_status_mux);
                    g_weld_state = WELD_STATE_BLOCKED;
                    ui_update_weld_state(WELD_STATE_BLOCKED);
                    status_led_set_event(LED_EVT_PROTECTION_FAULT);
                    audio_play_error();
                    ESP_LOGW(TAG, "PROTECTION FAULT: Rail=%.1fV (expected %.1f-%.1fV)",
                             prot_v, PROTECT_RAIL_MIN_V, PROTECT_RAIL_MAX_V);
                }
            }
        } else {
            s_protect_start_us = 0;
            if (weld_status_snapshot().protection_fault) {
                taskENTER_CRITICAL(&g_weld_status_mux);
                g_weld_status.protection_fault = false;
                bool low_block = g_weld_status.low_voltage_block;
                taskEXIT_CRITICAL(&g_weld_status_mux);
                if (g_weld_state == WELD_STATE_BLOCKED && !low_block) {
                    g_weld_state = WELD_STATE_IDLE;
                    ui_update_weld_state(WELD_STATE_IDLE);
                    ESP_LOGI(TAG, "Protection fault cleared");
                }
            }
        }

        // Check supercap voltage (skip while the post-pulse sag blanking window
        // is open — ADC also holds the last good EMA, this is belt-and-suspenders)
        float cap_v = weld_status_snapshot().supercap_voltage;
        if (!supercap_v_blanking()) {
            float weak_thresh = settings_get_weak_warn();
            float block_thresh = settings_get_low_block();
            bool warn = (cap_v < weak_thresh && cap_v > 0.1f);
            taskENTER_CRITICAL(&g_weld_status_mux);
            g_weld_status.low_voltage_warn = warn;
            taskEXIT_CRITICAL(&g_weld_status_mux);

            // Weak-weld advisory (e.g. 5.0 V) — welding still allowed above block threshold
            if (cap_v < weak_thresh && cap_v >= block_thresh && cap_v > 0.1f) {
                if (s_weak_v_start_us == 0) {
                    s_weak_v_start_us = esp_timer_get_time();
                } else if ((esp_timer_get_time() - s_weak_v_start_us) > (LOW_V_CONFIRM_MS * 1000LL)) {
                    if (!s_weak_weld_announced) {
                        s_weak_weld_announced = true;
                        audio_play_weak_weld_warning();
                        ESP_LOGW(TAG, "WEAK WELD ADVISORY: %.1fV < %.1fV", cap_v, weak_thresh);
                    }
                }
            } else if (cap_v >= weak_thresh + SUPERCAP_V_WEAK_HYST) {
                s_weak_v_start_us = 0;
                s_weak_weld_announced = false;
            } else if (cap_v < block_thresh) {
                s_weak_v_start_us = 0;
            }

            if (cap_v < block_thresh && cap_v > 0.1f) {
                if (s_low_v_start_us == 0) {
                    s_low_v_start_us = esp_timer_get_time();
                } else if ((esp_timer_get_time() - s_low_v_start_us) > (LOW_V_CONFIRM_MS * 1000LL)) {
                    bool announce = false;
                    taskENTER_CRITICAL(&g_weld_status_mux);
                    if (!g_weld_status.low_voltage_block) {
                        g_weld_status.low_voltage_block = true;
                        announce = !s_low_charge_announced;
                    }
                    taskEXIT_CRITICAL(&g_weld_status_mux);

                    if (announce) {
                        s_low_charge_announced = true;
                        if (g_weld_state == WELD_STATE_IDLE) {
                            g_weld_state = WELD_STATE_BLOCKED;
                            ui_update_weld_state(WELD_STATE_BLOCKED);
                        }
                        status_led_set_event(LED_EVT_LOW_VOLTAGE);
                        audio_play_low_charge_warning();
                        ESP_LOGW(TAG, "LOW VOLTAGE: %.1fV < %.1fV", cap_v, block_thresh);
                    }
                }
            } else {
                s_low_v_start_us = 0;
                if (weld_status_snapshot().low_voltage_block) {
                    taskENTER_CRITICAL(&g_weld_status_mux);
                    g_weld_status.low_voltage_block = false;
                    bool prot_fault = g_weld_status.protection_fault;
                    taskEXIT_CRITICAL(&g_weld_status_mux);
                    s_low_charge_announced = false;
                    if (g_weld_state == WELD_STATE_BLOCKED && !prot_fault) {
                        g_weld_state = WELD_STATE_IDLE;
                        ui_update_weld_state(WELD_STATE_IDLE);
                        ESP_LOGI(TAG, "Low voltage cleared");
                    }
                }
            }
        }

        // "Ready" notification when caps fully charged
        if (cap_v >= settings_get_full_voltage() && !s_was_ready) {
            s_was_ready = true;
            status_led_set_event(LED_EVT_FULLY_CHARGED);
            audio_play_ready();
            ESP_LOGI(TAG, "Supercaps fully charged: %.1fV", cap_v);
        } else if (cap_v < settings_get_full_voltage() - 0.5f) {
            if (s_was_ready) {
                status_led_set_event(LED_EVT_CHARGING);
            }
            s_was_ready = false; // Hysteresis
        }

        // ==============================================
        // Charger Hold-off Timer (non-blocking)
        // Charger stays disabled for POST_PULSE_CHARGE_DELAY_MS after pulse,
        // but this does NOT prevent arming or welding.
        // ==============================================
        if (s_charger_holdoff) {
            int64_t elapsed_us = esp_timer_get_time() - s_cooldown_start_us;
            if (elapsed_us >= (int64_t)POST_PULSE_CHARGE_DELAY_MS * 1000LL) {
                // Only re-enable if voltage-based cutoff is NOT active
                // and MOSFET hold is not latching the output
                if (!s_charger_cutoff && !s_mosfet_hold) {
                    charger_gpio_enable();
                    ESP_LOGI(TAG, "Charger hold-off complete, charger re-enabled");
                } else {
                    ESP_LOGI(TAG, "Charger hold-off complete, but cutoff/hold active (%.1fV)",
                             cap_v);
                }
                s_charger_holdoff = false;
                s_cooldown_start_us = 0;
            }
        }

        // ==============================================
        // Welding Logic (only if not blocked and NOT in OTA)
        // ==============================================

        // SAFETY: Block ALL welding during OTA firmware updates.
        // Firing during flash writes could corrupt the update AND is dangerous.
        if (ota_is_active()) {
            // Force IDLE state and skip all trigger logic during OTA
            if (g_weld_state == WELD_STATE_ARMED) {
                g_weld_state = WELD_STATE_IDLE;
                ui_update_weld_state(WELD_STATE_IDLE);
            }
            // Also suspend diagnostic modes during OTA
            if (s_continuous_pulse || s_mosfet_hold) {
                welding_diag_stop_all();
            }
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
            continue;
        }

        // ==============================================
        // Debug: MOSFET hold — keep driver GPIO latched HIGH
        // ==============================================
        if (s_mosfet_hold) {
            // Reinforce output high (in case something else cleared it)
            gpio_set_level(PIN_OUTPUT, 1);
            // Keep charger disabled while output is held
            if (charger_gpio_is_on()) {
                charger_gpio_disable();
            }
            // Skip normal trigger / continuous pulse while hold is active
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
            continue;
        }

        // ==============================================
        // Debug: Continuous pulse — repeat set pulse sequence
        // ==============================================
        if (s_continuous_pulse) {
            // Disarm AUTO wait if somehow armed
            if (g_weld_state == WELD_STATE_ARMED) {
                g_weld_state = WELD_STATE_IDLE;
                ui_update_weld_state(WELD_STATE_IDLE);
            }

            if (g_weld_state == WELD_STATE_IDLE) {
                int64_t now = esp_timer_get_time();
                if (s_cont_next_fire_us == 0 || now >= s_cont_next_fire_us) {
                    // Allow continuous pulsing even under low voltage so GPIO timing
                    // can be scoped without a full charge. Still refuse on protection fault.
                    weld_status_t snap = weld_status_snapshot();
                    if (!snap.protection_fault) {
                        welding_fire_pulse_internal(false);
                        s_cont_next_fire_us = esp_timer_get_time() +
                            (int64_t)CONTINUOUS_PULSE_GAP_MS * 1000LL;
                    } else {
                        // Back off while faulted so we don't spin the log
                        s_cont_next_fire_us = now + 500000LL; // 500ms
                    }
                }
            }
            // Skip normal MAN/AUTO triggers while continuous pulse is active
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
            continue;
        }

        if (g_weld_state == WELD_STATE_IDLE || g_weld_state == WELD_STATE_ARMED) {
            // --- MAN Mode: Physical button trigger (with debounce + one-shot) ---
            if (!g_settings.auto_mode) {
                // Post-weld lockout: skip all trigger processing during cooldown
                // This prevents EMI noise from the weld pulse from causing
                // false "release → press" transitions on the trigger pin
                if (s_man_lockout_us > 0) {
                    int64_t elapsed = esp_timer_get_time() - s_man_lockout_us;
                    if (elapsed >= (int64_t)MAN_RETRIGGER_LOCKOUT_MS * 1000LL) {
                        s_man_lockout_us = 0;
                        // Re-read current pin state as baseline after lockout
                        s_start_btn_prev = (gpio_get_level(PIN_START) == 0);
                        s_debounce_count = 0;
                        s_man_fired = s_start_btn_prev; // If still held, stay locked
                        ESP_LOGI(TAG, "MAN: Retrigger lockout expired, pin=%d",
                                 s_start_btn_prev);
                    }
                    // Skip trigger logic while locked out
                } else {
                    bool btn_raw = (gpio_get_level(PIN_START) == 0); // Active LOW

                    // Debounce: require stable reading for DEBOUNCE_MS / 10ms = N cycles
                    if (btn_raw != s_start_btn_prev) {
                        s_debounce_count++;
                        if (s_debounce_count >= (DEBOUNCE_MS / 10 + 1)) {
                            bool btn_pressed = btn_raw;
                            bool was_pressed = s_start_btn_prev;
                            s_start_btn_prev = btn_pressed;
                            s_debounce_count = 0;

                            if (btn_pressed && !was_pressed) {
                                // FALLING EDGE — button just pressed
                                if (!s_man_fired) { // One-shot: ignore if already fired this press
                                    weld_status_t snap = weld_status_snapshot();
                                    if (!snap.low_voltage_block && !snap.protection_fault) {
                                        welding_fire_pulse();
                                        s_man_fired = true; // Block re-fire until button released
                                        s_man_lockout_us = esp_timer_get_time(); // Start lockout
                                        ESP_LOGI(TAG, "MAN: Weld fired, lockout %dms",
                                                 MAN_RETRIGGER_LOCKOUT_MS);
                                    } else {
                                        audio_play_error();
                                        ESP_LOGW(TAG, "MAN trigger blocked: lowV=%d protFault=%d",
                                                 snap.low_voltage_block,
                                                 snap.protection_fault);
                                    }
                                }
                            } else if (!btn_pressed && was_pressed) {
                                // RISING EDGE — button released: clear one-shot lock
                                if (s_man_fired) {
                                    s_man_fired = false;
                                    ESP_LOGI(TAG, "MAN: Button released, ready for next weld");
                                }
                            }
                        }
                    } else {
                        s_debounce_count = 0;
                    }
                } // end lockout else
            }

            // --- AUTO Mode: Contact detection ---
            if (g_settings.auto_mode) {
                bool contact = weld_status_snapshot().contact_detected;
                if (contact) {
                    // If we already fired on this contact, ignore until released
                    if (s_auto_fired) {
                        // Do nothing — waiting for user to lift electrodes
                    } else if (g_weld_state == WELD_STATE_IDLE) {
                        // Contact just detected — start timing
                        g_weld_state = WELD_STATE_ARMED;
                        s_contact_start_us = esp_timer_get_time();
                        status_led_set_event(LED_EVT_CONTACT_DETECT);
                        audio_play_contact();
                        ui_update_weld_state(WELD_STATE_ARMED);
                        ESP_LOGI(TAG, "AUTO: Contact detected, arming (S=%.1fs)", g_settings.s_value);
                    } else if (g_weld_state == WELD_STATE_ARMED) {
                        // Contact held — check if S delay has elapsed
                        int64_t elapsed_us = esp_timer_get_time() - s_contact_start_us;
                        float elapsed_s = (float)elapsed_us / 1000000.0f;
                        if (elapsed_s >= g_settings.s_value) {
                            weld_status_t auto_snap = weld_status_snapshot();
                            if (!auto_snap.low_voltage_block && !auto_snap.protection_fault) {
                                welding_fire_pulse();
                                s_auto_fired = true; // Block re-fire until contact released
                                ESP_LOGI(TAG, "AUTO: Weld complete, waiting for contact release");
                            }
                            s_contact_start_us = 0;
                        }
                    }
                } else {
                    // Contact RELEASED — clear one-shot lock and disarm
                    if (s_auto_fired) {
                        s_auto_fired = false;
                        ESP_LOGI(TAG, "AUTO: Contact released, ready for next weld");
                    }
                    if (g_weld_state == WELD_STATE_ARMED) {
                        g_weld_state = WELD_STATE_IDLE;
                        s_contact_start_us = 0;
                        ui_update_weld_state(WELD_STATE_IDLE);
                    }
                }
            }
        }

        // 100Hz polling (10ms period)
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}

// ============================================================================
// ADC Sampling Task
// ============================================================================

void adc_task(void *pvParameters)
{
    ESP_LOGI(TAG, "ADC task started on Core %d", xPortGetCoreID());

    adc_hw_init();

    // EMA filter state
    float ema_cap = 0.0f;
    float ema_prot = 0.0f;
    bool ema_initialized = false;

    uint32_t graph_counter = 0;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        // Read all ADC channels (multi-sampled internally)
        float v_cap_raw = adc_read_voltage(ADC_CHANNEL_4, SUPERCAP_V_MULT, g_settings.adc_cal_voltage);
        float v_prot_raw = adc_read_voltage(ADC_CHANNEL_5, PROTECTION_V_MULT, g_settings.adc_cal_protection);
        float v_contact = adc_read_voltage(ADC_CHANNEL_6, 1.0f, 1.0f); // Raw 0–3.3V (no EMA — needs fast response)

        // Apply EMA smoothing to voltage channels (not contact — it needs instant response).
        // Hold the last good supercap sample during/after a pulse so ESR sag does not
        // poison the filter (and then the low-voltage / weak-weld voice).
        if (!ema_initialized) {
            ema_cap = v_cap_raw;
            ema_prot = v_prot_raw;
            ema_initialized = true;
        } else {
            if (!supercap_v_blanking()) {
                ema_cap = ADC_EMA_ALPHA * v_cap_raw + (1.0f - ADC_EMA_ALPHA) * ema_cap;
            }
            ema_prot = ADC_EMA_ALPHA * v_prot_raw + (1.0f - ADC_EMA_ALPHA) * ema_prot;
        }

        float v_cap = ema_cap;
        float v_prot = ema_prot;

        // Update global status (read by welding task and UI/BLE on Core 0)
        // Protected by spinlock to prevent torn reads across cores.
        taskENTER_CRITICAL(&g_weld_status_mux);
        g_weld_status.supercap_voltage = v_cap;
        g_weld_status.protection_voltage = v_prot;
        g_weld_status.contact_voltage = v_contact;
        g_weld_status.contact_detected = (v_contact > settings_get_contact_threshold());
        taskEXIT_CRITICAL(&g_weld_status_mux);

        // Disable charger at max voltage
        // Re-enable charger at full voltage (hysteresis)
        // ==============================================
        if (!s_charger_cutoff && v_cap >= settings_get_max_voltage()) {
            s_charger_cutoff = true;
            charger_gpio_disable();
            ESP_LOGI(TAG, "CHARGE CUTOFF: %.2fV >= %.1fV — charger disabled",
                     v_cap, settings_get_max_voltage());
        } else if (s_charger_cutoff && v_cap <= settings_get_full_voltage()) {
            s_charger_cutoff = false;
            // Only re-enable if not in pulse hold-off and MOSFET hold is off
            if (!s_charger_holdoff && !s_mosfet_hold) {
                charger_gpio_enable();
                ESP_LOGI(TAG, "CHARGE RESUME: %.2fV <= %.1fV — charger enabled",
                         v_cap, settings_get_full_voltage());
            }
        }

        // Update UI voltage display (every sample)
        ui_update_voltage(v_cap);
        ui_update_protection(v_prot);

        // Add point to voltage graph (every ADC_SAMPLE_INTERVAL)
        graph_counter++;
        if (graph_counter >= (ADC_SAMPLE_INTERVAL / 100)) { // 500ms / 100ms = every 5 samples
            ui_graph_add_point(v_cap);
            graph_counter = 0;
        }

        // BLE status update (every 1 second)
        static uint32_t ble_counter = 0;
        ble_counter++;
        if (ble_counter >= 10) { // 10 × 100ms = 1s
            ble_serial_send_status();
            ble_counter = 0;
        }

        // 10Hz sampling (100ms period)
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100));
    }
}

const char* welding_state_str(weld_state_t state)
{
    switch (state) {
        case WELD_STATE_IDLE:       return "READY";
        case WELD_STATE_ARMED:      return "ARMED";
        case WELD_STATE_PRE_FIRE:   return "PRE-FIRE";
        case WELD_STATE_FIRING_P1:  return "FIRING P1";
        case WELD_STATE_PAUSE_1:    return "PAUSE 1";
        case WELD_STATE_FIRING_P2:  return "FIRING P2";
        case WELD_STATE_PAUSE_2:    return "PAUSE 2";
        case WELD_STATE_FIRING_P3:  return "FIRING P3";
        case WELD_STATE_PAUSE_3:    return "PAUSE 3";
        case WELD_STATE_FIRING_P4:  return "FIRING P4";
        case WELD_STATE_COOLDOWN:   return "COOLDOWN";
        case WELD_STATE_BLOCKED:    return "BLOCKED";
        case WELD_STATE_ERROR:      return "ERROR";
        default:                    return "UNKNOWN";
    }
}

bool welding_is_charging(void)
{
    return charger_gpio_is_on();
}
