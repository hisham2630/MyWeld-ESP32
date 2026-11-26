/**
 * MyWeld ESP32-S3 — 20×4 Character LCD Driver (I2C, PCF8574)
 *
 * Drives an HD44780-compatible character LCD via PCF8574 I2C backpack.
 * Only compiled when DISPLAY_TYPE == DISPLAY_LCD_2004.
 *
 * LCD Layout (4 rows × 20 cols):
 *   Row 0: "5.7V  ████████  95%"    ← Voltage + charge bar + percentage
 *   Row 1: " P1:05  T:00  P2:00"   ← Pulse parameters (> arrow = focused)
 *   Row 2: " P3:00  P4:00 S:0.5"   ← More pulses + S delay
 *   Row 3: "READY     AUTO UD B"   ← Status + Mode + Badge + BLE
 *
 * Wiring: SDA → GPIO8, SCL → GPIO9, VCC → 5V (USB VBUS), GND → GND
 *   Note: On DevKitC-1 with dual USB-C, 5V comes from the USB port (not COM port)
 */

#include "board_config.h"

#if HAS_CHAR_LCD

#include "lcd2004.h"
#include "config.h"
#include "ui.h"
#include "audio_hal.h"
#include "boot_audio.h"
#include "encoder.h"
#include "settings.h"
#include "audio.h"

#include "driver/i2c.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include <stdio.h>
#include <string.h>

static const char *TAG = "lcd2004";

// Serialize all HD44780/I2C access — concurrent writes (or flash-cache stalls
// mid-nibble during OTA) corrupt the display into garbage characters.
static SemaphoreHandle_t s_lcd_mutex = NULL;

static void lcd_lock(void)
{
    if (s_lcd_mutex) {
        xSemaphoreTake(s_lcd_mutex, pdMS_TO_TICKS(500));
    }
}

static void lcd_unlock(void)
{
    if (s_lcd_mutex) {
        xSemaphoreGive(s_lcd_mutex);
    }
}

// HD44780 commands
#define LCD_CMD_CLEAR       0x01
#define LCD_CMD_HOME        0x02
#define LCD_CMD_ENTRY_MODE  0x06  // Increment cursor, no shift
#define LCD_CMD_DISPLAY_ON  0x0C  // Display ON, cursor OFF, blink OFF
#define LCD_CMD_FUNCTION    0x28  // 4-bit mode, 2-line, 5×8 dots
#define LCD_CMD_SET_DDRAM   0x80

// PCF8574 bit mapping (directly wired to HD44780)
#define LCD_RS   (1 << 0)  // Register select
#define LCD_RW   (1 << 1)  // Read/Write
#define LCD_EN   (1 << 2)  // Enable
#define LCD_BL   (1 << 3)  // Backlight

// Row start addresses for a 20×4 display
// (differs from 16×4 which uses 0x00, 0x40, 0x10, 0x50)
static const uint8_t ROW_ADDR[4] = {0x00, 0x40, 0x14, 0x54};

static bool s_backlight = true;

// ============================================================================
// Encoder Navigation State
// ============================================================================

typedef enum {
    LCD_ENC_NAV,     // Rotate = move focus
    LCD_ENC_EDIT     // Rotate = change value
} lcd_enc_mode_t;

// Focus item IDs (real index into position table)
#define LCD_FOCUS_P1    0
#define LCD_FOCUS_T     1
#define LCD_FOCUS_P2    2
#define LCD_FOCUS_P3    3
#define LCD_FOCUS_P4    4
#define LCD_FOCUS_S     5
#define LCD_FOCUS_MODE  6
#define LCD_FOCUS_COUNT 7

// Focus position metadata: arrow_col = column for '>' indicator
typedef struct {
    uint8_t row;
    uint8_t col;       // Start column of the value text
    uint8_t len;       // Length of the value text
    uint8_t arrow_col; // Column where '>' arrow is placed
    float   min_val;
    float   max_val;
    float   step;
    bool    allow_off;
} lcd_focus_meta_t;

//                                                          Arrow positions:
// Row 1: " P1:05  T:00  P2:00"  -> arrows at col 0, 7, 13
// Row 2: " P3:00  P4:00 S:0.5 " -> arrows at col 0, 7, 13
// Row 3: "status    AUTO UD  B" -> arrow at col 9
static const lcd_focus_meta_t s_focus_meta[LCD_FOCUS_COUNT] = {
    {1,  1, 5,  0, PULSE_MIN_MS, PULSE_MAX_MS, PULSE_STEP_MS, false}, // P1
    {1,  8, 4,  7, PAUSE_MIN_MS, PAUSE_MAX_MS, PAUSE_STEP_MS, true},  // T
    {1, 14, 5, 13, PULSE_MIN_MS, PULSE_MAX_MS, PULSE_STEP_MS, true},  // P2
    {2,  1, 5,  0, PULSE_MIN_MS, PULSE_MAX_MS, PULSE_STEP_MS, true},  // P3
    {2,  8, 5,  7, PULSE_MIN_MS, PULSE_MAX_MS, PULSE_STEP_MS, true},  // P4
    {2, 14, 5, 13, S_VALUE_MIN,  S_VALUE_MAX,  S_VALUE_STEP,  false}, // S
    {3, 10, 4,  9, 0, 0, 0, false},                                  // MODE
};

static int            s_enc_focus = -1;       // -1 = no focus
static lcd_enc_mode_t s_enc_mode  = LCD_ENC_NAV;
static int            s_blink_tick = 0;
static bool           s_blink_visible = true;

// Blink state consumed by display_hal_update
static int  s_blink_real = -1;   // Real focus ID for blanking
static bool s_blink_blank = false;

// ============================================================================
// Preset (PR) Mode State
// ============================================================================

// PR mode has only 2 focusable items on the dashboard
#define LCD_PR_FOCUS_PRESET  0   // Row 1: preset name
#define LCD_PR_FOCUS_MODE    1   // Row 3: AUTO/MAN toggle
#define LCD_PR_FOCUS_COUNT   2

// Track UD/PR transitions to reset focus on switch
static bool s_was_preset_mode = false;

static bool lcd_is_preset_mode(void) {
    return g_settings.active_preset != PRESET_USER_DEFINED;
}

// ── Horizontal scroll state for long preset names (MP3-player marquee) ──
#define SCROLL_VISIBLE_WIDTH  18   // Chars available for preset name on row 1
#define SCROLL_PAUSE_TICKS    4    // Pause at start/end (~1s at 4Hz)
static int      s_scroll_offset   = 0;   // Current scroll position
static int      s_scroll_tick     = 0;   // Tick counter for scroll timing
static uint8_t  s_scroll_preset   = 0xFF; // Track which preset is scrolling

// ============================================================================
// Settings Screen State
// ============================================================================

typedef enum {
    LCD_SCREEN_MAIN,      // Normal dashboard
    LCD_SCREEN_SETTINGS   // Settings overlay
} lcd_screen_t;

static lcd_screen_t s_screen = LCD_SCREEN_MAIN;

// Settings focus items
#define STNG_FOCUS_VOLUME  0   // Row 1: "Volume:  80%"
#define STNG_FOCUS_MUTE    1   // Row 2: "Sound:   ON"
#define STNG_FOCUS_PRESET  2   // Row 3: "Preset: 0.15mm Ni"
#define STNG_FOCUS_COUNT   3

static int s_stng_focus = 0;

// Preset browsing sub-state
typedef enum {
    STNG_PRESET_BROWSING,   // Scrolling through presets
    STNG_PRESET_CONFIRMING  // Showing params, waiting for confirm
} stng_preset_state_t;

static stng_preset_state_t s_preset_state = STNG_PRESET_BROWSING;
static uint8_t s_stng_preset_idx = 0;  // Currently viewed preset

// Inactivity timer: auto-return to main after 30 seconds
#define STNG_TIMEOUT_US  (30 * 1000000LL)  // 30 seconds in microseconds
static int64_t s_stng_last_activity = 0;

// ============================================================================
// I2C helpers
// ============================================================================

static esp_err_t lcd_i2c_write_byte(uint8_t data) {
    uint8_t buf = data | (s_backlight ? LCD_BL : 0);
    // Retry once — flash-cache stalls during OTA can drop a single I2C byte
    esp_err_t err = i2c_master_write_to_device(LCD_I2C_NUM, LCD_I2C_ADDR,
                                               &buf, 1, pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        err = i2c_master_write_to_device(LCD_I2C_NUM, LCD_I2C_ADDR,
                                         &buf, 1, pdMS_TO_TICKS(100));
    }
    return err;
}

static void lcd_pulse_enable(uint8_t data) {
    lcd_i2c_write_byte(data | LCD_EN);
    esp_rom_delay_us(1);
    lcd_i2c_write_byte(data & ~LCD_EN);
    esp_rom_delay_us(50);
}

static void lcd_send_nibble(uint8_t nibble, uint8_t mode) {
    uint8_t data = (nibble & 0xF0) | mode;
    lcd_pulse_enable(data);
}

static void lcd_send_byte(uint8_t byte, uint8_t mode) {
    lcd_send_nibble(byte & 0xF0, mode);           // High nibble
    lcd_send_nibble((byte << 4) & 0xF0, mode);    // Low nibble
}

static void lcd_command(uint8_t cmd) {
    lcd_send_byte(cmd, 0);  // RS=0 for command
}

static void lcd_data(uint8_t ch) {
    lcd_send_byte(ch, LCD_RS);  // RS=1 for data
}

// ============================================================================
// Public API
// ============================================================================

void lcd2004_init(void) {
    s_lcd_mutex = xSemaphoreCreateMutex();

    // Initialize I2C
    i2c_config_t i2c_cfg = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = PIN_LCD_SDA,
        .scl_io_num       = PIN_LCD_SCL,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000,  // 100kHz standard I2C
    };
    i2c_param_config(LCD_I2C_NUM, &i2c_cfg);
    i2c_driver_install(LCD_I2C_NUM, I2C_MODE_MASTER, 0, 0, 0);

    ESP_LOGI(TAG, "I2C initialized (SDA=IO%d, SCL=IO%d)", PIN_LCD_SDA, PIN_LCD_SCL);

    // --- I2C bus scan: detect all devices ---
    ESP_LOGI(TAG, "Scanning I2C bus...");
    int found = 0;
    uint8_t found_addr = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        uint8_t probe = 0;
        esp_err_t ret = i2c_master_write_to_device(
            LCD_I2C_NUM, addr, &probe, 1, pdMS_TO_TICKS(50));
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "  I2C device at 0x%02X", addr);
            found_addr = addr;
            found++;
        }
    }

    if (found == 0) {
        ESP_LOGE(TAG, "No I2C devices found! Check: SDA=IO%d, SCL=IO%d, VCC=5V, GND",
                 PIN_LCD_SDA, PIN_LCD_SCL);
        return;
    }

    // Warn if found address doesn't match configured
    if (found == 1 && found_addr != LCD_I2C_ADDR) {
        ESP_LOGE(TAG, "ADDRESS MISMATCH: configured=0x%02X, found=0x%02X — update board_config.h",
                 LCD_I2C_ADDR, found_addr);
    }

    // Turn on backlight
    s_backlight = true;
    uint8_t bl = LCD_BL;
    i2c_master_write_to_device(LCD_I2C_NUM, LCD_I2C_ADDR, &bl, 1, pdMS_TO_TICKS(100));

    // HD44780 initialization sequence (4-bit mode)
    vTaskDelay(pdMS_TO_TICKS(100));  // Wait for LCD power-up

    // Send 0x30 three times to reliably enter 8-bit mode first
    lcd_send_nibble(0x30, 0); vTaskDelay(pdMS_TO_TICKS(5));   // Wait >4.1ms
    lcd_send_nibble(0x30, 0); vTaskDelay(pdMS_TO_TICKS(2));   // Wait >100us
    lcd_send_nibble(0x30, 0); vTaskDelay(pdMS_TO_TICKS(2));
    lcd_send_nibble(0x20, 0); vTaskDelay(pdMS_TO_TICKS(2));   // Switch to 4-bit

    lcd_command(LCD_CMD_FUNCTION);    // 4-bit, 2-line, 5×8
    vTaskDelay(pdMS_TO_TICKS(1));
    lcd_command(LCD_CMD_DISPLAY_ON);  // Display ON
    vTaskDelay(pdMS_TO_TICKS(1));
    lcd_command(LCD_CMD_CLEAR);       // Clear
    vTaskDelay(pdMS_TO_TICKS(3));     // Clear needs 1.52ms
    lcd_command(LCD_CMD_ENTRY_MODE);  // Increment, no shift
    vTaskDelay(pdMS_TO_TICKS(1));

    // Show brief init message (splash is shown separately via display_hal_show_splash)
    lcd2004_print_row(1, "  Initializing...   ");

    ESP_LOGI(TAG, "LCD 20x4 initialized (addr=0x%02X, SDA=IO%d, SCL=IO%d)",
             LCD_I2C_ADDR, PIN_LCD_SDA, PIN_LCD_SCL);
}

// ============================================================================
// Splash Screen (2-phase)
// ============================================================================

static void lcd2004_center_row(uint8_t row, const char *text) {
    char buf[21];
    int len = (int)strlen(text);
    if (len > 20) len = 20;
    int pad = (20 - len) / 2;
    memset(buf, ' ', 20);
    buf[20] = '\0';
    memcpy(buf + pad, text, len);
    lcd2004_print_row(row, buf);
}

static void lcd2004_show_splash(void) {
    // Phase 1: Welcome
    lcd2004_clear();
    lcd2004_center_row(1, SPLASH_MSG_WELCOME);
    audio_play_welcome();
    vTaskDelay(pdMS_TO_TICKS(SPLASH_WELCOME_MS));

    // Phase 2: App name + version + credits
    lcd2004_clear();
    char version_line[21];
    snprintf(version_line, sizeof(version_line), "%s v%s",
             SPLASH_MSG_APP_NAME, FW_VERSION_STRING);
    lcd2004_center_row(1, version_line);
    lcd2004_center_row(2, SPLASH_MSG_CREDITS);
    vTaskDelay(pdMS_TO_TICKS(SPLASH_VERSION_MS));

    // Clear for dashboard
    lcd2004_clear();
    boot_audio_on_splash_done();
}

void lcd2004_clear(void) {
    lcd_lock();
    lcd_command(LCD_CMD_CLEAR);
    lcd_unlock();
    // CLEAR needs >1.52ms before the next command
    vTaskDelay(pdMS_TO_TICKS(2));
}

void lcd2004_set_cursor(uint8_t row, uint8_t col) {
    if (row > 3) row = 3;
    if (col > 19) col = 19;
    lcd_lock();
    lcd_command(LCD_CMD_SET_DDRAM | (ROW_ADDR[row] + col));
    lcd_unlock();
}

void lcd2004_print(const char *text) {
    lcd_lock();
    while (*text) {
        lcd_data((uint8_t)*text++);
    }
    lcd_unlock();
}

void lcd2004_print_row(uint8_t row, const char *text) {
    // Entire row under one lock so a cursor+20 chars never interleaves
    // with another writer (or a torn transaction after flash stall).
    char buf[21];
    snprintf(buf, sizeof(buf), "%-20.20s", text);

    if (row > 3) row = 3;
    lcd_lock();
    lcd_command(LCD_CMD_SET_DDRAM | (ROW_ADDR[row] + 0));
    for (int i = 0; i < 20; i++) {
        lcd_data((uint8_t)buf[i]);
    }
    lcd_unlock();
}

void lcd2004_backlight(bool on) {
    s_backlight = on;
    lcd_lock();
    lcd_i2c_write_byte(0);  // Refresh backlight state
    lcd_unlock();
}

// ============================================================================
// Encoder Navigation Helpers
// ============================================================================

static int lcd_focus_count(void) {
    return g_settings.auto_mode ? LCD_FOCUS_COUNT : (LCD_FOCUS_COUNT - 1);
}

// Map logical index (skips hidden S in MAN) to real focus ID
static int lcd_logical_to_real(int logical) {
    if (!g_settings.auto_mode && logical >= LCD_FOCUS_S)
        return logical + 1;  // Skip S
    return logical;
}

static float* lcd_get_value_ptr(int real) {
    switch (real) {
        case LCD_FOCUS_P1: return &g_settings.p1;
        case LCD_FOCUS_T:  return &g_settings.t;
        case LCD_FOCUS_P2: return &g_settings.p2;
        case LCD_FOCUS_P3: return &g_settings.p3;
        case LCD_FOCUS_P4: return &g_settings.p4;
        case LCD_FOCUS_S:  return &g_settings.s_value;
        default: return NULL;
    }
}

static void lcd_handle_encoder(encoder_event_t evt) {
    int max_items = lcd_focus_count();

    // First rotation activates focus
    if (s_enc_focus < 0) {
        if (evt == ENC_EVENT_CW || evt == ENC_EVENT_CCW) {
            s_enc_mode = LCD_ENC_NAV;
            s_enc_focus = 0;
            s_blink_tick = 0;
            s_blink_visible = true;
            audio_play_beep();
        }
        return;
    }

    if (s_enc_mode == LCD_ENC_NAV) {
        if (evt == ENC_EVENT_CW) {
            s_enc_focus = (s_enc_focus + 1) % max_items;
            s_blink_tick = 0;
            s_blink_visible = true;
            audio_play_beep();
        } else if (evt == ENC_EVENT_CCW) {
            s_enc_focus = (s_enc_focus - 1 + max_items) % max_items;
            s_blink_tick = 0;
            s_blink_visible = true;
            audio_play_beep();
        } else if (evt == ENC_EVENT_PRESS) {
            int real = lcd_logical_to_real(s_enc_focus);
            if (real == LCD_FOCUS_MODE) {
                g_settings.auto_mode = !g_settings.auto_mode;
                if (s_enc_focus >= lcd_focus_count())
                    s_enc_focus = lcd_focus_count() - 1;
                settings_save();
            } else {
                s_enc_mode = LCD_ENC_EDIT;
                s_blink_visible = true;
            }
            audio_play_beep();
        }
    } else {
        // Edit mode
        if (evt == ENC_EVENT_PRESS) {
            s_enc_mode = LCD_ENC_NAV;
            settings_save();
            s_blink_tick = 0;
            audio_play_beep();
        } else {
            int dir = (evt == ENC_EVENT_CW) ? 1 : -1;
            int accel = encoder_accel_mult();
            int real = lcd_logical_to_real(s_enc_focus);
            float *val = lcd_get_value_ptr(real);
            if (val) {
                const lcd_focus_meta_t *m = &s_focus_meta[real];
                *val = settings_nudge_param(*val, dir * m->step * accel, m->min_val,
                                            m->max_val, m->allow_off);
                settings_sync_pulse_chain();
            }
            if (accel <= 1) audio_play_beep();
        }
    }
}

// Place arrow indicator at the focused item's position in a line buffer
// NAV mode = '>', EDIT mode = '*'
static void lcd_apply_arrow(char *line, int row) {
    if (s_enc_focus < 0) return;
    int real = lcd_logical_to_real(s_enc_focus);
    if (real < 0 || real >= LCD_FOCUS_COUNT) return;
    const lcd_focus_meta_t *m = &s_focus_meta[real];
    if (m->row != (uint8_t)row) return;
    if (m->arrow_col < 20) {
        line[m->arrow_col] = (s_enc_mode == LCD_ENC_EDIT) ? '*' : '>';
    }
}

// Reset all blink state (called on screen transitions)
static void lcd_reset_blink(void) {
    s_blink_tick = 0;
    s_blink_visible = true;
    s_blink_real = -1;
    s_blink_blank = false;
}

// ============================================================================
// PR Mode Encoder Handler
// ============================================================================

static void lcd_handle_encoder_pr(encoder_event_t evt) {
    // First rotation activates focus
    if (s_enc_focus < 0) {
        if (evt == ENC_EVENT_CW || evt == ENC_EVENT_CCW) {
            s_enc_mode = LCD_ENC_NAV;
            s_enc_focus = 0;  // Start on PRESET
            s_blink_tick = 0;
            s_blink_visible = true;
            audio_play_beep();
        }
        return;
    }

    if (s_enc_mode == LCD_ENC_NAV) {
        if (evt == ENC_EVENT_CW || evt == ENC_EVENT_CCW) {
            s_enc_focus = (s_enc_focus + 1) % LCD_PR_FOCUS_COUNT;
            s_blink_tick = 0;
            s_blink_visible = true;
            audio_play_beep();
        } else if (evt == ENC_EVENT_PRESS) {
            if (s_enc_focus == LCD_PR_FOCUS_PRESET) {
                s_enc_mode = LCD_ENC_EDIT;
                s_blink_visible = true;
                audio_play_beep();
            } else if (s_enc_focus == LCD_PR_FOCUS_MODE) {
                g_settings.auto_mode = !g_settings.auto_mode;
                settings_save();
                audio_play_beep();
            }
        }
    } else {
        // EDIT mode — only for PRESET focus: cycle through presets
        if (evt == ENC_EVENT_PRESS) {
            s_enc_mode = LCD_ENC_NAV;
            s_blink_tick = 0;
            audio_play_beep();
        } else {
            int dir = (evt == ENC_EVENT_CW) ? 1 : -1;
            int idx = (int)g_settings.active_preset + dir;
            if (idx >= MAX_PRESETS) idx = 0;
            if (idx < 0) idx = MAX_PRESETS - 1;
            settings_load_preset((uint8_t)idx);
            audio_play_beep();
        }
    }
}

// ============================================================================
// Settings Screen Rendering
// ============================================================================

static void lcd_render_settings(void) {
    char line[21];

    // Row 0: title
    lcd2004_print_row(0, "== SETTINGS ========");

    // Row 1: Volume
    char c1 = (s_stng_focus == STNG_FOCUS_VOLUME) ? '>' : ' ';
    snprintf(line, sizeof(line), "%cVolume:       %3d%%", c1, g_settings.volume);
    if (s_stng_focus == STNG_FOCUS_VOLUME && s_blink_blank)
        memset(line + 14, ' ', 4);  // Blank value area when blinking
    lcd2004_print_row(1, line);

    // Row 2: Sound mute
    char c2 = (s_stng_focus == STNG_FOCUS_MUTE) ? '>' : ' ';
    const char *mute_str = g_settings.sound_on ? "ON " : "OFF";
    snprintf(line, sizeof(line), "%cSound:        %3s", c2, mute_str);
    if (s_stng_focus == STNG_FOCUS_MUTE && s_blink_blank)
        memset(line + 14, ' ', 3);
    lcd2004_print_row(2, line);

    // Row 3: Preset
    char c3 = (s_stng_focus == STNG_FOCUS_PRESET) ? '>' : ' ';
    const char *pname;
    if (s_enc_mode == LCD_ENC_EDIT && s_stng_focus == STNG_FOCUS_PRESET) {
        // Browsing: show the preview preset name
        pname = (s_stng_preset_idx < MAX_PRESETS)
                ? g_settings.presets[s_stng_preset_idx].name
                : "???";
    } else {
        // NAV: show the currently active preset
        pname = (g_settings.active_preset < MAX_PRESETS)
                ? g_settings.presets[g_settings.active_preset].name
                : "User Defined";
    }
    snprintf(line, sizeof(line), "%c%-19.19s", c3, pname);
    if (s_stng_focus == STNG_FOCUS_PRESET && s_blink_blank)
        memset(line + 1, ' ', 19);
    lcd2004_print_row(3, line);
}

static void lcd_render_preset_confirm(void) {
    if (s_stng_preset_idx >= MAX_PRESETS) return;  // Bounds guard

    char line[21];
    const weld_preset_t *p = &g_settings.presets[s_stng_preset_idx];

    lcd2004_print_row(0, "== LOAD PRESET? ====");

    // Row 1: preset name
    snprintf(line, sizeof(line), " %-19.19s", p->name);
    lcd2004_print_row(1, line);

    // Row 2: P1/T/P2 preview
    snprintf(line, sizeof(line), " P1:%02.0f T:%02.0f P2:%02.0f",
             p->p1, p->t, p->p2);
    lcd2004_print_row(2, line);

    // Row 3: instructions
    lcd2004_print_row(3, " Press=OK   Turn=No");
}

// ============================================================================
// Settings Encoder Handler
// ============================================================================

static void lcd_handle_encoder_settings(encoder_event_t evt) {
    s_stng_last_activity = esp_timer_get_time();  // Reset inactivity timer

    // Long-press: exit settings → main
    if (evt == ENC_EVENT_LONG_PRESS) {
        s_screen = LCD_SCREEN_MAIN;
        s_enc_mode = LCD_ENC_NAV;
        s_preset_state = STNG_PRESET_BROWSING;
        lcd_reset_blink();
        audio_play_beep();
        return;
    }

    // If in preset confirm sub-screen
    if (s_preset_state == STNG_PRESET_CONFIRMING) {
        if (evt == ENC_EVENT_PRESS) {
            // Load the preset!
            if (s_stng_preset_idx < MAX_PRESETS) {
                settings_load_preset(s_stng_preset_idx);
                audio_play_ready();  // Ascending chime = loaded
            }
            s_preset_state = STNG_PRESET_BROWSING;
            s_enc_mode = LCD_ENC_NAV;
            // Return to main screen after loading
            s_screen = LCD_SCREEN_MAIN;
            lcd_reset_blink();
        } else {
            // CW/CCW = cancel confirm, back to browsing
            s_preset_state = STNG_PRESET_BROWSING;
            audio_play_beep();
        }
        return;
    }

    // Normal settings navigation
    if (s_enc_mode == LCD_ENC_NAV) {
        if (evt == ENC_EVENT_CW) {
            s_stng_focus = (s_stng_focus + 1) % STNG_FOCUS_COUNT;
            s_blink_tick = 0;
            s_blink_visible = true;
            audio_play_beep();
        } else if (evt == ENC_EVENT_CCW) {
            s_stng_focus = (s_stng_focus - 1 + STNG_FOCUS_COUNT) % STNG_FOCUS_COUNT;
            s_blink_tick = 0;
            s_blink_visible = true;
            audio_play_beep();
        } else if (evt == ENC_EVENT_PRESS) {
            s_enc_mode = LCD_ENC_EDIT;
            // For preset: initialize browse index to current active preset
            if (s_stng_focus == STNG_FOCUS_PRESET) {
                s_stng_preset_idx = g_settings.active_preset;
                if (s_stng_preset_idx >= MAX_PRESETS)
                    s_stng_preset_idx = 0;  // Clamp if user-defined
            }
            audio_play_beep();
        }
    } else {
        // EDIT mode
        if (evt == ENC_EVENT_PRESS) {
            if (s_stng_focus == STNG_FOCUS_PRESET) {
                // Show confirm sub-screen
                s_preset_state = STNG_PRESET_CONFIRMING;
                audio_play_beep();
            } else {
                // Volume/Mute: confirm and save
                s_enc_mode = LCD_ENC_NAV;
                settings_save();
                audio_play_beep();
            }
        } else {
            int dir = (evt == ENC_EVENT_CW) ? 1 : -1;
            switch (s_stng_focus) {
                case STNG_FOCUS_VOLUME: {
                    int v = (int)g_settings.volume + dir * 10;
                    if (v > 100) v = 100;
                    if (v < 0) v = 0;
                    g_settings.volume = (uint8_t)v;
                    audio_set_volume(g_settings.volume);
                    break;
                }
                case STNG_FOCUS_MUTE: {
                    // Play beep BEFORE toggling mute (solves "mute paradox")
                    audio_play_beep();
                    g_settings.sound_on = !g_settings.sound_on;
                    audio_set_muted(!g_settings.sound_on);
                    // Flash backlight as visual feedback for mute toggle
                    lcd2004_backlight(false);
                    vTaskDelay(pdMS_TO_TICKS(50));
                    lcd2004_backlight(true);
                    return;  // Already played beep, skip the one below
                }
                case STNG_FOCUS_PRESET: {
                    int p = (int)s_stng_preset_idx + dir;
                    if (p >= MAX_PRESETS) p = 0;
                    if (p < 0) p = MAX_PRESETS - 1;
                    s_stng_preset_idx = (uint8_t)p;
                    break;
                }
            }
            audio_play_beep();
        }
    }
}

// ============================================================================
// Display HAL interface implementation
// ============================================================================

void display_hal_init(void) {
    lcd2004_init();
}

void display_hal_show_splash(void) {
    lcd2004_show_splash();
}

void display_hal_update(
    float voltage_v, uint8_t charge_pct,
    float p1_ms, float t_ms, float p2_ms, float p3_ms, float p4_ms,
    bool auto_mode, float s_delay,
    const char *status_text, bool ble_connected
) {
    char line[21];  // 20 chars + null
    bool is_pr = lcd_is_preset_mode();

    // Row 0: Voltage + charge bar + percentage (same for both modes)
    int bars = (charge_pct * 8) / 100;
    char bar_str[9] = "        ";
    for (int i = 0; i < bars && i < 8; i++) bar_str[i] = 0xFF;
    snprintf(line, sizeof(line), "%4.1fV %s %3d%%", voltage_v, bar_str, charge_pct);
    lcd2004_print_row(0, line);

    if (is_pr) {
        // ── PR Mode: Row 1 = Preset name (scrolling), Row 2 = empty ──
        const char *pname = (g_settings.active_preset < MAX_PRESETS)
            ? g_settings.presets[g_settings.active_preset].name
            : "???";
        int name_len = (int)strlen(pname);

        // Reset scroll when preset changes
        if (g_settings.active_preset != s_scroll_preset) {
            s_scroll_preset = g_settings.active_preset;
            s_scroll_offset = 0;
            s_scroll_tick = 0;
        }

        if (name_len <= SCROLL_VISIBLE_WIDTH) {
            // Short name — display centered, no scrolling
            snprintf(line, sizeof(line), " %-18.18s", pname);
        } else {
            // Long name — MP3-player horizontal scroll
            int max_offset = name_len - SCROLL_VISIBLE_WIDTH;
            char window[SCROLL_VISIBLE_WIDTH + 1];
            memcpy(window, pname + s_scroll_offset, SCROLL_VISIBLE_WIDTH);
            window[SCROLL_VISIBLE_WIDTH] = '\0';
            snprintf(line, sizeof(line), " %s ", window);

            // Advance scroll: pause at start and end
            s_scroll_tick++;
            if (s_scroll_offset == 0 || s_scroll_offset == max_offset) {
                // Pause at boundaries
                if (s_scroll_tick >= SCROLL_PAUSE_TICKS) {
                    s_scroll_tick = 0;
                    if (s_scroll_offset == 0)
                        s_scroll_offset++;           // Start scrolling right
                    else
                        s_scroll_offset = 0;         // Wrap back to start
                }
            } else {
                // Scroll one char per tick
                s_scroll_tick = 0;
                s_scroll_offset++;
            }
        }

        // Arrow indicator when preset name is focused
        if (s_enc_focus == LCD_PR_FOCUS_PRESET) {
            line[0] = (s_enc_mode == LCD_ENC_EDIT) ? '*' : '>';
        }
        lcd2004_print_row(1, line);

        lcd2004_print_row(2, "                    ");
    } else {
        // ── UD Mode: Row 1 = P1/T/P2, Row 2 = P3/P4/S ──
        // Leading space reserves col 0 for arrow; extra spaces at col 7,13 for arrows
        snprintf(line, sizeof(line), " P1:%02.0f  T:%02.0f  P2:%02.0f",
                 p1_ms, t_ms, p2_ms);
        lcd_apply_arrow(line, 1);
        lcd2004_print_row(1, line);

        if (auto_mode) {
            snprintf(line, sizeof(line), " P3:%02.0f  P4:%02.0f S:%.1f",
                     p3_ms, p4_ms, s_delay);
        } else {
            snprintf(line, sizeof(line), " P3:%02.0f  P4:%02.0f",
                     p3_ms, p4_ms);
        }
        lcd_apply_arrow(line, 2);
        lcd2004_print_row(2, line);
    }

    // Row 3: Status + Mode + UD/PR Badge + BLE indicator
    snprintf(line, sizeof(line), "%-9.9s %4s %2s %c",
             status_text, auto_mode ? "AUTO" : " MAN",
             is_pr ? "PR" : "UD",
             ble_connected ? 'B' : ' ');
    if (is_pr) {
        // PR arrow on MODE area (col 9)
        if (s_enc_focus == LCD_PR_FOCUS_MODE) {
            char arrow = (s_enc_mode == LCD_ENC_EDIT) ? '*' : '>';
            line[9] = arrow;
        }
    } else {
        lcd_apply_arrow(line, 3);  // UD arrow on MODE item
    }
    lcd2004_print_row(3, line);
}

void display_hal_show_status(const char *message) {
    lcd2004_print_row(3, message);
}

void display_hal_weld_fired(void) {
    // Flash backlight as visual feedback
    lcd2004_backlight(false);
    vTaskDelay(pdMS_TO_TICKS(50));
    lcd2004_backlight(true);
}

void display_hal_set_brightness(uint8_t percent) {
    lcd2004_backlight(percent > 0);
}

static void lcd_update_task(void *pvParams) {
    (void)pvParams;
    ESP_LOGI(TAG, "lcd_update_task running — 4Hz refresh + encoder");

    bool ota_was_active = false;

    while (1) {
        // ── OTA mode: skip ALL normal logic, only render OTA overlay ──
        if (ui_stub_is_ota_active()) {
            // Leave settings/edit UI so we never mix badge/dashboard with OTA
            if (s_screen != LCD_SCREEN_MAIN) {
                s_screen = LCD_SCREEN_MAIN;
                s_enc_mode = LCD_ENC_NAV;
                s_enc_focus = -1;
            }

            // Drain (discard) any encoder events during OTA
            encoder_event_t discard;
            while (encoder_poll(&discard)) { /* ignore */ }

            // First frame of OTA: hard-clear to wipe any torn dashboard/badge
            // glyphs left by an I2C glitch when flash cache stalled mid-write.
            if (!ota_was_active) {
                lcd2004_clear();
                ota_was_active = true;
            }

            // Always redraw the OTA screen (not only when dirty). Flash writes
            // on Core 1 can corrupt a previous I2C frame; redrawing heals it.
            ui_stub_refresh_display();

            // 2 Hz during OTA — fewer I2C txns while SPI flash is busy
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (ota_was_active) {
            // Leaving OTA — clear once so leftover OTA glyphs don't linger
            lcd2004_clear();
            ota_was_active = false;
        }

        // ── Poll rotary encoder ──
        bool enc_activity = false;
        encoder_event_t enc_evt;
        while (encoder_poll(&enc_evt)) {
            enc_activity = true;
            if (s_screen == LCD_SCREEN_MAIN) {
                if (enc_evt == ENC_EVENT_LONG_PRESS) {
                    // Enter settings screen
                    s_screen = LCD_SCREEN_SETTINGS;
                    s_stng_focus = 0;
                    s_enc_mode = LCD_ENC_NAV;
                    s_preset_state = STNG_PRESET_BROWSING;
                    lcd_reset_blink();
                    s_stng_last_activity = esp_timer_get_time();
                    audio_play_beep();
                } else if (lcd_is_preset_mode()) {
                    lcd_handle_encoder_pr(enc_evt);
                } else {
                    lcd_handle_encoder(enc_evt);
                }
            } else {
                lcd_handle_encoder_settings(enc_evt);
            }
        }

        // ── Settings inactivity timeout (30s) ──
        if (s_screen == LCD_SCREEN_SETTINGS) {
            int64_t now = esp_timer_get_time();
            if ((now - s_stng_last_activity) > STNG_TIMEOUT_US) {
                s_screen = LCD_SCREEN_MAIN;
                s_enc_mode = LCD_ENC_NAV;
                s_preset_state = STNG_PRESET_BROWSING;
                lcd_reset_blink();
                ESP_LOGI(TAG, "Settings timeout — returning to main");
            }
        }

        // ── Detect UD/PR mode transition → reset focus ──
        bool is_pr_now = lcd_is_preset_mode();
        if (is_pr_now != s_was_preset_mode) {
            s_enc_focus = -1;
            s_enc_mode = LCD_ENC_NAV;
            lcd_reset_blink();
            s_was_preset_mode = is_pr_now;
        }

        // ── Update blink/refresh state ──
        bool need_blink_refresh = false;

        if (s_screen == LCD_SCREEN_SETTINGS) {
            // Settings screen: keep blink for value editing feedback
            s_blink_tick++;
            if (s_enc_mode == LCD_ENC_NAV) {
                bool new_vis = (s_blink_tick % 2) == 0;
                if (new_vis != s_blink_visible) {
                    s_blink_visible = new_vis;
                    need_blink_refresh = true;
                }
                s_blink_blank = !s_blink_visible;
            } else {
                s_blink_visible = true;
                s_blink_blank = false;
                need_blink_refresh = true;
            }
        } else if (s_enc_focus >= 0) {
            // Main screen: arrow-based (no blink), but still trigger
            // refresh so arrow is drawn on every frame
            s_blink_real = -1;
            s_blink_blank = false;
            need_blink_refresh = true;
        } else {
            s_blink_real = -1;
            s_blink_blank = false;
        }

        // ── Render ──
        if (s_screen == LCD_SCREEN_SETTINGS) {
            if (s_preset_state == STNG_PRESET_CONFIRMING) {
                lcd_render_preset_confirm();
            } else {
                lcd_render_settings();
            }
        } else if (ui_stub_is_dirty() || need_blink_refresh) {
            ui_stub_refresh_display();
        }
        // Encoder events are ISR-queued; poll often while turning so the
        // display tracks the knob. Idle stays at 4 Hz for I2C.
        vTaskDelay(pdMS_TO_TICKS(enc_activity ? 15 : 250));
    }
}

void display_hal_start_task(void) {
    xTaskCreatePinnedToCore(lcd_update_task, "lcd_task", 4096, NULL,
                            TASK_UI_PRIORITY, NULL, TASK_UI_CORE);
    ESP_LOGI(TAG, "LCD update task started");
}

#endif // HAS_CHAR_LCD
