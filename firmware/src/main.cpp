// Yantra X — Autonomous Akhada (ESP32-S3 N16R8 Dual-Core Firmware Skeleton)
// ZERO WIRELESS: No WiFi.h / esp_wifi.h / esp_now.h / BLEDevice.h included.

#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <esp_task_wdt.h>
#include "pins.h"
#include "config_tuning.h"

// ---- Shared Snapshots (Core 0 -> Core 1) ----
struct EdgeSnapshot {
    bool fl, fr, ml, mr, bl, br;
    uint16_t raw[6];
    uint32_t timestamp_ms;
};

struct ToFSnapshot {
    uint16_t dist_mm[5]; // [0]=0, [1]=-26, [2]=+26, [3]=-65, [4]=+65 deg
    bool valid[5];
    uint32_t timestamp_ms;
};

static portMUX_TYPE g_snap_mux = portMUX_INITIALIZER_UNLOCKED;
static EdgeSnapshot g_edge = {};
static ToFSnapshot  g_tof  = {};
static volatile uint8_t g_dip_bits = 0b110; // Default: AUTO_SCAN (110)
static volatile bool g_start_ir_mode = false;
static volatile bool g_start_requested = false;

static VL53L0X g_tof_dev[5];
static int g_edge_pins[6] = {
    PIN_EDGE_FL, PIN_EDGE_FR, PIN_EDGE_ML,
    PIN_EDGE_MR, PIN_EDGE_BL, PIN_EDGE_BR
};
static int g_edge_thresh[6] = {2000, 2000, 2000, 2000, 2000, 2000};

// ---- FSM States (P0..P8 Priority Stack) ----
enum class State : uint8_t {
    SAFETY_STOP = 0,
    EDGE_ESCAPE,
    UNDER_PUSH_ESCAPE,
    STALL_DEADLOCK_BREAK,
    WAIT_START,
    BENCH_DIAG,
    OPENING_GAMBIT,
    PUSH_RAM,
    TRACK_AND_ALIGN,
    SEARCH
};

static State    g_state = State::WAIT_START;
static uint32_t g_state_enter_ms = 0;
static uint32_t g_match_start_ms = 0;
static uint32_t g_countdown_start_ms = 0;
static bool     g_countdown_active = false;
static uint32_t g_post_edge_until_ms = 0;
static uint32_t g_last_seen_ms = 0;
static int8_t   g_last_seen_dir = 1;
static int16_t  g_cur_l = 0, g_cur_r = 0;

// ---- Motor Helpers (20 kHz LEDC via 74HCT244 buffer) ----
static void motorsInit() {
    pinMode(PIN_MOT_EN, OUTPUT);
    digitalWrite(PIN_MOT_EN, LOW); // Safe OFF on boot

    ledcSetup(0, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(1, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(2, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(3, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(PIN_L_RPWM, 0);
    ledcAttachPin(PIN_L_LPWM, 1);
    ledcAttachPin(PIN_R_RPWM, 2);
    ledcAttachPin(PIN_R_LPWM, 3);
    ledcWrite(0, 0); ledcWrite(1, 0);
    ledcWrite(2, 0); ledcWrite(3, 0);
}

static void motorsBrake() {
    // Active short-brake: EN=HIGH, RPWM=0, LPWM=0
    digitalWrite(PIN_MOT_EN, HIGH);
    ledcWrite(0, 0); ledcWrite(1, 0);
    ledcWrite(2, 0); ledcWrite(3, 0);
    g_cur_l = 0; g_cur_r = 0;
}

static void motorsCoastOff() {
    digitalWrite(PIN_MOT_EN, LOW);
    ledcWrite(0, 0); ledcWrite(1, 0);
    ledcWrite(2, 0); ledcWrite(3, 0);
    g_cur_l = 0; g_cur_r = 0;
}

static int16_t slewStep(int16_t cur, int16_t tgt) {
    // Asymmetric ramp: smooth accel, instant brake/reverse
    if (tgt == 0 || (tgt > 0 && cur < 0) || (tgt < 0 && cur > 0)) return tgt;
    if (abs(tgt) < abs(cur)) return tgt;
    int16_t d = tgt - cur;
    if (d >  SLEW_ACCEL_STEP) return cur + SLEW_ACCEL_STEP;
    if (d < -SLEW_ACCEL_STEP) return cur - SLEW_ACCEL_STEP;
    return tgt;
}

static void motorsDrivePct(int8_t l_pct, int8_t r_pct) {
    int16_t tl = (int16_t)constrain(l_pct, -100, 100) * PWM_MAX / 100;
    int16_t tr = (int16_t)constrain(r_pct, -100, 100) * PWM_MAX / 100;
    g_cur_l = slewStep(g_cur_l, tl);
    g_cur_r = slewStep(g_cur_r, tr);
    digitalWrite(PIN_MOT_EN, HIGH);

    ledcWrite(0, g_cur_l > 0 ?  g_cur_l : 0);
    ledcWrite(1, g_cur_l < 0 ? -g_cur_l : 0);
    ledcWrite(2, g_cur_r > 0 ?  g_cur_r : 0);
    ledcWrite(3, g_cur_r < 0 ? -g_cur_r : 0);
}

// ---- PCF8574 DIP Reader (active-LOW) ----
static uint8_t readPCF8574() {
    Wire.requestFrom(I2C_ADDR_PCF8574, (uint8_t)1);
    if (Wire.available()) return (uint8_t)(~Wire.read() & 0x0F);
    return 0b0110; // Fallback: AUTO_SCAN, manual button
}

// ---- 5x VL53L0X Open-Drain XSHUT Boot Sequencing ----
static bool initToFArray() {
    for (int i = 0; i < 5; i++) {
        pinMode(PIN_TOF_XSHUT[i], OUTPUT_OPEN_DRAIN);
        digitalWrite(PIN_TOF_XSHUT[i], LOW);
    }
    delay(10);

    bool ok_all = true;
    for (int i = 0; i < 5; i++) {
        digitalWrite(PIN_TOF_XSHUT[i], HIGH); // Hi-Z, pulled up to 2.8 V by breakout
        delay(5);
        g_tof_dev[i].setBus(&Wire);
        g_tof_dev[i].setTimeout(TOF_BUS_TIMEOUT_MS);
        if (!g_tof_dev[i].init()) {
            ok_all = false;
            continue;
        }
        g_tof_dev[i].setAddress(TOF_BASE_ADDR + i);
        g_tof_dev[i].setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
        g_tof_dev[i].startContinuous(0);
    }
    return ok_all;
}

static void calibrateEdges() {
    for (int ch = 0; ch < 6; ch++) {
        int32_t sum = 0;
        for (int n = 0; n < EDGE_CAL_SAMPLES; n++) {
            sum += analogRead(g_edge_pins[ch]);
            delay(1);
        }
        int mean = sum / EDGE_CAL_SAMPLES;
        // Adjust polarity if white reads higher on your TCRT5000 breakout
        g_edge_thresh[ch] = constrain(mean - EDGE_DELTA_OFFSET, 100, 3995);
    }
}

// ---- Core 0: 1 kHz TCRT5000 ADC1 Polling + Debounce ----
static void tcrtTask(void*) {
    int white_cnt[6] = {}, black_cnt[6] = {};
    bool state[6] = {};
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        uint16_t raw[6];
        for (int ch = 0; ch < 6; ch++) {
            raw[ch] = analogRead(g_edge_pins[ch]);
            bool is_white = raw[ch] < g_edge_thresh[ch];
            if (is_white) {
                black_cnt[ch] = 0;
                if (++white_cnt[ch] >= EDGE_WHITE_DEBOUNCE) state[ch] = true;
            } else {
                white_cnt[ch] = 0;
                if (++black_cnt[ch] >= EDGE_BLACK_DEBOUNCE) state[ch] = false;
            }
        }
        portENTER_CRITICAL(&g_snap_mux);
        g_edge.fl = state[0]; g_edge.fr = state[1];
        g_edge.ml = state[2]; g_edge.mr = state[3];
        g_edge.bl = state[4]; g_edge.br = state[5];
        for (int i = 0; i < 6; i++) g_edge.raw[i] = raw[i];
        g_edge.timestamp_ms = millis();
        portEXIT_CRITICAL(&g_snap_mux);

        vTaskDelayUntil(&last, pdMS_TO_TICKS(TCRT_PERIOD_MS));
    }
}

// ---- Core 0: ~50 Hz VL53L0X ToF Polling ----
static void tofTask(void*) {
    for (;;) {
        uint16_t d[5];
        bool v[5];
        for (int i = 0; i < 5; i++) {
            uint16_t mm = g_tof_dev[i].readRangeContinuousMillimeters();
            bool to = g_tof_dev[i].timeoutOccurred();
            v[i] = !to && mm > 0 && mm < 1900;
            d[i] = v[i] ? mm : 2000;
        }
        portENTER_CRITICAL(&g_snap_mux);
        for (int i = 0; i < 5; i++) { g_tof.dist_mm[i] = d[i]; g_tof.valid[i] = v[i]; }
        g_tof.timestamp_ms = millis();
        portEXIT_CRITICAL(&g_snap_mux);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// ---- Core 0: Start Button / IR / Status UI ----
static void startUiTask(void*) {
    for (;;) {
        if (g_state == State::WAIT_START) {
            uint8_t dip = readPCF8574();
            g_dip_bits = dip & 0x07;
            g_start_ir_mode = (dip & 0x08) != 0;
            if (!g_start_ir_mode && digitalRead(PIN_START_BTN) == LOW) {
                delay(50);
                if (digitalRead(PIN_START_BTN) == LOW) g_start_requested = true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static void enterState(State s, uint32_t now) {
    g_state = s;
    g_state_enter_ms = now;
}

// ---- Core 1: 200 Hz Deterministic Priority FSM ----
static void fsmMotorTask(void*) {
    esp_task_wdt_add(NULL);
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        esp_task_wdt_reset();
        uint32_t now = millis();

        EdgeSnapshot edge;
        ToFSnapshot  tof;
        portENTER_CRITICAL(&g_snap_mux);
        edge = g_edge;
        tof  = g_tof;
        portEXIT_CRITICAL(&g_snap_mux);

        uint16_t gate_mm = (now < g_post_edge_until_ms) ? TOF_GATE_POST_EDGE_MM : TOF_GATE_NORMAL_MM;
        uint16_t best_mm = 2000;
        int best_idx = -1;
        for (int i = 0; i < 5; i++) {
            if (tof.valid[i] && tof.dist_mm[i] <= gate_mm && tof.dist_mm[i] < best_mm) {
                best_mm = tof.dist_mm[i];
                best_idx = i;
            }
        }
        if (best_idx >= 0) {
            g_last_seen_ms = now;
            if (TOF_ANGLE_DEG[best_idx] != 0.0f) {
                g_last_seen_dir = (TOF_ANGLE_DEG[best_idx] > 0.0f) ? 1 : -1;
            }
        }

        bool front_edge = edge.fl || edge.fr || edge.ml || edge.mr;
        bool rear_edge  = edge.bl || edge.br;
        bool front_close = (tof.valid[0] && tof.dist_mm[0] <= TOF_UNDER_PUSH_MM) ||
                           (tof.valid[1] && tof.dist_mm[1] <= TOF_UNDER_PUSH_MM) ||
                           (tof.valid[2] && tof.dist_mm[2] <= TOF_UNDER_PUSH_MM);

        // P1 / P2 Preemption (active match states only)
        bool in_match = (g_state != State::WAIT_START && g_state != State::BENCH_DIAG &&
                         g_state != State::SAFETY_STOP);
        if (in_match && rear_edge && front_close && g_state != State::UNDER_PUSH_ESCAPE) {
            enterState(State::UNDER_PUSH_ESCAPE, now);
        } else if (in_match && front_edge && g_state != State::EDGE_ESCAPE &&
                   g_state != State::UNDER_PUSH_ESCAPE) {
            enterState(State::EDGE_ESCAPE, now);
        }

        uint32_t dt = now - g_state_enter_ms;
        switch (g_state) {
            case State::SAFETY_STOP:
                motorsCoastOff();
                break;

            case State::WAIT_START:
                motorsCoastOff();
                if (g_dip_bits == 0b111) {
                    g_countdown_active = false;
                    enterState(State::BENCH_DIAG, now);
                } else if (g_start_requested && !g_countdown_active) {
                    g_start_requested = false;
                    g_countdown_active = true;
                    g_countdown_start_ms = now;
                } else if (g_countdown_active && (now - g_countdown_start_ms >= START_COUNTDOWN_MS)) {
                    g_countdown_active = false;
                    g_match_start_ms = now;
                    enterState(State::OPENING_GAMBIT, now);
                }
                break;

            case State::BENCH_DIAG:
                motorsCoastOff();
                if (dt > 200) {
                    Serial.printf("DIP=%u,TOF=%u,%u,%u,%u,%u,TCRT=%u,%u,%u,%u,%u,%u\n",
                        g_dip_bits,
                        tof.dist_mm[0], tof.dist_mm[1], tof.dist_mm[2], tof.dist_mm[3], tof.dist_mm[4],
                        edge.raw[0], edge.raw[1], edge.raw[2], edge.raw[3], edge.raw[4], edge.raw[5]);
                    g_state_enter_ms = now;
                }
                break;

            case State::OPENING_GAMBIT:
                // Implement DIP 000..110 gambits per docs/strategy-fsm.md §3
                if (best_idx >= 0 && dt >= 60) {
                    enterState(State::TRACK_AND_ALIGN, now);
                } else if (dt >= 250) {
                    enterState(State::SEARCH, now);
                } else if (g_dip_bits == 0b000) {
                    motorsDrivePct(-90, 90);
                } else if (g_dip_bits == 0b001) {
                    motorsDrivePct(90, -90);
                } else {
                    motorsDrivePct(70, 70);
                }
                break;

            case State::EDGE_ESCAPE:
                if (dt < EDGE_BRAKE_MS) {
                    motorsBrake();
                } else if (dt < EDGE_BRAKE_MS + EDGE_REVERSE_MS) {
                    motorsDrivePct(-80, -80);
                } else if (dt < EDGE_BRAKE_MS + EDGE_REVERSE_MS + EDGE_SPIN_MS) {
                    motorsDrivePct(85, -85);
                } else {
                    g_post_edge_until_ms = now + POST_EDGE_GATE_MS;
                    enterState(State::SEARCH, now);
                }
                break;

            case State::UNDER_PUSH_ESCAPE:
                if (dt < UNDER_PUSH_PEEL_MS) {
                    motorsDrivePct(edge.br ? -30 : 100, edge.br ? 100 : -30);
                } else if (dt < UNDER_PUSH_PEEL_MS + UNDER_PUSH_ARC_MS) {
                    motorsDrivePct(95, 55);
                } else {
                    enterState(State::SEARCH, now);
                }
                break;

            case State::STALL_DEADLOCK_BREAK:
                if (dt < STALL_BACK_MS) {
                    motorsDrivePct(-85, -85);
                } else if (dt < STALL_BACK_MS + STALL_CUT_MS) {
                    motorsDrivePct(85 * g_last_seen_dir, -85 * g_last_seen_dir);
                } else if (dt < STALL_BACK_MS + STALL_CUT_MS + STALL_SURGE_MS) {
                    motorsDrivePct(90, 65);
                } else {
                    enterState(State::SEARCH, now);
                }
                break;

            case State::PUSH_RAM:
                motorsDrivePct(100, 100);
                if (dt >= STALL_TRIGGER_MS) {
                    enterState(State::STALL_DEADLOCK_BREAK, now);
                } else if (now - g_last_seen_ms > 150) {
                    enterState(State::TRACK_AND_ALIGN, now);
                }
                break;

            case State::TRACK_AND_ALIGN:
                if (best_idx == 0 && best_mm <= TOF_CLOSE_RAM_MM) {
                    enterState(State::PUSH_RAM, now);
                } else if (now - g_last_seen_ms > TARGET_LOST_MS) {
                    enterState(State::SEARCH, now);
                } else if (best_idx >= 0) {
                    int8_t turn = (int8_t)constrain((int)(TOF_ANGLE_DEG[best_idx] * 1.1f), -70, 70);
                    motorsDrivePct(70 + turn, 70 - turn);
                }
                break;

            case State::SEARCH:
                if (best_idx >= 0) {
                    enterState(State::TRACK_AND_ALIGN, now);
                } else {
                    motorsDrivePct(55 * g_last_seen_dir, -55 * g_last_seen_dir);
                }
                break;
        }

        vTaskDelayUntil(&last, pdMS_TO_TICKS(FSM_PERIOD_MS));
    }
}

void setup() {
    Serial.begin(115200);
    motorsInit();

    pinMode(PIN_START_BTN, INPUT_PULLUP);
    pinMode(PIN_IR_RX, INPUT);
    pinMode(PIN_STATUS_LED, OUTPUT);
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_STATUS_LED, HIGH); // Solid ON = autonomous / radio-off

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    calibrateEdges();
    initToFArray();

    esp_task_wdt_init(WDT_TIMEOUT_MS / 1000 + 1, true);

    xTaskCreatePinnedToCore(tcrtTask,     "TCRT",  2048, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(tofTask,      "ToF",   4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(startUiTask,  "UI",    2048, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(fsmMotorTask, "FSM",   4096, NULL, 5, NULL, 1);
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
