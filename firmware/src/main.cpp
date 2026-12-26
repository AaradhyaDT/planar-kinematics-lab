// Yantra X — Autonomous Akhada (ESP32-S3 N16R8 Dual-Core Firmware)
// ZERO WIRELESS: Radio stacks disabled via sdkconfig.defaults; zero wireless headers.

#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <esp_task_wdt.h>
#include "pins.h"
#include "config_tuning.h"
#include "bsp_hal.h"
#include "fsm_core.h"

// ---- Shared Snapshots (Core 0 -> Core 1) ----
struct EdgeSnapshot {
    sumo::EdgeInput edge;
    uint16_t raw[6];
    uint32_t timestamp_ms;
};

struct ToFSnapshot {
    sumo::RawToFReading raw;
    uint32_t seq;
    uint32_t timestamp_ms;
};

static portMUX_TYPE g_snap_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t g_i2c_mux = nullptr;

static EdgeSnapshot g_edge = {};
static ToFSnapshot  g_tof  = {};

static volatile uint8_t  g_dip_bits        = 0b110; // Default: AUTO_SCAN (110)
static volatile bool     g_start_ir_mode   = false; // DIP4: 0=Manual, 1=IR Start/Stop
static volatile bool     g_start_requested = false;
static volatile bool     g_safety_stop     = false;
static volatile bool     g_reset_stop      = false;
static volatile uint32_t g_i2c_recoveries  = 0;
static volatile bool     g_tof_init_ok     = true;
static volatile bool     g_low_battery     = false;
static volatile uint32_t g_vbat_mv         = 0;

static volatile sumo::State g_fsm_state_mirror = sumo::State::WAIT_START;
static volatile bool        g_countdown_mirror = false;

static VL53L0X g_tof_dev[sumo::TOF_COUNT];
static const int g_edge_pins[6] = {
    PIN_EDGE_FL, PIN_EDGE_FR, PIN_EDGE_ML,
    PIN_EDGE_MR, PIN_EDGE_BL, PIN_EDGE_BR
};
static int g_edge_thresh[6] = {2000, 2000, 2000, 2000, 2000, 2000};

static int16_t g_cur_l = 0;
static int16_t g_cur_r = 0;
static sumo::SumoFSM g_fsm;

// ---- Motor Helpers (20 kHz LEDC via 74HCT244 3.3V -> 5V buffer) ----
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
    g_cur_l = 0;
    g_cur_r = 0;
}

static void motorsCoastOff() {
    digitalWrite(PIN_MOT_EN, LOW);
    ledcWrite(0, 0); ledcWrite(1, 0);
    ledcWrite(2, 0); ledcWrite(3, 0);
    g_cur_l = 0;
    g_cur_r = 0;
}

static int16_t slewStep(int16_t cur, int16_t tgt) {
    // Asymmetric ramp: smooth accel (+12%/5 ms), instant brake/reverse
    if (tgt == 0 || (tgt > 0 && cur < 0) || (tgt < 0 && cur > 0)) return tgt;
    if (abs(tgt) < abs(cur)) return tgt;
    int16_t d = tgt - cur;
    if (d >  SLEW_ACCEL_STEP) return cur + SLEW_ACCEL_STEP;
    if (d < -SLEW_ACCEL_STEP) return cur - SLEW_ACCEL_STEP;
    return tgt;
}

static void motorsApply(const sumo::MotorCmd& cmd) {
    if (!cmd.enable) {
        motorsCoastOff();
        return;
    }
    if (cmd.brake) {
        motorsBrake();
        return;
    }
    int16_t tl = static_cast<int16_t>(constrain(cmd.left_pct, -100, 100)) * PWM_MAX / 100;
    int16_t tr = static_cast<int16_t>(constrain(cmd.right_pct, -100, 100)) * PWM_MAX / 100;
    g_cur_l = slewStep(g_cur_l, tl);
    g_cur_r = slewStep(g_cur_r, tr);
    digitalWrite(PIN_MOT_EN, HIGH);

    ledcWrite(0, g_cur_l > 0 ?  g_cur_l : 0);
    ledcWrite(1, g_cur_l < 0 ? -g_cur_l : 0);
    ledcWrite(2, g_cur_r > 0 ?  g_cur_r : 0);
    ledcWrite(3, g_cur_r < 0 ? -g_cur_r : 0);
}

// ---- PCF8574 DIP Reader (active-LOW, caller holds g_i2c_mux) ----
static uint8_t readPCF8574Locked() {
    Wire.requestFrom(I2C_ADDR_PCF8574, static_cast<uint8_t>(1));
    if (Wire.available()) {
        return static_cast<uint8_t>(~Wire.read() & 0x0F);
    }
    return 0b0110; // Fallback: AUTO_SCAN, manual button
}

// ---- Runtime I2C 9-Clock SCL Bus-Hang Recovery (Core 0 only) ----
static void i2cBusRecover9Clocks() {
    Wire.end();

    pinMode(PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(10);

    // Clock SCL up to 9 times until stuck slave releases SDA HIGH
    for (int clk = 0; clk < 9; clk++) {
        digitalWrite(PIN_I2C_SCL, LOW);
        delayMicroseconds(5);
        digitalWrite(PIN_I2C_SCL, HIGH);
        delayMicroseconds(5);
        if (digitalRead(PIN_I2C_SDA) == HIGH) {
            break;
        }
    }

    // Emit manual I2C STOP condition: SDA LOW -> SCL HIGH -> SDA HIGH
    pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_I2C_SDA, LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(5);
    digitalWrite(PIN_I2C_SDA, HIGH);
    delayMicroseconds(10);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
}

// ---- Single-Channel VL53L0X XSHUT Re-Init (Core 0 only) ----
static bool reinitToFChannel(int ch) {
    if (ch < 0 || ch >= sumo::TOF_COUNT) return false;
    pinMode(PIN_TOF_XSHUT[ch], OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_TOF_XSHUT[ch], LOW);
    vTaskDelay(pdMS_TO_TICKS(10));
    digitalWrite(PIN_TOF_XSHUT[ch], HIGH); // Hi-Z, pulled up to 2.8 V by breakout
    vTaskDelay(pdMS_TO_TICKS(5));

    g_tof_dev[ch].setBus(&Wire);
    g_tof_dev[ch].setTimeout(TOF_BUS_TIMEOUT_MS);
    if (!g_tof_dev[ch].init()) {
        return false;
    }
    g_tof_dev[ch].setAddress(TOF_BASE_ADDR + ch);
    g_tof_dev[ch].setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
    g_tof_dev[ch].startContinuous(0);
    return true;
}

// ---- 5x VL53L0X Open-Drain XSHUT Boot Sequencing ----
static bool initToFArray() {
    for (int i = 0; i < sumo::TOF_COUNT; i++) {
        pinMode(PIN_TOF_XSHUT[i], OUTPUT_OPEN_DRAIN);
        digitalWrite(PIN_TOF_XSHUT[i], LOW);
    }
    delay(10);

    bool ok_all = true;
    for (int i = 0; i < sumo::TOF_COUNT; i++) {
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

// ---- Core 0: 1 kHz TCRT5000 ADC1 Polling + 3-of-3 Debounce ----
static void tcrtTask(void*) {
    int white_cnt[6] = {};
    int black_cnt[6] = {};
    bool state[6] = {};
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        uint16_t raw[6];
        for (int ch = 0; ch < 6; ch++) {
            raw[ch] = static_cast<uint16_t>(analogRead(g_edge_pins[ch]));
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
        g_edge.edge.fl = state[0]; g_edge.edge.fr = state[1];
        g_edge.edge.ml = state[2]; g_edge.edge.mr = state[3];
        g_edge.edge.bl = state[4]; g_edge.edge.br = state[5];
        for (int i = 0; i < 6; i++) g_edge.raw[i] = raw[i];
        g_edge.timestamp_ms = millis();
        portEXIT_CRITICAL(&g_snap_mux);

        vTaskDelayUntil(&last, pdMS_TO_TICKS(TCRT_PERIOD_MS));
    }
}

// ---- Core 0: ~50 Hz VL53L0X Polling + Non-Blocking I2C Bus Recovery ----
static void tofTask(void*) {
    uint32_t last_ok_ms[sumo::TOF_COUNT];
    uint32_t now0 = millis();
    for (int i = 0; i < sumo::TOF_COUNT; i++) last_ok_ms[i] = now0;
    uint32_t seq = 0;

    for (;;) {
        sumo::RawToFReading reading = {};
        int hung_ch = -1;
        uint32_t now = millis();

        if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(30)) == pdTRUE) {
            for (int i = 0; i < sumo::TOF_COUNT; i++) {
                uint16_t mm = g_tof_dev[i].readRangeContinuousMillimeters();
                bool to = g_tof_dev[i].timeoutOccurred();
                reading.timeout[i] = to;
                if (!to) {
                    last_ok_ms[i] = now;
                    // Pololu VL53L0X reports >= 8190 on out-of-range / SPAD phase fail
                    if (mm >= 8190) {
                        reading.saturated[i] = true;
                        reading.dist_mm[i]   = 0;
                    } else {
                        reading.saturated[i] = (mm < sumo::TOF_SAT_MIN_MM);
                        reading.dist_mm[i]   = mm;
                    }
                } else {
                    reading.dist_mm[i] = sumo::TOF_INVALID_MM;
                    if (hung_ch < 0 && (now - last_ok_ms[i] > TOF_BUS_TIMEOUT_MS)) {
                        hung_ch = i;
                    }
                }
            }

            // Runtime I2C 9-clock SCL recovery + XSHUT channel re-init (Core 0 only;
            // Core 1 FSM & EDGE_ESCAPE continue running uninterrupted at 200 Hz).
            if (hung_ch >= 0) {
                g_i2c_recoveries++;
                i2cBusRecover9Clocks();
                if (!reinitToFChannel(hung_ch)) {
                    initToFArray();
                }
                uint32_t t_rec = millis();
                for (int i = 0; i < sumo::TOF_COUNT; i++) last_ok_ms[i] = t_rec;
            }
            xSemaphoreGive(g_i2c_mux);
        }

        portENTER_CRITICAL(&g_snap_mux);
        g_tof.raw          = reading;
        g_tof.seq          = ++seq;
        g_tof.timestamp_ms = millis();
        portEXIT_CRITICAL(&g_snap_mux);

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// ---- Core 0: Start Button / PIN_IR_RX Start & STOP / Status UI ----
static void startUiTask(void*) {
    bool ir_armed = false;
    uint8_t ir_high_cnt = 0;
    uint8_t ir_low_cnt  = 0;

    for (;;) {
        sumo::State st = g_fsm_state_mirror;

        // Read PCF8574 DIP switches while idle or in bench diagnostics
        if (st == sumo::State::WAIT_START || st == sumo::State::BENCH_DIAG) {
            if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
                uint8_t dip = readPCF8574Locked();
                xSemaphoreGive(g_i2c_mux);
                g_dip_bits      = dip & 0x07;
                g_start_ir_mode = (dip & 0x08) != 0;
            }
        }

        if (g_start_ir_mode) {
            // Mode B: External IR Start/Stop Module (JSumo MicroStart / demodulator on PIN_IR_RX)
            // HIGH = START, falling LOW during active match = immediate P0 SAFETY_STOP
            bool ir_high = (digitalRead(PIN_IR_RX) == HIGH);
            if (ir_high) {
                ir_low_cnt = 0;
                if (ir_high_cnt < 5) ir_high_cnt++;
            } else {
                ir_high_cnt = 0;
                if (ir_low_cnt < 5) ir_low_cnt++;
            }

            if (st == sumo::State::WAIT_START && ir_high_cnt >= 2) {
                ir_armed = true;
                g_safety_stop = false;
                g_start_requested = true;
            } else if (ir_armed && ir_low_cnt >= 2 &&
                       st != sumo::State::WAIT_START && st != sumo::State::BENCH_DIAG) {
                // Referee IR STOP -> immediate P0 SAFETY_STOP
                g_safety_stop = true;
                ir_armed = false;
            }
        } else {
            // Mode A: Manual tactile start button (active-LOW with 50 ms debounce)
            if (st == sumo::State::WAIT_START && digitalRead(PIN_START_BTN) == LOW) {
                vTaskDelay(pdMS_TO_TICKS(50));
                if (digitalRead(PIN_START_BTN) == LOW) {
                    g_start_requested = true;
                }
            }
        }

        // Allow manual button hold (200 ms) to clear SAFETY_STOP back to WAIT_START
        if (st == sumo::State::SAFETY_STOP && digitalRead(PIN_START_BTN) == LOW) {
            vTaskDelay(pdMS_TO_TICKS(200));
            if (digitalRead(PIN_START_BTN) == LOW) {
                g_safety_stop = false;
                g_reset_stop = true;
            }
        }

        // Sample 3S LiPo divider (ignore < 1000 mV when USB-powered without battery)
        uint32_t vbat_mv = bsp::vbatAdcToMv(static_cast<uint16_t>(analogRead(PIN_VBAT_SENSE)));
        g_vbat_mv = vbat_mv;
        g_low_battery = (vbat_mv >= 1000u && vbat_mv < bsp::ACTIVE_PROFILE.vbat_warn_mv);

        // Non-blocking status LED & buzzer fault-code driver via BSP HAL
        bsp::FaultCode fault = bsp::selectFaultCode(
            st == sumo::State::SAFETY_STOP,
            !g_tof_init_ok,
            g_low_battery,
            g_i2c_recoveries > 0,
            st == sumo::State::BENCH_DIAG,
            g_countdown_mirror);
        bsp::DiagSignal sig = bsp::diagOutput(fault, millis());
        digitalWrite(PIN_STATUS_LED, sig.led_on ? HIGH : LOW);
        digitalWrite(PIN_BUZZER, sig.buzzer_on ? HIGH : LOW);

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ---- Core 1: 200 Hz Deterministic Priority FSM ----
static void fsmMotorTask(void*) {
    esp_task_wdt_add(NULL);
    TickType_t last = xTaskGetTickCount();
    uint32_t last_tof_seq = 0;
    uint32_t last_diag_ms = 0;

    g_fsm.reset(millis());

    for (;;) {
        esp_task_wdt_reset();
        uint32_t now = millis();

        EdgeSnapshot edge_snap;
        ToFSnapshot  tof_snap;
        portENTER_CRITICAL(&g_snap_mux);
        edge_snap = g_edge;
        tof_snap  = g_tof;
        portEXIT_CRITICAL(&g_snap_mux);

        sumo::FsmInput in = {};
        in.now_ms        = now;
        in.edge          = edge_snap.edge;
        in.raw_tof       = tof_snap.raw;
        in.tof_updated   = (tof_snap.seq != last_tof_seq);
        last_tof_seq     = tof_snap.seq;
        in.dip_bits      = g_dip_bits;
        in.start_trigger = g_start_requested;
        in.safety_stop   = g_safety_stop;
        in.reset_stop    = g_reset_stop;

        if (g_start_requested) g_start_requested = false;
        if (g_reset_stop)      g_reset_stop = false;

        sumo::MotorCmd cmd = g_fsm.tick(in);
        motorsApply(cmd);

        sumo::State cur_state = g_fsm.state();
        g_fsm_state_mirror = cur_state;
        g_countdown_mirror = g_fsm.countdownActive();

        // DIP 111 BENCH_DIAG CSV telemetry (motors guaranteed OFF by FSM)
        if (cur_state == sumo::State::BENCH_DIAG && (now - last_diag_ms >= 200)) {
            const sumo::FusedToF& f = g_fsm.lastToF();
            bsp::FaultCode fault = bsp::selectFaultCode(
                g_safety_stop, !g_tof_init_ok, g_low_battery,
                g_i2c_recoveries > 0, true, false);
            Serial.printf("PROFILE=%s,FAULT=%u,VBAT=%lu,DIP=%u,TOF=%u,%u,%u,%u,%u,TCRT=%u,%u,%u,%u,%u,%u,I2C_REC=%lu\n",
                bsp::ACTIVE_PROFILE.name,
                static_cast<unsigned>(fault),
                static_cast<unsigned long>(g_vbat_mv),
                static_cast<unsigned>(g_dip_bits),
                f.dist_mm[0], f.dist_mm[1], f.dist_mm[2], f.dist_mm[3], f.dist_mm[4],
                edge_snap.raw[0], edge_snap.raw[1], edge_snap.raw[2],
                edge_snap.raw[3], edge_snap.raw[4], edge_snap.raw[5],
                static_cast<unsigned long>(g_i2c_recoveries));
            last_diag_ms = now;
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
    digitalWrite(PIN_BUZZER, LOW);

    g_i2c_mux = xSemaphoreCreateMutex();

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    calibrateEdges();
    g_tof_init_ok = initToFArray();

    esp_task_wdt_init(WDT_TIMEOUT_MS / 1000 + 1, true);

    xTaskCreatePinnedToCore(tcrtTask,     "TCRT", 2048, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(tofTask,      "ToF",  4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(startUiTask,  "UI",   2048, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(fsmMotorTask, "FSM",  4096, NULL, 5, NULL, 1);
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}
