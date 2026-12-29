#pragma once
/**
 * ESPHome External Component: Landis+Gyr T330 / Ultraheat Heat Meter
 * ====================================================================
 * Board:    ESP32S3 (WiFi)
 * UART:     UART2, TX/RX configurable via YAML
 *
 * Protokoll: M-Bus, 4-Sequenz-Handshake
 *   Seq1: Wake-up + Versionsanfrage   (2400 Baud)
 *   Seq2: Application Reset           (2400 Baud)
 *   Seq3: Slave-Auswahl               (2400 Baud)
 *   Seq4: Daten anfordern, zweiphasig lesen:
 *         Phase 1: 2400 Baud (800 ms)  -> Frame 0: stor=0 Aktualdaten
 *         Phase 2: 9600 Baud           -> Frames 1-27: Archive stor=1..25
 *
 * Architektur: FreeRTOS-Task auf Core 1 - ESPHome-Hauptloop (Core 1) wird
 *
 * Hintergrund zweiphasige Lektuere:
 *   Der T330 sendet die Aktualdaten (stor=0) bei 2400 Baud, wechselt dann
 *   selbst auf 9600 Baud fuer die Archivdaten. Ein Linux-UART-Treiber puffert
 *   Bytes unabhaengig vom eingestellten Baud (daher funktioniert das Perl-Skript
 *   mit 1500ms Verzoegerung). Die ESP32-UART-Hardware verwirft Bytes mit
 *   Framing-Fehlern sofort - deshalb ist Phase 1 bei 2400 Baud notwendig.
 */

#include "esphome/core/component.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/network/util.h"
#include "esphome/components/time/real_time_clock.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <cstring>
#include <vector>
#include <cmath>
#include <atomic>

namespace esphome {
namespace t330_meter {

static const char *const TAG = "t330";

#define T330_UART_PORT   UART_NUM_2
#define T330_RX_BUF_SIZE 8192

// ── Messwert-Container ────────────────────────────────────────────────────────
struct T330Data {
    float energy_kwh          = NAN;
    float volume_qm           = NAN;
    float power_w             = NAN;
    float volume_flow_qm_h    = NAN;
    float flow_temp_c         = NAN;
    float return_temp_c       = NAN;
    float temp_diff_k         = NAN;
    float operating_time_h    = NAN;
    float activity_duration_s = NAN;
    float seq1_attempts       = NAN;
    std::string fabrication_number;
    float extra[12] = {NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN, NAN};
    std::string extra_text[7];
};

// Zusatzwerte; die Reihenfolge muss zu EXTRA_SENSORS / EXTRA_TEXT_SENSORS in __init__.py passen
enum Extra {
    MAX_POWER, MAX_FLOW, MAX_FLOW_TEMP, MAX_RETURN_TEMP,
    PREV_ENERGY, PREV_VOLUME, PREV_ON_TIME, PREV_OPERATING_TIME,
    ON_TIME, AVERAGING_DURATION, ACCESS_NUMBER, STATUS_BYTE, EXTRA_COUNT
};
enum ExtraText {
    VERSION, MBUS_ADDRESS, METER_DATETIME, MAX_POWER_DATETIME, MAX_FLOW_DATETIME,
    MAX_FLOW_TEMP_DATETIME, MAX_RETURN_TEMP_DATETIME, EXTRA_TEXT_COUNT
};

// ─────────────────────────────────────────────────────────────────────────────
class T330Component : public PollingComponent {
 public:
    void set_tx_pin(int p) { tx_pin_ = p; }
    void set_rx_pin(int p) { rx_pin_ = p; }

    void set_energy_kwh_sensor(sensor::Sensor *s)           { energy_kwh_sensor_ = s; }
    void set_volume_qm_sensor(sensor::Sensor *s)            { volume_qm_sensor_ = s; }
    void set_power_w_sensor(sensor::Sensor *s)              { power_w_sensor_ = s; }
    void set_volume_flow_sensor(sensor::Sensor *s)          { volume_flow_sensor_ = s; }
    void set_flow_temp_sensor(sensor::Sensor *s)            { flow_temp_sensor_ = s; }
    void set_return_temp_sensor(sensor::Sensor *s)          { return_temp_sensor_ = s; }
    void set_temp_diff_sensor(sensor::Sensor *s)            { temp_diff_sensor_ = s; }
    void set_operating_time_sensor(sensor::Sensor *s)       { operating_time_sensor_ = s; }
    void set_activity_duration_sensor(sensor::Sensor *s)    { activity_duration_sensor_ = s; }
    void set_fabrication_sensor(text_sensor::TextSensor *s) { fabrication_sensor_ = s; }
    void set_last_read_sensor(text_sensor::TextSensor *s)    { last_read_sensor_ = s; }
    void set_read_status_sensor(text_sensor::TextSensor *s)  { read_status_sensor_ = s; }
    void set_seq1_attempts_sensor(sensor::Sensor *s)          { seq1_attempts_sensor_ = s; }
    void set_time(time::RealTimeClock *t)                    { time_ = t; }
    void set_extra_sensor(int i, sensor::Sensor *s)                  { extra_sensors_[i] = s; }
    void set_extra_text_sensor(int i, text_sensor::TextSensor *s)    { extra_text_sensors_[i] = s; }
    void set_dump_records(bool d)                                    { dump_records_ = d; }
    void set_max_failures(int n)                                     { max_failures_ = n; }

    // Sperre nach zu vielen Fehlversuchen aufheben und einmal ablesen
    void release_lock() {
        failures_ = 0;
        ESP_LOGI(TAG, "Ablesung freigegeben");
        update();
    }

    // Abfrageintervall zur Laufzeit aendern; der neue Takt beginnt nach einem vollen Intervall
    void change_interval(uint32_t ms) {
        if (ms == get_update_interval()) return;
        set_update_interval(ms);
        ESP_LOGI(TAG, "Abfrageintervall: %u min", (unsigned)(ms / 60000));
        if (started_) schedule_poller_();
    }

    float get_setup_priority() const override { return setup_priority::DATA; }

    void dump_config() override {
        ESP_LOGCONFIG(TAG, "T330 Heat Meter:");
        ESP_LOGCONFIG(TAG, "  TX Pin: GPIO%d", tx_pin_);
        ESP_LOGCONFIG(TAG, "  RX Pin: GPIO%d", rx_pin_);
    }

    void setup() override {
        ESP_LOGI(TAG, "Setup UART2: TX=GPIO%d RX=GPIO%d", tx_pin_, rx_pin_);
        trigger_sem_ = xSemaphoreCreateBinary();
        data_mutex_  = xSemaphoreCreateMutex();
        uart_init_(2400);
        // Der Poller startet erst nach der ersten Ablesung (loop), sobald das Netzwerk steht
        stop_poller();
        // Fehlversuche ueberleben Neustarts, sonst wuerde ein Neustart die Sperre aufheben
        pref_ = global_preferences->make_preference<int>(fnv1_hash("t330_failures"));
        int stored = 0;
        if (pref_.load(&stored)) failures_ = stored;
        saved_failures_ = failures_;
        if (locked_()) set_status_(locked_text_());
        // Task auf Core 1 (App-Core) starten, nicht Core 0 (WiFi-Core)!
        // WiFi-Interrupts auf Core 0 unterbrechen den UART-TX-Interrupt-Handler,
        // was Luecken im IR-Preamble erzeugt und die Aufweckenergie reduziert.
        // Dieser Effekt verschlechtert sich ueber Stunden, da WiFi-Hintergrund-
        // aktivitaet (Scanning, mDNS, Beacons) zunimmt.
        xTaskCreatePinnedToCore(meter_task_, "t330_task", 12288, this, 5, &task_handle_, 1);
        ESP_LOGI(TAG, "FreeRTOS task gestartet auf Core 1 (App-Core)");
    }

    void update() override {
        if (locked_()) {
            ESP_LOGW(TAG, "Ablesung gesperrt, Freigabe noetig");
            set_status_(locked_text_());
            return;
        }
        ESP_LOGI(TAG, "Triggering read cycle");
        xSemaphoreGive(trigger_sem_);
    }

    void loop() override {
        if (!started_ && network::is_connected()) {
            started_ = true;
            ESP_LOGI(TAG, "Netzwerk steht - erste Ablesung");
            update();
            schedule_poller_();
        }
        if (failures_ != saved_failures_) {
            saved_failures_ = failures_;
            pref_.save(&saved_failures_);
            global_preferences->sync();
        }

        // Status publizieren (nach jedem Leseversuch, auch bei Fehler)
        if (status_ready_) {
            std::string st;
            if (xSemaphoreTake(data_mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
                st = pending_status_;
                status_ready_ = false;
                xSemaphoreGive(data_mutex_);
            }
            if (read_status_sensor_ && !st.empty()) {
                read_status_sensor_->publish_state(st);
                ESP_LOGI(TAG, "Lesestatus: %s", st.c_str());
            }
        }

        // Messdaten/Diagnostik publizieren (bei Erfolg alle Werte, bei Totalausfall nur seq1_attempts)
        if (!data_ready_) return;
        T330Data d;
        if (xSemaphoreTake(data_mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
            d = pending_data_;
            data_ready_ = false;
            xSemaphoreGive(data_mutex_);
        } else {
            return;
        }
        publish_(d);
        ESP_LOGI(TAG, "Data published to Home Assistant");
    }

 private:
    bool                started_        = false;
    int                 max_failures_   = 10;
    std::atomic<int>    failures_{0};
    int                 saved_failures_ = 0;
    ESPPreferenceObject pref_;

    bool locked_() const { return failures_ >= max_failures_; }

    std::string locked_text_() const {
        char msg[64];
        snprintf(msg, sizeof(msg), "GESPERRT nach %d Fehlversuchen - Freigabe noetig", max_failures_);
        return msg;
    }

    // start_poller() liest schon nach wenigen Sekunden, darum erst nach einem Intervall starten
    void schedule_poller_() {
        stop_poller();
        this->set_timeout("t330_poll", get_update_interval(), [this]() { this->start_poller(); });
    }

    int  tx_pin_         = 4;
    int  rx_pin_         = 36;
    bool uart_installed_ = false;

    TaskHandle_t      task_handle_  = nullptr;
    SemaphoreHandle_t trigger_sem_  = nullptr;
    SemaphoreHandle_t data_mutex_   = nullptr;
    std::atomic<bool> data_ready_{false};
    std::atomic<bool> status_ready_{false};
    T330Data          pending_data_;
    sensor::Sensor          *extra_sensors_[EXTRA_COUNT]           = {};
    text_sensor::TextSensor *extra_text_sensors_[EXTRA_TEXT_COUNT] = {};
    bool              dump_records_ = false;
    std::string       version_;
    std::string       pending_status_;

    sensor::Sensor          *energy_kwh_sensor_        = nullptr;
    sensor::Sensor          *volume_qm_sensor_         = nullptr;
    sensor::Sensor          *power_w_sensor_           = nullptr;
    sensor::Sensor          *volume_flow_sensor_       = nullptr;
    sensor::Sensor          *flow_temp_sensor_         = nullptr;
    sensor::Sensor          *return_temp_sensor_       = nullptr;
    sensor::Sensor          *temp_diff_sensor_         = nullptr;
    sensor::Sensor          *operating_time_sensor_    = nullptr;
    sensor::Sensor          *activity_duration_sensor_ = nullptr;
    sensor::Sensor          *seq1_attempts_sensor_     = nullptr;
    text_sensor::TextSensor *fabrication_sensor_       = nullptr;
    text_sensor::TextSensor *last_read_sensor_          = nullptr;
    text_sensor::TextSensor *read_status_sensor_        = nullptr;
    time::RealTimeClock     *time_                      = nullptr;

    static void meter_task_(void *param) {
        static_cast<T330Component *>(param)->task_loop_();
    }

    void task_loop_() {
        for (;;) {
            xSemaphoreTake(trigger_sem_, portMAX_DELAY);
            if (!network::is_connected()) {
                set_status_("FEHLER: Netzwerk nicht verbunden");
                ESP_LOGW(TAG, "Netzwerk nicht verbunden - Abfrage uebersprungen");
                continue;
            }
            if (locked_()) continue;
            ESP_LOGI(TAG, "Task: starting meter read");

            // Kumulative Aufweckversuche ueber alle Zyklen:
            //   1-15:  Erfolg im 1. Zyklus (Versuchsnummer)
            //  16-30:  1. Zyklus fehlgeschlagen, Retry 1 erfolgreich
            //  31-45:  2 Zyklen fehlgeschlagen, Retry 2 erfolgreich
            //      0:  Totalausfall (alle Zyklen fehlgeschlagen)
            int total_seq1 = 0;
            T330Data data;

            if (read_meter_(data)) {
                failures_ = 0;
                total_seq1 = (int)data.seq1_attempts;
                data.seq1_attempts = (float)total_seq1;
                if (xSemaphoreTake(data_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
                    pending_data_ = data;
                    data_ready_   = true;
                    xSemaphoreGive(data_mutex_);
                }
                set_status_("OK");
                ESP_LOGI(TAG, "Task: read successful (seq1_total=%d)", total_seq1);
            } else {
                total_seq1 += (int)data.seq1_attempts;
                failures_++;

                // Retry-Strategie: bis zu 2 Retries mit UART-Reset
                //   Retry 1: nach  60s (kurze Pause + UART-Reset)
                //   Retry 2: nach 120s (laengere Pause fuer tiefen Schlaf)
                bool retry_ok = false;
                static const int retry_delays[] = {60, 120}; // Sekunden
                static const int max_retries = 2;

                for (int r = 0; r < max_retries && !retry_ok && !locked_(); r++) {
                    int delay_s = retry_delays[r];
                    ESP_LOGW(TAG, "Task: read failed - Retry %d/%d in %ds (seq1_total=%d)",
                             r + 1, max_retries, delay_s, total_seq1);
                    if (r == 0)
                        set_status_("FEHLER: Ablesung fehlgeschlagen - Retry in 60s");
                    else
                        set_status_("FEHLER: Retry 1 fehlgeschlagen - Retry 2 in 120s");

                    vTaskDelay(pdMS_TO_TICKS(delay_s * 1000));

                    ESP_LOGI(TAG, "Task: starting retry %d/%d", r + 1, max_retries);
                    T330Data retry_data;
                    if (read_meter_(retry_data)) {
                        failures_ = 0;
                        total_seq1 += (int)retry_data.seq1_attempts;
                        retry_data.seq1_attempts = (float)total_seq1;
                        if (xSemaphoreTake(data_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
                            pending_data_ = retry_data;
                            data_ready_   = true;
                            xSemaphoreGive(data_mutex_);
                        }
                        char msg[48];
                        snprintf(msg, sizeof(msg), "OK (Retry %d)", r + 1);
                        set_status_(msg);
                        ESP_LOGI(TAG, "Task: retry %d successful (seq1_total=%d)", r + 1, total_seq1);
                        retry_ok = true;
                    } else {
                        total_seq1 += (int)retry_data.seq1_attempts;
                        failures_++;
                    }
                }

                if (!retry_ok) {
                    set_status_(locked_() ? locked_text_() : std::string("FEHLER: Ablesung fehlgeschlagen (auch nach 2 Retries)"));
                    ESP_LOGW(TAG, "Task: all %d retries failed (seq1_total=%d)", max_retries, total_seq1);
                    // Totalausfall: nur seq1_attempts=0 publizieren (keine Messdaten)
                    T330Data fail_data;
                    fail_data.seq1_attempts = 0.0f;
                    if (xSemaphoreTake(data_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
                        pending_data_ = fail_data;
                        data_ready_   = true;
                        xSemaphoreGive(data_mutex_);
                    }
                }
            }
        }
    }

    void set_status_(const std::string &status) {
        if (xSemaphoreTake(data_mutex_, pdMS_TO_TICKS(100)) == pdTRUE) {
            pending_status_ = status;
            status_ready_ = true;
            xSemaphoreGive(data_mutex_);
        }
    }

    // ── UART Hilfsfunktionen ──────────────────────────────────────────────────
    void uart_init_(int baud) {
        if (uart_installed_) { uart_driver_delete(T330_UART_PORT); uart_installed_ = false; }
        uart_config_t cfg{};
        cfg.baud_rate  = baud;
        cfg.data_bits  = UART_DATA_8_BITS;
        cfg.parity     = UART_PARITY_EVEN;
        cfg.stop_bits  = UART_STOP_BITS_1;
        cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
        cfg.source_clk = UART_SCLK_APB;
        uart_param_config(T330_UART_PORT, &cfg);
        uart_set_pin(T330_UART_PORT, tx_pin_, rx_pin_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        uart_driver_install(T330_UART_PORT, T330_RX_BUF_SIZE, 0, 0, nullptr, 0);
        uart_installed_ = true;
    }

    void uart_set_baud_(int baud) { uart_set_baudrate(T330_UART_PORT, baud); }
    void uart_flush_()            { uart_flush_input(T330_UART_PORT); }
    void uart_write_(const uint8_t *data, size_t len) {
        uart_write_bytes(T330_UART_PORT, (const char *)data, len);
    }
    int uart_read_(uint8_t *buf, size_t max_len, int timeout_ms) {
        return uart_read_bytes(T330_UART_PORT, buf, max_len, pdMS_TO_TICKS(timeout_ms));
    }

    std::vector<uint8_t> make_cmd_(const uint8_t *cmd, size_t len, size_t pre = 240) {
        std::vector<uint8_t> buf(pre, 0x00);
        buf.insert(buf.end(), cmd, cmd + len);
        return buf;
    }

    // ── Sequenz 1: Wake-up + Versionsanfrage ─────────────────────────────────
    //
    // Progressive Preamble-Strategie:
    //   Versuche  1- 5: 240 Null-Bytes (~1.0s IR-Energie)
    //   Versuche  6-10: 480 Null-Bytes (~2.0s IR-Energie)
    //   -- 5 Sekunden Pause (Meter-Aufwachzeit) --
    //   Versuche 11-15: 960 Null-Bytes (~4.0s IR-Energie)
    //
    // Hintergrund: Der T330 ist batteriebetrieben und hat einen
    // Kondensator-basierten IR-Aufweckkreis. Bei 3.3V Versorgung und
    // 30-min-Intervallen benoetigt er mindestens ~480 Null-Bytes.
    //
    // Gibt die Anzahl der benoetigten Versuche zurueck (0 = fehlgeschlagen)
    int seq1_wakeup_() {
        static const uint8_t C[] = {0x68,0x05,0x05,0x68,0x73,0xFE,0x51,0x0F,0x0F,0xE0,0x16};
        uint8_t resp[64];
        const int max_attempts = 15;

        for (int i = 1; i <= max_attempts; i++) {
            // Progressive preamble: mehr IR-Energie fuer spaetere Versuche
            size_t pre_len = (i <= 5) ? 240 : (i <= 10) ? 480 : 960;
            auto buf = make_cmd_(C, sizeof(C), pre_len);

            // Nach 10 fehlgeschlagenen Versuchen: Pause, damit der Meter
            // die akkumulierte IR-Energie verarbeiten kann
            if (i == 11) {
                ESP_LOGI(TAG, "Seq1: 10 Versuche ohne Antwort - 5s Pause, erhoehe Preamble auf 960 Bytes");
                vTaskDelay(pdMS_TO_TICKS(5000));
            }

            uart_flush_();
            uart_write_(buf.data(), buf.size());
            int n = uart_read_(resp, sizeof(resp), 1500);

            if (n <= 0) {
                ESP_LOGI(TAG, "Seq1 #%d/%d: keine Antwort (preamble=%d)", i, max_attempts, (int)pre_len);
                continue;
            }
            if (n >= (int)sizeof(C)) {
                bool echo = true;
                for (size_t k = 0; k < sizeof(C) && echo; k++)
                    if (resp[n - sizeof(C) + k] != C[k]) echo = false;
                if (echo) { ESP_LOGW(TAG, "Seq1 #%d/%d: Echo - IR-Kopf falsch platziert!", i, max_attempts); continue; }
            }
            for (int k = 0; k < n - 1; k++) {
                if (resp[k] == 'N' && resp[k+1] == 'b') {
                    ESP_LOGI(TAG, "Seq1 OK - Versionsstring empfangen (%d Bytes, Versuch %d, preamble=%d)", n, i, (int)pre_len);
                    // Version = laengster druckbarer Text in der Antwort (hinter dem Frame-Kopf)
                    std::string run;
                    version_.clear();
                    for (int j = 7; j < n - 2; j++) {  // ohne Pruefsumme und Endezeichen
                        if (resp[j] >= 32 && resp[j] <= 126) run.push_back((char)resp[j]);
                        else run.clear();
                        if (run.size() > version_.size()) version_ = run;
                    }
                    return i;  // Anzahl der benoetigten Versuche
                }
            }
            // Bytes empfangen aber kein Versionsstring - Hex-Dump zur Diagnose
            ESP_LOGW(TAG, "Seq1 #%d/%d: %d Bytes empfangen aber kein Versionsstring", i, max_attempts, n);
            ESP_LOGW(TAG, "  Hex: %02X %02X %02X %02X %02X %02X %02X %02X",
                     n > 0 ? resp[0] : 0, n > 1 ? resp[1] : 0,
                     n > 2 ? resp[2] : 0, n > 3 ? resp[3] : 0,
                     n > 4 ? resp[4] : 0, n > 5 ? resp[5] : 0,
                     n > 6 ? resp[6] : 0, n > 7 ? resp[7] : 0);
        }
        ESP_LOGW(TAG, "Seq1 FEHLGESCHLAGEN nach %d Versuchen", max_attempts);
        return 0;  // 0 = fehlgeschlagen
    }

    // ── Sequenz 2: Application Reset ─────────────────────────────────────────
    bool seq2_reset_() {
        static const uint8_t C[] = {0x68,0x04,0x04,0x68,0x53,0xFE,0x50,0x00,0xA1,0x16};
        auto buf = make_cmd_(C, sizeof(C));
        uint8_t resp[16];
        for (int i = 1; i <= 10; i++) {
            uart_flush_();
            uart_write_(buf.data(), buf.size());
            int n = uart_read_(resp, sizeof(resp), 1500);
            if (n <= 0) continue;
            for (int k = 0; k < n; k++) {
                if (resp[k] == 0xE5) { ESP_LOGI(TAG, "Seq2 OK - ACK (0xE5) empfangen"); return true; }
            }
        }
        ESP_LOGW(TAG, "Seq2 FEHLGESCHLAGEN - kein ACK");
        return false;
    }

    // ── Sequenz 3: Slave auswaehlen ───────────────────────────────────────────
    bool seq3_select_() {
        static const uint8_t C[] = {0x68,0x07,0x07,0x68,0x73,0xFE,0x51,0x0F,0x70,0x00,0x01,0x42,0x16};
        auto buf = make_cmd_(C, sizeof(C));
        uint8_t resp[64];
        for (int i = 1; i <= 10; i++) {
            uart_flush_();
            uart_write_(buf.data(), buf.size());
            int n = uart_read_(resp, sizeof(resp), 1500);
            if (n <= 0) continue;
            if (n == 11) { ESP_LOGI(TAG, "Seq3 OK - Bestaetigung (11 Bytes)"); return true; }
            for (int k = 0; k <= n - 7; k++) {
                if (resp[k]==0x68 && resp[k+1]==0x05 && resp[k+2]==0x05 &&
                    resp[k+3]==0x68 && resp[k+4]==0x08 && resp[k+6]==0x72) {
                    ESP_LOGI(TAG, "Seq3 OK - Frame erkannt (%d Bytes)", n);
                    return true;
                }
            }
        }
        ESP_LOGW(TAG, "Seq3 FEHLGESCHLAGEN");
        return false;
    }

    // ── Sequenz 4: Daten anfordern, zweiphasig lesen ─────────────────────────
    bool seq4_read_data_(std::vector<uint8_t> &out) {
        static const uint8_t C[] = {0x10,0x7C,0xFE,0x7A,0x16};
        auto buf = make_cmd_(C, sizeof(C));

        uart_flush_();
        uart_write_(buf.data(), buf.size());

        // Phase 1: 2400 Baud, 800 ms - Frame 0 mit stor=0 Aktualdaten empfangen
        {
            uint8_t p1[256];
            int n = uart_read_(p1, sizeof(p1), 800);
            if (n > 0) {
                ESP_LOGI(TAG, "Seq4 - Phase 1: %d Bytes @ 2400 Baud", n);
                out.insert(out.end(), p1, p1 + n);
            }
        }

        // Phase 2: 9600 Baud - Archiv-Frames (stor=1..25) empfangen
        // Nur Baud-Register umschalten - kein voller UART-Reset!
        // Der Meter streamt bereits, uart_init_() wuerde Bytes verlieren.
        uart_set_baud_(9600);
        {
            uint8_t chunk[512];
            int retries = 4, p2 = 0;
            do {
                int n = uart_read_(chunk, sizeof(chunk), 2000);
                if (n > 0) { out.insert(out.end(), chunk, chunk + n); p2 += n; }
                else retries--;
            } while (retries > 0);
            ESP_LOGI(TAG, "Seq4 - Phase 2: %d Bytes @ 9600 Baud", p2);
        }

        // Zurueck auf 2400 Baud
        uart_set_baud_(2400);
        int total = (int)out.size();
        if (total > 0) {
            ESP_LOGI(TAG, "Seq4 OK - %d Bytes gesamt empfangen", total);
            return true;
        }
        ESP_LOGW(TAG, "Seq4 FEHLGESCHLAGEN - keine Nutzdaten empfangen");
        return false;
    }

    // ── Haupt-Lesefunktion ────────────────────────────────────────────────────
    bool read_meter_(T330Data &out) {
        // Voller UART-Hardware-Reset bei jedem Lesevorgang:
        // Der ESP32-UART-Peripherie akkumuliert ueber Stunden/Tage
        // interne Zustandsfehler (Error-Flags, FIFO-Drift, Shift-Register),
        // die die RX-Empfindlichkeit verschlechtern.
        // uart_init_() loescht alles durch Driver-Delete + Reinstall.
        // Hier sicher, da der Meter noch nicht sendet.
        uart_init_(2400);

        ESP_LOGI(TAG, "── Starte M-Bus Kommunikation (4 Sequenzen) ──");
        int seq1_tries = seq1_wakeup_();
        // Immer speichern: 15 bei Totalausfall von Seq1, sonst tatsaechliche Versuche
        out.seq1_attempts = (float)(seq1_tries == 0 ? 15 : seq1_tries);
        if (seq1_tries == 0) { ESP_LOGW(TAG, "Abbruch nach Seq1"); return false; }
        if (!seq2_reset_())  { ESP_LOGW(TAG, "Abbruch nach Seq2"); return false; }
        if (!seq3_select_()) { ESP_LOGW(TAG, "Abbruch nach Seq3"); return false; }
        std::vector<uint8_t> raw;
        if (!seq4_read_data_(raw)) { ESP_LOGW(TAG, "Abbruch nach Seq4"); return false; }
        ESP_LOGI(TAG, "Alle Sequenzen erfolgreich - starte Parser");
        out.extra_text[VERSION] = version_;
        if (dump_records_) {
            // Rohdaten aller Bloecke, zum Dekodieren am Rechner (tools/t330_bloecke.py)
            for (size_t o = 0; o < raw.size(); o += 64) {
                std::string hex;
                for (size_t i = o; i < o + 64 && i < raw.size(); i++) {
                    char h[3]; snprintf(h, sizeof(h), "%02X", raw[i]); hex += h;
                }
                ESP_LOGI(TAG, "RAW %04u %s", (unsigned)o, hex.c_str());
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
        bool ok = parse_mbus_(raw, out);
        if (!ok) ESP_LOGW(TAG, "Parser: Keine Messwerte mit stor=0/tar=0/su=0 gefunden");
        return ok;
    }

    // ── M-Bus Frame-Parser ────────────────────────────────────────────────────
    bool parse_mbus_(const std::vector<uint8_t> &raw, T330Data &out) {
        size_t pos = 0; bool any = false; int cs_errors = 0;
        while (pos < raw.size()) {
            uint8_t ft = raw[pos++];
            if (ft == 0xE5) continue;
            if (ft == 0x10) { if (pos + 4 <= raw.size()) pos += 4; else break; continue; }
            if (ft != 0x68) continue;
            if (pos + 3 > raw.size()) break;
            uint8_t l1 = raw[pos], l2 = raw[pos+1]; pos += 3;
            if (l1 != l2 || pos + l1 + 2 > raw.size()) { pos += l1 + 2; continue; }
            uint8_t cs = 0;
            for (size_t i = pos; i < pos + l1; i++) cs += raw[i];
            if (raw[pos+l1] != cs || raw[pos+l1+1] != 0x16) { cs_errors++; pos += l1 + 2; continue; }
            const uint8_t *blk = &raw[pos]; pos += l1 + 2;
            if ((blk[0] & 0x0F) == 0x08)
                if (decode_rsp_ud_(blk, l1, out)) any = true;
        }
        if (cs_errors) ESP_LOGW(TAG, "Parser: %d CS-Fehler", cs_errors);
        return any;
    }

    bool decode_rsp_ud_(const uint8_t *b, size_t len, T330Data &out) {
        if (len < 15) return false;
        if (b[2] != 0x72 && b[2] != 0x76) return false;
        // Frame-Kopf: Zaehleradresse (BCD, LSB zuerst), Zugriffsnummer, Status
        if (out.extra_text[MBUS_ADDRESS].empty()) {
            char id[9];
            snprintf(id, sizeof(id), "%02X%02X%02X%02X", b[6], b[5], b[4], b[3]);
            out.extra_text[MBUS_ADDRESS] = id;
        }
        set_extra_(out, ACCESS_NUMBER, b[11]);
        set_extra_(out, STATUS_BYTE, b[12]);
        return decode_data_blocks_(&b[15], len - 15, out);
    }

    // Je Ablesung zaehlt der erste Wert
    static void set_extra_(T330Data &out, Extra i, double v) {
        if (std::isnan(out.extra[i])) out.extra[i] = (float)v;
    }

    // Dauer in Stunden bzw. Sekunden, Einheit steckt im Namen (..._sec/_min/_hours/_days)
    static double seconds_(const std::string &unit, double v) {
        auto ends = [&](const char *s) {
            size_t n = strlen(s);
            return unit.size() >= n && unit.compare(unit.size() - n, n, s) == 0;
        };
        if (ends("_min"))   return v * 60;
        if (ends("_hours")) return v * 3600;
        if (ends("_days"))  return v * 86400;
        return v;
    }

    // Zeitstempel Typ F (EN 13757-3), 4 Byte
    static std::string datetime_(uint32_t raw) {
        const unsigned minute = raw & 0x3F, hour = (raw >> 8) & 0x1F, day = (raw >> 16) & 0x1F;
        const unsigned month = (raw >> 24) & 0x0F;
        const unsigned year = 2000 + (((raw >> 21) & 0x07) | (((raw >> 28) & 0x0F) << 3));
        if (minute > 59 || hour > 23 || day < 1 || month < 1 || month > 12) return "";
        char buf[24];
        snprintf(buf, sizeof(buf), "%04u-%02u-%02u %02u:%02u", year, month, day, hour, minute);
        return buf;
    }

    // Maximalwerte (Function 1, Tarif 1), Vorperiode (Storage 1) und weitere Momentanwerte
    void decode_extra_(const std::string &unit, double reading, double value, uint8_t df,
                       uint32_t stor, uint32_t tar, uint32_t su, uint8_t fun, bool is_time,
                       T330Data &out) {
        if (su != 0) return;
        const bool current  = fun == 0 && tar == 0 && stor == 0;
        const bool previous = fun == 0 && tar == 0 && stor == 1;
        const bool maximum  = fun == 1 && tar == 1 && stor == 0;

        if (unit == "date_time" || is_time) {
            if (df != 4) return;
            int i = -1;
            if (unit == "date_time" && current)              i = METER_DATETIME;
            else if (maximum && unit == "power_w")           i = MAX_POWER_DATETIME;
            else if (maximum && unit == "volume_flow_qm_h")  i = MAX_FLOW_DATETIME;
            else if (maximum && unit == "flow_temp_c")       i = MAX_FLOW_TEMP_DATETIME;
            else if (maximum && unit == "return_temp_c")     i = MAX_RETURN_TEMP_DATETIME;
            if (i >= 0 && out.extra_text[i].empty()) out.extra_text[i] = datetime_((uint32_t)reading);
            return;
        }

        const bool on_time   = unit.rfind("on_time_", 0) == 0;
        const bool operating = unit.rfind("operating_time_", 0) == 0;
        if (maximum) {
            if (unit == "power_w")               set_extra_(out, MAX_POWER, value);
            else if (unit == "volume_flow_qm_h") set_extra_(out, MAX_FLOW, value);
            else if (unit == "flow_temp_c")      set_extra_(out, MAX_FLOW_TEMP, value);
            else if (unit == "return_temp_c")    set_extra_(out, MAX_RETURN_TEMP, value);
        } else if (previous) {
            if (unit == "energy_kwh")     set_extra_(out, PREV_ENERGY, value);
            else if (unit == "volume_qm") set_extra_(out, PREV_VOLUME, value);
            else if (on_time)             set_extra_(out, PREV_ON_TIME, seconds_(unit, value) / 3600.0);
            else if (operating)           set_extra_(out, PREV_OPERATING_TIME, seconds_(unit, value) / 3600.0);
        } else if (current) {
            if (on_time)                                  set_extra_(out, ON_TIME, seconds_(unit, value) / 3600.0);
            else if (unit.rfind("avg_duration_", 0) == 0) set_extra_(out, AVERAGING_DURATION, seconds_(unit, value));
        }
    }

    // ── DIF/VIF Datenblock-Decoder ────────────────────────────────────────────
    // Filter: stor=0, tar=0, su=0  (aequivalent zu Perl MQTT-Topic /storage/0/0/0/)
    bool decode_data_blocks_(const uint8_t *data, size_t len, T330Data &out) {
        size_t pos = 0;
        while (pos < len) {
            uint8_t dif  = data[pos++];
            bool dif_ext = (dif >> 7) & 1;
            uint8_t  df  =  dif & 0x0F;
            uint32_t stor = (dif >> 6) & 1;          // Bit 6 = Storage Number (EN 13757-3)
            uint8_t  fun  = (dif >> 4) & 3;          // Bits 5-4 = Function (0=Inst,1=Max,2=Min,3=Err)
            uint32_t tar = 0, su = 0; int dc = 0;

            while (dif_ext && dc < 10) {
                if (pos >= len) break;
                uint8_t de = data[pos++];
                dif_ext = (de >> 7) & 1;
                su   += ((de >> 6) & 1) << dc;
                tar  += ((de >> 4) & 3) << (dc * 2);
                stor +=  (de & 0x0F) << (1 + dc * 4);
                dc++;
            }

            if (df == 0x0F) {
                if (dif == 0x0F || dif == 0x1F) break;
                continue;  // 0x2F = Idle-Filler
            }

            if (pos >= len) break;
            uint8_t vr = data[pos++]; bool ve = (vr >> 7) & 1; uint8_t v = vr & 0x7F;
            std::string unit; double sc = 1.0; int vt = 0;
            decode_vif_(v, unit, sc, vt);

            // VIFE merken: manche kennzeichnen den Datensatz als Zeitpunkt
            bool is_time = false;
            std::string vife_hex;
            while (ve) {
                if (pos >= len) break;
                const uint8_t e = data[pos++];
                ve = (e >> 7) & 1;
                if ((e & 0x7A) == 0x6A || (e & 0x7F) == 0x39) is_time = true;
                if (dump_records_) { char h[4]; snprintf(h, sizeof(h), "%02X ", e); vife_hex += h; }
            }

            if (vt == 1) {
                if (pos >= len) break;
                uint8_t tl = data[pos++];
                if (pos + tl > len) break;
                unit = std::string((const char *)&data[pos], tl); pos += tl; sc = 1.0;
            }

            double reading = 0; bool has = false;
            switch (df) {
                case 0:  break;
                case 1:  if(pos>=len)   goto done; reading=data[pos++]; has=true; break;
                case 2:  if(pos+2>len)  goto done; reading=data[pos]|(data[pos+1]<<8); pos+=2; has=true; break;
                case 3:  if(pos+3>len)  goto done; reading=data[pos]|(data[pos+1]<<8)|(data[pos+2]<<16); pos+=3; has=true; break;
                case 4:  if(pos+4>len)  goto done;
                    reading=(uint32_t)(data[pos]|(data[pos+1]<<8)|(data[pos+2]<<16)|(data[pos+3]<<24));
                    pos+=4; has=true; break;
                case 5:  { if(pos+4>len) goto done; float fv; memcpy(&fv,&data[pos],4); reading=fv; pos+=4; has=true; break; }
                case 6:  if(pos+6>len)  goto done; reading=0; for(int i=0;i<6;i++) reading+=data[pos+i]*pow(256.0,i); pos+=6; has=true; break;
                case 7:  if(pos+8>len)  goto done; reading=0; for(int i=0;i<8;i++) reading+=data[pos+i]*pow(256.0,i); pos+=8; has=true; break;
                case 9:  if(pos>=len)   goto done; reading=bcd_(data+pos,1); pos+=1; has=true; break;
                case 10: if(pos+2>len)  goto done; reading=bcd_(data+pos,2); pos+=2; has=true; break;
                case 11: if(pos+3>len)  goto done; reading=bcd_(data+pos,3); pos+=3; has=true; break;
                case 12: if(pos+4>len)  goto done; reading=bcd_(data+pos,4); pos+=4; has=true; break;
                case 14: if(pos+6>len)  goto done; reading=bcd_(data+pos,6); pos+=6; has=true; break;
                default: pos++; break;
            }

            if (has && vt == 0 && stor == 0 && tar == 0 && su == 0 && fun == 0) {
                double sv = (sc != 0.0) ? reading * sc : reading;
                assign_(unit, sv, out);
            }
            if (has && vt == 0) {
                const double value = (sc != 0.0) ? reading * sc : reading;
                decode_extra_(unit, reading, value, df, stor, tar, su, fun, is_time, out);
            }
            if (has && dump_records_ && stor <= 1) {
                ESP_LOGI(TAG, "Datensatz DIF=%02X VIF=%02X VIFE=%s st=%u tar=%u su=%u fun=%u roh=%.0f wert=%.3f %s",
                         dif, vr, vife_hex.c_str(), (unsigned)stor, (unsigned)tar, (unsigned)su,
                         (unsigned)fun, reading, (sc != 0.0) ? reading * sc : reading, unit.c_str());
                vTaskDelay(pdMS_TO_TICKS(20));  // sonst verschluckt das Log Zeilen
            }
            continue;
done:       break;
        }
        return !std::isnan(out.energy_kwh)          || !std::isnan(out.volume_qm)        ||
               !std::isnan(out.power_w)             || !std::isnan(out.volume_flow_qm_h) ||
               !std::isnan(out.flow_temp_c)         || !std::isnan(out.return_temp_c)    ||
               !std::isnan(out.temp_diff_k)         || !std::isnan(out.operating_time_h) ||
               !std::isnan(out.activity_duration_s) || !out.fabrication_number.empty();
    }

    // ── VIF-Tabelle (EN 13757-3) ──────────────────────────────────────────────
    void decode_vif_(uint8_t v, std::string &u, double &s, int &t) {
        t=0; s=1.0; u="unknown";
        if(v==0x7C){u="ascii";t=1;return;}
        if(v==0x7B||v==0x7D){t=2;return;} if(v==0x7E){t=3;return;} if(v==0x7F){t=4;return;}
        if(v<=0x07){u="energy_kwh";       s=pow(10,(int)(v&7)-6); return;}
        if(v<=0x0F){u="energy_j";         s=pow(10,(int)(v&7));   return;}
        if(v<=0x17){u="volume_qm";        s=pow(10,(int)(v&7)-6); return;}
        if(v<=0x1F){u="mass_kg";          s=pow(10,(int)(v&7)-3); return;}
        if(v>=0x20&&v<=0x23){static const char*a[]={"on_time_sec","on_time_min","on_time_hours","on_time_days"};u=a[v&3];return;}
        if(v>=0x24&&v<=0x27){static const char*a[]={"operating_time_sec","operating_time_min","operating_time_hours","operating_time_days"};u=a[v&3];return;}
        if(v<=0x2F){u="power_w";          s=pow(10,(int)(v&7)-3); return;}
        if(v<=0x37){u="power_j_h";        s=pow(10,(int)(v&7));   return;}
        if(v<=0x3F){u="volume_flow_qm_h"; s=pow(10,(int)(v&7)-6); return;}
        if(v<=0x47){u="volume_flow_qm_min";s=pow(10,(int)(v&7)-7);return;}
        if(v<=0x4F){u="volume_flow_qm_s"; s=pow(10,(int)(v&7)-9); return;}
        if(v<=0x57){u="mass_flow_kgh";    s=pow(10,(int)(v&7)-3); return;}
        if(v<=0x5B){u="flow_temp_c";      s=pow(10,(int)(v&3)-3); return;}
        if(v<=0x5F){u="return_temp_c";    s=pow(10,(int)(v&3)-3); return;}
        if(v<=0x63){u="temp_diff_k";      s=pow(10,(int)(v&3)-3); return;}
        if(v<=0x67){u="ext_temp_c";       s=pow(10,(int)(v&3)-3); return;}
        if(v<=0x6B){u="pressure_bar";     s=pow(10,(int)(v&3)-3); return;}
        if(v==0x6C){u="date";s=0;return;} if(v==0x6D){u="date_time";s=0;return;}
        if(v==0x6E){u="units_hca";s=0;return;}
        if(v>=0x70&&v<=0x73){static const char*a[]={"avg_duration_sec","avg_duration_min","avg_duration_hours","avg_duration_days"};u=a[v&3];return;}
        if(v>=0x74&&v<=0x77){static const char*a[]={"activity_duration_sec","activity_duration_min","activity_duration_hours","activity_duration_days"};u=a[v&3];return;}
        if(v==0x78){u="fabrication_number";s=0;return;}
        if(v==0x79){u="enhanced";s=0;return;}
        if(v==0x7A){u="bus_address";s=0;return;}
    }

    double bcd_(const uint8_t *b, int n) {
        double r=0, m=1;
        for(int i=0;i<n;i++){r+=(b[i]&0x0F)*m;m*=10;r+=((b[i]>>4)&0x0F)*m;m*=10;}
        return r;
    }

    // ── Sensorzuweisung ───────────────────────────────────────────────────────
    bool assign_(const std::string &unit, double sv, T330Data &out) {
        if (unit == "energy_kwh") {
            if (std::isnan(out.energy_kwh)) { out.energy_kwh = (float)sv; ESP_LOGI(TAG, "  energy_kwh            = %.3f kWh", sv); return true; }
        } else if (unit == "volume_qm") {
            if (std::isnan(out.volume_qm)) { out.volume_qm = (float)sv; ESP_LOGI(TAG, "  volume_qm             = %.4f m3", sv); return true; }
        } else if (unit == "power_w") {
            if (std::isnan(out.power_w)) { out.power_w = (float)sv; ESP_LOGI(TAG, "  power_w               = %.1f W", sv); return true; }
        } else if (unit == "volume_flow_qm_h") {
            if (std::isnan(out.volume_flow_qm_h)) { out.volume_flow_qm_h = (float)sv; ESP_LOGI(TAG, "  volume_flow_qm_h      = %.4f m3/h", sv); return true; }
        } else if (unit == "flow_temp_c") {
            if (std::isnan(out.flow_temp_c)) { out.flow_temp_c = (float)sv; ESP_LOGI(TAG, "  flow_temp_c           = %.2f C", sv); return true; }
        } else if (unit == "return_temp_c") {
            if (std::isnan(out.return_temp_c)) { out.return_temp_c = (float)sv; ESP_LOGI(TAG, "  return_temp_c         = %.2f C", sv); return true; }
        } else if (unit == "temp_diff_k") {
            if (std::isnan(out.temp_diff_k)) { out.temp_diff_k = (float)sv; ESP_LOGI(TAG, "  temp_diff_k           = %.2f K", sv); return true; }
        } else if (unit == "operating_time_hours") {
            if (std::isnan(out.operating_time_h)) { out.operating_time_h = (float)sv; ESP_LOGI(TAG, "  operating_time_hours  = %.0f h", sv); return true; }
        } else if (unit == "operating_time_sec") {
            if (std::isnan(out.operating_time_h)) { out.operating_time_h = (float)(sv/3600.0); ESP_LOGI(TAG, "  operating_time_sec    = %.0f s -> %.2f h", sv, sv/3600.0); return true; }
        } else if (unit == "operating_time_min") {
            if (std::isnan(out.operating_time_h)) { out.operating_time_h = (float)(sv/60.0); ESP_LOGI(TAG, "  operating_time_min    = %.0f min -> %.2f h", sv, sv/60.0); return true; }
        } else if (unit == "operating_time_days") {
            if (std::isnan(out.operating_time_h)) { out.operating_time_h = (float)(sv*24.0); ESP_LOGI(TAG, "  operating_time_days   = %.0f d -> %.0f h", sv, sv*24.0); return true; }
        } else if (unit == "activity_duration_sec") {
            if (std::isnan(out.activity_duration_s)) { out.activity_duration_s = (float)sv; ESP_LOGI(TAG, "  activity_duration_sec = %.0f s", sv); return true; }
        } else if (unit == "fabrication_number") {
            if (out.fabrication_number.empty()) {
                char buf[32]; snprintf(buf, sizeof(buf), "%.0f", sv);
                out.fabrication_number = buf;
                ESP_LOGI(TAG, "  fabrication_number    = %s", buf);
                return true;
            }
        }
        return false;
    }

    // ── Werte an Home Assistant publizieren ───────────────────────────────────
    void publish_(const T330Data &d) {
        // Pruefe ob echte Messdaten vorhanden (false bei Totalausfall, nur seq1_attempts)
        bool has_meter_data = !std::isnan(d.energy_kwh) || !std::isnan(d.volume_qm) ||
                              !std::isnan(d.power_w);

        if (has_meter_data) {
        ESP_LOGI(TAG, "══════════════════════════════════════════");
        ESP_LOGI(TAG, "  Publizierte Werte (stor=0/tar=0):");
        if(!std::isnan(d.energy_kwh))         ESP_LOGI(TAG, "  Waermeenergie       : %.4f kWh",  d.energy_kwh);
        else                                   ESP_LOGW(TAG, "  Waermeenergie       : NICHT GEFUNDEN");
        if(!std::isnan(d.volume_qm))           ESP_LOGI(TAG, "  Wasservolumen       : %.4f m3",   d.volume_qm);
        else                                   ESP_LOGW(TAG, "  Wasservolumen       : NICHT GEFUNDEN");
        if(!std::isnan(d.power_w))             ESP_LOGI(TAG, "  Heizleistung        : %.1f W",    d.power_w);
        else                                   ESP_LOGW(TAG, "  Heizleistung        : NICHT GEFUNDEN");
        if(!std::isnan(d.volume_flow_qm_h))    ESP_LOGI(TAG, "  Volumenstrom        : %.4f m3/h", d.volume_flow_qm_h);
        else                                   ESP_LOGW(TAG, "  Volumenstrom        : NICHT GEFUNDEN");
        if(!std::isnan(d.flow_temp_c))         ESP_LOGI(TAG, "  Vorlauftemperatur   : %.4f C",    d.flow_temp_c);
        else                                   ESP_LOGW(TAG, "  Vorlauftemperatur   : NICHT GEFUNDEN");
        if(!std::isnan(d.return_temp_c))       ESP_LOGI(TAG, "  Ruecklauftemperatur : %.4f C",    d.return_temp_c);
        else                                   ESP_LOGW(TAG, "  Ruecklauftemperatur : NICHT GEFUNDEN");
        if(!std::isnan(d.temp_diff_k))         ESP_LOGI(TAG, "  Temperaturspreizung : %.4f K",    d.temp_diff_k);
        if(!std::isnan(d.operating_time_h))    ESP_LOGI(TAG, "  Betriebszeit        : %.0f h",    d.operating_time_h);
        if(!std::isnan(d.activity_duration_s)) ESP_LOGI(TAG, "  Aktivitaetsdauer    : %.0f s",    d.activity_duration_s);
        if(!d.fabrication_number.empty())      ESP_LOGI(TAG, "  Fabriknummer        : %s",        d.fabrication_number.c_str());
        ESP_LOGI(TAG, "══════════════════════════════════════════");
        }

        if(!std::isnan(d.seq1_attempts)) ESP_LOGI(TAG, "  Aufweckversuche (kumulativ): %.0f", d.seq1_attempts);

        if(energy_kwh_sensor_        &&!std::isnan(d.energy_kwh))          energy_kwh_sensor_->publish_state(d.energy_kwh);
        if(volume_qm_sensor_         &&!std::isnan(d.volume_qm))           volume_qm_sensor_->publish_state(d.volume_qm);
        if(power_w_sensor_           &&!std::isnan(d.power_w))             power_w_sensor_->publish_state(d.power_w);
        if(volume_flow_sensor_       &&!std::isnan(d.volume_flow_qm_h))    volume_flow_sensor_->publish_state(d.volume_flow_qm_h);
        if(flow_temp_sensor_         &&!std::isnan(d.flow_temp_c))         flow_temp_sensor_->publish_state(d.flow_temp_c);
        if(return_temp_sensor_       &&!std::isnan(d.return_temp_c))       return_temp_sensor_->publish_state(d.return_temp_c);
        if(temp_diff_sensor_         &&!std::isnan(d.temp_diff_k))         temp_diff_sensor_->publish_state(d.temp_diff_k);
        if(operating_time_sensor_    &&!std::isnan(d.operating_time_h))    operating_time_sensor_->publish_state(d.operating_time_h);
        if(activity_duration_sensor_ &&!std::isnan(d.activity_duration_s)) activity_duration_sensor_->publish_state(d.activity_duration_s);
        if(seq1_attempts_sensor_     &&!std::isnan(d.seq1_attempts))       seq1_attempts_sensor_->publish_state(d.seq1_attempts);
        for (int i = 0; i < EXTRA_COUNT; i++)
            if (extra_sensors_[i] && !std::isnan(d.extra[i])) extra_sensors_[i]->publish_state(d.extra[i]);
        for (int i = 0; i < EXTRA_TEXT_COUNT; i++)
            if (extra_text_sensors_[i] && !d.extra_text[i].empty()) extra_text_sensors_[i]->publish_state(d.extra_text[i]);
        if(fabrication_sensor_       &&!d.fabrication_number.empty())      fabrication_sensor_->publish_state(d.fabrication_number);

        // Zeitstempel nur bei erfolgreicher Ablesung (nicht bei Totalausfall)
        if (has_meter_data && last_read_sensor_ && time_) {
            auto now = time_->now();
            if (now.is_valid()) {
                char buf[25];
                snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d",
                         now.year, now.month, now.day_of_month,
                         now.hour, now.minute, now.second);
                last_read_sensor_->publish_state(buf);
                ESP_LOGI(TAG, "  Letzte Ablesung     : %s", buf);
            }
        }
    }
};

}  // namespace t330_meter
}  // namespace esphome
