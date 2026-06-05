// pi_uart_task.cpp — Pi UART bridge for EVM control + G-code routing
//
// Runs on Core 0 (FluidNC motion engine uses Core 1).
//
// ALL bytes from the Pi arrive on UART2 (GPIO 16 RX / 17 TX).
// This task is the sole reader of Serial2 so there is no conflict
// with FluidNC. Lines are classified on receipt:
//
//   PROJ_ON\n    → drive GPIO 18 HIGH → EVM P1-15 PROJ_ON_EXT, reply OK
//   PROJ_OFF\n   → drive GPIO 18 LOW,  reply OK
//   INIT_DONE?\n → read GPIO 21 ← EVM INIT_DONE, reply HIGH or LOW
//   <anything>   → G-code; push char-by-char into gcode_queue for
//                  PiChannel (a FluidNC Channel) to drain
//
// FluidNC reads G-code through PiChannel::read() → gcode_queue.
// Pi sees lowercase "ok\n" from FluidNC, uppercase "OK\n" / "HIGH\n" /
// "LOW\n" from this task — the two namespaces don't collide.
//
// Deploy both this file and machine_init.cpp to:
//   FluidNC/FluidNC/src/Custom/

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "../Channel.h"     // FluidNC Channel base class
#include "../Serial.h"      // allChannels (AllChannels)

// ── Hardware pins ─────────────────────────────────────────────────────────────

#define PIN_PROJ_ON    18
#define PIN_INIT_DONE  21
#define PI_UART        Serial2
#define PI_UART_RX     16
#define PI_UART_TX     17
#define PI_UART_BAUD   115200

// ── G-code queue (pi_uart_task → PiChannel) ──────────────────────────────────
// 512 bytes covers several G-code lines in flight simultaneously.

static QueueHandle_t gcode_queue = nullptr;

// ── PiChannel ─────────────────────────────────────────────────────────────────
// FluidNC calls channel.read() in its polling loop on Core 1.
// We return characters from the queue, or -1 when empty.

class PiChannel : public Channel {
public:
    PiChannel() : Channel("pi_uart") {}

    int read() override {
        char c;
        if (xQueueReceive(gcode_queue, &c, 0) == pdTRUE) {
            return (uint8_t)c;
        }
        return -1;
    }

    size_t write(uint8_t c) override {
        // FluidNC sends responses (ok, error:N) back through the channel.
        // Forward them to the Pi over Serial2.
        PI_UART.write(c);
        return 1;
    }

    // FluidNC polls this to decide whether to call read().
    int available() override {
        return (int)uxQueueMessagesWaiting(gcode_queue);
    }
};

static PiChannel* pi_channel = nullptr;

// ── pi_uart_task ──────────────────────────────────────────────────────────────

static void pi_uart_task(void* pvParameters) {
    PI_UART.begin(PI_UART_BAUD, SERIAL_8N1, PI_UART_RX, PI_UART_TX);
    pinMode(PIN_PROJ_ON,   OUTPUT);
    pinMode(PIN_INIT_DONE, INPUT);
    digitalWrite(PIN_PROJ_ON, LOW);

    String cmd;
    cmd.reserve(64);

    while (true) {
        while (PI_UART.available()) {
            char c = (char)PI_UART.read();

            if (c == '\n') {
                cmd.trim();

                if (cmd == "PROJ_ON") {
                    digitalWrite(PIN_PROJ_ON, HIGH);
                    PI_UART.println("OK");
                } else if (cmd == "PROJ_OFF") {
                    digitalWrite(PIN_PROJ_ON, LOW);
                    PI_UART.println("OK");
                } else if (cmd == "INIT_DONE?") {
                    PI_UART.println(digitalRead(PIN_INIT_DONE) ? "HIGH" : "LOW");
                } else if (cmd.length() > 0) {
                    // G-code line — push to queue for PiChannel + terminator
                    for (int i = 0; i < (int)cmd.length(); i++) {
                        char ch = cmd[i];
                        xQueueSend(gcode_queue, &ch, portMAX_DELAY);
                    }
                    char nl = '\n';
                    xQueueSend(gcode_queue, &nl, portMAX_DELAY);
                }

                cmd = "";
            } else if (c != '\r') {
                cmd += c;
            }
        }
        vTaskDelay(1);
    }
}

// ── Public init function (called from machine_init.cpp) ───────────────────────

void register_pi_uart_task() {
    gcode_queue = xQueueCreate(512, sizeof(char));
    pi_channel  = new PiChannel();
    // Register with FluidNC so it polls our channel alongside USB/BT/etc.
    allChannels.registration(pi_channel);

    xTaskCreatePinnedToCore(
        pi_uart_task,
        "pi_uart",
        4096,
        nullptr,
        1,
        nullptr,
        0   // Core 0
    );
}
