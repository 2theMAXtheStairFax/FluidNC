// pi_uart_task.cpp — Pi UART bridge for EVM control + G-code routing
//
// Registered as a FluidNC Module so init() is called automatically from setup().
// machine_init() is a no-op in FluidNC 4.x and must NOT be used.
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
// Deploy this file to:
//   FluidNC/FluidNC/src/Custom/
// machine_init.cpp is no longer needed and should be removed.

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "../Channel.h"     // FluidNC Channel base class
#include "../Serial.h"      // allChannels (AllChannels)
#include "../Module.h"      // Module base class + ModuleFactory

// ── Hardware pins ─────────────────────────────────────────────────────────────

#define PIN_PROJ_ON    18
#define PIN_INIT_DONE  21
#define PI_UART        Serial2
#define PI_UART_RX     16
#define PI_UART_TX     17
#define PI_UART_BAUD   115200

// ── G-code queue (pi_uart_task → PiChannel) ──────────────────────────────────

static QueueHandle_t gcode_queue = nullptr;

// ── PiChannel ─────────────────────────────────────────────────────────────────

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
        PI_UART.write(c);
        return 1;
    }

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

// ── PiUartModule — self-registers with FluidNC Module system ─────────────────
// FluidNC calls Module::init() from setup() for every registered module.
// This replaces the machine_init() pattern which is never called in v4.x.

class PiUartModule : public Module {
public:
    PiUartModule(const char* name) : Module(name) {}

    void init() override {
        gcode_queue = xQueueCreate(512, sizeof(char));
        pi_channel  = new PiChannel();
        allChannels.registration(pi_channel);

        xTaskCreatePinnedToCore(
            pi_uart_task,
            "pi_uart",
            4096,
            nullptr,
            1,       // priority
            nullptr,
            0        // Core 0
        );
    }
};

// autocreate=true: adds an instance to objects_ immediately at static init time
// so setup() sees it in Modules() and calls init() without needing a config.yaml entry.
ModuleFactory::InstanceBuilder<PiUartModule> pi_uart_module("pi_uart", true);
