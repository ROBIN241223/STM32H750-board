// ESP32 + nRF24L01 <-> USB serial bridge for the PC tuner (tools/rf_tuner).
//
// Wiring (ESP32 DevKit, VSPI):  nRF24 SCK=18 MISO=19 MOSI=23 CSN=5 CE=4, VCC=3.3V (add 10uF
// across VCC/GND on the module), GND.  USB serial 115200.
//
// Plug and play: on power-up, and whenever the FC has been silent for 1 s, it hops through
// channels 0..125 until FC packets arrive, then stays there. Packets from the FC go to USB
// as-is; frames from the PC are returned to the FC in ACK payloads (the FC is PTX).
// AT commands on USB (CR/LF terminated): AT?  AT+FREQ=2.476G  AT+SCAN
#include <Arduino.h>
#include <SPI.h>
#include "bridge_core.h"

static const int PIN_CE = 4, PIN_CSN = 5;
static const uint32_t SILENT_MS = 1000, DWELL_MS = 60;   // FC sends every 20 ms

static nrf24_t radio;
static bridge_in_t usb_in;
static bool radio_ok = false, auto_scan = true;
static uint32_t last_rx = 0, last_hop = 0, last_check = 0;
static uint8_t pending[3][NRF24_MAX_PAYLOAD], pending_len[3];   // PC frames waiting for ACK FIFO room
static int npending = 0;

static void xfer(void *, const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_CSN, LOW);
    for (uint32_t i = 0; i < n; i++) rx[i] = SPI.transfer(tx[i]);
    digitalWrite(PIN_CSN, HIGH);
    SPI.endTransaction();
}
static void ce(void *, bool high) { digitalWrite(PIN_CE, high ? HIGH : LOW); }
static uint32_t ms(void *) { return millis(); }

void setup()
{
    Serial.begin(115200);
    pinMode(PIN_CE, OUTPUT);
    pinMode(PIN_CSN, OUTPUT);
    digitalWrite(PIN_CSN, HIGH);
    SPI.begin(18, 19, 23, PIN_CSN);
    radio.io = { xfer, ce, ms, nullptr };
    radio.channel = NRF24_DEFAULT_CHANNEL;
    radio.rf_setup = NRF24_RF_1MBPS;
    memcpy(radio.addr, NRF24_DEFAULT_ADDR, 5);
}

void loop()
{
    const uint32_t now = millis();

    // the bridge's own radio may be plugged in late or reseated
    if (now - last_check >= 500) {
        last_check = now;
        bool ok = radio_ok ? NRF24_Present(&radio) : NRF24_Init(&radio, true);
        if (ok && !radio_ok) last_rx = last_hop = now;
        radio_ok = ok;
    }

    while (Serial.available() > 0) {
        int k = Bridge_Push(&usb_in, (uint8_t)Serial.read());
        if (k == BRIDGE_FRAME && npending < 3) {
            memcpy(pending[npending], usb_in.frame, usb_in.n);
            pending_len[npending++] = usb_in.n;
        } else if (k == BRIDGE_LINE) {
            char reply[256];
            size_t n = Bridge_At(&radio, usb_in.line, &auto_scan, reply, sizeof(reply));
            if (n == 0) n = (size_t)snprintf(reply, sizeof(reply), "ERROR\r\n");
            if (!radio_ok) Serial.print("NRF24=missing\r\n");
            Serial.write((const uint8_t *)reply, n);
        }
    }
    if (!radio_ok) return;

    while (npending > 0 && NRF24_QueueAck(&radio, pending[0], pending_len[0])) {
        for (int i = 1; i < npending; i++) {
            memcpy(pending[i - 1], pending[i], NRF24_MAX_PAYLOAD);
            pending_len[i - 1] = pending_len[i];
        }
        npending--;
    }

    uint8_t pkt[NRF24_MAX_PAYLOAD];
    uint8_t len;
    while ((len = NRF24_Receive(&radio, pkt)) > 0) {
        Serial.write(pkt, len);
        last_rx = now;
    }

    if (auto_scan && now - last_rx >= SILENT_MS && now - last_hop >= DWELL_MS) {
        last_hop = now;
        NRF24_SetChannel(&radio, (uint8_t)((radio.channel + 1) % 126));
    }
}
