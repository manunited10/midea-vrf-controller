/*
 * Midea VRF D1D2 RS485 Controller
 *
 * Polls all IDUs over the D1D2 RS485 bus, decodes their state, and publishes
 * it to Home Assistant via MQTT.  Accepts commands via MQTT and queues them
 * as RS485 frames.
 *
 * D1D2 frame layout:
 *
 *  AA  CMD      RECV_LO  RECV_HI      SRC_LO  SRC_HI    PAYLEN    [PAYLOAD ... ]  CRC_LO CRC_HI  55 FE
 *       └── CRC (Modbus CRC16) covers from CMD through end of payload ──┘
 *
 * MQTT topic convention:
 *   midea_ac_vrf/<room>/state/<field>   — published by this device
 *   midea_ac_vrf/<room>/cmnd/<field>    — received from e.g. Home Assistant
 *
 * Example MQTT Climate in Home Assistant:
   mqtt:
    climate:
      - name: Study
        min_temp: 17
        max_temp: 30
        precision: 0.5
        temp_step: 0.5
        modes: ["off", "cool", "heat", "dry", "fan_only",]
        fan_modes:              ["auto", "1", "2", "3", "4", "5", "6", "7",]
        swing_modes:            ["auto", "1", "2", "3", "4", "5",] # vertical
        swing_horizontal_modes: ["auto", "1", "2", "3", "4", "5",]
        # state topics
        mode_state_topic:                    "midea_ac_vrf/study/state/mode"
        temperature_state_topic:             "midea_ac_vrf/study/state/temp"
        fan_mode_state_topic:                "midea_ac_vrf/study/state/fan"
        swing_horizontal_mode_state_topic:   "midea_ac_vrf/study/state/swing_h"
        swing_mode_state_topic:              "midea_ac_vrf/study/state/swing_v"
        # commands
        power_command_topic:                 "midea_ac_vrf/study/cmnd/power"
        mode_command_topic:                  "midea_ac_vrf/study/cmnd/mode"
        temperature_command_topic:           "midea_ac_vrf/study/cmnd/temp"
        fan_mode_command_topic:              "midea_ac_vrf/study/cmnd/fan"
        swing_horizontal_mode_command_topic: "midea_ac_vrf/study/cmnd/swing_h"
        swing_mode_command_topic:            "midea_ac_vrf/study/cmnd/swing_v"
 */


#include <WiFi.h>
#include <PubSubClient.h>
#include <deque>
#include <vector>
#include "secrets.h"

// ─── Configuration ────────────────────────────────────────────────────────────

// Network (wifi) and MQTT info are in secrets.h

// RS485 hardware
const int PIN_RX              = 16;
const int PIN_TX              = 17;
const int PIN_DE_RE           = 18;  // MAX485 DE + RE; HIGH = transmit, LOW = receive

// D1D2 protocol
const uint8_t FRAME_START          = 0xAA;
const uint8_t FRAME_END_1          = 0x55;
const uint8_t FRAME_END_2          = 0xFE;
const uint8_t CMD_STATUS           = 0x23; // Used for both status reports (IDU→master) and set-commands (master→IDU)
const uint8_t PAYLOAD_POLL_REQUEST = 0x65; // Single-byte payload that asks an IDU for a status report

// This controller's own address on the bus.
// 0x0064 (100) is outside the IDU range (0x00–0x05), so it never collides.
const uint8_t SENDER_ID_LO    = 0x64;
const uint8_t SENDER_ID_HI    = 0x00;

// Timing
const uint32_t POLL_INTERVAL_MS   = 1000; // Minimum gap between polling successive units
const uint32_t TX_COOLDOWN_MS     = 500;  // Minimum gap between any two transmissions
const uint32_t RX_TIMEOUT_MS      = 200;  // Discard a partial frame after this many ms of silence

// MQTT
const String MQTT_BASE            = "midea_ac_vrf";
const String MQTT_CMND_GLOB       = MQTT_BASE + "/+/cmnd/#"; // Subscription wildcard

// ─── Data Structures ──────────────────────────────────────────────────────────

struct AcUnit {
  const char* name;     // Room label — also the MQTT sub-topic, e.g. "study"
  uint8_t     id;       // D1D2 bus address (low byte; high byte is always 0x00)
  String      power;    // "on" | "off"
  String      mode;     // "cool" | "heat" | "dry" | "fan_only"
  String      fan;      // "auto" | "1"–"7"
  String      swingV;   // "auto" | "1"–"5"
  String      swingH;   // "auto" | "1"–"5"
  float       setpoint; // temperature (°C); 17.0 to 30.0 in step of 0.5
};

struct QueuedCommand {
  uint8_t              targetId;
  std::vector<uint8_t> payload;
};

// ─── Global State ─────────────────────────────────────────────────────────────

#include "ac_config.h"

std::deque<QueuedCommand> cmdQueue;  // Pending RS485 writes (std::deque for O(1) pop_front)
uint32_t lastTxMs   = 0;            // Timestamp of the last transmission
uint32_t lastPollMs = 0;            // Timestamp of the last poll
int      pollIndex  = 0;            // Which unit gets polled next (round-robin)

// RX parser state (persistent across loop() iterations)
std::vector<uint8_t> rxBuf;
bool     rxCollecting = false;
uint32_t rxStartMs    = 0;

WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

// ─── Forward Declarations ─────────────────────────────────────────────────────
// Required because mqttCallback() calls helpers that are defined later in the file.

uint16_t crc16Modbus  (const std::vector<uint8_t>& data);
bool     validateFrame(const std::vector<uint8_t>& frame);
void     sendRawFrame (const std::vector<uint8_t>& frame);
void     buildAndSend (uint8_t targetId, uint8_t cmd, const std::vector<uint8_t>& payload);
int      findUnitById (uint8_t id);
float    decodeTemp   (uint8_t b);
uint8_t  encodeTemp   (float celsius);
uint8_t  modeToByte   (const String& mode);
uint8_t  swingToByte  (const String& swing);
void     publishState (int idx);
void     mqttCallback (char* topic, byte* payload, unsigned int length);
void     maintainWifi ();
void     maintainMqtt ();
void     processRx    ();
void     processQueue ();
void     runPollCycle ();

// ─── CRC ──────────────────────────────────────────────────────────────────────

uint16_t crc16Modbus(const std::vector<uint8_t>& data) {
  uint16_t crc = 0xFFFF;
  for (uint8_t b : data) {
    crc ^= b;
    for (int i = 0; i < 8; i++)
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

// Returns true if the frame passes all structural and CRC checks.
//
// Frame overhead (bytes that are always present regardless of payload length):
//   AA(1) CMD(1) RECV(2) SRC(2) PAYLEN(1) CRC(2) END(2) = 11 bytes
bool validateFrame(const std::vector<uint8_t>& f) {
  size_t len = f.size();

  if (len < 11)                                              return false;
  if (f[0] != FRAME_START)                                   return false;
  if (f[len-2] != FRAME_END_1 || f[len-1] != FRAME_END_2)    return false;

  // The declared payload length must match the actual received size
  uint8_t declaredPayLen = f[6];
  if (len != (size_t)(11 + declaredPayLen))                  return false;

  // CRC covers f[1] (CMD) through f[len-5] (last payload byte), inclusive.
  // CRC bytes are at f[len-4] (low) and f[len-3] (high).
  uint16_t rxCrc       = (uint16_t)f[len-4] | ((uint16_t)f[len-3] << 8);
  uint16_t computedCrc = crc16Modbus({ f.begin() + 1, f.end() - 4 });
  return rxCrc == computedCrc;
}

// ─── Encode / Decode Helpers ──────────────────────────────────────────────────

// Temperature encoding: 24.0°C -> 0x80; each ±0.5°C step = ±1 count.
float decodeTemp(uint8_t b) {
  return 24.0f + ((int)b - 0x80) / 2.0f;
}

uint8_t encodeTemp(float celsius) {
  celsius = constrain(celsius, 17.0f, 30.0f);
  return (uint8_t)((celsius - 24.0f) * 2.0f + 128.0f);
}

uint8_t modeToByte(const String& mode) {
  if (mode.equalsIgnoreCase("fan_only")) return 0x01;
  if (mode.equalsIgnoreCase("cool"))     return 0x02;
  if (mode.equalsIgnoreCase("heat"))     return 0x03;
  if (mode.equalsIgnoreCase("dry"))      return 0x06;
  return 0x02;  // fallback: cool
}

uint8_t swingToByte(const String& swing) {
  if (swing.equalsIgnoreCase("auto")) return 0x0E;
  int v = swing.toInt();
  if (v >= 1 && v <= 5) return (uint8_t)v;
  return 0x0E;  // fallback: auto
}

// Searches ac[] by bus address. Returns array index, or -1 if not found.
int findUnitById(uint8_t id) {
  for (int i = 0; i < NUM_ACS; i++) {
    if (ac[i].id == id) return i;
  }
  return -1;
}

// ─── RS485 TX ─────────────────────────────────────────────────────────────────

void sendRawFrame(const std::vector<uint8_t>& frame) {
  Serial.print("TX: ");
  for (uint8_t b : frame) {
    if (b < 0x10) Serial.print('0');
    Serial.print(b, HEX);
    Serial.print(' ');
  }
  Serial.println();

  digitalWrite(PIN_DE_RE, HIGH);           // Enable driver output (TX mode)
  Serial2.write(frame.data(), frame.size());
  Serial2.flush();                         // Block until all bytes have left the UART FIFO
  delay(10);                               // Small margin before releasing the bus
  digitalWrite(PIN_DE_RE, LOW);            // Back to receiver mode
}

// Assembles a complete D1D2 frame from its logical parts and transmits it.
void buildAndSend(uint8_t targetId, uint8_t cmd, const std::vector<uint8_t>& payload) {
  std::vector<uint8_t> frame;
  frame.push_back(FRAME_START);
  frame.push_back(cmd);
  frame.push_back(targetId);        // Receiver – low byte
  frame.push_back(0x00);            // Receiver – high byte
  frame.push_back(SENDER_ID_LO);    // Sender   – low byte
  frame.push_back(SENDER_ID_HI);    // Sender   – high byte
  frame.push_back((uint8_t)payload.size());
  for (uint8_t b : payload) frame.push_back(b);

  // CRC covers everything from CMD (index 1) through the last payload byte
  uint16_t crc = crc16Modbus({ frame.begin() + 1, frame.end() });
  frame.push_back(crc & 0xFF);
  frame.push_back((crc >> 8) & 0xFF);
  frame.push_back(FRAME_END_1);
  frame.push_back(FRAME_END_2);

  sendRawFrame(frame);
}

// ─── MQTT Publishing ──────────────────────────────────────────────────────────

void publishState(int idx) {
  String base = MQTT_BASE + "/" + ac[idx].name + "/state/";

  // HA climate entities expect "off" as a mode value when the unit is powered off.
  // We publish that here but deliberately keep ac[].mode intact in memory so the
  // last active mode is restored automatically when the unit is turned back on.
  String reportedMode = (ac[idx].power == "off") ? "off" : ac[idx].mode;

  mqtt.publish((base + "power").c_str(),   ac[idx].power.c_str(),               true);
  mqtt.publish((base + "mode").c_str(),    reportedMode.c_str(),                true);
  mqtt.publish((base + "fan").c_str(),     ac[idx].fan.c_str(),                 true);
  mqtt.publish((base + "swing_v").c_str(), ac[idx].swingV.c_str(),              true);
  mqtt.publish((base + "swing_h").c_str(), ac[idx].swingH.c_str(),              true);
  mqtt.publish((base + "temp").c_str(),    String(ac[idx].setpoint, 1).c_str(), true);
}

// ─── RS485 RX Parser ──────────────────────────────────────────────────────────

void processRx() {
  static String lastHex = "";   // Deduplication: skip frames identical to the previous one

  while (Serial2.available()) {
    uint8_t b = Serial2.read();

    // Detect the start of a new frame
    if (b == FRAME_START && !rxCollecting) {
      rxBuf.clear();
      rxCollecting = true;
      rxStartMs    = millis();
    }

    if (!rxCollecting) continue;

    // Abandon a frame that has stalled (bus noise or a collision fragment)
    if (millis() - rxStartMs > RX_TIMEOUT_MS) {
      Serial.printf("RX: timeout, dropped %d-byte fragment\n", (int)rxBuf.size());
      rxCollecting = false;
      rxBuf.clear();
      if (b == FRAME_START) {   // This new byte could be the start of a fresh frame
        rxBuf.push_back(b);
        rxCollecting = true;
        rxStartMs    = millis();
      }
      continue;
    }

    rxBuf.push_back(b);
    size_t len = rxBuf.size();

    // Keep accumulating until we see the two-byte end marker (minimum valid frame = 11 bytes)
    if (len < 11 || rxBuf[len-2] != FRAME_END_1 || rxBuf[len-1] != FRAME_END_2) continue;

    // ── Complete frame received ──────────────────────────────────────────────
    rxCollecting = false;

    if (!validateFrame(rxBuf)) {
      Serial.println("RX: validation failed (bad length or CRC) — discarded");
      rxBuf.clear();
      continue;
    }

    // Build hex string for logging and deduplication
    String hex = "";
    for (size_t i = 0; i < len; i++) {
      if (rxBuf[i] < 0x10) hex += '0';
      hex += String(rxBuf[i], HEX);
      if (i < len - 1) hex += ' ';
    }
    hex.toUpperCase();

    if (hex == lastHex) {     // Identical to the last frame — skip silently
      rxBuf.clear();
      continue;
    }
    lastHex = hex;
    Serial.println("RX: " + hex);

    // ── Decode status message ────────────────────────────────────────────────
    //
    // Status frames have CMD=0x23 and SRC high byte=0x00.
    // We need at least 18 bytes to safely index byte 17 (the swing byte).
    //
    // Byte map:
    //  [0]  AA        start
    //  [1]  CMD       0x23
    //  [2]  RECV_LO   destination unit address LSB
    //  [3]  RECV_HI   destination unit address MSB (always 0x00)
    //  [4]  SRC_LO    source unit address LSB  ← identifies the sending IDU
    //  [5]  SRC_HI    source unit address MSB  (always 0x00)
    //  [6]  PAYLEN    payload byte count
    //  [8]  pwr+mode  [7:4] = power nibble (0x4=on, 0x0=off)  [3:0] = mode nibble
    //  [9]  fan       0x80=auto, 0x01–0x07=fixed speed
    //  [10] temp      encoded setpoint (see decodeTemp())
    //  [17] swing     [7:4] = horizontal  [3:0] = vertical  (0xE=auto, 1–5=fixed)

    if (len >= 18 && rxBuf[1] == CMD_STATUS && rxBuf[5] == 0x00) {
      int idx = findUnitById(rxBuf[4]);
      if (idx < 0) {
        Serial.printf("RX: status from unknown unit 0x%02X\n", rxBuf[4]);
        rxBuf.clear();
        continue;
      }

      AcUnit& unit = ac[idx];

      // Power + mode (combined byte)
      uint8_t pwrMode = rxBuf[8];
      unit.power = (pwrMode & 0xF0) == 0x40 ? "on" : "off";
      switch (pwrMode & 0x0F) {
        case 0x01: unit.mode = "fan_only"; break;
        case 0x02: unit.mode = "cool";     break;
        case 0x03: unit.mode = "heat";     break;
        case 0x06: unit.mode = "dry";      break;
        default:   unit.mode = "unknown";  break;
      }

      // Fan speed
      uint8_t fanByte = rxBuf[9];
      if      (fanByte == 0x80)                        unit.fan = "auto";
      else if (fanByte >= 0x01 && fanByte <= 0x07)     unit.fan = String(fanByte);
      else                                             unit.fan = "unknown";

      // Temperature setpoint
      unit.setpoint = decodeTemp(rxBuf[10]);

      // Swing (both axes packed into one byte)
      uint8_t swingByte = rxBuf[17];
      uint8_t sv = swingByte & 0x0F;
      uint8_t sh = swingByte >> 4;
      unit.swingV = (sv == 0xE) ? "auto" : (sv >= 1 && sv <= 5) ? String(sv) : "unknown";
      unit.swingH = (sh == 0xE) ? "auto" : (sh >= 1 && sh <= 5) ? String(sh) : "unknown";

      Serial.printf("[%s] pwr=%s mode=%s fan=%s temp=%.1f swing_v=%s swing_h=%s\n",
        unit.name, unit.power.c_str(), unit.mode.c_str(), unit.fan.c_str(),
        unit.setpoint, unit.swingV.c_str(), unit.swingH.c_str());

      publishState(idx);
    }

    rxBuf.clear();
  }
}

// ─── MQTT Callback ────────────────────────────────────────────────────────────

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg = "";
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  msg.trim();

  String t(topic);
  Serial.printf("MQTT RX: %s -> %s\n", topic, msg.c_str());

  // Topic format: midea_ac_vrf / <room> / cmnd / <action>
  int s1 = t.indexOf('/');
  int s2 = t.indexOf('/', s1 + 1);
  int s3 = t.indexOf('/', s2 + 1);
  if (s1 < 0 || s2 < 0 || s3 < 0) return;

  String room   = t.substring(s1 + 1, s2);
  String action = t.substring(s3 + 1);

  int idx = -1;
  for (int i = 0; i < NUM_ACS; i++) {
    if (String(ac[i].name) == room) { idx = i; break; }
  }
  if (idx < 0) {
    Serial.printf("MQTT: unknown room '%s'\n", room.c_str());
    return;
  }

  AcUnit& unit = ac[idx];
  std::vector<uint8_t> txPayload;

  if (action == "temp") {
    uint8_t tb = encodeTemp(msg.toFloat());
    // Three payload fields carry the setpoint simultaneously per protocol reverse engineering:
    // sub-field 0x02 = active setpoint, 0x03 = cooling setpoint, 0x04 = heating setpoint.
    txPayload = { 0x01, 0x03, tb, 0x04, tb, 0x02, tb };
  }
  else if (action == "mode") {
    // HA sends "off" as a mode to turn the unit off; any other value is an active mode.
    uint8_t pwrNibble, modeNibble;
    if (msg.equalsIgnoreCase("off")) {
      pwrNibble  = 0x00;
      modeNibble = modeToByte(unit.mode); // retain the last active mode in the protocol byte
      unit.power = "off";
    } else {
      pwrNibble  = 0x40;
      modeNibble = modeToByte(msg);
      unit.mode  = msg;
      unit.power = "on";
    }
    txPayload = { 0x01, 0x00, (uint8_t)(pwrNibble | modeNibble) };
  }
  else if (action == "power") {
    unit.power  = msg.equalsIgnoreCase("on") ? "on" : "off";
    uint8_t pwr = (unit.power == "on") ? 0x40 : 0x00;
    txPayload   = { 0x01, 0x00, (uint8_t)(pwr | modeToByte(unit.mode)) };
  }
  else if (action == "fan") {
    uint8_t fb = msg.equalsIgnoreCase("auto") ? 0x80
                 : (uint8_t)constrain(msg.toInt(), 1, 7);
    unit.fan   = msg;
    txPayload  = { 0x01, 0x01, fb };
  }
  else if (action == "swing_v" || action == "swing_h") {
    if (action == "swing_v") unit.swingV = msg;
    else                      unit.swingH = msg;
    // Both axes share a single protocol byte; rebuild it from current stored state
    uint8_t sb = (swingToByte(unit.swingH) << 4) | swingToByte(unit.swingV);
    txPayload  = { 0x01, 0x09, sb, 0x0D, 0x0F };
  }
  else {
    Serial.printf("MQTT: unknown action '%s'\n", action.c_str());
    return;
  }

  cmdQueue.push_back({ unit.id, txPayload });
  Serial.printf("Queue: +cmd for %s (0x%02X), depth=%d\n",
                unit.name, unit.id, (int)cmdQueue.size());
}

// ─── Connection Maintenance ───────────────────────────────────────────────────

// Non-blocking WiFi watchdog. Initiates a reconnect if the link drops; the
// stack reconnects in the background so the RS485 bus keeps running.
void maintainWifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.println("WiFi: link lost — reconnecting...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// Non-blocking MQTT watchdog. Retries every 5 s without delaying the main loop.
void maintainMqtt() {
  if (mqtt.connected()) return;

  static uint32_t lastAttemptMs = 0;
  if (millis() - lastAttemptMs < 5000) return;
  lastAttemptMs = millis();

  Serial.print("MQTT: connecting... ");
  if (mqtt.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASSWORD)) {
    Serial.println("connected");
    mqtt.subscribe(MQTT_CMND_GLOB.c_str());
  } else {
    Serial.printf("failed (rc=%d)\n", mqtt.state());
  }
}

// ─── Poll Cycle ───────────────────────────────────────────────────────────────

// Queries one unit per interval in round-robin order.
// Yields to the command queue when commands are pending.
void runPollCycle() {
  if (!cmdQueue.empty())                         return;  // commands take priority
  if (millis() - lastPollMs < POLL_INTERVAL_MS)  return;
  if (millis() - lastTxMs   < TX_COOLDOWN_MS)    return;

  AcUnit& unit = ac[pollIndex];
  Serial.printf("Poll: querying %s (0x%02X)\n", unit.name, unit.id);
  buildAndSend(unit.id, CMD_STATUS, { PAYLOAD_POLL_REQUEST });

  lastTxMs   = millis();
  lastPollMs = millis();
  pollIndex  = (pollIndex + 1) % NUM_ACS;
}

// ─── Command Queue Processor ──────────────────────────────────────────────────

// Sends the next pending command if the TX cooldown has elapsed.
void processQueue() {
  if (cmdQueue.empty())                        return;
  if (millis() - lastTxMs < TX_COOLDOWN_MS)    return;

  QueuedCommand& cmd = cmdQueue.front();
  Serial.printf("Queue: sending to 0x%02X (%d remaining after this)\n",
                cmd.targetId, (int)cmdQueue.size() - 1);

  buildAndSend(cmd.targetId, CMD_STATUS, cmd.payload);

  lastTxMs   = millis();
  lastPollMs = millis();    // Defer the next poll so it doesn't immediately follow the command
  cmdQueue.pop_front();     // O(1) with std::deque
}

// ─── Entry Points ─────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);

  // RS485
  Serial2.begin(4800, SERIAL_8N1, PIN_RX, PIN_TX);
  pinMode(PIN_DE_RE, OUTPUT);
  digitalWrite(PIN_DE_RE, LOW);   // Default: receive mode

  // WiFi — blocking on first connect only; maintainWifi() handles subsequent drops
  Serial.print("WiFi: connecting");
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print('.');
  }
  Serial.println("\nWiFi: " + WiFi.localIP().toString());

  // MQTT
  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setBufferSize(512);    // Bump from the default 256 — long topic names + retained payloads fill up fast
  mqtt.setCallback(mqttCallback);
}

void loop() {
  maintainWifi();
  maintainMqtt();
  mqtt.loop();        // Process incoming MQTT messages and keep-alive pings

  processRx();        // Read and decode incoming RS485 frames
  processQueue();     // Send the next queued command if the cooldown has elapsed
  runPollCycle();     // Issue a status poll if no commands are waiting
}
