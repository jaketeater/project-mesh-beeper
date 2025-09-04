/*
TODO: 
 - Check if this will send along messages if it doesn't recognize the sender. It should.
 - Make sure the number of available nodes corresponds to the number of available buttons.
*/



// Project: Mesh Beeper for Seeed XIAO ESP32-C6
// Unified sketch: any node can send (via up to 4 buttons), repeat, and beep.
// Transport: ESP-NOW flood with TTL and small randomized backoff.
// Simplicity first: no acks, no encryption.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// =============================
// Configuration (edit as needed)
// =============================

// Enable/disable serial logging and LED indicators
#define DEBUG_LOG 1

// Radio
static const uint8_t ESPNOW_CHANNEL = 1;        // All nodes must use the same channel
static const bool ENABLE_WIFI_LONG_RANGE = true; // Try to enable LR; will noop if unsupported
static const int8_t MAX_TX_POWER = 78;           // 0.25 dBm units (78 ~= 19.5 dBm)

// Mesh behavior
static const uint8_t DEFAULT_TTL = 2;            // Limit flooding radius
static const uint16_t REBROADCAST_BACKOFF_MIN_MS = 10;
static const uint16_t REBROADCAST_BACKOFF_MAX_MS = 50;

// Buzzer
static const int PIN_BUZZER = D5;                // PWM capable pin
static const bool BUZZER_INVERT = false;         // Set true if hardware inverts logic
static const uint8_t LEDC_RES_BITS = 10;         // 10-bit resolution
static const uint16_t LEDC_DUTY_ACTIVE = 512;    // ~50% duty for passive buzzer
static const uint16_t LEDC_DUTY_IDLE = 0;        // Off

// Default beep when sending via any button
static const uint16_t DEFAULT_BEEP_FREQ_HZ = 2000;
static const uint16_t DEFAULT_BEEP_DURATION_MS = 500;
static const uint8_t DEFAULT_BEEP_PATTERN = 0;   // 0 = continuous, 1 = triple burst

// Local feedback beep for button press
static const uint16_t FEEDBACK_BEEP_FREQ_HZ = 2000;
static const uint16_t FEEDBACK_BEEP_DURATION_MS = 80;

// LED indicator (onboard LED on XIAO ESP32-C6)
static const int PIN_LED = LED_BUILTIN;

// Buttons (active-low with internal pull-ups)
static const int PIN_BTN_PARENT = D1;            // Sends to parent node
static const int PIN_BTN_CHILD1 = D2;            // Sends to child 1
static const int PIN_BTN_CHILD2 = D3;            // Sends to child 2
static const int PIN_BTN_CHILD3 = D4;            // Sends to child 3
static const uint16_t DEBOUNCE_MS = 30;

// Node IDs (fill MACs below). Keep 1..8 for clarity; 0 means NONE.
enum NodeId : uint8_t {
  NODE_NONE = 0,
  NODE_1 = 1,
  NODE_2 = 2,
  NODE_3 = 3,
  NODE_4 = 4,
  NODE_5 = 5,
  NODE_6 = 6,
  NODE_7 = 7,
  NODE_8 = 8
};

// Button mappings to target Node IDs
// For a "parent" device, wire all 4 buttons.
// For a "child" device, wire only PIN_BTN_PARENT to send to the parent's Node ID.
static const NodeId TARGET_FOR_BTN_PARENT = NODE_1; // parent Node ID (example placeholder)
static const NodeId TARGET_FOR_BTN_CHILD1 = NODE_2; // child Node ID #1 (example placeholder)
static const NodeId TARGET_FOR_BTN_CHILD2 = NODE_3; // child Node ID #2 (example placeholder)
static const NodeId TARGET_FOR_BTN_CHILD3 = NODE_4; // child Node ID #3 (example placeholder)

// MAC mapping: fill in actual MAC addresses for each Node ID.
// Obtain each device MAC from Serial logs at boot or via WiFi.macAddress().
struct NodeMacEntry {
  NodeId id;
  uint8_t mac[6];
};

static NodeMacEntry NODE_MAC_TABLE[] = {
  // FILL THESE WITH REAL MACS (hex). Example: { NODE_1, {0x7C,0xDF,0xA1,0x12,0x34,0x56} }
  { NODE_1, {0x98,0xA3,0x16,0x61,0x1E,0x7C} },
  { NODE_2, {0x98,0xA3,0x16,0x61,0x0B,0x08} }, // 98:A3:16:FF:FE:61
  { NODE_3, {0x00,0x00,0x00,0x00,0x00,0x03} },
  { NODE_4, {0x00,0x00,0x00,0x00,0x00,0x04} },
  { NODE_5, {0x00,0x00,0x00,0x00,0x00,0x05} },
  { NODE_6, {0x00,0x00,0x00,0x00,0x00,0x06} },
  { NODE_7, {0x00,0x00,0x00,0x00,0x00,0x07} },
  { NODE_8, {0x00,0x00,0x00,0x00,0x00,0x08} },
};

static const size_t NODE_MAC_TABLE_COUNT = sizeof(NODE_MAC_TABLE) / sizeof(NODE_MAC_TABLE[0]);

// =============================
// Internals (no changes usually needed below)
// =============================

static uint8_t SELF_MAC[6] = {0};
static NodeId SELF_ID = NODE_NONE;
static uint32_t g_msgCounter = 1;

// Broadcast MAC for ESP-NOW
static const uint8_t ESPNOW_BROADCAST_ADDR[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

// Beep message (packed)
typedef struct __attribute__((packed)) {
  uint8_t version;        // 1
  uint8_t senderId;       // 1..8
  uint8_t targetId;       // 0 (none) or 1..8
  uint8_t ttl;            // remaining hops
  uint16_t freqHz;        // 100..5000 typical
  uint16_t durationMs;    // e.g., 50..2000
  uint8_t patternId;      // 0=continuous,1=triple burst
  uint32_t msgCounter;    // per-sender sequence
} MeshBeepMsg;

static_assert(sizeof(MeshBeepMsg) <= 32, "Message must stay small");

// Duplicate suppression: simple LRU of last seen (senderId, msgCounter)
struct SeenEntry {
  uint8_t senderId;
  uint32_t msgCounter;
};

static const size_t SEEN_CACHE_SIZE = 32;
static SeenEntry g_seen[SEEN_CACHE_SIZE];
static size_t g_seenWriteIdx = 0;

// Buttons
struct ButtonDef {
  int pin;
  NodeId targetId;
  bool activeLow;
  bool lastStablePressed;
  bool lastReadingPressed;
  unsigned long lastChangeMs;
};

static ButtonDef g_buttons[] = {
  { PIN_BTN_PARENT, TARGET_FOR_BTN_PARENT, true, false, false, 0 },
  { PIN_BTN_CHILD1, TARGET_FOR_BTN_CHILD1, true, false, false, 0 },
  { PIN_BTN_CHILD2, TARGET_FOR_BTN_CHILD2, true, false, false, 0 },
  { PIN_BTN_CHILD3, TARGET_FOR_BTN_CHILD3, true, false, false, 0 },
};

static const size_t BUTTON_COUNT = sizeof(g_buttons) / sizeof(g_buttons[0]);

// Logging helper
static void logf(const char *fmt, ...) {
#if DEBUG_LOG
  char buf[192];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.println(buf);
#else
  (void)fmt;
#endif
}

// Helpers
static bool macEquals(const uint8_t *a, const uint8_t *b) {
  for (int i = 0; i < 6; i++) if (a[i] != b[i]) return false;
  return true;
}

static NodeId lookupNodeIdByMac(const uint8_t mac[6]) {
  for (size_t i = 0; i < NODE_MAC_TABLE_COUNT; i++) {
    if (macEquals(mac, NODE_MAC_TABLE[i].mac)) return NODE_MAC_TABLE[i].id;
  }
  return NODE_NONE;
}

static void printMac(const uint8_t mac[6]) {
  char buf[24];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.print(buf);
}

// Buzzer control
static void buzzerInit() {
  // Arduino-ESP32 v3 LEDC API uses pin-based attach
  ledcAttach(PIN_BUZZER, DEFAULT_BEEP_FREQ_HZ, LEDC_RES_BITS);
}

static void buzzerSetFrequency(uint16_t freqHz) {
  ledcWriteTone(PIN_BUZZER, freqHz);
}

static void buzzerOn() {
  const uint16_t duty = BUZZER_INVERT ? LEDC_DUTY_IDLE : LEDC_DUTY_ACTIVE;
  ledcWrite(PIN_BUZZER, duty);
}

static void buzzerOff() {
  const uint16_t duty = BUZZER_INVERT ? LEDC_DUTY_ACTIVE : LEDC_DUTY_IDLE;
  ledcWrite(PIN_BUZZER, duty);
}

static void playBeep(uint16_t freqHz, uint16_t durationMs, uint8_t patternId) {
  if (freqHz == 0 || durationMs == 0) return;
  
#if DEBUG_LOG
  digitalWrite(PIN_LED, LOW); // Turn on LED during beep (active-low)
#endif
  
  buzzerSetFrequency(freqHz);
  if (patternId == 1) {
    // Triple burst: split duration into 3 equal on segments with equal off gaps
    uint16_t onMs = durationMs / 6;   // three on and three off -> on is 1/6 total
    uint16_t offMs = onMs;            // equal off
    for (int i = 0; i < 3; i++) {
      buzzerOn();
      delay(onMs);
      buzzerOff();
      if (i < 2) delay(offMs);
    }
  } else {
    buzzerOn();
    delay(durationMs);
    buzzerOff();
  }
  
#if DEBUG_LOG
  digitalWrite(PIN_LED, HIGH); // Turn off LED after beep (active-low)
#endif
}

static void feedbackBeep() {
  playBeep(FEEDBACK_BEEP_FREQ_HZ, FEEDBACK_BEEP_DURATION_MS, 0);
}

// Duplicate suppression
static bool hasSeen(uint8_t senderId, uint32_t msgCounter) {
  for (size_t i = 0; i < SEEN_CACHE_SIZE; i++) {
    if (g_seen[i].senderId == senderId && g_seen[i].msgCounter == msgCounter) return true;
  }
  return false;
}

static void rememberSeen(uint8_t senderId, uint32_t msgCounter) {
  g_seen[g_seenWriteIdx].senderId = senderId;
  g_seen[g_seenWriteIdx].msgCounter = msgCounter;
  g_seenWriteIdx = (g_seenWriteIdx + 1) % SEEN_CACHE_SIZE;
}

// ESP-NOW send helper
static bool sendBeepMessage(const MeshBeepMsg &msg) {
  esp_err_t err = esp_now_send(ESPNOW_BROADCAST_ADDR, (const uint8_t *)&msg, sizeof(msg));
  if (err != ESP_OK) {
    logf("esp_now_send failed: %d", (int)err);
    return false;
  }
  return true;
}

// Button press handler -> build and send message + local feedback
static void onButtonPressed(NodeId targetId) {
  if (targetId == NODE_NONE) return; // unassigned/unwired
  MeshBeepMsg msg{};
  msg.version = 1;
  msg.senderId = (uint8_t)SELF_ID;
  msg.targetId = (uint8_t)targetId;
  msg.ttl = DEFAULT_TTL;
  msg.freqHz = DEFAULT_BEEP_FREQ_HZ;
  msg.durationMs = DEFAULT_BEEP_DURATION_MS;
  msg.patternId = DEFAULT_BEEP_PATTERN;
  msg.msgCounter = g_msgCounter++;

  logf("Send: s=%u t=%u ttl=%u f=%u d=%u p=%u c=%lu",
       msg.senderId, msg.targetId, msg.ttl, msg.freqHz, msg.durationMs, msg.patternId, (unsigned long)msg.msgCounter);

  sendBeepMessage(msg);
  feedbackBeep();
}

// ESP-NOW callbacks
static void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  (void)tx_info;
  (void)status;
#if DEBUG_LOG
  Serial.print("Send status: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "SUCCESS" : "FAIL");
#endif
}

static void onDataRecv(const esp_now_recv_info *info, const uint8_t *data, int data_len) {
  (void)info;
  if (data_len != (int)sizeof(MeshBeepMsg)) {
    logf("Recv ignored: size=%d", data_len);
    return;
  }
  MeshBeepMsg msg;
  memcpy(&msg, data, sizeof(msg));

  // Duplicate check
  if (hasSeen(msg.senderId, msg.msgCounter)) {
    logf("Duplicate drop: s=%u c=%lu", msg.senderId, (unsigned long)msg.msgCounter);
    return;
  }
  rememberSeen(msg.senderId, msg.msgCounter);

  logf("Recv: s=%u t=%u ttl=%u f=%u d=%u p=%u c=%lu",
       msg.senderId, msg.targetId, msg.ttl, msg.freqHz, msg.durationMs, msg.patternId, (unsigned long)msg.msgCounter);

  // Act if targeted at this node
  if (msg.targetId == (uint8_t)SELF_ID) {
    logf("BEEP RECEIVED: Playing %uHz for %ums, pattern=%u", msg.freqHz, msg.durationMs, msg.patternId);
    playBeep(msg.freqHz, msg.durationMs, msg.patternId);
    logf("BEEP COMPLETED");
    return; // Don't forward - message has reached its destination
  }

  // Forward if TTL > 0 (only if not targeted at this node)
  if (msg.ttl > 0) {
    MeshBeepMsg fwd = msg;
    fwd.ttl = msg.ttl - 1;
    uint16_t backoff = REBROADCAST_BACKOFF_MIN_MS + (esp_random() % (REBROADCAST_BACKOFF_MAX_MS - REBROADCAST_BACKOFF_MIN_MS + 1));
    delay(backoff);
    sendBeepMessage(fwd);
  }
}

// Radio/ESP-NOW setup
static void initRadioAndEspNow() {
  // Station mode for ESP-NOW
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // Set channel
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  // Max TX power
  esp_wifi_set_max_tx_power(MAX_TX_POWER);

  // Long-Range (if supported)
  if (ENABLE_WIFI_LONG_RANGE) {
    // Try to enable LR; ignore error if unsupported
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
  }

  if (esp_now_init() != ESP_OK) {
    logf("ESP-NOW init failed");
    // Retry once after small delay
    delay(100);
    if (esp_now_init() != ESP_OK) {
      logf("ESP-NOW init failed again; halting");
      while (true) delay(1000);
    }
  }

  // Register callbacks
  esp_now_register_send_cb(onDataSent);
  esp_now_register_recv_cb(onDataRecv);

  // Add broadcast peer
  esp_now_peer_info_t peer{};
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, ESPNOW_BROADCAST_ADDR, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;
  esp_err_t err = esp_now_add_peer(&peer);
  if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
    logf("Add broadcast peer failed: %d", (int)err);
  }
}

static void initButtons() {
  for (size_t i = 0; i < BUTTON_COUNT; i++) {
    pinMode(g_buttons[i].pin, INPUT_PULLUP);
    g_buttons[i].lastStablePressed = false;
    g_buttons[i].lastReadingPressed = false;
    g_buttons[i].lastChangeMs = millis();
  }
}

static bool readPressedRaw(const ButtonDef &b) {
  int raw = digitalRead(b.pin);
  bool pressed = b.activeLow ? (raw == LOW) : (raw == HIGH);
  return pressed;
}

static void serviceButtons() {
  unsigned long now = millis();
  for (size_t i = 0; i < BUTTON_COUNT; i++) {
    ButtonDef &b = g_buttons[i];
    if (b.targetId == NODE_NONE) continue; // unassigned
    bool reading = readPressedRaw(b);
    if (reading != b.lastReadingPressed) {
      b.lastChangeMs = now;
      b.lastReadingPressed = reading;
    }
    if ((now - b.lastChangeMs) >= DEBOUNCE_MS) {
      if (b.lastStablePressed != reading) {
        b.lastStablePressed = reading;
        if (reading) {
          onButtonPressed(b.targetId);
        }
      }
    }
  }
}

static void detectSelfId() {
  WiFi.macAddress(SELF_MAC);
  SELF_ID = lookupNodeIdByMac(SELF_MAC);
  Serial.print("Self MAC: ");
  printMac(SELF_MAC);
  Serial.println();
  if (SELF_ID == NODE_NONE) {
    Serial.println("WARNING: Self MAC not found in NODE_MAC_TABLE. This node will still operate (send, repeat, and beep if targeted by its ID), but senderId will be 0.");
  } else {
    Serial.print("Self Node ID: ");
    Serial.println((int)SELF_ID);
  }
}

void setup() {
#if DEBUG_LOG
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("Mesh Beeper starting...");
#endif

  // Seed RNG for backoff
  uint32_t seed = esp_random();
  randomSeed(seed);

  buzzerInit();
  
#if DEBUG_LOG
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH); // Start with LED off (active-low)
#endif
  
  initRadioAndEspNow();
  initButtons();
  detectSelfId();

  logf("Channel=%u, LR=%s, TXpwr=%d", ESPNOW_CHANNEL, ENABLE_WIFI_LONG_RANGE ? "on" : "off", (int)MAX_TX_POWER);
}

void loop() {
  serviceButtons();
  // Idle short delay to reduce busy loop
  delay(2);
}


