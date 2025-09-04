## Mesh Beeper (Seeed XIAO ESP32-C6)

Unified Arduino sketch for a simple ESP-NOW flood mesh that can:
- Send beep commands via up to 4 buttons (3 child targets + 1 parent target)
- Repeat (flood) received messages with TTL control and randomized backoff
- Play tones on a passive buzzer via PWM (LEDC)

Keep it simple: no acks, no encryption, minimal configuration.

Reference board: Seeed Studio XIAO ESP32-C6. See board guide: [Seeed XIAO ESP32C6 Getting Started](https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/)

### Features
- ESP-NOW flood with TTL=2 and 10–50 ms randomized backoff
- Duplicate suppression using `(senderId, msgCounter)` cache
- Passive buzzer playback: continuous or triple-burst pattern
- 4 buttons (INPUT_PULLUP, active-low) with 30 ms debounce
- Local short feedback beep on button press
- Long-range mode attempted and max TX power set for range-first behavior

---

## Wiring

Use a low-side NPN/MOSFET driver for the passive buzzer. The GPIO drives the transistor base/gate; the buzzer is powered from 3.3 V and grounded through the transistor. Add a flyback diode if using an inductive transducer (most piezo buzzers are not inductive).

- Buzzer PWM: `D5` → transistor driver → buzzer → 3.3 V
- Buttons (momentary to GND, use internal pull-ups):
  - Parent target button: `D1`
  - Child 1 target button: `D2`
  - Child 2 target button: `D3`
  - Child 3 target button: `D4`

Leave any unused buttons unwired; they will be ignored. If your hardware inverts the buzzer logic, set `BUZZER_INVERT = true` in the sketch.

---

## Configuration

Open `project-mesh-beeper.ino` and edit the Configuration section near the top:

- Pin assignments: `PIN_BUZZER`, `PIN_BTN_PARENT`, `PIN_BTN_CHILD1/2/3`
- Buzzer logic: `BUZZER_INVERT` (false by default)
- Mesh radio:
  - `ESPNOW_CHANNEL` (default 1)
  - `ENABLE_WIFI_LONG_RANGE` (true)
  - `MAX_TX_POWER` (78 ≈ 19.5 dBm)
- Defaults for beep: `DEFAULT_BEEP_FREQ_HZ`, `DEFAULT_BEEP_DURATION_MS`, `DEFAULT_BEEP_PATTERN`
- Node mapping:
  1) Choose Node IDs you’ll use (`NODE_1..NODE_8`).
  2) Fill `NODE_MAC_TABLE` with each device’s MAC address for its assigned Node ID.
     - Build and open Serial monitor at 115200 to see each device’s MAC on boot.
  3) Set which Node IDs each button targets:
     - `TARGET_FOR_BTN_PARENT` (child→parent button)
     - `TARGET_FOR_BTN_CHILD1/2/3` (parent device’s three buttons)

Self-identification: at boot the device matches its MAC to the table to determine `SELF_ID`. If not found, it still operates, but `senderId` will be 0.

Message fields (for completeness): `{version, senderId, targetId, ttl, freqHz, durationMs, patternId, msgCounter}`

---

## Build & Upload (Arduino IDE)

1. Install the ESP32 boards package that supports ESP32-C6 (最新/compatible `arduino-esp32`).
2. Select board: Seeed XIAO ESP32-C6 (or the correct variant).
3. Open `project-mesh-beeper.ino`.
4. Edit the configuration block as described above (fill `NODE_MAC_TABLE`).
5. Connect your board, select the correct port, compile, and upload.
6. Open Serial Monitor at 115200 to verify MAC, node ID, and mesh status.

Tip: Program all devices with the same sketch. Only the MAC table and button wiring differentiate parent, child, and repeater behaviors. Repeaters can omit buzzer and buttons; they will forward messages only.

---

## Operation

- Pressing any wired button sends a beep command to its configured target node ID with TTL=2. The sender plays a short local feedback beep (not an ack).
- Nodes receiving a message:
  - If `targetId` equals their own node ID, they play the beep.
  - If `ttl > 0`, they rebroadcast once after a small randomized backoff, with `ttl` decremented.
- Duplicate messages are ignored based on `(senderId, msgCounter)`.

---

## Notes

- Range-first: long-range mode is requested and TX power is maximized; if LR is unsupported, it falls back gracefully.
- Flooding is fire-and-forget; no encryption or acknowledgements.
- Keep the message size small for ESP-NOW reliability.


