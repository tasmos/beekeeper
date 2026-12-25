/*
  xdrv_99_honey_vending.ino - Coin Counter with Per-Box Pricing
  ======================================================================
  Counts pulses from CH-926 coin acceptor and calculates monetary value.
  Each box can have its own price. Select a box, insert coins, get honey!
  
  Pulse mapping:
  - 10c → 1 pulse
  - 20c → 2-4 pulses
  - 50c → 5-7 pulses
  - 1€  → 10-14 pulses
  - 2€  → 20-25 pulses

  ======================================================================
  TASMOTA CONSOLE COMMANDS (prefix: Vending)
  ======================================================================
  VendingStatus          - Show coin counter, selected box, total inserted
  VendingToggle <id>     - Toggle box 1..N between AVAILABLE / EMPTY
  VendingSet <id> <0|1>  - Set box status directly (0=EMPTY, 1=AVAILABLE)
  VendingBoxStatus       - List all boxes with status, price, timestamp
  VendingDisplay         - Print current/required/remaining amounts to log
  VendingReset           - Reset coin counter and deselect box (new customer)
  VendingTest <pulses>   - Simulate a coin pulse train for testing
  VendingDebug           - Print extended debug info to log
  VendingRawSettings     - Dump raw settings strings from flash
  VendingClearAll        - Set all boxes to EMPTY
  VendingFillAll         - Set all boxes to AVAILABLE
  VendingPublish         - Force publish all boxes + system to MQTT
  VendingDiscovery       - Re-send Home Assistant MQTT discovery config
  VendingBoxCount <n>    - Set number of active boxes (1–30)
  VendingSetPrice <id> <cents>  - Set price for box (e.g. "VendingSetPrice 3 750" = €7.50)
  VendingSelectBox <id>  - Select box for vending (starts coin counter); 0 = deselect
  VendingUnlock <id>     - Manually unlock a box solenoid for HONEY_UNLOCK_SECONDS
  VendingMotor COIN_ACCEPT  - Move servo to ACCEPT position (auto-returns to center)
  VendingMotor COIN_REJECT  - Move servo to REJECT position (auto-returns to center)
  VendingMotor RESET        - Move servo to CENTER (home) position
  VendingLCDWrite <row> <text>  - Write text to LCD row (0=top, 1=bottom)
  VendingLCDClear           - Clear the LCD display
  VendingButtons            - Read MCP23017 and log any pressed buttons
  ======================================================================

  I2C BUS (GPIO21=SDA, GPIO22=SCL) — shared devices:
  ├── LCD 2004  (default I2C address: 0x27 or 0x3F via PCF8574 backpack)
  └── MCP23017  (default I2C address: 0x20, all address pins A0-A2 to GND)
      ├── GPA0..GPA7 = buttons 1..8   (pins pulled HIGH internally, active LOW)
      └── GPB0..GPB7 = buttons 9..16  (pins pulled HIGH internally, active LOW)
*/

#ifdef USE_HONEY_VENDING_MACHINE

#define XDRV_99  99

#warning **** Honey Vending Machine Driver (Per-Box Pricing) is included... ****

#include <WebServer.h>
#include <Wire.h>               // I2C bus (shared: LCD + MCP23017)
#include <LiquidCrystal_I2C.h> // LCD 2004 via PCF8574 I2C backpack


WebServer server(80);

#define HONEY_VENDING_GPIO  27   // GPIO27 = input-only pin (coin acceptor pulse)

// ── 74HC595 Shift Register Pins ───────────────────────────────────────────────
#define HONEY_SR_DATA_PIN   23   // GPIO23 = SER  (DS  pin on 74HC595)
#define HONEY_SR_CLOCK_PIN  18   // GPIO18 = SRCLK
#define HONEY_SR_LATCH_PIN   5   // GPIO5  = RCLK (latch)

#define HONEY_SR_CHIPS       3                    // 3× 74HC595 = 24 outputs
#define HONEY_SR_BITS       (HONEY_SR_CHIPS * 8)  // 24 addressable outputs

// ── Board vending-machine-12ch-2027 (build: pio run -e tasmota32-beekeeper-12ch) ──
#ifdef HONEY_BOARD_12CH
#define HONEY_SR_ENABLE_PIN 25   // HIGH = 74HC595 outputs on (board keeps them off during boot)
#define HONEY_CANCEL_PIN    35   // Cancel button, active LOW (pull-up on the board)
// Index 0 = box 1. Bit 0 = first 74HC595 Q0 ... bit 39 = fifth 74HC595 Q7
static const uint8_t kLockBit[12]   = {  0,  1,  2,  3,  4,  5,  6,  7,  9, 13, 14, 15 };
static const uint8_t kButtonLed[12] = { 26, 25, 24, 27, 20, 18, 17, 16,  8, 10, 11, 12 };
static const uint8_t kBoxLight[12]  = { 39, 38, 37, 36, 35, 34, 33, 31, 30, 29, 28, 19 };
static const uint8_t kButtonPin[12] = {  8,  9,  6,  5,  4,  3,  2,  1,  0, 12, 13, 14 };  // MCP23017: 0-7 = GPA, 8-15 = GPB
#endif

#define COIN_TIMEOUT_MS      200   // 200ms between pulses (coins pulse very fast!)
#define DEFAULT_PRICE_CENTS  500   // Default €5.00 = 500 cents per box
#define PULSE_DEBOUNCE_MS    5     // 5ms debounce between pulses
#ifdef HONEY_BOARD_12CH
#define MAX_HONEY_BOX_COUNT  12
#define DEFAULT_HONEY_BOX_COUNT 12
#else
#define MAX_HONEY_BOX_COUNT  30    // Maximum number of honey boxes (compile-time limit)
#define DEFAULT_HONEY_BOX_COUNT 5 // Default number of boxes
#endif
#define HONEY_SETTINGS_INDEX 20    // Settings storage index for box status
#define HONEY_TIMESTAMP_INDEX 21   // Settings storage index for timestamps
#define HONEY_BOX_COUNT_INDEX 22   // Settings storage index for box count
#define HONEY_PRICE_INDEX 23       // Settings storage index for box prices
#define HONEY_PUBLISH_INTERVAL 300000  // 5 minutes in milliseconds
#define CANCEL_BUTTON_NUMBER   1       // Button number used to cancel vending operation

// ── Shift register module-level state (replaces per-struct arrays) ────────────
static uint32_t honey_sr_state     = 0;   // 74HC595 module II: 24 relay/lock outputs (coin unlock only)
static uint32_t honey_led_state    = 0;   // 74HC595 module I : 24 switch-light outputs (box status)
static int8_t   honey_unlock_bit   = -1;  // which output is currently unlocked (-1 = none)
static uint32_t honey_unlock_timer = 0;   // TasmotaGlobal.uptime when unlock started

// ========== DS3218 270° SERVO MOTOR (Coin Gate) ==========
//
//  DS3218 SPEC:  500µs = 0°,  2500µs = 270°  →  7.407 µs/degree
//  Tasmota ServoWrite(0–180) maps to 500–2500µs
//  Conversion:  ServoWrite_value = physical_degrees ÷ 1.5
//
//  Wiring:
//    BROWN  (GND)    → ESP GND + External PSU GND
//    RED    (VCC)    → External 5V PSU  (NOT ESP pin!)
//    ORANGE (Signal) → SERVO_GPIO pin below
//
#ifdef HONEY_BOARD_12CH
#define SERVO_GPIO          26
#else
#define SERVO_GPIO          14      // Signal wire → GPIO14 (change as needed)
#endif

// Physical angles (degrees the DS3218 moves to). Adjust to your coin gate geometry.
#define PHYS_CENTER_DEG     135     // 135° = true mechanical center
#define PHYS_REJECT_DEG     210     // 210° = left  / reject gate
#define PHYS_ACCEPT_DEG      60     //  60° = right / accept gate

// How long servo holds at accept/reject before auto-returning to center
#define SERVO_RETURN_TIME   800     // milliseconds

// DS3218 angle → Tasmota ServoWrite value
#define DS3218_TO_SW(deg)   ((int)((deg) / 1.5f))

#define SERVO_INDEX         0
#define SERVO_CENTER        DS3218_TO_SW(PHYS_CENTER_DEG)   // = 90  → 1500µs → 135°
#define SERVO_REJECT        DS3218_TO_SW(PHYS_REJECT_DEG)   // = 40  →  944µs →  60°
#define SERVO_ACCEPT        DS3218_TO_SW(PHYS_ACCEPT_DEG)   // = 140 → 2056µs → 210°

typedef enum {
  COIN_ACCEPT = 0,   // Move servo to ACCEPT position (auto-returns to center)
  COIN_REJECT = 1,   // Move servo to REJECT position (auto-returns to center)
  MOTOR_RESET = 2    // Return servo to center (home) position
} MotorAction_t;

// DS3218 servo via ESP32 Arduino core 3.x ledc API (built-in, no library needed)
// API: ledcAttach(pin, freq, res_bits)  ledcWrite(pin, duty)
static uint32_t ServoToDuty(int val) {
  uint32_t us = 500UL + (uint32_t)val * 2000UL / 180UL;  // 0-180 → 500-2500µs
  return (us * 65535UL) / 20000UL;
}
// Servo auto-return state
static uint32_t coin_servo_timer  = 0;
static bool     coin_servo_active = false;

// ========== LCD 2004 + MCP23017 (I2C, shared bus) ==========
#define I2C_SDA_PIN       21     // GPIO21 = SDA (shared by LCD and MCP23017)
#define I2C_SCL_PIN       22     // GPIO22 = SCL (shared by LCD and MCP23017)

// NOTE: #⚠️ If LCD stays blank after flashing, change LCD_I2C_ADDR from 0x27 to 0x3F — both are common for PCF8574 backpacks.
#define LCD_I2C_ADDR      0x27   // PCF8574 backpack address (try 0x3F if 0x27 fails)
#define LCD_COLS          20     // LCD 2004 = 20 columns
#define LCD_ROWS          4      // LCD 2004 = 4 rows

#ifdef HONEY_BOARD_12CH
#define MCP23017_I2C_ADDR 0x26
#else
#define MCP23017_I2C_ADDR 0x20   // MCP23017 address (A0=A1=A2=GND → 0x20)
#endif
// MCP23017 register map
#define MCP23017_IODIRA   0x00   // Direction register GPA  (1=input, 0=output)
#define MCP23017_IODIRB   0x01   // Direction register GPB  (1=input, 0=output)
#define MCP23017_GPPUA    0x0C   // Pull-up enable register GPA (1=pull-up on)
#define MCP23017_GPPUB    0x0D   // Pull-up enable register GPB (1=pull-up on)
#define MCP23017_GPIOA    0x12   // GPIO read register GPA  (buttons 1–8)
#define MCP23017_GPIOB    0x13   // GPIO read register GPB  (buttons 9–16)
// Buttons are ACTIVE LOW: pressed = bit 0, released = bit 1 (pull-ups enabled)

// LCD object — constructed with (I2C address, columns, rows)
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);

// Machine state
struct {
  volatile uint32_t pulse_count;       // pulses in current coin
  volatile uint32_t last_pulse_ms;     // timestamp of last pulse
  volatile uint32_t first_pulse_ms;    // timestamp of first pulse in coin
  
  uint32_t total_cents;                // total money inserted (cents)
  uint32_t last_coin_cents;            // value of last detected coin
  uint32_t coins_detected;             // total number of coins
  
  bool honey_available;                // Target price reached?
  bool initialized;
  uint8_t box_count;                   // Current number of active boxes (configurable)
  uint8_t selected_box_id;             // Currently selected box for vending (0 = none)
  bool box_status[MAX_HONEY_BOX_COUNT];    // true = honey available, false = empty
  uint32_t box_price[MAX_HONEY_BOX_COUNT]; // price in cents for each box
  uint32_t box_last_changed[MAX_HONEY_BOX_COUNT];  // Unix timestamp of last status change
  uint32_t last_publish_ms;            // Last time we published to MQTT
  bool discovery_sent;                 // Home Assistant discovery config sent?
  uint32_t device_id;                  // Unique device ID (chip ID)

  // LCD + MCP23017 state
  bool lcd_initialized;                // true once LCD init succeeded
  bool mcp_initialized;                // true once MCP23017 init succeeded
  uint16_t last_button_state;          // previous GPA+GPB reading (for edge detection)

} vending;


// ========== FORWARD DECLARATIONS ==========
void HoneyVending_SaveStatus(void);
void HoneyVending_LoadStatus(void);
void HoneyVending_SaveBoxCount(void);
void HoneyVending_LoadBoxCount(void);
void HoneyVending_SavePrices(void);
void HoneyVending_LoadPrices(void);
void HoneyVending_SetBoxCount(uint8_t count);
void HoneyVending_SetStatus(uint8_t box_id, bool has_honey);
void HoneyVending_SetPrice(uint8_t box_id, uint32_t price_cents);
uint32_t HoneyVending_GetPrice(uint8_t box_id);
bool HoneyVending_GetStatus(uint8_t box_id);
void HoneyVending_ToggleStatus(uint8_t box_id);
void HoneyVending_SelectBox(uint8_t box_id);
void CentsToEuroString(uint32_t cents, char* buffer, size_t len);
void HoneyVending_DisplayValues(void);
void HoneyVending_PublishBoxMQTT(uint8_t box_id);
void HoneyVending_PublishAllBoxesMQTT(void);
void HoneyVending_PublishSystemMQTT(void);
void HoneyVending_PublishDiscovery(void);

// Shift Register / Lock Control Functions
void ShiftReg_Init(void);
void UnlockBoxKey(uint8_t box_id);
void CheckUnlockTimeout(void);

// Motor / Coin Gate Functions (DS3218 Servo)
void Motor_Init(void);
void Motor_DoAction(MotorAction_t action);

// LCD Functions
void LCD_Init(void);
void LCD_WriteText(uint8_t row, uint8_t col, const char* text);
void LCD_Clear(void);
void CentsToLCDString(uint32_t cents, char* buffer, size_t len);   
void HoneyVending_UpdateLCD(void);                                 

// MCP23017 / Button Functions
void MCP23017_Init(void);
uint16_t MCP23017_ReadButtons(void);
void HoneyVending_HandleButtonPress(uint8_t button_number);



// ========== MQTT FUNCTIONS ==========

// Publish Home Assistant MQTT Discovery configuration
void HoneyVending_PublishDiscovery(void) {
  if (!MqttIsConnected()) return;
  
  char topic[128];
  char device_name[64];
  char unique_id[64];
  
  // Get device name from Tasmota settings
  snprintf(device_name, sizeof(device_name), "%s", SettingsText(SET_DEVICENAME));
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Publishing Home Assistant Discovery config..."));
  
  // Publish discovery config for each box (binary_sensor)
  for (int i = 1; i <= vending.box_count; i++) {
    snprintf(unique_id, sizeof(unique_id), "honey_%04X_box_%d", (unsigned int)vending.device_id, i);
    snprintf(topic, sizeof(topic), "homeassistant/binary_sensor/%s_box%d/config", device_name, i);
    
    Response_P(PSTR("{"
      "\"name\":\"Honey Box %d\","
      "\"unique_id\":\"%s\","
      "\"state_topic\":\"beekeeper_%04X/honey/all_boxes/box_%d\","
      "\"value_template\":\"{{ value_json.status }}\","
      "\"payload_on\":\"available\","
      "\"payload_off\":\"not_available\","
      "\"device_class\":\"occupancy\","
      "\"icon\":\"mdi:beehive\","
      "\"device\":{"
        "\"identifiers\":[\"%s_honey_%04X\"],"
        "\"name\":\"Honey Vending %04X\","
        "\"model\":\"Custom Tasmota Driver\","
        "\"manufacturer\":\"Beekeeper\""
      "}"
    "}"), i, unique_id, (unsigned int)vending.device_id, i, device_name, 
         (unsigned int)vending.device_id, (unsigned int)vending.device_id);
    
    MqttPublish(topic, true);  // retained = true
  }
  
  // Publish discovery config for summary sensor
  snprintf(topic, sizeof(topic), "homeassistant/sensor/%s_boxes_available/config", device_name);
  Response_P(PSTR("{"
    "\"name\":\"Honey Boxes Available\","
    "\"unique_id\":\"honey_%04X_boxes_available\","
    "\"state_topic\":\"beekeeper_%04X/honey/summary\","
    "\"value_template\":\"{{ value_json.available }}\","
    "\"unit_of_measurement\":\"boxes\","
    "\"icon\":\"mdi:beehive-outline\","
    "\"device\":{"
      "\"identifiers\":[\"%s_honey_%04X\"],"
      "\"name\":\"Honey Vending %04X\","
      "\"model\":\"Custom Tasmota Driver\","
      "\"manufacturer\":\"Beekeeper\""
    "}"
  "}"), (unsigned int)vending.device_id, (unsigned int)vending.device_id, 
       device_name, (unsigned int)vending.device_id, (unsigned int)vending.device_id);
  MqttPublish(topic, true);
  
  // Publish discovery config for system status
  snprintf(topic, sizeof(topic), "homeassistant/sensor/%s_vending_total/config", device_name);
  Response_P(PSTR("{"
    "\"name\":\"Honey Vending Total\","
    "\"unique_id\":\"honey_%04X_vending_total\","
    "\"state_topic\":\"beekeeper_%04X/honey/system\","
    "\"value_template\":\"{{ value_json.total }}\","
    "\"icon\":\"mdi:currency-eur\","
    "\"device\":{"
      "\"identifiers\":[\"%s_honey_%04X\"],"
      "\"name\":\"Honey Vending %04X\","
      "\"model\":\"Custom Tasmota Driver\","
      "\"manufacturer\":\"Beekeeper\""
    "}"
  "}"), (unsigned int)vending.device_id, (unsigned int)vending.device_id,
       device_name, (unsigned int)vending.device_id, (unsigned int)vending.device_id);
  MqttPublish(topic, true);
  
  vending.discovery_sent = true;
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Home Assistant Discovery config published (ID: %04X, Boxes: %d)"), 
    (unsigned int)vending.device_id, vending.box_count);
}

// Publish individual box status to custom MQTT topic with retained
void HoneyVending_PublishBoxMQTT(uint8_t box_id) {
  if (box_id < 1 || box_id > vending.box_count) return;
  if (!MqttIsConnected()) return;
  
  bool has_honey = vending.box_status[box_id - 1];
  uint32_t timestamp = vending.box_last_changed[box_id - 1];
  uint32_t price_cents = vending.box_price[box_id - 1];
  
  // Format timestamp as ISO 8601 string
  char time_str[32];
  if (timestamp > 0) {
    TIME_T tm;
    BreakTime(timestamp, tm);
    snprintf(time_str, sizeof(time_str), "%04d-%02d-%02dT%02d:%02d:%02dZ", 
             tm.year + 1970, tm.month, tm.day_of_month, tm.hour, tm.minute, tm.second);
  } else {
    snprintf(time_str, sizeof(time_str), "1970-01-01T00:00:00Z");
  }
  
  char price_str[16];
  CentsToEuroString(price_cents, price_str, sizeof(price_str));
  
  // Build JSON payload
  Response_P(PSTR("{"
    "\"id\":%d,"
    "\"status\":\"%s\","
    "\"price_cents\":%lu,"
    "\"price\":\"%s\","
    "\"timestamp\":\"%s\""
  "}"),
    box_id,
    has_honey ? "available" : "not_available",
    (unsigned long)price_cents,
    price_str,
    time_str
  );
  
  // Publish to beekeeper_<ID>/honey/all_boxes/box_N with retained=true
  char topic[64];
  snprintf(topic, sizeof(topic), "beekeeper_%04X/honey/all_boxes/box_%d", 
           (unsigned int)vending.device_id, box_id);
  
  MqttPublish(topic, true);  // retained = true
  
  AddLog(LOG_LEVEL_DEBUG, PSTR("VENDING: Published Box %d to %s"), box_id, topic);
}

// Publish all boxes status
void HoneyVending_PublishAllBoxesMQTT(void) {
  if (!MqttIsConnected()) return;
  
  AddLog(LOG_LEVEL_DEBUG, PSTR("VENDING: Publishing all boxes to MQTT..."));
  
  // Publish each box individually to retained topics
  for (int i = 1; i <= vending.box_count; i++) {
    HoneyVending_PublishBoxMQTT(i);
  }
  
  // Also publish summary
  int available_count = 0;
  int empty_count = 0;
  for (int i = 0; i < vending.box_count; i++) {
    if (vending.box_status[i]) {
      available_count++;
    } else {
      empty_count++;
    }
  }
  
  Response_P(PSTR("{"
    "\"total\":%d,"
    "\"available\":%d,"
    "\"empty\":%d"
  "}"),
    vending.box_count, available_count, empty_count);
  
  char topic[64];
  snprintf(topic, sizeof(topic), "beekeeper_%04X/honey/summary", (unsigned int)vending.device_id);
  MqttPublish(topic, true);  // retained
  
  vending.last_publish_ms = millis();
  AddLog(LOG_LEVEL_DEBUG, PSTR("VENDING: All boxes published"));
}

// Publish system status (coin counter, total, etc.)
void HoneyVending_PublishSystemMQTT(void) {
  if (!MqttIsConnected()) return;
  
  char total_str[16];
  char target_str[16];
  CentsToEuroString(vending.total_cents, total_str, sizeof(total_str));
  
  uint32_t target_cents = 0;
  if (vending.selected_box_id > 0 && vending.selected_box_id <= vending.box_count) {
    target_cents = vending.box_price[vending.selected_box_id - 1];
  }
  CentsToEuroString(target_cents, target_str, sizeof(target_str));
  
  Response_P(PSTR("{"
    "\"total_cents\":%lu,"
    "\"total\":\"%s\","
    "\"target_cents\":%lu,"
    "\"target\":\"%s\","
    "\"selected_box\":%d,"
    "\"coins_detected\":%lu,"
    "\"honey_available\":%d,"
    "\"box_count\":%d"
  "}"),
    (unsigned long)vending.total_cents,
    total_str,
    (unsigned long)target_cents,
    target_str,
    vending.selected_box_id,
    (unsigned long)vending.coins_detected,
    vending.honey_available ? 1 : 0,
    vending.box_count
  );
  
  char topic[64];
  snprintf(topic, sizeof(topic), "beekeeper_%04X/honey/system", (unsigned int)vending.device_id);
  MqttPublish(topic, true);  // retained
  
  AddLog(LOG_LEVEL_DEBUG, PSTR("VENDING: System status published"));
}


// ========== PERSISTENT STORAGE FUNCTIONS ==========

// Save box count to Settings
void HoneyVending_SaveBoxCount(void) {
  char buffer[10];
  snprintf(buffer, sizeof(buffer), "C%02d", vending.box_count);
  
  SettingsUpdateText(HONEY_BOX_COUNT_INDEX, buffer);
  SettingsSave(1);
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Box count saved: %d"), vending.box_count);
}

// Load box count from Settings
void HoneyVending_LoadBoxCount(void) {
  const char* stored = SettingsText(HONEY_BOX_COUNT_INDEX);
  
  if (stored && strlen(stored) >= 3 && stored[0] == 'C') {
    uint8_t count = (uint8_t)atoi(stored + 1);
    if (count >= 1 && count <= MAX_HONEY_BOX_COUNT) {
      vending.box_count = count;
      AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Loaded box count: %d"), vending.box_count);
      return;
    }
  }
  
  // Default
  vending.box_count = DEFAULT_HONEY_BOX_COUNT;
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: No saved box count, using default: %d"), vending.box_count);
  HoneyVending_SaveBoxCount();
}

// Save box prices to Settings
void HoneyVending_SavePrices(void) {
  // Save prices (format: "P:price1,price2,price3,...")
  char price_buffer[512];
  int offset = 0;
  offset += snprintf(price_buffer + offset, sizeof(price_buffer) - offset, "P:");
  
  for (int i = 0; i < vending.box_count; i++) {
    if (i > 0) {
      offset += snprintf(price_buffer + offset, sizeof(price_buffer) - offset, ",");
    }
    offset += snprintf(price_buffer + offset, sizeof(price_buffer) - offset, "%lu", 
                      (unsigned long)vending.box_price[i]);
  }
  
  SettingsUpdateText(HONEY_PRICE_INDEX, price_buffer);
  SettingsSave(1);
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Prices saved"));
  AddLog(LOG_LEVEL_DEBUG, PSTR("VENDING: Price data: %s"), price_buffer);
}

// Load box prices from Settings
void HoneyVending_LoadPrices(void) {
  const char* price_stored = SettingsText(HONEY_PRICE_INDEX);
  
  if (price_stored && strlen(price_stored) > 2 && price_stored[0] == 'P' && price_stored[1] == ':') {
    // Parse prices
    const char* ptr = price_stored + 2;  // Skip "P:"
    for (int i = 0; i < vending.box_count; i++) {
      uint32_t price = strtoul(ptr, nullptr, 10);
      vending.box_price[i] = (price > 0) ? price : DEFAULT_PRICE_CENTS;
      
      ptr = strchr(ptr, ',');
      if (ptr) {
        ptr++;  // Move past comma
      } else {
        // No more prices, use default for remaining boxes
        for (int j = i + 1; j < vending.box_count; j++) {
          vending.box_price[j] = DEFAULT_PRICE_CENTS;
        }
        break;
      }
    }
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Prices loaded from memory"));
  } else {
    // No prices saved yet, initialize all to default
    for (int i = 0; i < vending.box_count; i++) {
      vending.box_price[i] = DEFAULT_PRICE_CENTS;
    }
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: No prices found, initialized to default €5.00"));
    HoneyVending_SavePrices();
  }
}

// Set box count (1-30)
void HoneyVending_SetBoxCount(uint8_t count) {
  if (count < 1 || count > MAX_HONEY_BOX_COUNT) {
    AddLog(LOG_LEVEL_ERROR, PSTR("VENDING: Invalid box count %d (must be 1-%d)"), 
           count, MAX_HONEY_BOX_COUNT);
    return;
  }
  
  uint8_t old_count = vending.box_count;
  vending.box_count = count;
  
  // If increasing count, initialize new boxes as EMPTY with default price
  if (count > old_count) {
    for (int i = old_count; i < count; i++) {
      vending.box_status[i] = false;
      vending.box_last_changed[i] = Rtc.utc_time;
      vending.box_price[i] = DEFAULT_PRICE_CENTS;
    }
  }
  
  if (vending.selected_box_id > count) CmndVendingReset();  // selected box no longer exists

  HoneyVending_SaveBoxCount();
  HoneyVending_SaveStatus();
  HoneyVending_SavePrices();
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Box count changed from %d to %d"), old_count, count);
  
  // Republish everything to MQTT
  vending.discovery_sent = false;
  if (MqttIsConnected()) {
    HoneyVending_CleanupOldBoxes(old_count, count); 
    HoneyVending_PublishDiscovery();
    HoneyVending_PublishAllBoxesMQTT();
    HoneyVending_PublishSystemMQTT();
  }
}

void HoneyVending_CleanupOldBoxes(uint8_t old_count, uint8_t new_count) {
  if (new_count >= old_count) return;
  if (!MqttIsConnected()) return;
  
  char topic[128];
  char device_name[64];
  snprintf(device_name, sizeof(device_name), "%s", SettingsText(SET_DEVICENAME));
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Cleaning up boxes %d-%d from HA"), 
         new_count + 1, old_count);
  
  for (int i = new_count + 1; i <= old_count; i++) {
    snprintf(topic, sizeof(topic), 
             "homeassistant/binary_sensor/%s_box%d/config", device_name, i);
    MqttPublish(topic, true);
  }
}

// Save box status to Settings
void HoneyVending_SaveStatus(void) {
  uint32_t packed = 0;
  for (int i = 0; i < vending.box_count; i++) {
    if (vending.box_status[i]) {
      packed |= (1 << i);
    }
  }
  
  char buffer[16];
  snprintf(buffer, sizeof(buffer), "H%08lX", (unsigned long)packed);
  
  SettingsUpdateText(HONEY_SETTINGS_INDEX, buffer);
  
  // Save timestamps
  char ts_buffer[512];
  int offset = 0;
  offset += snprintf(ts_buffer + offset, sizeof(ts_buffer) - offset, "T:");
  
  for (int i = 0; i < vending.box_count; i++) {
    if (i > 0) {
      offset += snprintf(ts_buffer + offset, sizeof(ts_buffer) - offset, ",");
    }
    offset += snprintf(ts_buffer + offset, sizeof(ts_buffer) - offset, "%lu", 
                      (unsigned long)vending.box_last_changed[i]);
  }
  
  SettingsUpdateText(HONEY_TIMESTAMP_INDEX, ts_buffer);
  SettingsSave(1);
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Status saved '%s' (0x%08lX)"), buffer, (unsigned long)packed);
}

// Load box status from Settings
void HoneyVending_LoadStatus(void) {
  const char* stored = SettingsText(HONEY_SETTINGS_INDEX);
  uint32_t packed = 0;
  bool valid_data = false;
  
  if (stored && strlen(stored) >= 5 && stored[0] == 'H') {
    packed = (uint32_t)strtoul(stored + 1, nullptr, 16);
    valid_data = true;
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Loaded status '%s' (0x%08lX)"), stored, (unsigned long)packed);
  } else {
    packed = 0x00000000;
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: No saved status, initializing all boxes as EMPTY"));
    
    for (int i = 0; i < vending.box_count; i++) {
      vending.box_status[i] = false;
      vending.box_last_changed[i] = 0;
    }
    HoneyVending_SaveStatus();
    return;
  }

  for (int i = 0; i < vending.box_count; i++) {
    vending.box_status[i] = (packed & (1 << i)) != 0;
  }
  
  // Load timestamps
  const char* ts_stored = SettingsText(HONEY_TIMESTAMP_INDEX);
  if (ts_stored && strlen(ts_stored) > 2 && ts_stored[0] == 'T' && ts_stored[1] == ':') {
    const char* ptr = ts_stored + 2;
    for (int i = 0; i < vending.box_count; i++) {
      vending.box_last_changed[i] = strtoul(ptr, nullptr, 10);
      ptr = strchr(ptr, ',');
      if (ptr) {
        ptr++;
      } else {
        break;
      }
    }
  } else {
    for (int i = 0; i < vending.box_count; i++) {
      vending.box_last_changed[i] = 0;
    }
  }
  
  int available_count = 0;
  for (int i = 0; i < vending.box_count; i++) {
    if (vending.box_status[i]) available_count++;
  }
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Loaded %d/%d boxes as AVAILABLE"), 
         available_count, vending.box_count);
}

// Set status for a specific box (1-N)
void HoneyVending_SetStatus(uint8_t box_id, bool has_honey) {
  if (box_id < 1 || box_id > vending.box_count) {
    AddLog(LOG_LEVEL_ERROR, PSTR("VENDING: Invalid box ID %d (must be 1-%d)"), 
           box_id, vending.box_count);
    return;
  }
  
  vending.box_status[box_id - 1] = has_honey;
  vending.box_last_changed[box_id - 1] = Rtc.utc_time;
  HoneyVending_SaveStatus();
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Box %d → %s (timestamp: %lu)"), 
    box_id, has_honey ? "AVAILABLE" : "EMPTY", (unsigned long)Rtc.utc_time);
  
  HoneyVending_PublishBoxMQTT(box_id);
  
  int available_count = 0;
  for (int i = 0; i < vending.box_count; i++) {
    if (vending.box_status[i]) available_count++;
  }
  
  Response_P(PSTR("{\"total\":%d,\"available\":%d,\"empty\":%d}"),
    vending.box_count, available_count, vending.box_count - available_count);
  
  char topic[64];
  snprintf(topic, sizeof(topic), "beekeeper_%04X/honey/summary", (unsigned int)vending.device_id);
  MqttPublish(topic, true);
}

// Set price for a specific box (1-N)
void HoneyVending_SetPrice(uint8_t box_id, uint32_t price_cents) {
  if (box_id < 1 || box_id > vending.box_count) {
    AddLog(LOG_LEVEL_ERROR, PSTR("VENDING: Invalid box ID %d (must be 1-%d)"), 
           box_id, vending.box_count);
    return;
  }
  
  if (price_cents < 10 || price_cents > 10000) {
    AddLog(LOG_LEVEL_ERROR, PSTR("VENDING: Invalid price %lu cents (must be 10-10000)"), 
           (unsigned long)price_cents);
    return;
  }
  
  char old_price_str[16];
  char new_price_str[16];
  CentsToEuroString(vending.box_price[box_id - 1], old_price_str, sizeof(old_price_str));
  CentsToEuroString(price_cents, new_price_str, sizeof(new_price_str));
  
  vending.box_price[box_id - 1] = price_cents;
  HoneyVending_SavePrices();
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Box %d price: %s → %s"), 
    box_id, old_price_str, new_price_str);
  
  HoneyVending_PublishBoxMQTT(box_id);
}

// Get price for a specific box (1-N)
uint32_t HoneyVending_GetPrice(uint8_t box_id) {
  if (box_id < 1 || box_id > vending.box_count) {
    return DEFAULT_PRICE_CENTS;
  }
  return vending.box_price[box_id - 1];
}

// Get status for a specific box (1-N)
bool HoneyVending_GetStatus(uint8_t box_id) {
  if (box_id < 1 || box_id > vending.box_count) {
    return false;
  }
  return vending.box_status[box_id - 1];
}

// Get timestamp for a specific box (1-N)
uint32_t HoneyVending_GetTimestamp(uint8_t box_id) {
  if (box_id < 1 || box_id > vending.box_count) {
    return 0;
  }
  return vending.box_last_changed[box_id - 1];
}

// Toggle status for a specific box (1-N)
void HoneyVending_ToggleStatus(uint8_t box_id) {
  if (box_id < 1 || box_id > vending.box_count) {
    AddLog(LOG_LEVEL_ERROR, PSTR("VENDING: Invalid box ID %d (must be 1-%d)"), 
           box_id, vending.box_count);
    return;
  }
  
  bool new_status = !vending.box_status[box_id - 1];
  HoneyVending_SetStatus(box_id, new_status);
}

// Select a box for vending operation
void HoneyVending_SelectBox(uint8_t box_id) {
  if (box_id < 1 || box_id > vending.box_count) {
    AddLog(LOG_LEVEL_ERROR, PSTR("VENDING: Invalid box ID %d (must be 1-%d)"), 
           box_id, vending.box_count);
    return;
  }
  
  if (!vending.box_status[box_id - 1]) {
    AddLog(LOG_LEVEL_ERROR, PSTR("VENDING: Box %d is EMPTY - cannot select for vending"), box_id);
    return;
  }
  
  vending.selected_box_id = box_id;
  uint32_t target_price = vending.box_price[box_id - 1];
  
  char price_str[16];
  CentsToEuroString(target_price, price_str, sizeof(price_str));
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Selected Box %d (Price: %s)"), box_id, price_str);
  
  // Reset coin counter for new transaction
  vending.total_cents = 0;
  vending.coins_detected = 0;
  vending.honey_available = false;
  
  HoneyVending_PublishSystemMQTT();
  HoneyVending_DisplayValues();
}


// ========== COMMAND FUNCTIONS ==========

void CmndVendingBoxCount(void) {
  if (XdrvMailbox.data_len > 0) {
    uint8_t new_count = atoi(XdrvMailbox.data);
    if (new_count >= 1 && new_count <= MAX_HONEY_BOX_COUNT) {
      HoneyVending_SetBoxCount(new_count);
      Response_P(PSTR("{\"BoxCount\":%d,\"Max\":%d}"), vending.box_count, MAX_HONEY_BOX_COUNT);
      return;
    } else {
      ResponseCmndError();
      return;
    }
  }
  
  Response_P(PSTR("{\"BoxCount\":%d,\"Max\":%d}"), vending.box_count, MAX_HONEY_BOX_COUNT);
}

void CmndVendingToggle(void) {
  if (XdrvMailbox.data_len > 0) {
    uint8_t box_id = atoi(XdrvMailbox.data);
    if (box_id >= 1 && box_id <= vending.box_count) {
      HoneyVending_ToggleStatus(box_id);
      
      bool new_status = HoneyVending_GetStatus(box_id);
      uint32_t timestamp = HoneyVending_GetTimestamp(box_id);
      uint32_t price = HoneyVending_GetPrice(box_id);
      
      if(new_status==false){ // empty then unlock box - From UI its good to have this ( So that From UI I can unlock it)
        UnlockBoxKey(box_id);
      }

      char price_str[16];
      CentsToEuroString(price, price_str, sizeof(price_str));
      
      Response_P(PSTR("{\"Box\":%d,\"Status\":\"%s\",\"Price\":\"%s\",\"PriceCents\":%lu,\"Timestamp\":%lu}"), 
        box_id, new_status ? "AVAILABLE" : "EMPTY", price_str, (unsigned long)price, (unsigned long)timestamp);
      return;
    }
  }
  ResponseCmndError();
}

void CmndVendingSet(void) {
  if (XdrvMailbox.data_len > 0) {
    char* space_pos = strchr(XdrvMailbox.data, ' ');
    if (space_pos != nullptr) {
      *space_pos = '\0';
      uint8_t box_id = atoi(XdrvMailbox.data);
      uint8_t status = atoi(space_pos + 1);
      
      if (box_id >= 1 && box_id <= vending.box_count) {
        HoneyVending_SetStatus(box_id, status != 0);
        ResponseCmndDone();
        return;
      }
    }
  }
  ResponseCmndError();
}

void CmndVendingSetPrice(void) {
  if (XdrvMailbox.data_len > 0) {
    char* space_pos = strchr(XdrvMailbox.data, ' ');
    if (space_pos != nullptr) {
      *space_pos = '\0';
      uint8_t box_id = atoi(XdrvMailbox.data);
      uint32_t price_cents = atoi(space_pos + 1);
      
      if (box_id >= 1 && box_id <= vending.box_count) {
        HoneyVending_SetPrice(box_id, price_cents);
        
        char price_str[16];
        CentsToEuroString(price_cents, price_str, sizeof(price_str));
        
        Response_P(PSTR("{\"Box\":%d,\"Price\":\"%s\",\"PriceCents\":%lu}"), 
          box_id, price_str, (unsigned long)price_cents);
        return;
      }
    }
  }
  ResponseCmndError();
}

void CmndVendingSelectBox(void) {
  if (XdrvMailbox.data_len > 0) {
    uint8_t box_id = atoi(XdrvMailbox.data);
    if (box_id >= 1 && box_id <= vending.box_count) {
      if (vending.box_status[box_id - 1]) {
        HoneyVending_SelectBox(box_id);
        
        uint32_t price = HoneyVending_GetPrice(box_id);
        char price_str[16];
        CentsToEuroString(price, price_str, sizeof(price_str));
        
        Response_P(PSTR("{\"SelectedBox\":%d,\"Price\":\"%s\",\"PriceCents\":%lu}"), 
          box_id, price_str, (unsigned long)price);
        return;
      } else {
        Response_P(PSTR("{\"Error\":\"Box %d is EMPTY\"}"), box_id);
        return;
      }
    }
  }
  
  // Deselect (box_id = 0)
  vending.selected_box_id = 0;
  vending.total_cents = 0;
  vending.coins_detected = 0;
  vending.honey_available = false;
  
  Response_P(PSTR("{\"SelectedBox\":0,\"Status\":\"Deselected\"}"));
}

void CmndVendingBoxStatus(void) {
  Response_P(PSTR("{\"Boxes\":["));
  
  for (int i = 1; i <= vending.box_count; i++) {
    bool has_honey = HoneyVending_GetStatus(i);
    uint32_t timestamp = HoneyVending_GetTimestamp(i);
    uint32_t price = HoneyVending_GetPrice(i);
    
    char price_str[16];
    CentsToEuroString(price, price_str, sizeof(price_str));
    
    if (i > 1) ResponseAppend_P(PSTR(","));
    ResponseAppend_P(PSTR("{\"id\":%d,\"status\":\"%s\",\"price\":\"%s\",\"price_cents\":%lu,\"timestamp\":%lu}"), 
      i, has_honey ? "AVAILABLE" : "EMPTY", price_str, (unsigned long)price, (unsigned long)timestamp);
  }
  
  ResponseAppend_P(PSTR("]}"));
}

void CmndVendingStatus(void) {
  char total_str[16];
  char target_str[16];
  CentsToEuroString(vending.total_cents, total_str, sizeof(total_str));
  
  uint32_t target_cents = 0;
  if (vending.selected_box_id > 0) {
    target_cents = vending.box_price[vending.selected_box_id - 1];
  }
  CentsToEuroString(target_cents, target_str, sizeof(target_str));
  
  Response_P(PSTR("{\"Total\":\"%s\",\"Target\":\"%s\",\"SelectedBox\":%d,\"Coins\":%d,\"HoneyAvailable\":%d,\"BoxCount\":%d,\"DeviceID\":\"%04X\"}"),
    total_str, target_str, vending.selected_box_id, vending.coins_detected, 
    vending.honey_available ? 1 : 0, vending.box_count, (unsigned int)vending.device_id);
}

void CmndVendingDisplay(void) {
  HoneyVending_DisplayValues();
  ResponseCmndDone();
}

void CmndVendingReset(void) {
  vending.total_cents = 0;
  vending.coins_detected = 0;
  vending.honey_available = false;
  vending.pulse_count = 0;
  vending.selected_box_id = 0;
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: System reset - ready for new customer"));
  
  HoneyVending_PublishSystemMQTT();
  HoneyVending_UpdateLCD();
  ResponseCmndDone();
}

void CmndVendingTest(void) {
  if (XdrvMailbox.data_len > 0) {
    uint32_t test_pulses = atoi(XdrvMailbox.data);
    if (test_pulses > 0) {
      vending.pulse_count = test_pulses;
      vending.last_pulse_ms = millis() - COIN_TIMEOUT_MS - 100;
      
      AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Test mode - simulating %lu pulses"), 
        (unsigned long)test_pulses);
      ResponseCmndDone();
      return;
    }
  }
  ResponseCmndError();
}

void CmndVendingDebug(void) {
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: === Debug Info ==="));
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Device ID: %04X"), (unsigned int)vending.device_id);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Box count: %d (max: %d)"), vending.box_count, MAX_HONEY_BOX_COUNT);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Selected box: %d"), vending.selected_box_id);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Current pulse count: %lu"), (unsigned long)vending.pulse_count);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Last pulse: %lu ms ago"), vending.last_pulse_ms > 0 ? (millis() - vending.last_pulse_ms) : 0);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: GPIO%d state: %d"), HONEY_VENDING_GPIO, digitalRead(HONEY_VENDING_GPIO));
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Current UTC time: %lu"), (unsigned long)Rtc.utc_time);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: SR state: 0x%06lX  unlock_bit: %d  unlock_timer: %lu"),
    (unsigned long)honey_sr_state, honey_unlock_bit, (unsigned long)honey_unlock_timer);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Servo GPIO: %d  Active: %d  Reject=%d° Center=%d° Accept=%d°"),
    SERVO_GPIO, coin_servo_active, PHYS_REJECT_DEG, PHYS_CENTER_DEG, PHYS_ACCEPT_DEG);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: LCD init: %d  MCP23017 init: %d"), vending.lcd_initialized, vending.mcp_initialized);
  ResponseCmndDone();
}

void CmndVendingRawSettings(void) {
  const char* stored = SettingsText(HONEY_SETTINGS_INDEX);
  const char* ts_stored = SettingsText(HONEY_TIMESTAMP_INDEX);
  const char* count_stored = SettingsText(HONEY_BOX_COUNT_INDEX);
  const char* price_stored = SettingsText(HONEY_PRICE_INDEX);
  
  Response_P(PSTR("{\"RawSettings\":\"%s\",\"RawTimestamps\":\"%s\",\"RawBoxCount\":\"%s\",\"RawPrices\":\"%s\"}"), 
    stored ? stored : "null", 
    ts_stored ? ts_stored : "null", 
    count_stored ? count_stored : "null",
    price_stored ? price_stored : "null");
}

void CmndVendingClearAll(void) {
  for (int i = 0; i < vending.box_count; i++) {
    vending.box_status[i] = false;
    vending.box_last_changed[i] = Rtc.utc_time;
  }
  HoneyVending_SaveStatus();
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: All %d boxes cleared to EMPTY"), vending.box_count);
  
  HoneyVending_PublishAllBoxesMQTT();
  
  ResponseCmndDone();
}

void CmndVendingFillAll(void) {
  for (int i = 0; i < vending.box_count; i++) {
    vending.box_status[i] = true;
    vending.box_last_changed[i] = Rtc.utc_time;
  }
  HoneyVending_SaveStatus();
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: All %d boxes set to AVAILABLE"), vending.box_count);
  
  HoneyVending_PublishAllBoxesMQTT();
  
  ResponseCmndDone();
}

void CmndVendingPublish(void) {
  HoneyVending_PublishAllBoxesMQTT();
  HoneyVending_PublishSystemMQTT();
  ResponseCmndDone();
}

void CmndVendingDiscovery(void) {
  HoneyVending_PublishDiscovery();
  ResponseCmndDone();
}

// Lock control commands 
void CmndVendingUnlock(void) {
  uint8_t box_id = atoi(XdrvMailbox.data);
  if (box_id >= 1 && box_id <= vending.box_count) {
    UnlockBoxKey(box_id);
    Response_P(PSTR("{\"Box\":%d,\"Status\":\"Unlocked\"}"), box_id);
    return;
  }
  ResponseCmndError();
}

// Motor command: VendingMotor COIN_ACCEPT | COIN_REJECT | RESET
void CmndVendingMotor(void) {
  if (XdrvMailbox.data_len > 0) {
    if (strcasecmp(XdrvMailbox.data, "COIN_ACCEPT") == 0) {
      Motor_DoAction(COIN_ACCEPT);
      Response_P(PSTR("{\"Motor\":\"COIN_ACCEPT\",\"Physical_deg\":%d}"),
        PHYS_ACCEPT_DEG);
      return;
    } else if (strcasecmp(XdrvMailbox.data, "COIN_REJECT") == 0) {
      Motor_DoAction(COIN_REJECT);
      Response_P(PSTR("{\"Motor\":\"COIN_REJECT\",\"Physical_deg\":%d}"),
        PHYS_REJECT_DEG);
      return;
    } else if (strcasecmp(XdrvMailbox.data, "RESET") == 0) {
      Motor_DoAction(MOTOR_RESET);
      Response_P(PSTR("{\"Motor\":\"RESET\",\"Physical_deg\":%d}"), PHYS_CENTER_DEG);
      return;
    }
  }
  // Usage hint on bad input
  Response_P(PSTR("{\"Error\":\"Usage: VendingMotor COIN_ACCEPT|COIN_REJECT|RESET\"}"));
}

// LCD command: VendingLCDWrite <row> <text>
void CmndVendingLCDWrite(void) {
  if (XdrvMailbox.data_len > 0) {
    char* space_pos = strchr(XdrvMailbox.data, ' ');
    if (space_pos != nullptr) {
      *space_pos = '\0';
      uint8_t row = (uint8_t)atoi(XdrvMailbox.data);
      const char* text = space_pos + 1;
      if (row < LCD_ROWS) {
        LCD_WriteText(row, 0, text);
        Response_P(PSTR("{\"LCD\":\"OK\",\"Row\":%d,\"Text\":\"%s\"}"), row, text);
        return;
      }
    }
  }
  Response_P(PSTR("{\"Error\":\"Usage: VendingLCDWrite <row 0-3> <text>\"}"));
}

// LCD clear command: VendingLCDClear
void CmndVendingLCDClear(void) {
  LCD_Clear();
  ResponseCmndDone();
}


// Command definitions
const char kHoneyVendingCommands[] PROGMEM = 
  "Vending|"
  "Status|Toggle|Set|BoxStatus|Display|Reset|Test|Debug|RawSettings|ClearAll|FillAll|Publish|Discovery|BoxCount|SetPrice|SelectBox|Unlock|Motor|LCDWrite|LCDClear";

void (* const HoneyVendingCommand[])(void) PROGMEM = {
  &CmndVendingStatus, &CmndVendingToggle, &CmndVendingSet, &CmndVendingBoxStatus,
  &CmndVendingDisplay, &CmndVendingReset, &CmndVendingTest, &CmndVendingDebug,
  &CmndVendingRawSettings, &CmndVendingClearAll, &CmndVendingFillAll, &CmndVendingPublish,
  &CmndVendingDiscovery, &CmndVendingBoxCount, &CmndVendingSetPrice, &CmndVendingSelectBox,
  &CmndVendingUnlock, &CmndVendingMotor,
  &CmndVendingLCDWrite, &CmndVendingLCDClear
};


// ========== DYNAMIC HTML GENERATION ==========

void HoneyVending_ShowWebButton(void) {
  // Inject CSS and JavaScript
  WSContentSend_P(PSTR(
    "<style>"
    ".honey-grid{display:grid;grid-template-columns:repeat(5,1fr);gap:8px;margin:10px 0;}"
    ".honey-grid button{padding:10px 6px;font-size:0.85rem;min-width:50px;display:flex;flex-direction:column;align-items:center;line-height:1.3;border:none;cursor:pointer;border-radius:5px;}"
    ".honey-available{background-color:#4CAF50;color:white;}"
    ".honey-empty{background-color:#f44336;color:white;}"
    ".box-number{font-weight:bold;font-size:0.95rem;margin-bottom:3px;}"
    ".box-price{font-size:0.8rem;font-weight:bold;margin:3px 0;}"
    ".box-date{font-size:0.7rem;opacity:0.9;margin-top:3px;}"
    "</style>"
    "<style>"
    "#priceModal{display:none;position:fixed;z-index:1000;left:0;top:0;width:100%%;height:100%%;background-color:rgba(0,0,0,0.4);}"
    ".modal-content{background-color:#fefefe;color:#000;margin:10%% auto;padding:20px;border:1px solid #888;width:90%%;max-width:400px;border-radius:8px;}"
    ".modal-header{font-size:1.2rem;font-weight:bold;margin-bottom:15px;}"
    ".modal-body{margin:15px 0;}"
    ".modal-input{width:100%%;padding:8px;margin:5px 0;font-size:1rem;box-sizing:border-box;}"
    ".modal-buttons{display:flex;gap:10px;margin-top:15px;}"
    ".modal-buttons button{flex:1;padding:10px;font-size:1rem;cursor:pointer;border:none;border-radius:5px;}"
    ".btn-save{background-color:#4CAF50;color:white;}"
    ".btn-cancel{background-color:#f44336;color:white;}"
    "</style>"
    "<script>"
    "var boxPrices=%s;"
    "function toggleBox(id){"
      "var btn=document.getElementById('box'+id);"
      "var wasEmpty=btn.classList.contains('honey-empty');"
      "if(wasEmpty){"
        "showPriceModal(id);"
      "}else{"
        "fetch('/cm?cmnd=VendingToggle '+id)"
        ".then(r=>r.json())"
        ".then(data=>{"
          "console.log('Toggle result:',data);"
          "setTimeout(()=>location.reload(),300);"
        "})"
        ".catch(e=>console.error('Toggle failed:',e));"
      "}"
    "}"
    "function showPriceModal(boxId){"
      "var modal=document.getElementById('priceModal');"
      "var currentPrice=(boxPrices[boxId-1]/100).toFixed(2);"
      "document.getElementById('modalBoxId').textContent=boxId;"
      "document.getElementById('modalCurrentPrice').textContent=currentPrice;"
      "document.getElementById('modalNewPrice').value=currentPrice;"
      "modal.style.display='block';"
      "document.getElementById('modalNewPrice').focus();"
    "}"
    "function closePriceModal(){"
      "document.getElementById('priceModal').style.display='none';"
    "}"
    "function savePriceAndToggle(){"
      "var boxId=parseInt(document.getElementById('modalBoxId').textContent);"
      "var newPrice=parseFloat(document.getElementById('modalNewPrice').value);"
      "if(isNaN(newPrice)||newPrice<0.1||newPrice>100){"
        "alert('Invalid price! Must be between €0.10 and €100.00');"
        "return;"
      "}"
      "var priceCents=Math.round(newPrice*100);"
      "fetch('/cm?cmnd=VendingSetPrice '+boxId+' '+priceCents)"
      ".then(r=>r.json())"
      ".then(data=>{"
        "console.log('Price set:',data);"
        "return fetch('/cm?cmnd=VendingToggle '+boxId);"
      "})"
      ".then(()=>{"
        "setTimeout(()=>location.reload(),300);"
      "})"
      ".catch(e=>console.error('Save failed:',e));"
      "closePriceModal();"
    "}"
    "</script>"
  ), 
  "[]"  // We'll build this below
  );
  
  // Build JavaScript array of prices
  WSContentSend_P(PSTR("<script>boxPrices=["));
  for (int i = 0; i < vending.box_count; i++) {
    if (i > 0) WSContentSend_P(PSTR(","));
    WSContentSend_P(PSTR("%lu"), (unsigned long)vending.box_price[i]);
  }
  WSContentSend_P(PSTR("];</script>"));
  
  // Show coin counter if a box is selected
  if (vending.selected_box_id > 0) {
    char target_str[16];
    char total_str[16];
    uint32_t target_cents = vending.box_price[vending.selected_box_id - 1];
    CentsToEuroString(target_cents, target_str, sizeof(target_str));
    CentsToEuroString(vending.total_cents, total_str, sizeof(total_str));
    
    WSContentSend_P(PSTR(
      "<div style='background-color:#FFF3CD;border:1px solid #FFD700;padding:10px;margin:10px 0;border-radius:5px;'>"
      "<b>🎯 Selected Box:</b> %d | <b>Target:</b> %s | <b>Inserted:</b> %s | <b>Coins:</b> %d"
      "</div>"
    ), vending.selected_box_id, target_str, total_str, vending.coins_detected);
  }
  
  // Main header
  WSContentSend_P(PSTR(
    "<p><b>🍯 Honey Vending Machine (ID: %04X, Boxes: %d/%d) 2</b></p>"
    "<div class='honey-grid'>"
  ), (unsigned int)vending.device_id, vending.box_count, MAX_HONEY_BOX_COUNT);
  
  // Generate grid buttons with box number, price, and date
  for (int i = 1; i <= vending.box_count; i++) {
    bool has_honey = HoneyVending_GetStatus(i);
    uint32_t timestamp = HoneyVending_GetTimestamp(i);
    uint32_t price_cents = HoneyVending_GetPrice(i);
    
    const char* css_class = has_honey ? "honey-available" : "honey-empty";
    const char* icon = has_honey ? "🍯 " : "";
    
    char price_str[16];
    CentsToEuroString(price_cents, price_str, sizeof(price_str));
    
    char date_str[32] = "";
    if (timestamp > 0) {
      TIME_T tm;
      BreakTime(timestamp, tm);
      snprintf(date_str, sizeof(date_str), "📅 %02d/%02d %02d:%02d", 
               tm.day_of_month, tm.month, tm.hour, tm.minute);
    } else {
      snprintf(date_str, sizeof(date_str), "📅 --/-- --:--");
    }
    
    WSContentSend_P(PSTR(
      "<button id='box%d' class='%s' onclick='toggleBox(%d)'>"
      "<span class='box-number'>%sBox %d</span>"
      "<span class='box-price'>💰 %s</span>"
      "<span class='box-date'>%s</span>"
      "</button>"
    ), i, css_class, i, icon, i, price_str, date_str);
  }
  
  WSContentSend_P(PSTR("</div>"));
  
  // Price editing modal
  WSContentSend_P(PSTR(
    "<div id='priceModal'>"
    "<div class='modal-content'>"
    "<div class='modal-header'>💰 Set Price for Box <span id='modalBoxId'>1</span></div>"
    "<div class='modal-body'>"
    "<p><b>Current Price:</b> €<span id='modalCurrentPrice'>5.00</span></p>"
    "<p><b>New Price (€):</b></p>"
    "<input type='number' id='modalNewPrice' class='modal-input' min='0.10' max='100' step='0.01' value='5.00'>"
    "</div>"
    "<div class='modal-buttons'>"
    "<button class='btn-save' onclick='savePriceAndToggle()'>💾 Save</button>"
    "<button class='btn-cancel' onclick='closePriceModal()'>❌ Cancel</button>"
    "</div>"
    "</div>"
    "</div>"
  ));
}


// ========== USER LOOP ==========

void userLoop() {
  server.handleClient();
}


// ========== ISR AND COIN DETECTION ==========

static void IRAM_ATTR HoneyVending_PulseISR(void) {
  uint32_t now = millis();
  
  if (vending.pulse_count > 0 && (now - vending.last_pulse_ms) < PULSE_DEBOUNCE_MS) {
    return;
  }
  
  if (vending.pulse_count == 0) {
    vending.first_pulse_ms = now;
  }
  
  vending.pulse_count++;
  vending.last_pulse_ms = now;
}

uint32_t PulsesToCents(uint32_t pulses) {
  // Ranges tolerate extra pulses from the coin acceptor
  if (pulses == 1)                  return 10;   // 10 cent
  if (pulses >= 2  && pulses <= 4)  return 20;   // 20 cent
  if (pulses >= 5  && pulses <= 7)  return 50;   // 50 cent
  if (pulses >= 10 && pulses <= 14) return 100;  // 1 euro
  if (pulses >= 20 && pulses <= 25) return 200;  // 2 euro
  return 0;
}

void CentsToEuroString(uint32_t cents, char* buffer, size_t len) {
  uint32_t euros = cents / 100;
  uint32_t cents_part = cents % 100;
  snprintf(buffer, len, "€%lu.%02lu", (unsigned long)euros, (unsigned long)cents_part);
}

void HoneyVending_DisplayValues(void) {
  char current_str[16];
  char required_str[16];
  uint32_t remaining_cents = 0;
  
  CentsToEuroString(vending.total_cents, current_str, sizeof(current_str));
  
  uint32_t target_cents = 0;
  if (vending.selected_box_id > 0 && vending.selected_box_id <= vending.box_count) {
    target_cents = vending.box_price[vending.selected_box_id - 1];
  }
  CentsToEuroString(target_cents, required_str, sizeof(required_str));
  
  if (vending.total_cents < target_cents) {
    remaining_cents = target_cents - vending.total_cents;
  }
  
  char remaining_str[16];
  CentsToEuroString(remaining_cents, remaining_str, sizeof(remaining_str));
  
  AddLog(LOG_LEVEL_INFO, PSTR("DISPLAY: Current=%s Required=%s Remaining=%s"), 
    current_str, required_str, remaining_str);
}

void HoneyVending_HoneyAvailable(void) {
  if (vending.selected_box_id > 0) {
    
    UnlockBoxKey(vending.selected_box_id);
    Motor_DoAction(COIN_ACCEPT);

    char total_str[16];
    CentsToEuroString(vending.total_cents, total_str, sizeof(total_str));
    
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: ╔════════════════════════════════════╗"));
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: ║  🍯🍯 HONEY IS AVAILABLE! 🍯        ║"));
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: ║  Box %d - Target reached!          ║"), vending.selected_box_id);
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: ║  Total: %s                         ║"), total_str);
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: ╚════════════════════════════════════╝"));
    
    HoneyVending_PublishSystemMQTT();
    
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Auto-resetting for next customer..."));
    
    // Mark box as dispensed (set to EMPTY)
    HoneyVending_SetStatus(vending.selected_box_id, false);
    // Reset the vending machine
    CmndVendingReset();
  }
}


// ========== SHIFT REGISTER / LOCK CONTROL FUNCTIONS ==========
// ── Low-level bit-bang ────────────────────────────────────────────────────────

static void HoneySR_Write(uint32_t bits) {
  honey_sr_state = bits & 0x00FFFFFF;
#ifdef HONEY_BOARD_12CH
  const int chain_bits = 40;
  uint64_t chain = 0;
  for (uint8_t i = 0; i < 12; i++) {
    if (honey_sr_state & (1UL << i)) chain |= 1ULL << kLockBit[i];
    if (i < vending.box_count && vending.box_status[i]) {  // honey inside: button LED + box light on
      chain |= (1ULL << kButtonLed[i]) | (1ULL << kBoxLight[i]);
    }
  }
#else
  const int chain_bits = 2 * HONEY_SR_BITS;
  // Chain: ESP → module I (lights) → module II (relays). The first 24 bits shifted end up in module II.
  uint64_t chain = ((uint64_t)honey_sr_state << HONEY_SR_BITS) | (honey_led_state & 0x00FFFFFF);
#endif
  digitalWrite(HONEY_SR_LATCH_PIN, LOW);
  for (int i = chain_bits - 1; i >= 0; i--) {
    digitalWrite(HONEY_SR_CLOCK_PIN, LOW);
    digitalWrite(HONEY_SR_DATA_PIN, (chain >> i) & 1);
    digitalWrite(HONEY_SR_CLOCK_PIN, HIGH);
  }
  digitalWrite(HONEY_SR_LATCH_PIN, HIGH);
}

static void HoneySR_SetBit(uint8_t bit, bool on) {
  if (bit >= HONEY_SR_BITS) return;
  if (on) honey_sr_state |=  (1UL << bit);
  else    honey_sr_state &= ~(1UL << bit);
  HoneySR_Write(honey_sr_state);
}

static void UnlockBoxKey(uint8_t box_id) {
  if (box_id < 1 || box_id > vending.box_count) return;  // only boxes in use (VendingBoxCount)
  uint8_t bit = box_id - 1; // 1-based is more human-readable (box 1 is Q0, box 2 is Q1, etc.)

  honey_sr_state = 0;  // only one lock at a time: release the previous one
  HoneySR_SetBit(bit, true);
  honey_unlock_bit   = bit;
  honey_unlock_timer = TasmotaGlobal.uptime;
  AddLog(LOG_LEVEL_INFO, PSTR("HONEY: Q%d → HIGH (unlocked)"), bit);
}

static void ShiftReg_Init(void) {
  pinMode(HONEY_SR_DATA_PIN,  OUTPUT);
  pinMode(HONEY_SR_CLOCK_PIN, OUTPUT);
  pinMode(HONEY_SR_LATCH_PIN, OUTPUT);
  digitalWrite(HONEY_SR_DATA_PIN,  LOW);
  digitalWrite(HONEY_SR_CLOCK_PIN, LOW);
  digitalWrite(HONEY_SR_LATCH_PIN, HIGH);
  HoneySR_Write(0);
#ifdef HONEY_BOARD_12CH
  pinMode(HONEY_CANCEL_PIN, INPUT);
  pinMode(HONEY_SR_ENABLE_PIN, OUTPUT);
  digitalWrite(HONEY_SR_ENABLE_PIN, HIGH);  // registers are clean now, switch outputs on
#endif
  AddLog(LOG_LEVEL_INFO, PSTR("HONEY: Driver initialized, all outputs LOW"));
}


// ========== DS3218 270° SERVO MOTOR FUNCTIONS (Coin Gate) ==========

// Initialize DS3218 servo — assign GPIO and move to center
void Motor_Init(void) {
  ledcAttach(SERVO_GPIO, 50, 16);                    // pin, 50Hz, 16-bit resolution
  ledcWrite(SERVO_GPIO, ServoToDuty(SERVO_CENTER));  // Boot to center position
  coin_servo_active = false;
  coin_servo_timer  = 0;
  AddLog(LOG_LEVEL_INFO, PSTR("MOTOR: DS3218 servo ready | GPIO%d | "
    "Reject=%d deg  Center=%d deg  Accept=%d deg"),
    SERVO_GPIO, PHYS_REJECT_DEG, PHYS_CENTER_DEG, PHYS_ACCEPT_DEG);
}

// Perform a named coin gate action
void Motor_DoAction(MotorAction_t action) {
  switch (action) {
    case COIN_ACCEPT:
      ledcWrite(SERVO_GPIO, ServoToDuty(SERVO_ACCEPT));
      coin_servo_timer  = millis();
      coin_servo_active = true;
      AddLog(LOG_LEVEL_INFO, PSTR("MOTOR: COIN_ACCEPT → %d deg physical (~%d us)"),
        PHYS_ACCEPT_DEG, 500 + (SERVO_ACCEPT * 2000 / 180));
      break;

    case COIN_REJECT:
      ledcWrite(SERVO_GPIO, ServoToDuty(SERVO_REJECT));
      coin_servo_timer  = millis();
      coin_servo_active = true;
      AddLog(LOG_LEVEL_INFO, PSTR("MOTOR: COIN_REJECT → %d deg physical (~%d us)"),
        PHYS_REJECT_DEG, 500 + (SERVO_REJECT * 2000 / 180));
      break;

    case MOTOR_RESET:
      ledcWrite(SERVO_GPIO, ServoToDuty(SERVO_CENTER));
      coin_servo_active = false;
      AddLog(LOG_LEVEL_INFO, PSTR("MOTOR: RESET → %d deg physical (center)"),
        PHYS_CENTER_DEG);
      break;
  }
}

// Auto-return servo to center after SERVO_RETURN_TIME ms — call from Every100ms
static void Motor_ServoCheck(void) {
  if (coin_servo_active && (millis() - coin_servo_timer > SERVO_RETURN_TIME)) {
    Motor_DoAction(MOTOR_RESET);
  }
}


// ========== LCD 2004 FUNCTIONS (I2C, GPIO21=SDA, GPIO22=SCL) ==========

void LCD_Init(void) {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  // Tasmota 15.4+ LiquidCrystal_I2C talks to the bus through a pointer that
  // starts empty; without this, lcd.init() crashes (Guru Meditation, LoadProhibited).
  lcd.setWire(&Wire);
  lcd.init();
  lcd.backlight();
  lcd.clear();

  vending.lcd_initialized = true;

  AddLog(LOG_LEVEL_INFO, PSTR("LCD: Initialized 20x4 at I2C 0x%02X (SDA=%d SCL=%d)"),
    LCD_I2C_ADDR, I2C_SDA_PIN, I2C_SCL_PIN);

  LCD_WriteText(0, 0, "   Honig Automat    ");
  LCD_WriteText(1, 0, "   Starte...        ");
}

void LCD_WriteText(uint8_t row, uint8_t col, const char* text) {
  if (!vending.lcd_initialized) {
    AddLog(LOG_LEVEL_ERROR, PSTR("LCD: Not initialized — call LCD_Init() first"));
    return;
  }
  if (row >= LCD_ROWS || col >= LCD_COLS) {
    AddLog(LOG_LEVEL_ERROR, PSTR("LCD: Invalid position row=%d col=%d (max row=%d col=%d)"),
      row, col, LCD_ROWS - 1, LCD_COLS - 1);
    return;
  }

  uint8_t available = LCD_COLS - col;
  char padded[LCD_COLS + 1];
  memset(padded, ' ', LCD_COLS);
  memcpy(padded, text, strnlen(text, available));
  padded[available] = '\0';

  lcd.setCursor(col, row);
  lcd.print(padded);

  AddLog(LOG_LEVEL_DEBUG, PSTR("LCD: Row%d Col%d → \"%s\""), row, col, padded);
}

void LCD_Clear(void) {
  if (!vending.lcd_initialized) return;
  lcd.clear();
  AddLog(LOG_LEVEL_INFO, PSTR("LCD: Screen cleared"));
}

void CentsToLCDString(uint32_t cents, char* buffer, size_t len) {
  snprintf(buffer, len, "%lu.%02lu Euro", (unsigned long)(cents / 100), (unsigned long)(cents % 100));
}

void HoneyVending_UpdateLCD(void) {
  if (!vending.lcd_initialized) return;

  if (vending.selected_box_id == 0) {
    LCD_WriteText(0, 0, "   Honig Automat    ");
    LCD_WriteText(1, 0, "                    ");
    LCD_WriteText(2, 0, " Bitte Box waehlen  ");
    LCD_WriteText(3, 0, "   zum Starten...   ");
    return;
  }

  uint32_t price_cents     = vending.box_price[vending.selected_box_id - 1];
  uint32_t inserted_cents  = vending.total_cents;
  uint32_t remaining_cents = (inserted_cents < price_cents) ? (price_cents - inserted_cents) : 0;

  char amount[14];
  char line[LCD_COLS + 1];

  snprintf(line, sizeof(line), "Box %d gewaehlt     ", vending.selected_box_id);
  LCD_WriteText(0, 0, line);

  CentsToLCDString(price_cents, amount, sizeof(amount));
  snprintf(line, sizeof(line), "Gesamt:   %s", amount);
  LCD_WriteText(1, 0, line);

  CentsToLCDString(inserted_cents, amount, sizeof(amount));
  snprintf(line, sizeof(line), "Eingeworfen:%s", amount);
  LCD_WriteText(2, 0, line);

  CentsToLCDString(remaining_cents, amount, sizeof(amount));
  snprintf(line, sizeof(line), "Noch:     %s", amount);
  LCD_WriteText(3, 0, line);
}


// ========== MCP23017 BUTTON FUNCTIONS (I2C, GPIO21=SDA, GPIO22=SCL) ==========

static void MCP23017_WriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MCP23017_I2C_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

static uint8_t MCP23017_ReadReg(uint8_t reg) {
  Wire.beginTransmission(MCP23017_I2C_ADDR);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom((uint8_t)MCP23017_I2C_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void MCP23017_Init(void) {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  MCP23017_WriteReg(MCP23017_IODIRA, 0xFF);
  MCP23017_WriteReg(MCP23017_IODIRB, 0xFF);
  MCP23017_WriteReg(MCP23017_GPPUA,  0xFF);
  MCP23017_WriteReg(MCP23017_GPPUB,  0xFF);

  vending.mcp_initialized  = true;
  vending.last_button_state = 0xFFFF;

  AddLog(LOG_LEVEL_INFO, PSTR("MCP23017: Initialized at I2C 0x%02X — 16 inputs with pull-ups (SDA=%d SCL=%d)"),
    MCP23017_I2C_ADDR, I2C_SDA_PIN, I2C_SCL_PIN);
}

uint16_t MCP23017_ReadButtons(void) {
  if (!vending.mcp_initialized) {
    AddLog(LOG_LEVEL_ERROR, PSTR("MCP23017: Not initialized — call MCP23017_Init() first"));
    return 0xFFFF;
  }
  uint8_t gpa = MCP23017_ReadReg(MCP23017_GPIOA);
  uint8_t gpb = MCP23017_ReadReg(MCP23017_GPIOB);
  uint16_t raw = (uint16_t)(gpa | ((uint16_t)gpb << 8));
#ifdef HONEY_BOARD_12CH
  // Same order as the handler expects: button 1 = Cancel, button 2 = box 1, ...
  uint16_t ordered = 0xFFFF;
  if (digitalRead(HONEY_CANCEL_PIN) == LOW) ordered &= ~1;
  for (uint8_t i = 0; i < 12; i++) {
    if (!(raw & (1 << kButtonPin[i]))) ordered &= ~(1 << (i + 1));
  }
  return ordered;
#else
  return raw;
#endif
}

// Single button action handler — called from Every100ms on debounced edge detection
void HoneyVending_HandleButtonPress(uint8_t button_number) {
  uint8_t box_id = button_number - 1;  // button 1 = CANCEL, button 2 → box 1, button 3 → box 2, etc.

  AddLog(LOG_LEVEL_INFO, PSTR("BUTTONS: *** Button %d PRESSED ***"), button_number);

  if (button_number == CANCEL_BUTTON_NUMBER) {
    AddLog(LOG_LEVEL_INFO, PSTR("BUTTONS: ABBRECHEN gedrueckt — Vorgang wird zurueckgesetzt"));
    LCD_WriteText(0, 0, "    ABBRECHEN...    ");
    LCD_WriteText(1, 0, "  Vorgang beendet   ");
    LCD_WriteText(2, 0, "                    ");
    LCD_WriteText(3, 0, " Bitte Box waehlen  ");
    Motor_DoAction(COIN_REJECT);
    CmndVendingReset();

  } else if (box_id < 1 || box_id > vending.box_count) {
    AddLog(LOG_LEVEL_INFO, PSTR("BUTTONS: Taste %d hat keine Box zugewiesen (Boxanzahl = %d)"),
      button_number, vending.box_count);
    LCD_WriteText(0, 0, "  Ungueltige Box!   ");
    LCD_WriteText(1, 0, " Keine Box vergeben ");
    LCD_WriteText(2, 0, "                    ");
    LCD_WriteText(3, 0, " Bitte Box waehlen  ");

  } else if (!vending.box_status[box_id - 1]) {
    AddLog(LOG_LEVEL_INFO, PSTR("BUTTONS: Box %d ist LEER — Benutzer wird informiert"), box_id);
    char line0[LCD_COLS + 1];
    snprintf(line0, sizeof(line0), "   Box %2d ist LEER  ", box_id);
    LCD_WriteText(0, 0, line0);
    LCD_WriteText(1, 0, "  Bitte eine andere ");
    LCD_WriteText(2, 0, "   Box auswaehlen   ");
    LCD_WriteText(3, 0, "                    ");

  } else {
    uint32_t price_cents = vending.box_price[box_id - 1];
    char price_log[16];   // for console log — uses € symbol
    char price_lcd[16];   // for LCD display — uses "Euro" text
    CentsToEuroString(price_cents, price_log, sizeof(price_log));
    CentsToLCDString(price_cents, price_lcd, sizeof(price_lcd));

    AddLog(LOG_LEVEL_INFO, PSTR("BUTTONS: Box %d selected — Price: %s"), box_id, price_log);

    HoneyVending_SelectBox(box_id);

    char line0[LCD_COLS + 1];
    char line1[LCD_COLS + 1];
    snprintf(line0, sizeof(line0), "  Box %2d gewaehlt   ", box_id);
    snprintf(line1, sizeof(line1), "  Preis: %-11s", price_lcd);
    LCD_WriteText(0, 0, line0);
    LCD_WriteText(1, 0, line1);
    LCD_WriteText(2, 0, "  Bitte Muenzen     ");
    LCD_WriteText(3, 0, "  einwerfen...      ");
  }
}


// ========== INIT AND LOOP ==========
void HoneyVending_ConfigureDevice() {
   // ── Auto-configure device name and hostname if not already set ──────────────
  // Sets: Friendly Name = "Honey"
  //       Hostname       = "beekeeper-XXXX"  (XXXX = last 4 hex digits of chip ID)
  //       MQTT Topic     = "beekeeper_XXXX"
  char desired_name[]      = "Beekeeper";
  char desired_hostname[32];
  char desired_topic[32];
  snprintf(desired_hostname, sizeof(desired_hostname), "beekeeper-%04X", (unsigned int)vending.device_id);
  snprintf(desired_topic,    sizeof(desired_topic),    "beekeeper_%04X", (unsigned int)vending.device_id);

  bool need_save = false;

  if (strcmp(SettingsText(SET_DEVICENAME), desired_name) != 0) {
    SettingsUpdateText(SET_DEVICENAME, desired_name);
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Device name set to '%s'"), desired_name);
    need_save = true;
  }

  if (strcmp(SettingsText(SET_HOSTNAME), desired_hostname) != 0) {
    SettingsUpdateText(SET_HOSTNAME, desired_hostname);
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Hostname set to '%s'"), desired_hostname);
    need_save = true;
  }

  if (strcmp(SettingsText(SET_MQTT_TOPIC), desired_topic) != 0) {
    SettingsUpdateText(SET_MQTT_TOPIC, desired_topic);
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: MQTT topic set to '%s'"), desired_topic);
    need_save = true;
  }

  if (need_save) {
    SettingsSave(1);
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Device settings saved — restart recommended"));
  } else {
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Device settings already correct, no change needed"));
  }
}

void HoneyVending_Init(void) {
  memset(&vending, 0, sizeof(vending));
  
  #ifdef ESP8266
    vending.device_id = ESP.getChipId() & 0xFFFF;
  #else
    uint64_t chip_id = ESP.getEfuseMac();
    vending.device_id = (uint32_t)(chip_id & 0xFFFF);
  #endif
  
  int8_t pin = HONEY_VENDING_GPIO;
  
  pinMode(pin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(pin), HoneyVending_PulseISR, FALLING);
  
  vending.initialized = true;
  
  HoneyVending_LoadBoxCount();
  HoneyVending_LoadStatus();
  HoneyVending_LoadPrices();
  
  // Initialize shift register — all solenoids locked
  ShiftReg_Init();
  
  // Initialize DS3218 servo for coin gate
  Motor_Init();

  // Initialize LCD 2004 and MCP23017 on shared I2C bus
  LCD_Init();
  MCP23017_Init();

  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Initialized on GPIO%d"), pin);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Device ID: %04X"), (unsigned int)vending.device_id);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Box count: %d (max: %d)"), vending.box_count, MAX_HONEY_BOX_COUNT);
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Waiting for box selection..."));

  HoneyVending_ConfigureDevice();
  
  LCD_WriteText(0, 0, "   Honig Automat    ");
  LCD_WriteText(1, 0, "                    ");
  LCD_WriteText(2, 0, " Bitte Box waehlen  ");
  LCD_WriteText(3, 0, "   zum Starten...   ");
}

void HoneyVending_Every100ms(void) {
  if (!vending.initialized) return;
  // Skip first 3 seconds — MCP23017 unstable during boot
  if (millis() < 3000) return;

  static uint32_t last_check = 0;
  uint32_t now = millis();
  
  if (now - last_check < 100) return;
  last_check = now;

  // Check servo auto-return to center
  Motor_ServoCheck();
  
  if (vending.pulse_count > 0 && 
      (now - vending.last_pulse_ms) >= COIN_TIMEOUT_MS) {
    
    uint32_t pulses = vending.pulse_count;
    uint32_t duration_ms = vending.last_pulse_ms - vending.first_pulse_ms;
    uint32_t coin_value = PulsesToCents(pulses);
    
    AddLog(LOG_LEVEL_DEBUG, PSTR("VENDING: Pulse train complete: %lu pulses in %lu ms"),
      (unsigned long)pulses, (unsigned long)duration_ms);
    
    if (coin_value > 0) {
      vending.total_cents += coin_value;
      vending.last_coin_cents = coin_value;
      vending.coins_detected++;
      
      char coin_str[16];
      char total_str[16];
      CentsToEuroString(coin_value, coin_str, sizeof(coin_str));
      CentsToEuroString(vending.total_cents, total_str, sizeof(total_str));
      
      AddLog(LOG_LEVEL_INFO, PSTR("VENDING: *** COIN DETECTED: %s (pulses=%lu) ***"), 
        coin_str, (unsigned long)pulses);
      AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Total: %s"), total_str);

      HoneyVending_UpdateLCD();
      HoneyVending_DisplayValues();
      HoneyVending_PublishSystemMQTT();
      
      // Check if we reached the target price for selected box
      if (vending.selected_box_id > 0 && !vending.honey_available) {
        uint32_t target_price = vending.box_price[vending.selected_box_id - 1];
        if (vending.total_cents >= target_price) {
          vending.honey_available = true;
          HoneyVending_HoneyAvailable();
        }
      }
      
    } else {
      AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Unknown coin (%lu pulses) - ignoring"), 
        (unsigned long)pulses);
    }
    
    vending.pulse_count = 0;
  }

  // Poll MCP23017 for button presses using edge detection
  if (vending.mcp_initialized) {
    static uint32_t button_last_ms[16] = {0};

    uint16_t current_state = MCP23017_ReadButtons();
    uint16_t newly_pressed = (~current_state) & vending.last_button_state;

    // If more than 3 buttons fire at once → garbage I2C read, ignore
    if (__builtin_popcount(newly_pressed) > 3) {
      vending.last_button_state = current_state;
      return;
    }

    if (newly_pressed) {
      for (uint8_t i = 0; i < 16; i++) {
        if (newly_pressed & (1 << i)) {
          // Per-button 200ms debounce
          if ((now - button_last_ms[i]) < 200) continue;
          button_last_ms[i] = now;
          HoneyVending_HandleButtonPress(i + 1);
        }
      }
    }
    vending.last_button_state = current_state;
  }
}

void HoneyVending_EverySecond(void) {
  if (!vending.initialized) return;

  // Auto-lock after 2 s
  if (honey_unlock_bit >= 0 && (TasmotaGlobal.uptime - honey_unlock_timer) >= 2) {
    HoneySR_SetBit(honey_unlock_bit, false);
    AddLog(LOG_LEVEL_INFO, PSTR("HONEY: Q%d → LOW (locked)"), honey_unlock_bit);
    honey_unlock_bit = -1;
  }
  // Switch lights (module I): output N ON = box N has honey, OFF = box N empty
  for (uint8_t i = 0; i < vending.box_count && i < 23; i++) {
    if (vending.box_status[i]) honey_led_state |=  (1UL << i);
    else                       honey_led_state &= ~(1UL << i);
  }
  // Module I output 24 blinks every second (heartbeat)
  if (TasmotaGlobal.uptime % 2 == 0) honey_led_state |=  (1UL << 23);
  else                               honey_led_state &= ~(1UL << 23);
  HoneySR_Write(honey_sr_state);  // relays unchanged, lights updated
}

void HoneyVending_Every250ms(void) {
  if (!vending.initialized) return;
  if (!MqttIsConnected()) return;
  
  static uint32_t last_periodic_check = 0;
  uint32_t now = millis();

  if (now - last_periodic_check < 250) return;
  last_periodic_check = now;
  
  if ((now - vending.last_publish_ms) >= HONEY_PUBLISH_INTERVAL) {
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Periodic MQTT publish (5 min timer)"));
    HoneyVending_PublishAllBoxesMQTT();
    HoneyVending_PublishSystemMQTT();
  }
}

void HoneyVending_MqttConnected(void) {
  if (!vending.initialized) return;
  
  if (!vending.discovery_sent) {
    AddLog(LOG_LEVEL_INFO, PSTR("VENDING: Sending Home Assistant Discovery..."));
    HoneyVending_PublishDiscovery();
  }
  
  AddLog(LOG_LEVEL_INFO, PSTR("VENDING: MQTT connected, publishing initial status..."));
  HoneyVending_PublishAllBoxesMQTT();
  HoneyVending_PublishSystemMQTT();
}


bool Xdrv99(uint32_t function) {
  bool result = false;
  
  switch (function) {
    case FUNC_INIT:
      HoneyVending_Init();
      break;
      
    case FUNC_EVERY_100_MSECOND:
      HoneyVending_Every100ms();
      break;

    case FUNC_EVERY_SECOND:
      HoneyVending_EverySecond();
      break;
      
    case FUNC_EVERY_250_MSECOND:
      HoneyVending_Every250ms();
      break;
      
    case FUNC_COMMAND:
      result = DecodeCommand(kHoneyVendingCommands, HoneyVendingCommand);
      break;
      
    case FUNC_WEB_ADD_MAIN_BUTTON:
      HoneyVending_ShowWebButton();
      break;
      
    case FUNC_MQTT_INIT:
      HoneyVending_MqttConnected();
      break;
  }
  
  return result;
}

#endif  // USE_HONEY_VENDING_MACHINE
