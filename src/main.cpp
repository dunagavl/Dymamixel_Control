#include <Arduino.h>
#include <Dynamixel2Arduino.h>
//#include <HardwareSerial.h>

// -----------------------------
// Serial ports
// DEBUG_SERIAL goes to your PC serial monitor
// DXL_SERIAL is the Dynamixel TTL half-duplex bus on Serial2
// -----------------------------
#define DXL_SERIAL   Serial2
#define DEBUG_SERIAL Serial
#define DXL_SERIAL Serial1
#define DEBUG_SERIAL Serial

// NOTE: -1 means "no direction pin" (you are shorting TX/RX).
// For reliable half-duplex you should use a proper transceiver and set a real DIR pin.
const int DXL_DIR_PIN = -1;

// -----------------------------
// Dynamixel settings
// -----------------------------
const float   DYNAMIXEL_PROTOCOL_VERSION = 2.0;
const uint8_t BROADCAST_ID = 254;
const uint8_t DXL_ID_CNT   = 2;
const uint8_t DXL_ID_LIST[DXL_ID_CNT] = {1, 2};

// Control Table addresses (XL-/XC-series Protocol 2.0)
const uint16_t SR_START_ADDR = 132; // Present Position
const uint16_t SR_ADDR_LEN   = 4;
const uint16_t SW_START_ADDR = 116; // Goal Position
const uint16_t SW_ADDR_LEN   = 4;

// User packet buffer for fastSyncRead
const uint16_t user_pkt_buf_cap = 128;
uint8_t        user_pkt_buf[user_pkt_buf_cap];

// Data payload structs for sync R/W
typedef struct sr_data {
  int32_t present_position;
} __attribute__((packed)) sr_data_t;

typedef struct sw_data {
  int32_t goal_position;
} __attribute__((packed)) sw_data_t;

sr_data_t sr_data[DXL_ID_CNT];
DYNAMIXEL::InfoSyncReadInst_t  sr_infos;
DYNAMIXEL::XELInfoSyncRead_t   info_xels_sr[DXL_ID_CNT];

sw_data_t sw_data[DXL_ID_CNT];
DYNAMIXEL::InfoSyncWriteInst_t sw_infos;
DYNAMIXEL::XELInfoSyncWrite_t  info_xels_sw[DXL_ID_CNT];

// Library instance
Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);

// This namespace is required to use Control Table item names
using namespace ControlTableItem;

// App state
int32_t dxl_goal_position = 1024;

// Candidate baudrates to scan (common DXL defaults)
const long DXL_BAUDS[] = {57600, 115200, 1000000, 2000000};
long       g_dxl_baud  = 57600;   // default / fallback

// -----------------------------
// Helpers
// -----------------------------
bool ping_all_ids() {
  bool any = false;
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    uint8_t id = DXL_ID_LIST[i];
    if (dxl.ping(id)) {
      any = true;
      DEBUG_SERIAL.print("  Found ID "); DEBUG_SERIAL.println(id);
    }
  }
  return any;
}

bool auto_select_baud() {
  for (unsigned i = 0; i < sizeof(DXL_BAUDS)/sizeof(DXL_BAUDS[0]); ++i) {
    long b = DXL_BAUDS[i];

    // On ESP32, explicitly bind Serial2 pins (RX=16, TX=17) before dxl.begin
    #if defined(ARDUINO_ARCH_ESP32)
      DXL_SERIAL.begin(b, SERIAL_8N1, 16, 17);
    #endif
    dxl.begin(b);
    dxl.setPortProtocolVersion(DYNAMIXEL_PROTOCOL_VERSION);

    DEBUG_SERIAL.print("Scanning at "); DEBUG_SERIAL.print(b); DEBUG_SERIAL.println("...");
    if (ping_all_ids()) {
      g_dxl_baud = b;
      DEBUG_SERIAL.print("Using baud "); DEBUG_SERIAL.println(g_dxl_baud);
      return true;
    }
  }
  return false;
}

// -----------------------------
// Arduino
// -----------------------------
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  // PC serial monitor — be sure PlatformIO has: monitor_speed = 115200
  DEBUG_SERIAL.begin(115200);
  // Give some time for certain boards/USB bridges
  delay(100);

  DEBUG_SERIAL.println("\n=== Dynamixel Sync R/W Example (with auto-baud) ===");

  // Try to find the motors at one of the common baud rates
  if (!auto_select_baud()) {
    DEBUG_SERIAL.println("No motors responded during auto-baud scan.");
    DEBUG_SERIAL.println("Proceeding with default 57600 (operations may fail).");

    // Ensure ports are initialized even if scan failed
    #if defined(ARDUINO_ARCH_ESP32)
      DXL_SERIAL.begin(57600, SERIAL_8N1, 16, 17);
    #endif
    dxl.begin(57600);
    dxl.setPortProtocolVersion(DYNAMIXEL_PROTOCOL_VERSION);
  }

  // Configure operating mode
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    dxl.torqueOff(DXL_ID_LIST[i]);
    dxl.setOperatingMode(DXL_ID_LIST[i], OP_POSITION);
  }
  dxl.torqueOn(BROADCAST_ID);

  // ---- fastSyncRead setup (external user buffer) ----
  sr_infos.packet.buf_capacity = user_pkt_buf_cap;
  sr_infos.packet.p_buf        = user_pkt_buf;
  sr_infos.packet.is_completed = false;
  sr_infos.addr        = SR_START_ADDR;
  sr_infos.addr_length = SR_ADDR_LEN;
  sr_infos.p_xels      = info_xels_sr;
  sr_infos.xel_count   = 0;

  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    info_xels_sr[i].id        = DXL_ID_LIST[i];
    info_xels_sr[i].p_recv_buf = (uint8_t*)&sr_data[i];
    sr_infos.xel_count++;
  }
  sr_infos.is_info_changed = true;

  // ---- syncWrite setup (internal buffer) ----
  sw_infos.packet.p_buf      = nullptr;   // let library manage buffer
  sw_infos.packet.is_completed = false;
  sw_infos.addr        = SW_START_ADDR;
  sw_infos.addr_length = SW_ADDR_LEN;
  sw_infos.p_xels      = info_xels_sw;
  sw_infos.xel_count   = 0;

  // Initialize goal positions
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    sw_data[i].goal_position = dxl_goal_position;
  }
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    info_xels_sw[i].id     = DXL_ID_LIST[i];
    info_xels_sw[i].p_data = (uint8_t*)&sw_data[i].goal_position;
    sw_infos.xel_count++;
  }
  sw_infos.is_info_changed = true;

  DEBUG_SERIAL.println("Setup complete.");
}

void loop() {
  static uint32_t try_count = 0;

  // Keyboard control via the debug serial (monitor)
  if (DEBUG_SERIAL.available()) {
    char k = DEBUG_SERIAL.read();
    if (k == 'u') {                     // increase
      dxl_goal_position += 256;
    } else if (k == 'd') {              // decrease
      dxl_goal_position -= 256;
    } else if (k == 'r') {              // reset
      dxl_goal_position = 1024;
    }
  } else {
    // Auto-increment goal position for testing
    dxl_goal_position += 16;
    if (dxl_goal_position > 4096) {
      dxl_goal_position = 1024; // wrap around
    }
  }

  // Refresh syncWrite packet payload
  for (uint8_t i = 0; i < DXL_ID_CNT; i++) {
    sw_data[i].goal_position = dxl_goal_position;
  }
  sw_infos.is_info_changed = true;

  DEBUG_SERIAL.print("\n>>>>>> Sync Instruction Test : ");
  DEBUG_SERIAL.println(try_count++);

  // Send syncWrite (Goal Position)
  if (dxl.syncWrite(&sw_infos)) {
    DEBUG_SERIAL.println("[SyncWrite] Success");
    for (uint8_t i = 0; i < sw_infos.xel_count; i++) {
      DEBUG_SERIAL.print("  ID: "); DEBUG_SERIAL.print(sw_infos.p_xels[i].id);
      DEBUG_SERIAL.print("\t Goal Position: "); DEBUG_SERIAL.println(sw_data[i].goal_position);
    }
  } else {
    DEBUG_SERIAL.print("[SyncWrite] Fail, Lib error code: ");
    DEBUG_SERIAL.println(dxl.getLastLibErrCode());
  }

  delay(300);

  // fastSyncRead (Present Position)
  uint8_t recv_cnt = dxl.fastSyncRead(&sr_infos);
  if (recv_cnt > 0) {
    DEBUG_SERIAL.print("[fastSyncRead] Success, Received ID Count: ");
    DEBUG_SERIAL.println(recv_cnt);
    for (uint8_t i = 0; i < recv_cnt; i++) {
      DEBUG_SERIAL.print("  ID: ");
      DEBUG_SERIAL.print(sr_infos.p_xels[i].id);
      DEBUG_SERIAL.print("\t Present Position: ");
      DEBUG_SERIAL.println(sr_data[i].present_position);
    }
  } else {
    DEBUG_SERIAL.print("[fastSyncRead] Fail, Lib error code: ");
    DEBUG_SERIAL.println(dxl.getLastLibErrCode());
  }

  DEBUG_SERIAL.println();
  DEBUG_SERIAL.println("=======================================================");

  // Blink heartbeat
  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));

  delay(1000);
}
