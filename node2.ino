#include <Arduino.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ============================================================================
// 1. CAU HINH PHAN CUNG (ESP32-S3 SUPERMINI)
// ============================================================================
#define PIN_STEP_IN1       4
#define PIN_STEP_IN2       5
#define PIN_STEP_IN3       6
#define PIN_STEP_IN4       7

#define PIN_BUZZER         10
#define BUZZER_PASSIVE     0      // Dat = 1 neu dung coi thu dong (PWM)

#define PIN_RS485_TX       12     // GPIO12 (TX1) <-> TXD/RXD cua module RS-485
#define PIN_RS485_RX       13     // GPIO13 (RX1) <-> RXD/TXD cua module RS-485
#define RS485_BAUDRATE     9600   // Khop USART1 9600 8N1 cua STM32 (Node 1)

// Cau hinh Modbus-RTU Slave
#define MODBUS_SLAVE_ID    0x02
#define MODBUS_T35_MS      15     // Khoang lang tach khung RTU (>= 4ms o 9600bps)
#define MODBUS_MAX_FRAME   64

// Ma ham Modbus-RTU ho tro
#define MB_FC_READ_HOLD    0x03
#define MB_FC_WRITE_SINGLE 0x06
#define MB_FC_WRITE_MULTI  0x10

// Dia chi thanh ghi Holding Register
#define REG_STATUS         0x0000
#define REG_USER_ID        0x0001
#define REG_AUTH_MODE      0x0002
#define REG_FAIL_CNT       0x0003
#define REG_LOCKOUT_S      0x0004
#define REG_CMD_CTRL       0x0010
#define REG_AUTH_TYPE      0x0020
#define REG_AUTH_DATA0     0x0021
#define REG_AUTH_DATA1     0x0022
#define REG_AUTH_DATA2     0x0023

// Ma trang thai & loai xac thuc
#define AUTH_TYPE_RFID     0x01
#define AUTH_TYPE_FINGER   0x02
#define AUTH_TYPE_PIN      0x03

#define STATUS_DENIED      0x00
#define STATUS_UNLOCKED    0x01
#define STATUS_NEED_2FA    0x02
#define STATUS_LOCKOUT     0xEE

#define ADMIN_USER_ID      99     // ID dai dien khi mo khoa bang Admin PIN 999999

// Thong so van hanh
#define MAX_USER_COUNT     50
#define MAGIC_HEADER_VAL   0x55AA1235UL
#define AUTO_LOCK_MS       5000UL
#define LOCKOUT_MS         30000UL
#define MAX_FAILED_TRIES   5
#define TWO_FA_TIMEOUT_MS  15000UL
#define STEP_OPEN_COUNT    512
#define STEP_DELAY_MS      3

// Cau hinh BLE (Nordic UART Service - NUS)
#define BLE_DEVICE_NAME    "Node2_SmartLock"
#define BLE_SERVICE_UUID   "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_CHAR_RX_UUID   "6E400002-B5A3-F393-E0A9-E50E24DCCA9E" // PC -> ESP32
#define BLE_CHAR_TX_UUID   "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" // ESP32 -> PC

// ============================================================================
// 2. CAU TRUC NVS & FREERTOS
// ============================================================================
typedef struct __attribute__((packed)) {
  uint8_t  user_id;
  uint8_t  is_active;
  uint8_t  rfid_uid[4];
  uint16_t finger_id;
  uint8_t  pin_code[6];
} UserRecord_t;

typedef struct __attribute__((packed)) {
  uint32_t     magic_header;
  uint8_t      auth_mode;     // 0 = 1FA, 1 = 2FA
  uint8_t      admin_pin[6];  // 1 Admin duy nhat: "999999"
  uint8_t      total_users;
  UserRecord_t users[MAX_USER_COUNT];
  uint16_t     crc16;
} SystemConfig_t;

typedef enum {
  ACT_NONE = 0,
  ACT_UNLOCK_DOOR,
  ACT_BEEP_2FA,
  ACT_BEEP_DENIED,
  ACT_ALARM_LOCKOUT
} ActuatorAction_t;

static Preferences       g_prefs;
static SystemConfig_t    g_cfg;
static SemaphoreHandle_t xStorageMutex = NULL;
static QueueHandle_t     xActionQueue  = NULL;

// Trang thai he thong phan anh ra thanh ghi Modbus & BLE
static uint16_t g_reg_status      = STATUS_DENIED;
static uint16_t g_reg_last_user   = 0;
static uint8_t  g_failed_attempts = 0;
static uint32_t g_lockout_until   = 0;

static bool     g_2fa_pending     = false;
static uint8_t  g_2fa_user_id     = 0;
static uint8_t  g_2fa_first_type  = 0;
static uint32_t g_2fa_start_ms    = 0;

// Bien dieu phoi BLE
static BLECharacteristic *pTxChar        = nullptr;
static volatile bool   g_ble_connected   = false;
static volatile bool   g_ble_need_status = false;
static volatile bool   g_ble_need_users  = false;
static volatile bool   g_ble_reset_req   = false;
static volatile int8_t g_ble_mode_req    = -1;
static String          g_ble_pending_cmd = "";
static portMUX_TYPE    g_ble_cmd_mux     = portMUX_INITIALIZER_UNLOCKED;

static const int STEP_PINS[4] = {PIN_STEP_IN1, PIN_STEP_IN2, PIN_STEP_IN3, PIN_STEP_IN4};
static const uint8_t STEP_SEQ[4][4] = {
  {1, 1, 0, 0}, {0, 1, 1, 0}, {0, 0, 1, 1}, {1, 0, 0, 1}
};

// ============================================================================
// 3. CRC-16 MODBUS (POLY 0xA001, INIT 0xFFFF, LSB TRUOC)
// ============================================================================
uint16_t Modbus_CRC16(const uint8_t *buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else              crc >>= 1;
    }
  }
  return crc;
}

// ============================================================================
// 4. LUU TRU NVS (THONG NHAT 1 ADMIN 999999 + DONG BO 3 THE THAT NODE 1)
// ============================================================================
bool NVS_SaveConfig() {
  if (xSemaphoreTake(xStorageMutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;
  g_cfg.magic_header = MAGIC_HEADER_VAL;
  g_cfg.crc16 = Modbus_CRC16((const uint8_t *)&g_cfg, sizeof(SystemConfig_t) - sizeof(uint16_t));
  g_prefs.begin("access_cfg", false);
  size_t w = g_prefs.putBytes("sys_data", &g_cfg, sizeof(SystemConfig_t));
  g_prefs.end();
  xSemaphoreGive(xStorageMutex);
  return (w == sizeof(SystemConfig_t));
}

void NVS_InitDefaults() {
  memset(&g_cfg, 0, sizeof(g_cfg));
  g_cfg.magic_header = MAGIC_HEADER_VAL;
  g_cfg.auth_mode = 0;
  memcpy(g_cfg.admin_pin, "999999", 6);
  g_cfg.total_users = 4;

  // User #1: The that Node 1 (D0 9E EB 5F) | Finger ID 1 | PIN 123456
  g_cfg.users[0].user_id = 1;
  g_cfg.users[0].is_active = 0x01;
  uint8_t uid1[4] = {0xD0, 0x9E, 0xEB, 0x5F};
  memcpy(g_cfg.users[0].rfid_uid, uid1, 4);
  g_cfg.users[0].finger_id = 1;
  memcpy(g_cfg.users[0].pin_code, "123456", 6);

  // User #2: The that Node 1 (55 2E 0F 06) | Finger ID 2 | PIN 654321
  g_cfg.users[1].user_id = 2;
  g_cfg.users[1].is_active = 0x01;
  uint8_t uid2[4] = {0x55, 0x2E, 0x0F, 0x06};
  memcpy(g_cfg.users[1].rfid_uid, uid2, 4);
  g_cfg.users[1].finger_id = 2;
  memcpy(g_cfg.users[1].pin_code, "654321", 6);

  // User #3: The that Node 1 (43 60 8B 1B) | Finger ID 3 | PIN 112233
  g_cfg.users[2].user_id = 3;
  g_cfg.users[2].is_active = 0x01;
  uint8_t uid3[4] = {0x43, 0x60, 0x8B, 0x1B};
  memcpy(g_cfg.users[2].rfid_uid, uid3, 4);
  g_cfg.users[2].finger_id = 3;
  memcpy(g_cfg.users[2].pin_code, "112233", 6);

  // User #4: The mau gia lap (A1 B2 C3 D4) | Finger ID 4 | PIN 246810
  g_cfg.users[3].user_id = 4;
  g_cfg.users[3].is_active = 0x01;
  uint8_t uid4[4] = {0xA1, 0xB2, 0xC3, 0xD4};
  memcpy(g_cfg.users[3].rfid_uid, uid4, 4);
  g_cfg.users[3].finger_id = 4;
  memcpy(g_cfg.users[3].pin_code, "246810", 6);

  NVS_SaveConfig();
  Serial.println("[NVS] Khoi tao mac dinh: Admin=999999 + 3 the that Node 1 + 1 the test.");
}

void NVS_LoadConfig() {
  if (xSemaphoreTake(xStorageMutex, pdMS_TO_TICKS(500)) != pdTRUE) return;
  g_prefs.begin("access_cfg", true);
  size_t len = g_prefs.getBytesLength("sys_data");
  bool ok = false;
  if (len == sizeof(SystemConfig_t)) {
    g_prefs.getBytes("sys_data", &g_cfg, sizeof(SystemConfig_t));
    uint16_t calc = Modbus_CRC16((const uint8_t *)&g_cfg, sizeof(SystemConfig_t) - sizeof(uint16_t));
    if (g_cfg.magic_header == MAGIC_HEADER_VAL && calc == g_cfg.crc16) ok = true;
  }
  g_prefs.end();
  xSemaphoreGive(xStorageMutex);

  if (ok) Serial.printf("[NVS] Nap OK (%u user | %s | Admin: %.6s)\n",
                        g_cfg.total_users, g_cfg.auth_mode ? "2FA" : "1FA", (const char *)g_cfg.admin_pin);
  else    NVS_InitDefaults();
}

int NVS_FindUser(uint8_t auth_type, const uint8_t cred[6]) {
  int found = -1;
  if (xSemaphoreTake(xStorageMutex, pdMS_TO_TICKS(300)) != pdTRUE) return -1;

  if (auth_type == AUTH_TYPE_PIN && memcmp(g_cfg.admin_pin, cred, 6) == 0) {
    xSemaphoreGive(xStorageMutex);
    return ADMIN_USER_ID;
  }

  for (int i = 0; i < MAX_USER_COUNT; i++) {
    if (g_cfg.users[i].is_active != 0x01) continue;
    if (auth_type == AUTH_TYPE_RFID && memcmp(g_cfg.users[i].rfid_uid, cred, 4) == 0) {
      found = g_cfg.users[i].user_id; break;
    } else if (auth_type == AUTH_TYPE_FINGER) {
      uint16_t fid = ((uint16_t)cred[0] << 8) | cred[1];
      if (g_cfg.users[i].finger_id == fid) { found = g_cfg.users[i].user_id; break; }
    } else if (auth_type == AUTH_TYPE_PIN && memcmp(g_cfg.users[i].pin_code, cred, 6) == 0) {
      found = g_cfg.users[i].user_id; break;
    }
  }
  xSemaphoreGive(xStorageMutex);
  return found;
}

bool NVS_AddOrUpdateUser(uint8_t uid_num, const uint8_t rfid[4], uint16_t fid, const char pin[6]) {
  if (uid_num == 0 || uid_num > MAX_USER_COUNT) return false;
  if (xSemaphoreTake(xStorageMutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;

  int slot = -1;
  for (int i = 0; i < MAX_USER_COUNT; i++) {
    if (g_cfg.users[i].is_active == 0x01 && g_cfg.users[i].user_id == uid_num) {
      slot = i; break;
    }
  }
  if (slot < 0) {
    for (int i = 0; i < MAX_USER_COUNT; i++) {
      if (g_cfg.users[i].is_active != 0x01) { slot = i; break; }
    }
  }
  if (slot < 0) {
    xSemaphoreGive(xStorageMutex);
    return false;
  }

  bool is_new = (g_cfg.users[slot].is_active != 0x01);
  g_cfg.users[slot].user_id   = uid_num;
  g_cfg.users[slot].is_active = 0x01;
  memcpy(g_cfg.users[slot].rfid_uid, rfid, 4);
  g_cfg.users[slot].finger_id = fid;
  memcpy(g_cfg.users[slot].pin_code, pin, 6);
  if (is_new) g_cfg.total_users++;

  xSemaphoreGive(xStorageMutex);
  return NVS_SaveConfig();
}

bool NVS_DeleteUser(uint8_t uid_num) {
  if (xSemaphoreTake(xStorageMutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;
  bool deleted = false;
  for (int i = 0; i < MAX_USER_COUNT; i++) {
    if (g_cfg.users[i].is_active == 0x01 && g_cfg.users[i].user_id == uid_num) {
      memset(&g_cfg.users[i], 0, sizeof(UserRecord_t));
      if (g_cfg.total_users > 0) g_cfg.total_users--;
      deleted = true;
      break;
    }
  }
  xSemaphoreGive(xStorageMutex);
  if (deleted) NVS_SaveConfig();
  return deleted;
}

// ============================================================================
// 5. PHAN CUNG (28BYJ-48 & BUZZER)
// ============================================================================
void Motor_Release() {
  for (int i = 0; i < 4; i++) digitalWrite(STEP_PINS[i], LOW);
}

void Motor_Rotate(int steps, bool clockwise) {
  for (int s = 0; s < steps; s++) {
    int idx = clockwise ? (s % 4) : (3 - (s % 4));
    for (int p = 0; p < 4; p++) digitalWrite(STEP_PINS[p], STEP_SEQ[idx][p]);
    vTaskDelay(pdMS_TO_TICKS(STEP_DELAY_MS));
  }
  Motor_Release();
}

void Buzzer_Beep(int times, int onMs, int offMs) {
  for (int i = 0; i < times; i++) {
#if BUZZER_PASSIVE
    tone(PIN_BUZZER, 2500);
    vTaskDelay(pdMS_TO_TICKS(onMs));
    noTone(PIN_BUZZER);
#else
    digitalWrite(PIN_BUZZER, HIGH);
    vTaskDelay(pdMS_TO_TICKS(onMs));
    digitalWrite(PIN_BUZZER, LOW);
#endif
    if (i < times - 1) vTaskDelay(pdMS_TO_TICKS(offMs));
  }
}

void QueueAction(ActuatorAction_t act) {
  if (xActionQueue) xQueueSend(xActionQueue, &act, 0);
}

// ============================================================================
// 6. LOGIC XAC THUC 1FA / 2FA / LOCKOUT
// ============================================================================
void ProcessAuthentication(uint8_t auth_type, const uint8_t cred[6]) {
  uint32_t now = millis();
  if ((int32_t)(g_lockout_until - now) > 0) {
    g_reg_status = STATUS_LOCKOUT;
    g_reg_last_user = 0;
    Serial.println("[AUTH] Dang LOCKOUT -> Tu choi.");
    g_ble_need_status = true;
    return;
  }

  int uid = NVS_FindUser(auth_type, cred);
  if (uid < 0) {
    g_failed_attempts++;
    g_2fa_pending = false;
    g_reg_last_user = 0;
    if (g_failed_attempts >= MAX_FAILED_TRIES) {
      g_lockout_until = now + LOCKOUT_MS;
      g_failed_attempts = 0;
      g_reg_status = STATUS_LOCKOUT;
      QueueAction(ACT_ALARM_LOCKOUT);
      Serial.println("[SECURITY] LOCKOUT 30 GIAY!");
    } else {
      g_reg_status = STATUS_DENIED;
      QueueAction(ACT_BEEP_DENIED);
      Serial.printf("[AUTH] TU CHOI (sai %u/%u)\n", g_failed_attempts, MAX_FAILED_TRIES);
    }
    g_ble_need_status = true;
    return;
  }

  if (uid == ADMIN_USER_ID || g_cfg.auth_mode == 0) {
    g_failed_attempts = 0;
    g_2fa_pending = false;
    g_reg_status = STATUS_UNLOCKED;
    g_reg_last_user = (uint16_t)uid;
    QueueAction(ACT_UNLOCK_DOOR);
    Serial.printf("[AUTH] HOP LE (%s) User #%d -> Mo chot!\n",
                  (uid == ADMIN_USER_ID) ? "ADMIN" : "1FA", uid);
  } else {
    if (!g_2fa_pending || (now - g_2fa_start_ms > TWO_FA_TIMEOUT_MS)) {
      g_2fa_pending = true;
      g_2fa_user_id = (uint8_t)uid;
      g_2fa_first_type = auth_type;
      g_2fa_start_ms = now;
      g_reg_status = STATUS_NEED_2FA;
      g_reg_last_user = (uint16_t)uid;
      QueueAction(ACT_BEEP_2FA);
      Serial.printf("[AUTH] 2FA Buoc 1 OK (User #%d) -> Cho yeu to 2...\n", uid);
    } else if (uid == g_2fa_user_id && auth_type != g_2fa_first_type) {
      g_2fa_pending = false;
      g_failed_attempts = 0;
      g_reg_status = STATUS_UNLOCKED;
      g_reg_last_user = (uint16_t)uid;
      QueueAction(ACT_UNLOCK_DOOR);
      Serial.printf("[AUTH] HOP LE (2FA) User #%d -> Mo chot!\n", uid);
    } else {
      g_failed_attempts++;
      g_2fa_pending = false;
      g_reg_status = STATUS_DENIED;
      QueueAction(ACT_BEEP_DENIED);
      Serial.println("[AUTH] 2FA that bai (khong khop user/yeu to).");
    }
  }
  g_ble_need_status = true;
}

// ============================================================================
// 7. XU LY KHUNG MODBUS-RTU SLAVE (CALL-RESPONSE)
// ============================================================================
void Modbus_SendFrame(uint8_t *frame, size_t len_no_crc) {
  uint16_t crc = Modbus_CRC16(frame, len_no_crc);
  frame[len_no_crc]     = (uint8_t)(crc & 0xFF);        // CRC Low
  frame[len_no_crc + 1] = (uint8_t)((crc >> 8) & 0xFF); // CRC High

  Serial1.write(frame, len_no_crc + 2);
  Serial1.flush();

  Serial.print("[MB TX]: ");
  for (size_t i = 0; i < len_no_crc + 2; i++) Serial.printf("%02X ", frame[i]);
  Serial.println();
}

void Modbus_SendException(uint8_t fc, uint8_t ex_code) {
  uint8_t resp[5] = { MODBUS_SLAVE_ID, (uint8_t)(fc | 0x80), ex_code, 0, 0 };
  Modbus_SendFrame(resp, 3);
}

uint16_t ReadRegisterValue(uint16_t addr) {
  uint32_t now = millis();
  switch (addr) {
    case REG_STATUS:    return g_reg_status;
    case REG_USER_ID:   return g_reg_last_user;
    case REG_AUTH_MODE: return g_cfg.auth_mode;
    case REG_FAIL_CNT:  return g_failed_attempts;
    case REG_LOCKOUT_S:
      return ((int32_t)(g_lockout_until - now) > 0)
             ? (uint16_t)((g_lockout_until - now) / 1000UL + 1) : 0;
    default: return 0;
  }
}

void Modbus_ProcessFrame(const uint8_t *rx, size_t len) {
  if (len < 4) return;
  if (rx[0] != MODBUS_SLAVE_ID) return;

  uint16_t rx_crc   = (uint16_t)rx[len - 2] | ((uint16_t)rx[len - 1] << 8);
  uint16_t calc_crc = Modbus_CRC16(rx, len - 2);
  if (rx_crc != calc_crc) {
    Serial.printf("[MB] LOI CRC (nhan 0x%04X, tinh 0x%04X) -> Bo qua.\n", rx_crc, calc_crc);
    return;
  }

  uint8_t fc = rx[1];
  uint8_t tx[MODBUS_MAX_FRAME];

  if (fc == MB_FC_READ_HOLD && len == 8) {
    uint16_t start_addr = ((uint16_t)rx[2] << 8) | rx[3];
    uint16_t reg_count  = ((uint16_t)rx[4] << 8) | rx[5];
    if (reg_count == 0 || reg_count > 16) {
      Modbus_SendException(fc, 0x03);
      return;
    }
    tx[0] = MODBUS_SLAVE_ID;
    tx[1] = fc;
    tx[2] = (uint8_t)(reg_count * 2);
    for (uint16_t i = 0; i < reg_count; i++) {
      uint16_t val = ReadRegisterValue(start_addr + i);
      tx[3 + i * 2] = (uint8_t)(val >> 8);
      tx[4 + i * 2] = (uint8_t)(val & 0xFF);
    }
    Modbus_SendFrame(tx, 3 + reg_count * 2);
  } else if (fc == MB_FC_WRITE_SINGLE && len == 8) {
    uint16_t addr = ((uint16_t)rx[2] << 8) | rx[3];
    uint16_t val  = ((uint16_t)rx[4] << 8) | rx[5];

    if (addr == REG_AUTH_MODE) {
      g_cfg.auth_mode = (val != 0) ? 1 : 0;
      g_2fa_pending = false;
      NVS_SaveConfig();
      g_ble_need_status = true;
      Serial.printf("[MB] Doi che do -> %s\n", g_cfg.auth_mode ? "2FA" : "1FA");
    } else if (addr == REG_CMD_CTRL) {
      if (val == 1)      QueueAction(ACT_UNLOCK_DOOR);
      else if (val == 2) QueueAction(ACT_ALARM_LOCKOUT);
      else if (val == 3) { NVS_InitDefaults(); g_ble_need_users = true; g_ble_need_status = true; }
    } else {
      Modbus_SendException(fc, 0x02);
      return;
    }
    memcpy(tx, rx, 6);
    Modbus_SendFrame(tx, 6);
  } else if (fc == MB_FC_WRITE_MULTI && len >= 9) {
    uint16_t start_addr = ((uint16_t)rx[2] << 8) | rx[3];
    uint16_t reg_count  = ((uint16_t)rx[4] << 8) | rx[5];
    uint8_t  byte_count = rx[6];

    if (start_addr == REG_AUTH_TYPE && reg_count == 4 && byte_count == 8 && len == 17) {
      uint8_t auth_type = rx[8];
      uint8_t cred[6];
      memcpy(cred, &rx[9], 6);

      ProcessAuthentication(auth_type, cred);

      memcpy(tx, rx, 6);
      Modbus_SendFrame(tx, 6);
    } else {
      Modbus_SendException(fc, 0x02);
    }
  } else {
    Modbus_SendException(fc, 0x01);
  }
}

// ============================================================================
// 8. KET NOI BLE (NORDIC UART SERVICE) KET NOI WEB GUI MAY TINH
// ============================================================================
void BLE_SendLine(const String &msg) {
  if (!g_ble_connected || pTxChar == nullptr) return;
  pTxChar->setValue((uint8_t *)msg.c_str(), msg.length());
  pTxChar->notify();
  vTaskDelay(pdMS_TO_TICKS(25));
}

void BLE_PushStatus() {
  uint16_t lock_s = ReadRegisterValue(REG_LOCKOUT_S);
  char buf[64];
  snprintf(buf, sizeof(buf), "S:%u,%u,%u,%u,%u,%.6s\n",
           g_reg_status, g_reg_last_user, g_cfg.auth_mode,
           g_failed_attempts, lock_s, (const char *)g_cfg.admin_pin);
  BLE_SendLine(String(buf));
}

void BLE_PushUserList() {
  BLE_SendLine("U_CLEAR\n");
  if (xSemaphoreTake(xStorageMutex, pdMS_TO_TICKS(300)) == pdTRUE) {
    for (int i = 0; i < MAX_USER_COUNT; i++) {
      if (g_cfg.users[i].is_active == 0x01) {
        char buf[64];
        snprintf(buf, sizeof(buf), "U:%u,%02X%02X%02X%02X,%u,%.6s\n",
                 g_cfg.users[i].user_id,
                 g_cfg.users[i].rfid_uid[0], g_cfg.users[i].rfid_uid[1],
                 g_cfg.users[i].rfid_uid[2], g_cfg.users[i].rfid_uid[3],
                 g_cfg.users[i].finger_id,
                 (const char *)g_cfg.users[i].pin_code);
        BLE_SendLine(String(buf));
      }
    }
    xSemaphoreGive(xStorageMutex);
  }
}

bool ParseHexUID4(const String &hexStr, uint8_t out[4]) {
  String s = hexStr;
  s.replace(" ", "");
  s.trim();
  if (s.length() != 8) return false;
  for (int i = 0; i < 4; i++) {
    char pair[3] = { s[i * 2], s[i * 2 + 1], '\0' };
    char *endptr = nullptr;
    unsigned long v = strtoul(pair, &endptr, 16);
    if (endptr != pair + 2) return false;
    out[i] = (uint8_t)v;
  }
  return true;
}

void ProcessPendingBleCmd(const String &cmd) {
  if (cmd.startsWith("ADD_USER:")) {
    String body = cmd.substring(9);
    int c1 = body.indexOf(',');
    int c2 = body.indexOf(',', c1 + 1);
    int c3 = body.indexOf(',', c2 + 1);
    if (c1 > 0 && c2 > c1 && c3 > c2) {
      int id = body.substring(0, c1).toInt();
      String uidStr = body.substring(c1 + 1, c2);
      int fid = body.substring(c2 + 1, c3).toInt();
      String pinStr = body.substring(c3 + 1);
      pinStr.trim();

      uint8_t rfid[4];
      if (id >= 1 && id <= MAX_USER_COUNT && ParseHexUID4(uidStr, rfid) && pinStr.length() == 6) {
        if (NVS_AddOrUpdateUser((uint8_t)id, rfid, (uint16_t)fid, pinStr.c_str())) {
          BLE_SendLine("MSG:Da luu User #" + String(id) + " vao NVS\n");
          g_ble_need_users = true;
          return;
        }
      }
    }
    BLE_SendLine("MSG:Loi dinh dang ADD_USER (UID 8 ky tu HEX, PIN 6 so)\n");
  } else if (cmd.startsWith("DEL_USER:")) {
    int id = cmd.substring(9).toInt();
    if (NVS_DeleteUser((uint8_t)id)) {
      BLE_SendLine("MSG:Da xoa User #" + String(id) + "\n");
      g_ble_need_users = true;
    } else {
      BLE_SendLine("MSG:Khong tim thay User #" + String(id) + "\n");
    }
  }
}

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pServer) override {
    g_ble_connected = true;
    Serial.println("[BLE] May tinh da ket noi.");
  }
  void onDisconnect(BLEServer *pServer) override {
    g_ble_connected = false;
    Serial.println("[BLE] Ngat ket noi -> Phat quang cao lai.");
    BLEDevice::startAdvertising();
  }
};

class MyRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    String cmd = pChar->getValue().c_str();
    cmd.trim();
    Serial.printf("[BLE RX]: %s\n", cmd.c_str());

    if (cmd == "GET_STATUS")      g_ble_need_status = true;
    else if (cmd == "GET_USERS")  g_ble_need_users  = true;
    else if (cmd == "UNLOCK")     QueueAction(ACT_UNLOCK_DOOR);
    else if (cmd == "MODE_1")     g_ble_mode_req    = 0;
    else if (cmd == "MODE_2")     g_ble_mode_req    = 1;
    else if (cmd == "RESET_NVS")  g_ble_reset_req   = true;
    else if (cmd.startsWith("ADD_USER:") || cmd.startsWith("DEL_USER:")) {
      portENTER_CRITICAL(&g_ble_cmd_mux);
      g_ble_pending_cmd = cmd;
      portEXIT_CRITICAL(&g_ble_cmd_mux);
    }
  }
};

void BLE_Init() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(256);
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(BLE_SERVICE_UUID);
  pTxChar = pService->createCharacteristic(
      BLE_CHAR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pTxChar->addDescriptor(new BLE2902());

  BLECharacteristic *pRxChar = pService->createCharacteristic(
      BLE_CHAR_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRxChar->setCallbacks(new MyRxCallbacks());

  pService->start();
  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(BLE_SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->start();
  Serial.printf("[BLE] San sang voi ten: %s\n", BLE_DEVICE_NAME);
}

// ============================================================================
// 9. CAC TAC VU FREERTOS
// ============================================================================
void Task_Modbus_RS485(void *pvParameters) {
  (void)pvParameters;
  uint8_t  rx_buf[MODBUS_MAX_FRAME];
  size_t   rx_len = 0;
  uint32_t last_rx_ms = 0;

  for (;;) {
    while (Serial1.available()) {
      uint8_t b = (uint8_t)Serial1.read();
      if (rx_len < MODBUS_MAX_FRAME) rx_buf[rx_len++] = b;
      last_rx_ms = millis();
    }

    if (rx_len > 0 && (millis() - last_rx_ms >= MODBUS_T35_MS)) {
      Serial.print("[MB RX]: ");
      for (size_t i = 0; i < rx_len; i++) Serial.printf("%02X ", rx_buf[i]);
      Serial.println();

      Modbus_ProcessFrame(rx_buf, rx_len);
      rx_len = 0;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void Task_Access_Control(void *pvParameters) {
  (void)pvParameters;
  ActuatorAction_t act;
  for (;;) {
    if (xQueueReceive(xActionQueue, &act, portMAX_DELAY) == pdTRUE) {
      if (act == ACT_UNLOCK_DOOR) {
        Buzzer_Beep(1, 100, 0);
        Motor_Rotate(STEP_OPEN_COUNT, true);
        vTaskDelay(pdMS_TO_TICKS(AUTO_LOCK_MS));
        Motor_Rotate(STEP_OPEN_COUNT, false);
      } else if (act == ACT_BEEP_2FA) {
        Buzzer_Beep(2, 80, 80);
      } else if (act == ACT_BEEP_DENIED) {
        Buzzer_Beep(2, 200, 100);
      } else if (act == ACT_ALARM_LOCKOUT) {
        Buzzer_Beep(5, 300, 150);
      }
    }
  }
}

// ============================================================================
// 10. BO GIA LAP GOI MODBUS-RTU QUA SERIAL MONITOR
// ============================================================================
void SimSendModbus(uint8_t *frame, size_t len_no_crc) {
  uint16_t crc = Modbus_CRC16(frame, len_no_crc);
  frame[len_no_crc]     = (uint8_t)(crc & 0xFF);
  frame[len_no_crc + 1] = (uint8_t)((crc >> 8) & 0xFF);
  Modbus_ProcessFrame(frame, len_no_crc + 2);
}

void PrintUserListSerial() {
  Serial.printf("[NVS] Admin PIN: %.6s | Che do: %s | Tong user: %u\n",
                (const char *)g_cfg.admin_pin, g_cfg.auth_mode ? "2FA" : "1FA", g_cfg.total_users);
  for (int i = 0; i < MAX_USER_COUNT; i++) {
    if (g_cfg.users[i].is_active == 0x01) {
      Serial.printf("  User #%u | UID: %02X %02X %02X %02X | FingerID: %u | PIN: %.6s\n",
                    g_cfg.users[i].user_id,
                    g_cfg.users[i].rfid_uid[0], g_cfg.users[i].rfid_uid[1],
                    g_cfg.users[i].rfid_uid[2], g_cfg.users[i].rfid_uid[3],
                    g_cfg.users[i].finger_id,
                    (const char *)g_cfg.users[i].pin_code);
    }
  }
}

void HandleSerialCLI() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "sim_ok") {
    uint8_t f[17] = { 0x02, 0x10, 0x00, 0x20, 0x00, 0x04, 0x08,
                      0x00, 0x01, 0xD0, 0x9E, 0xEB, 0x5F, 0x00, 0x00, 0, 0 };
    SimSendModbus(f, 15);
  } else if (cmd == "sim_pin") {
    uint8_t f[17] = { 0x02, 0x10, 0x00, 0x20, 0x00, 0x04, 0x08,
                      0x00, 0x03, '1', '2', '3', '4', '5', '6', 0, 0 };
    SimSendModbus(f, 15);
  } else if (cmd == "sim_admin") {
    uint8_t f[17] = { 0x02, 0x10, 0x00, 0x20, 0x00, 0x04, 0x08,
                      0x00, 0x03, '9', '9', '9', '9', '9', '9', 0, 0 };
    SimSendModbus(f, 15);
  } else if (cmd == "sim_bad") {
    uint8_t f[17] = { 0x02, 0x10, 0x00, 0x20, 0x00, 0x04, 0x08,
                      0x00, 0x01, 0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x00, 0, 0 };
    SimSendModbus(f, 15);
  } else if (cmd == "sim_read") {
    uint8_t f[8] = { 0x02, 0x03, 0x00, 0x00, 0x00, 0x05, 0, 0 };
    SimSendModbus(f, 6);
  } else if (cmd == "mode 2") {
    uint8_t f[8] = { 0x02, 0x06, 0x00, 0x02, 0x00, 0x01, 0, 0 };
    SimSendModbus(f, 6);
  } else if (cmd == "mode 1") {
    uint8_t f[8] = { 0x02, 0x06, 0x00, 0x02, 0x00, 0x00, 0, 0 };
    SimSendModbus(f, 6);
  } else if (cmd == "list") {
    PrintUserListSerial();
  } else if (cmd == "reset_nvs") {
    NVS_InitDefaults();
    g_ble_need_users = true;
    g_ble_need_status = true;
  } else {
    Serial.println("Lenh test: sim_ok | sim_pin | sim_admin | sim_bad | sim_read | mode 1 | mode 2 | list | reset_nvs");
  }
}

// ============================================================================
// 11. KHOI TAO & VONG LAP CHINH
// ============================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  Serial1.begin(RS485_BAUDRATE, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);

  for (int i = 0; i < 4; i++) pinMode(STEP_PINS[i], OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  Motor_Release();

  delay(1200);
  xStorageMutex = xSemaphoreCreateMutex();
  xActionQueue  = xQueueCreate(8, sizeof(ActuatorAction_t));

  NVS_LoadConfig();
  BLE_Init();

  xTaskCreate(Task_Modbus_RS485,   "Task_Modbus_RS485",   4096, NULL, 5, NULL);
  xTaskCreate(Task_Access_Control, "Task_Access_Control", 4096, NULL, 4, NULL);

  Serial.println("=== NODE 2 ESP32-S3: MODBUS-RTU SLAVE (ID=0x02, 9600 8N1) + BLE ===");
  Serial.println("Admin PIN duy nhat: 999999 | The that: D09EEB5F, 552E0F06, 43608B1B");
  Serial.println("Lenh test: sim_ok | sim_pin | sim_admin | sim_bad | sim_read | mode 1 | mode 2 | list | reset_nvs");
}

void loop() {
  HandleSerialCLI();

  if (g_ble_mode_req >= 0) {
    g_cfg.auth_mode = (uint8_t)g_ble_mode_req;
    g_ble_mode_req = -1;
    g_2fa_pending = false;
    NVS_SaveConfig();
    Serial.printf("[BLE] Doi che do -> %s\n", g_cfg.auth_mode ? "2FA" : "1FA");
    g_ble_need_status = true;
  }

  if (g_ble_reset_req) {
    g_ble_reset_req = false;
    NVS_InitDefaults();
    g_ble_need_users = true;
    g_ble_need_status = true;
  }

  String pending = "";
  portENTER_CRITICAL(&g_ble_cmd_mux);
  if (g_ble_pending_cmd.length() > 0) {
    pending = g_ble_pending_cmd;
    g_ble_pending_cmd = "";
  }
  portEXIT_CRITICAL(&g_ble_cmd_mux);
  if (pending.length() > 0) {
    ProcessPendingBleCmd(pending);
  }

  if (g_ble_connected) {
    if (g_ble_need_status) { g_ble_need_status = false; BLE_PushStatus(); }
    if (g_ble_need_users)  { g_ble_need_users  = false; BLE_PushUserList(); }
  }

  vTaskDelay(pdMS_TO_TICKS(20));
}