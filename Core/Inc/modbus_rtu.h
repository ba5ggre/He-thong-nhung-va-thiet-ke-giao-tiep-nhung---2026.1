#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

/* UART RS-485 trên hientai: USART2 (PA2=TX2, PA3=RX2, 9600 8-N-1) */
extern UART_HandleTypeDef huart2;
#define MB_UART              (&huart2)

/* Đặt = 1 nếu dùng MAX485 có chân DE/RE; = 0 nếu module tự chuyển hướng */
#define RS485_USE_DE_RE      0
#if RS485_USE_DE_RE
#define RS485_DE_PORT        GPIOB
#define RS485_DE_PIN         GPIO_PIN_12
#endif

/* Khớp chính xác code Node 2 ESP32-S3 */
#define MB_SLAVE_ID          0x02U
#define MB_TIMEOUT_MS        500U
#define MB_INTERFRAME_MS     20U     /* Lớn hơn MODBUS_T35_MS (15 ms) của Node 2 */

/* Function Codes hỗ trợ trên Node 2 */
#define MB_FC_READ_HOLDING   0x03U
#define MB_FC_WRITE_SINGLE   0x06U
#define MB_FC_WRITE_MULTI    0x10U

/* Bản đồ Holding Register của Node 2 */
#define MB_REG_STATUS        0x0000U
#define MB_REG_USER_ID       0x0001U
#define MB_REG_AUTH_MODE     0x0002U
#define MB_REG_FAIL_CNT      0x0003U
#define MB_REG_LOCKOUT_S     0x0004U
#define MB_REG_CMD_CTRL      0x0010U
#define MB_REG_AUTH_TYPE     0x0020U
#define MB_REG_AUTH_DATA0    0x0021U
#define MB_REG_AUTH_DATA1    0x0022U
#define MB_REG_AUTH_DATA2    0x0023U

/* Loại xác thực */
#define AUTH_TYPE_RFID       0x01U
#define AUTH_TYPE_FINGER     0x02U
#define AUTH_TYPE_PIN        0x03U

/* Mã trạng thái trong REG_STATUS (0x0000) */
#define MB_STATUS_DENIED     0x00U
#define MB_STATUS_UNLOCKED   0x01U
#define MB_STATUS_NEED_2FA   0x02U
#define MB_STATUS_LOCKOUT    0xEEU

/* Lệnh điều khiển ghi vào REG_CMD_CTRL (0x0010) */
#define MB_CMD_UNLOCK        1U
#define MB_CMD_ALARM         2U
#define MB_CMD_RESET_NVS     3U

typedef struct {
    uint16_t status;      /* 0x0000: MB_STATUS_* */
    uint16_t user_id;     /* 0x0001: user_id gần nhất */
    uint16_t auth_mode;   /* 0x0002: 0 = 1FA, 1 = 2FA */
    uint16_t fail_cnt;    /* 0x0003: số lần sai liên tiếp */
    uint16_t lockout_s;   /* 0x0004: số giây lockout còn lại */
} MB_Status_t;

uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len);
uint8_t  Modbus_GetLastException(void);

bool Modbus_ReadHoldingRegs(uint8_t slave_id, uint16_t start_reg, uint16_t qty,
                            uint16_t *out_vals, uint32_t timeout_ms);
bool Modbus_WriteSingleReg(uint8_t slave_id, uint16_t reg_addr, uint16_t val,
                           uint32_t timeout_ms);
bool Modbus_WriteMultipleRegs(uint8_t slave_id, uint16_t start_reg, uint16_t qty,
                              const uint16_t *vals, uint32_t timeout_ms);

/* Hàm tiện ích cấp ứng dụng */
bool Modbus_ReadStatus(MB_Status_t *out);
bool Modbus_SetAuthMode(uint8_t mode_2fa);   /* 0 = 1FA, 1 = 2FA */
bool Modbus_SendCmd(uint16_t cmd);           /* MB_CMD_UNLOCK / ALARM / RESET_NVS */

/* Gửi dữ liệu xác thực (FC 0x10 tới 0x0020) rồi đọc kết quả (FC 0x03 từ 0x0000) */
bool Modbus_AuthRFID(const uint8_t uid4[4], MB_Status_t *out);
bool Modbus_AuthFinger(uint16_t finger_id, MB_Status_t *out);
bool Modbus_AuthPIN(const char pin6[6], MB_Status_t *out);

#endif
