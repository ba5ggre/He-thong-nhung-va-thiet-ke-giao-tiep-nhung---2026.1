#include "modbus_rtu.h"
#include "cmsis_os.h"   /* Dùng osDelay() trong FreeRTOS; nếu chạy bare-metal đổi sang HAL_Delay() */
#include <string.h>

static uint8_t g_last_exception = 0U;

uint8_t Modbus_GetLastException(void) {
    return g_last_exception;
}

/* CRC-16/Modbus: Init = 0xFFFF, Poly = 0xA001, truyền LSB trước */
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint16_t pos = 0U; pos < len; pos++) {
        crc ^= (uint16_t)buf[pos];
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (crc >> 1) ^ 0xA001U;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static void Modbus_FlushRx(void) {
    uint8_t dummy;
    __HAL_UART_CLEAR_OREFLAG(MB_UART);
    while (HAL_UART_Receive(MB_UART, &dummy, 1U, 2U) == HAL_OK) {
    }
}

static bool Modbus_SendRaw(const uint8_t *frame, uint16_t len) {
#if RS485_USE_DE_RE
    HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_SET);
#endif
    HAL_StatusTypeDef st = HAL_UART_Transmit(MB_UART, (uint8_t *)frame, len, 100U);
#if RS485_USE_DE_RE
    while (__HAL_UART_GET_FLAG(MB_UART, UART_FLAG_TC) == RESET) {}
    HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
#endif
    return (st == HAL_OK);
}

static bool Modbus_RecvResponse(uint8_t slave_id, uint8_t expected_fc,
                                uint8_t *rx_buf, uint16_t expected_len,
                                uint32_t timeout_ms) {
    uint32_t t0 = HAL_GetTick();
    uint8_t b = 0U;
    g_last_exception = 0U;

    while ((HAL_GetTick() - t0) < timeout_ms) {
        if (HAL_UART_Receive(MB_UART, &b, 1U, 10U) != HAL_OK) {
            continue;
        }
        if (b != slave_id) {
            continue;
        }
        rx_buf[0] = b;

        uint32_t elapsed = HAL_GetTick() - t0;
        if (elapsed >= timeout_ms) return false;
        if (HAL_UART_Receive(MB_UART, &rx_buf[1], 1U, timeout_ms - elapsed) != HAL_OK) {
            return false;
        }

        /* Exception frame (5 byte): [ID][FC|0x80][ExCode][CRCLo][CRCHi] */
        if (rx_buf[1] == (uint8_t)(expected_fc | 0x80U)) {
            elapsed = HAL_GetTick() - t0;
            if (elapsed >= timeout_ms) return false;
            if (HAL_UART_Receive(MB_UART, &rx_buf[2], 3U, timeout_ms - elapsed) != HAL_OK) {
                return false;
            }
            uint16_t crc_calc = Modbus_CRC16(rx_buf, 3U);
            uint16_t crc_rx = (uint16_t)rx_buf[3] | ((uint16_t)rx_buf[4] << 8);
            if (crc_calc == crc_rx) {
                g_last_exception = rx_buf[2];
            }
            return false;
        }

        if (rx_buf[1] != expected_fc) {
            continue;
        }

        elapsed = HAL_GetTick() - t0;
        if (elapsed >= timeout_ms) return false;
        if (HAL_UART_Receive(MB_UART, &rx_buf[2], (uint16_t)(expected_len - 2U),
                             timeout_ms - elapsed) != HAL_OK) {
            return false;
        }

        uint16_t crc_calc = Modbus_CRC16(rx_buf, (uint16_t)(expected_len - 2U));
        uint16_t crc_rx = (uint16_t)rx_buf[expected_len - 2U] |
                          ((uint16_t)rx_buf[expected_len - 1U] << 8);
        return (crc_calc == crc_rx);
    }
    return false;
}

bool Modbus_ReadHoldingRegs(uint8_t slave_id, uint16_t start_reg, uint16_t qty,
                            uint16_t *out_vals, uint32_t timeout_ms) {
    if (out_vals == NULL || qty == 0U || qty > 16U) return false;

    uint8_t tx[8];
    tx[0] = slave_id;
    tx[1] = MB_FC_READ_HOLDING;
    tx[2] = (uint8_t)(start_reg >> 8);
    tx[3] = (uint8_t)(start_reg & 0xFFU);
    tx[4] = (uint8_t)(qty >> 8);
    tx[5] = (uint8_t)(qty & 0xFFU);
    uint16_t crc = Modbus_CRC16(tx, 6U);
    tx[6] = (uint8_t)(crc & 0xFFU);
    tx[7] = (uint8_t)(crc >> 8);

    uint8_t rx[40];
    uint16_t exp_len = (uint16_t)(5U + 2U * qty);

    Modbus_FlushRx();
    if (!Modbus_SendRaw(tx, 8U)) return false;
    if (!Modbus_RecvResponse(slave_id, MB_FC_READ_HOLDING, rx, exp_len, timeout_ms)) {
        return false;
    }
    if (rx[2] != (uint8_t)(2U * qty)) return false;

    for (uint16_t i = 0U; i < qty; i++) {
        out_vals[i] = ((uint16_t)rx[3U + 2U * i] << 8) | (uint16_t)rx[4U + 2U * i];
    }
    return true;
}

bool Modbus_WriteSingleReg(uint8_t slave_id, uint16_t reg_addr, uint16_t val,
                           uint32_t timeout_ms) {
    uint8_t tx[8];
    tx[0] = slave_id;
    tx[1] = MB_FC_WRITE_SINGLE;
    tx[2] = (uint8_t)(reg_addr >> 8);
    tx[3] = (uint8_t)(reg_addr & 0xFFU);
    tx[4] = (uint8_t)(val >> 8);
    tx[5] = (uint8_t)(val & 0xFFU);
    uint16_t crc = Modbus_CRC16(tx, 6U);
    tx[6] = (uint8_t)(crc & 0xFFU);
    tx[7] = (uint8_t)(crc >> 8);

    uint8_t rx[16];
    Modbus_FlushRx();
    if (!Modbus_SendRaw(tx, 8U)) return false;
    if (!Modbus_RecvResponse(slave_id, MB_FC_WRITE_SINGLE, rx, 8U, timeout_ms)) {
        return false;
    }
    return (memcmp(tx, rx, 6U) == 0);
}

bool Modbus_WriteMultipleRegs(uint8_t slave_id, uint16_t start_reg, uint16_t qty,
                              const uint16_t *vals, uint32_t timeout_ms) {
    if (vals == NULL || qty == 0U || qty > 16U) return false;

    uint8_t tx[48];
    uint8_t byte_cnt = (uint8_t)(2U * qty);
    tx[0] = slave_id;
    tx[1] = MB_FC_WRITE_MULTI;
    tx[2] = (uint8_t)(start_reg >> 8);
    tx[3] = (uint8_t)(start_reg & 0xFFU);
    tx[4] = (uint8_t)(qty >> 8);
    tx[5] = (uint8_t)(qty & 0xFFU);
    tx[6] = byte_cnt;
    for (uint16_t i = 0U; i < qty; i++) {
        tx[7U + 2U * i] = (uint8_t)(vals[i] >> 8);
        tx[8U + 2U * i] = (uint8_t)(vals[i] & 0xFFU);
    }
    uint16_t body_len = (uint16_t)(7U + byte_cnt);
    uint16_t crc = Modbus_CRC16(tx, body_len);
    tx[body_len]      = (uint8_t)(crc & 0xFFU);
    tx[body_len + 1U] = (uint8_t)(crc >> 8);

    uint8_t rx[16];
    Modbus_FlushRx();
    if (!Modbus_SendRaw(tx, (uint16_t)(body_len + 2U))) return false;
    if (!Modbus_RecvResponse(slave_id, MB_FC_WRITE_MULTI, rx, 8U, timeout_ms)) {
        return false;
    }
    return (memcmp(tx, rx, 6U) == 0);
}

bool Modbus_ReadStatus(MB_Status_t *out) {
    if (out == NULL) return false;
    uint16_t regs[5] = {0};
    if (!Modbus_ReadHoldingRegs(MB_SLAVE_ID, MB_REG_STATUS, 5U, regs, MB_TIMEOUT_MS)) {
        return false;
    }
    out->status    = regs[0];
    out->user_id   = regs[1];
    out->auth_mode = regs[2];
    out->fail_cnt  = regs[3];
    out->lockout_s = regs[4];
    return true;
}

bool Modbus_SetAuthMode(uint8_t mode_2fa) {
    return Modbus_WriteSingleReg(MB_SLAVE_ID, MB_REG_AUTH_MODE,
                                 (mode_2fa != 0U) ? 1U : 0U, MB_TIMEOUT_MS);
}

bool Modbus_SendCmd(uint16_t cmd) {
    return Modbus_WriteSingleReg(MB_SLAVE_ID, MB_REG_CMD_CTRL, cmd, MB_TIMEOUT_MS);
}

static bool Modbus_AuthenticateInternal(uint8_t auth_type, const uint8_t cred6[6],
                                        MB_Status_t *out) {
    /* Đóng gói 4 thanh ghi 0x0020..0x0023 -> khung đúng 17 byte khớp Node 2 */
    uint16_t wbuf[4];
    wbuf[0] = (uint16_t)auth_type;
    wbuf[1] = ((uint16_t)cred6[0] << 8) | (uint16_t)cred6[1];
    wbuf[2] = ((uint16_t)cred6[2] << 8) | (uint16_t)cred6[3];
    wbuf[3] = ((uint16_t)cred6[4] << 8) | (uint16_t)cred6[5];

    if (!Modbus_WriteMultipleRegs(MB_SLAVE_ID, MB_REG_AUTH_TYPE, 4U, wbuf, MB_TIMEOUT_MS)) {
        return false;
    }

    /* Chờ qua khoảng lặng T3.5 (15 ms trên Node 2) trước khi đọc kết quả */
    osDelay(MB_INTERFRAME_MS);

    return Modbus_ReadStatus(out);
}

bool Modbus_AuthRFID(const uint8_t uid4[4], MB_Status_t *out) {
    uint8_t c[6] = { uid4[0], uid4[1], uid4[2], uid4[3], 0U, 0U };
    return Modbus_AuthenticateInternal(AUTH_TYPE_RFID, c, out);
}

bool Modbus_AuthFinger(uint16_t finger_id, MB_Status_t *out) {
    /* Big-Endian khớp ((uint16_t)cred[0] << 8) | cred[1] bên Node 2 */
    uint8_t c[6] = { (uint8_t)(finger_id >> 8), (uint8_t)(finger_id & 0xFFU), 0U, 0U, 0U, 0U };
    return Modbus_AuthenticateInternal(AUTH_TYPE_FINGER, c, out);
}

bool Modbus_AuthPIN(const char pin6[6], MB_Status_t *out) {
    uint8_t c[6];
    memcpy(c, pin6, 6U);
    return Modbus_AuthenticateInternal(AUTH_TYPE_PIN, c, out);
}
