/**
 * ==============================================================================
 * File: stm32f103_node/include/can_f103.h
 * Target: STM32F103C8T6 (ARM Cortex-M3 @ 72 MHz, APB1 @ 36 MHz)
 * Purpose: Bare-metal Register Driver for bxCAN on STM32F103
 * Standard: ISO 11898-1 CAN 2.0B
 * ==============================================================================
 */

#ifndef CAN_F103_H
#define CAN_F103_H

#include <stdint.h>
#include <stdbool.h>

/* Cấu hình chân phần cứng CAN trên STM32F103:
 * - Nếu USE_CAN_REMAP_PB8_PB9 = 0: Dùng chân mặc định PA11 (RX) và PA12 (TX).
 * - Nếu USE_CAN_REMAP_PB8_PB9 = 1: Remap sang chân PB8 (RX) và PB9 (TX).
 */
#define USE_CAN_REMAP_PB8_PB9 0

/* Cấu trúc Frame CAN 2.0B chuẩn 8 bytes */
typedef struct {
    uint32_t id;       /* Standard ID (11-bit: 0x000 - 0x7FF) */
    uint8_t  dlc;      /* Độ dài dữ liệu (0 - 8 bytes) */
    uint8_t  data[8];  /* Dữ liệu truyền nhận */
    bool     is_ext;   /* true nếu là Extended ID (29-bit), false nếu Standard (11-bit) */
    bool     is_rtr;   /* true nếu là Remote Frame, false nếu Data Frame */
} CAN_Frame_t;

/**
 * @brief Khởi tạo ngoại vi bxCAN trên STM32F103 ở tốc độ 500 kbps (Sample Point 83.33%)
 * @note  Tần số APB1 bus = 36 MHz. BRP = 4, TS1 = 14, TS2 = 3, SJW = 1.
 */
void CAN1_Init(void);

/**
 * @brief Cấu hình Filter Bank 0 nhận tất cả hoặc lọc ID chính xác
 * @param id_filter ID cần lọc (Standard 11-bit)
 * @param id_mask   Mặt nạ Mask (0x7FF = khớp tuyệt đối, 0x000 = nhận tất cả)
 */
void CAN1_Filter_Config(uint16_t id_filter, uint16_t id_mask);

/**
 * @brief Truyền một frame CAN qua một trong các Mailbox rảnh
 * @param pFrame Con trỏ tới struct dữ liệu cần truyền
 * @return true nếu gửi vào Mailbox thành công, false nếu cả 3 Mailbox đang bận
 */
bool CAN1_Transmit(const CAN_Frame_t *pFrame);

/**
 * @brief Kiểm tra và đọc dữ liệu từ Receive FIFO 0
 * @param pFrame Con trỏ nhận dữ liệu
 * @return true nếu có bản tin mới trong FIFO 0, false nếu rỗng
 */
bool CAN1_Receive(CAN_Frame_t *pFrame);

/**
 * @brief Kiểm tra xem ngoại vi CAN có đang bị lỗi Bus-Off không
 * @return true nếu bit BOFF trong CAN_ESR được dựng lên
 */
bool CAN1_IsBusOff(void);

#endif /* CAN_F103_H */
