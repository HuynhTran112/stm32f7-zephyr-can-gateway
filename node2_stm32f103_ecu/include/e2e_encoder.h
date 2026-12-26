/**
 * ==============================================================================
 * File: stm32f103_node/include/e2e_encoder.h
 * Target: STM32F103 Powertrain ECU Simulator
 * Purpose: AUTOSAR E2E Profile 1 CRC-8 Calculation & DBC Packet Packaging
 * ==============================================================================
 */

#ifndef E2E_ENCODER_H
#define E2E_ENCODER_H

#include <stdint.h>
#include <stdbool.h>

#define CAN_ID_ENGINE       0x123  /* ID bản tin Động cơ (Mailbox 0) */
#define CAN_ID_TRANSMISSION 0x124  /* ID bản tin Hộp số (Mailbox 1) */
#define CAN_ID_CHASSIS      0x125  /* ID bản tin Phanh & Khung gầm (Mailbox 2) */

#define VEHICLE_CAN_ID   CAN_ID_ENGINE
#define VEHICLE_DATA_ID  0x1A2B /* Data ID bảo mật cho mã E2E CRC-8 */

/**
 * @brief Đóng gói khung tin Động cơ (ID 0x123) theo chuẩn Vector DBC và AUTOSAR E2E CRC-8
 */
void e2e_encode_vehicle_frame(uint8_t speed_kmh, uint16_t engine_rpm, int16_t coolant_temp, uint8_t *out_payload);

/**
 * @brief Đóng gói khung tin Hộp số (ID 0x124) theo chuẩn Vector DBC và AUTOSAR E2E CRC-8
 */
void e2e_encode_transmission_frame(uint8_t gear_pos, uint16_t torque_nm, int16_t oil_temp, uint8_t *out_payload);

/**
 * @brief Đóng gói khung tin Phanh & Khung gầm (ID 0x125) theo chuẩn Vector DBC và AUTOSAR E2E CRC-8
 */
void e2e_encode_chassis_frame(uint8_t brake_pct, uint16_t wheel_speed, int16_t pad_temp, uint8_t *out_payload);

#endif /* E2E_ENCODER_H */
