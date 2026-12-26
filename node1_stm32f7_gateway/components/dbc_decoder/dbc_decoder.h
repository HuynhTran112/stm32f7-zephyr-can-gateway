/**
 * ==============================================================================
 * File: zephyr_project/src/dbc_decoder.h
 * Mục đích: Khai báo giao diện giải mã tín hiệu Vector DBC và AUTOSAR E2E
 * ==============================================================================
 */

#ifndef DBC_DECODER_H
#define DBC_DECODER_H

#include <stdint.h>
#include <stdbool.h>

#define VEHICLE_DATA_ID 0x1A2B /* Data ID bí mật của bản tin xe hơi */

#define CAN_ID_ENGINE       0x123  /* ID bản tin Động cơ (Mailbox 0) */
#define CAN_ID_TRANSMISSION 0x124  /* ID bản tin Hộp số (Mailbox 1) */
#define CAN_ID_CHASSIS      0x125  /* ID bản tin Phanh & Khung gầm (Mailbox 2) */

typedef struct {
    uint16_t speed_kmh;      /* Tốc độ xe (0 - 240 km/h) - ID 0x123 */
    uint16_t engine_rpm;     /* Vòng tua động cơ (0 - 8000 RPM) - ID 0x123 */
    int16_t  coolant_temp;   /* Nhiệt độ nước làm mát (-40 đến +150 degC) - ID 0x123 */
    uint8_t  gear_pos;       /* Tay số hộp số (1 - 5) - ID 0x124 */
    uint16_t engine_torque;  /* Mô-men xoắn động cơ (Nm) - ID 0x124 */
    uint8_t  brake_pct;      /* Áp lực phanh (%) - ID 0x125 */
    uint8_t  rolling_cnt;    /* Bộ đếm vòng E2E */
    bool     is_e2e_valid;   /* Cờ xác thực toàn vẹn dữ liệu */
} VehicleTelemetry_t;

typedef struct {
    uint32_t total_rx_frames;       /* Tổng số khung tin CAN đã nhận */
    uint32_t valid_e2e_frames;      /* Số khung tin hợp lệ 100% E2E */
    uint32_t crc_errors;            /* Số khung tin bị lỗi checksum CRC-8 */
    uint32_t lost_drop_frames;      /* Số frame bị rớt trên đường bus (Nhảy cóc counter) */
    uint32_t duplicate_frames;      /* Số frame bị trùng lặp counter (Replay attack) */
    uint32_t id_123_count;          /* Số frame Engine (ID 0x123 - MB0) */
    uint32_t id_124_count;          /* Số frame Transmission (ID 0x124 - MB1) */
    uint32_t id_125_count;          /* Số frame Chassis/Brake (ID 0x125 - MB2) */
} VehicleE2EStats_t;

/**
 * @brief Giải mã gói tin CAN theo ID, kiểm tra mã AUTOSAR E2E CRC-8 và bóc tách tín hiệu DBC
 * @param can_id Identifier của bản tin CAN
 * @param data Con trỏ dữ liệu 8 bytes
 * @param dlc Độ dài bản tin
 * @param out Con trỏ lưu trữ thông số sau giải mã
 * @return true nếu giải mã và kiểm tra E2E thành công
 */
bool dbc_decode_can_frame(uint32_t can_id, const uint8_t *data, uint8_t dlc, VehicleTelemetry_t *out);

/**
 * @brief Giải mã gói tin động cơ mặc định (ID 0x123)
 */
bool dbc_decode_vehicle_frame(const uint8_t *data, uint8_t dlc, VehicleTelemetry_t *out);

/**
 * @brief Lấy số liệu thống kê an toàn E2E thời gian thực
 * @param stats Con trỏ struct nhận thống kê
 */
void dbc_decoder_get_stats(VehicleE2EStats_t *stats);

/**
 * @brief Đặt lại toàn bộ số liệu thống kê E2E về 0
 */
void dbc_decoder_reset_stats(void);

/**
 * @brief Mô phỏng rớt N frame trên đường truyền CAN thực tế
 * @param count Số frame cần làm rớt
 */
void dbc_decoder_inject_drop(uint8_t count);

/**
 * @brief Mô phỏng lỗi sai mã CRC-8 (Bit-flip / Payload Tampering) trên khung tin kế tiếp
 */
void dbc_decoder_inject_corrupt(void);

/**
 * @brief Mô phỏng tấn công phát lại (Replay Attack / Duplicate Counter) trên khung tin kế tiếp
 */
void dbc_decoder_inject_replay(void);

/**
 * @brief Mô phỏng lỗi quá nhiệt nước làm mát (115 degC > 105 degC) trên khung tin kế tiếp
 */
void dbc_decoder_inject_overheat(void);

/**
 * @brief Mô phỏng lỗi quá vòng tua máy (6800 RPM > 6500 RPM) trên khung tin kế tiếp
 */
void dbc_decoder_inject_overspeed(void);

#endif /* DBC_DECODER_H */
