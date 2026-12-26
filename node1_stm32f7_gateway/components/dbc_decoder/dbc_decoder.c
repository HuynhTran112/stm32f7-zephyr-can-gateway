/**
 * ==============================================================================
 * File: zephyr_project/src/dbc_decoder.c
 * Mục đích: Cài đặt thuật toán kiểm tra AUTOSAR E2E Profile 1 và giải nén bit DBC
 * ==============================================================================
 */

#include "dbc_decoder.h"
#include "safety_monitor.h"
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(dbc_decoder, LOG_LEVEL_INF);

/* Bảng tra nhanh Lookup Table AUTOSAR E2E CRC-8 (Đa thức AUTOSAR CRC-8H2F 0x2F, Tối ưu hóa chu kỳ CPU) */
static const uint8_t e2e_crc8_table[256] = {
    0x00, 0x2F, 0x5E, 0x71, 0xBC, 0x93, 0xE2, 0xCD, 0x57, 0x78, 0x09, 0x26, 0xEB, 0xC4, 0xB5, 0x9A,
    0xAE, 0x81, 0xF0, 0xDF, 0x12, 0x3D, 0x4C, 0x63, 0xF9, 0xD6, 0xA7, 0x88, 0x45, 0x6A, 0x1B, 0x34,
    0x73, 0x5C, 0x2D, 0x02, 0xCF, 0xE0, 0x91, 0xBE, 0x24, 0x0B, 0x7A, 0x55, 0x98, 0xB7, 0xC6, 0xE9,
    0xDD, 0xF2, 0x83, 0xAC, 0x61, 0x4E, 0x3F, 0x10, 0x8A, 0xA5, 0xD4, 0xFB, 0x36, 0x19, 0x68, 0x47,
    0xE6, 0xC9, 0xB8, 0x97, 0x5A, 0x75, 0x04, 0x2B, 0xB1, 0x9E, 0xEF, 0xC0, 0x0D, 0x22, 0x53, 0x7C,
    0x48, 0x67, 0x16, 0x39, 0xF4, 0xDB, 0xAA, 0x85, 0x1F, 0x30, 0x41, 0x6E, 0xA3, 0x8C, 0xFD, 0xD2,
    0x95, 0xBA, 0xCB, 0xE4, 0x29, 0x06, 0x77, 0x58, 0xC2, 0xED, 0x9C, 0xB3, 0x7E, 0x51, 0x20, 0x0F,
    0x3B, 0x14, 0x65, 0x4A, 0x87, 0xA8, 0xD9, 0xF6, 0x6C, 0x43, 0x32, 0x1D, 0xD0, 0xFF, 0x8E, 0xA1,
    0xE3, 0xCC, 0xBD, 0x92, 0x5F, 0x70, 0x01, 0x2E, 0xB4, 0x9B, 0xEA, 0xC5, 0x08, 0x27, 0x56, 0x79,
    0x4D, 0x62, 0x13, 0x3C, 0xF1, 0xDE, 0xAF, 0x80, 0x1A, 0x35, 0x44, 0x6B, 0xA6, 0x89, 0xF8, 0xD7,
    0x90, 0xBF, 0xCE, 0xE1, 0x2C, 0x03, 0x72, 0x5D, 0xC7, 0xE8, 0x99, 0xB6, 0x7B, 0x54, 0x25, 0x0A,
    0x3E, 0x11, 0x60, 0x4F, 0x82, 0xAD, 0xDC, 0xF3, 0x69, 0x46, 0x37, 0x18, 0xD5, 0xFA, 0x8B, 0xA4,
    0x05, 0x2A, 0x5B, 0x74, 0xB9, 0x96, 0xE7, 0xC8, 0x52, 0x7D, 0x0C, 0x23, 0xEE, 0xC1, 0xB0, 0x9F,
    0xAB, 0x84, 0xF5, 0xDA, 0x17, 0x38, 0x49, 0x66, 0xFC, 0xD3, 0xA2, 0x8D, 0x40, 0x6F, 0x1E, 0x31,
    0x76, 0x59, 0x28, 0x07, 0xCA, 0xE5, 0x94, 0xBB, 0x21, 0x0E, 0x7F, 0x50, 0x9D, 0xB2, 0xC3, 0xEC,
    0xD8, 0xF7, 0x86, 0xA9, 0x64, 0x4B, 0x3A, 0x15, 0x8F, 0xA0, 0xD1, 0xFE, 0x33, 0x1C, 0x6D, 0x42,
};

static VehicleE2EStats_t s_e2e_stats = { 0 };

/* Thuật toán AUTOSAR E2E CRC-8 tối ưu bằng bảng tra (Đa thức AUTOSAR CRC-8H2F 0x2F, Init 0xFF, XOR 0xFF) */
static uint8_t compute_e2e_crc8(const uint8_t *data, uint8_t len, uint16_t data_id)
{
    uint8_t crc = 0xFF; /* Seed ban đầu */

    /* 1. Nhồi Data ID bí mật 16-bit vào trước bằng Lookup Table */
    crc = e2e_crc8_table[crc ^ (uint8_t)(data_id & 0xFF)];
    crc = e2e_crc8_table[crc ^ (uint8_t)((data_id >> 8) & 0xFF)];

    /* 2. Quét nhanh qua len bytes payload */
    for (uint8_t i = 0; i < len; i++) {
        crc = e2e_crc8_table[crc ^ data[i]];
    }

    return crc ^ 0xFF; /* XOR Out 0xFF */
}

static uint8_t s_last_counters[3] = { 0xFF, 0xFF, 0xFF };
static volatile uint8_t s_sim_drop_count = 0;
static volatile bool s_sim_corrupt = false;
static volatile bool s_sim_replay = false;
static volatile bool s_sim_overheat = false;
static volatile bool s_sim_overspeed = false;

void dbc_decoder_inject_drop(uint8_t count)
{
    s_sim_drop_count = count;
}

void dbc_decoder_inject_corrupt(void)
{
    s_sim_corrupt = true;
}

void dbc_decoder_inject_replay(void)
{
    s_sim_replay = true;
}

void dbc_decoder_inject_overheat(void)
{
    s_sim_overheat = true;
}

void dbc_decoder_inject_overspeed(void)
{
    s_sim_overspeed = true;
}

bool dbc_decode_can_frame(uint32_t can_id, const uint8_t *data, uint8_t dlc, VehicleTelemetry_t *out)
{
    if (dlc < 8 || out == NULL) return false;

    /* Mô phỏng khung tin bị rớt/mất hoàn toàn trên đường truyền CAN vật lý */
    if (can_id == CAN_ID_ENGINE && s_sim_drop_count > 0) {
        s_sim_drop_count--;
        return false;
    }

    s_e2e_stats.total_rx_frames++;

    uint8_t frame_data[8];
    memcpy(frame_data, data, 8);

    bool is_sim_corrupt = false;
    if (can_id == CAN_ID_ENGINE && s_sim_corrupt) {
        s_sim_corrupt = false;
        frame_data[0] ^= 0xAA; /* Làm sai lệch mã CRC-8 */
        is_sim_corrupt = true;
    }

    /* 1. KIỂM TRA LỚP 1: E2E CRC-8 (Tối ưu bằng LUT) */
    uint8_t received_crc = frame_data[0];
    uint8_t expected_crc = compute_e2e_crc8(&frame_data[1], 7, VEHICLE_DATA_ID);

    if (received_crc != expected_crc) {
        s_e2e_stats.crc_errors++;
        LOG_WRN("E2E CANH BAO: Sai ma CRC-8 tren ID 0x%03X! Nhan: 0x%02X, Tinh: 0x%02X", 
                can_id, received_crc, expected_crc);
        if (is_sim_corrupt) {
            uint8_t id_idx = (can_id >= CAN_ID_ENGINE && can_id <= CAN_ID_CHASSIS) ? (can_id - CAN_ID_ENGINE) : 0;
            s_last_counters[id_idx] = frame_data[1] & 0x0F;
        }
        safety_monitor_report_e2e_error();
        out->is_e2e_valid = false;
        return false;
    }

    /* 2. KIỂM TRA LỚP 2: ROLLING COUNTER (AUTOSAR Delta Checking riêng cho từng ID) */
    uint8_t id_idx = (can_id >= CAN_ID_ENGINE && can_id <= CAN_ID_CHASSIS) ? (can_id - CAN_ID_ENGINE) : 0;
    uint8_t current_counter = frame_data[1] & 0x0F;

    if (can_id == CAN_ID_ENGINE && s_sim_replay) {
        s_sim_replay = false;
        s_e2e_stats.duplicate_frames++;
        s_last_counters[id_idx] = current_counter; /* Đồng bộ sequence để bus không bị nhảy cóc */
        LOG_WRN("E2E CANH BAO: Duplicate Frame ID 0x%03X (Counter = %d)! Replay Attack.", can_id, current_counter);
        safety_monitor_report_e2e_error();
        out->is_e2e_valid = false;
        return false;
    }

    if (s_last_counters[id_idx] != 0xFF) {
        uint8_t delta = (current_counter >= s_last_counters[id_idx]) ? 
                        (current_counter - s_last_counters[id_idx]) : 
                        (current_counter + 16 - s_last_counters[id_idx]);

        if (delta == 0) {
            s_e2e_stats.duplicate_frames++;
            LOG_WRN("E2E CANH BAO: Duplicate Frame ID 0x%03X (Counter = %d)!", can_id, current_counter);
            safety_monitor_report_e2e_error();
            out->is_e2e_valid = false;
            return false;
        } else if (delta > 2) {
            s_e2e_stats.lost_drop_frames += (delta - 1);
            LOG_WRN("E2E CANH BAO: Phat hien %d frame bi rot tren ID 0x%03X!", delta - 1, can_id);
        } else if (delta == 2) {
            s_e2e_stats.lost_drop_frames += 1;
        }
    }
    s_last_counters[id_idx] = current_counter;
    out->rolling_cnt = current_counter;
    out->is_e2e_valid = true;
    s_e2e_stats.valid_e2e_frames++;

    /* 3. GIẢI MÃ TÍN HIỆU VECTOR DBC THEO ID BẢN TIN */
    switch (can_id) {
    case CAN_ID_ENGINE: /* 0x123 - Bản tin Động cơ (Mailbox 0) */
        s_e2e_stats.id_123_count++;
        out->speed_kmh    = (uint16_t)data[2];
        out->engine_rpm   = ((uint16_t)data[3] | ((uint16_t)data[4] << 8)) >> 2; /* Factor 0.25 */
        out->coolant_temp = (int16_t)data[5] - 40;

        if (s_sim_overspeed) {
            s_sim_overspeed = false;
            out->engine_rpm = 6800; /* Vượt ngưỡng an toàn 6500 RPM -> Kích hoạt DTC P0219 */
        }
        if (s_sim_overheat) {
            s_sim_overheat = false;
            out->coolant_temp = 115; /* Vượt ngưỡng an toàn 105 degC -> Kích hoạt DTC P0115 */
        }
        break;

    case CAN_ID_TRANSMISSION: /* 0x124 - Bản tin Hộp số (Mailbox 1) */
        s_e2e_stats.id_124_count++;
        out->gear_pos      = data[2];
        out->engine_torque = (uint16_t)data[3] | ((uint16_t)data[4] << 8);
        break;

    case CAN_ID_CHASSIS: /* 0x125 - Bản tin Khung gầm & Phanh (Mailbox 2) */
        s_e2e_stats.id_125_count++;
        out->brake_pct = data[2];
        break;

    default:
        break;
    }

    return true;
}

bool dbc_decode_vehicle_frame(const uint8_t *data, uint8_t dlc, VehicleTelemetry_t *out)
{
    return dbc_decode_can_frame(CAN_ID_ENGINE, data, dlc, out);
}

void dbc_decoder_get_stats(VehicleE2EStats_t *stats)
{
    if (stats != NULL) {
        *stats = s_e2e_stats;
    }
}

void dbc_decoder_reset_stats(void)
{
    s_e2e_stats.total_rx_frames = 0;
    s_e2e_stats.valid_e2e_frames = 0;
    s_e2e_stats.crc_errors = 0;
    s_e2e_stats.lost_drop_frames = 0;
    s_e2e_stats.duplicate_frames = 0;
    s_e2e_stats.id_123_count = 0;
    s_e2e_stats.id_124_count = 0;
    s_e2e_stats.id_125_count = 0;
    s_last_counters[0] = 0xFF;
    s_last_counters[1] = 0xFF;
    s_last_counters[2] = 0xFF;
}
