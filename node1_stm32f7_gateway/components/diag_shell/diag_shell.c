/**
 * ==============================================================================
 * File: zephyr_project/src/diag_shell.c
 * Mục đích: Giao diện dòng lệnh Zephyr Shell CLI phục vụ chẩn đoán kỹ thuật
 * ==============================================================================
 */

#include "can_gateway.h"
#include "dbc_decoder.h"
#include "safety_monitor.h"
#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

extern VehicleTelemetry_t g_current_telemetry;
extern struct k_mutex g_telemetry_mutex;

static int cmd_vehicle_status(const struct shell *sh, size_t argc,
                              char **argv) {
  ARG_UNUSED(argc);
  ARG_UNUSED(argv);

  k_mutex_lock(&g_telemetry_mutex, K_FOREVER);
  shell_print(sh, "========================================");
  shell_print(sh, "   THONG SO VAN HANH XE HOI (TELEMETRY) ");
  shell_print(sh, "========================================");
  shell_print(sh, "• Toc do hien tai : %u km/h", g_current_telemetry.speed_kmh);
  shell_print(sh, "• Vong tua may    : %u RPM", g_current_telemetry.engine_rpm);
  shell_print(sh, "• Nhiet do nuoc   : %d degC",
              g_current_telemetry.coolant_temp);
  shell_print(sh, "• Tay so hop so   : So %u",
              g_current_telemetry.gear_pos ? g_current_telemetry.gear_pos : 1);
  shell_print(sh, "• Mo-men xoan     : %u Nm",
              g_current_telemetry.engine_torque);
  shell_print(sh, "• Ap luc phanh    : %u%%", g_current_telemetry.brake_pct);
  shell_print(sh, "• Rolling Counter : %u", g_current_telemetry.rolling_cnt);

  /* Rà soát trạng thái sống/chết thời gian thực của đường truyền CAN */
  bool is_timed_out = safety_monitor_is_can_timed_out();

  const char *e2e_status = "VALID (OK)";
  if (is_timed_out) {
    e2e_status = "TIMEOUT / LOST COMM (FAIL)";
  } else if (!g_current_telemetry.is_e2e_valid) {
    e2e_status = "CORRUPT / INVALID (FAIL)";
  } else {
    e2e_status = "VALID (OK)";
  }

  shell_print(sh, "• E2E Integrity   : %s", e2e_status);
  shell_print(sh, "========================================");
  k_mutex_unlock(&g_telemetry_mutex);

  return 0;
}

static const char *get_dtc_desc(uint16_t dtc) {
  switch (dtc) {
  case DTC_P0115:
    return "P0115 - Qua nhiet nuoc lam mat dong co (> 105 degC)";
  case DTC_P0219:
    return "P0219 - Vuot nguong toc do vong tua may (> 6500 RPM)";
  case DTC_U0100:
    return "U0100 - Mat ket noi mang CAN dong co (Timeout > 1000ms)";
  case DTC_U0401:
    return "U0401 - Du lieu dong co sai lech / khong hop le (E2E Vi pham >= 3 "
           "lan)";
  default:
    return "Ma loi chua xac dinh";
  }
}

static int cmd_dtc_read(const struct shell *sh, size_t argc, char **argv) {
  ARG_UNUSED(argc);
  ARG_UNUSED(argv);

  uint16_t dtcs[8];
  uint8_t count = safety_monitor_get_active_dtc(dtcs, 8);

  shell_print(sh, "Danh sach ma loi chan doan (DTC) hien huu (%u loi):", count);
  if (count == 0) {
    shell_print(sh, "➔ Khong co ma loi nao. He thong AN TOAN tuyet doi.");
  } else {
    for (uint8_t i = 0; i < count; i++) {
      shell_print(sh, " [%u] DTC %s", i + 1, get_dtc_desc(dtcs[i]));
    }
  }
  return 0;
}

static int cmd_dtc_clear(const struct shell *sh, size_t argc, char **argv) {
  if (argc >= 2) {
    uint16_t target_dtc = 0;
    if (strstr(argv[1], "115") || strstr(argv[1], "P0115") ||
        strstr(argv[1], "p0115")) {
      target_dtc = DTC_P0115;
    } else if (strstr(argv[1], "219") || strstr(argv[1], "P0219") ||
               strstr(argv[1], "p0219")) {
      target_dtc = DTC_P0219;
    } else if (strstr(argv[1], "100") || strstr(argv[1], "U0100") ||
               strstr(argv[1], "u0100")) {
      target_dtc = DTC_U0100;
    } else if (strstr(argv[1], "401") || strstr(argv[1], "U0401") ||
               strstr(argv[1], "u0401")) {
      target_dtc = DTC_U0401;
    }

    if (target_dtc != 0) {
      safety_monitor_clear_single_dtc(target_dtc);
      shell_print(sh, "➔ Da xoa ma loi DTC %s thanh cong.",
                  get_dtc_desc(target_dtc));
    } else {
      shell_print(sh,
                  "Ma loi khong hop le! Ho tro: P0115, P0219, U0100, U0401");
    }
  } else {
    safety_monitor_clear_dtc();
    shell_print(sh, "➔ Da xoa toan bo ma loi chan doan thanh cong.");
  }
  return 0;
}

static bool s_auto_sim =
    false; /* Mặc định tắt để nhận bản tin thực tế từ Node 2 STM32F103; bật bằng
              'can auto on' khi chạy độc lập 1 board */

static void send_sim_frame(uint16_t speed, uint16_t rpm, int8_t temp,
                           bool corrupt_crc, int8_t counter_delta) {
  /* Đảm bảo rolling counter theo kịch bản:
   * - counter_delta = 1: Tăng tuần tự bình thường (hợp lệ)
   * - counter_delta = 0: Lặp lại counter cũ (Replay attack)
   * - counter_delta > 1: Nhảy cóc (Ví dụ +3 là rớt 2 frame)
   */
  k_mutex_lock(&g_telemetry_mutex, K_FOREVER);
  uint8_t counter = (g_current_telemetry.rolling_cnt + counter_delta) % 16;
  k_mutex_unlock(&g_telemetry_mutex);

  uint16_t raw_rpm = rpm * 4;
  uint8_t temp_raw = (uint8_t)(temp + 40);

  struct can_frame sim_frame = {
      .id = CAN_ID_ENGINE,
      .dlc = 8,
      .data = {0, /* Byte 0: CRC */
               counter & 0x0F, (uint8_t)speed, (uint8_t)(raw_rpm & 0xFF),
               (uint8_t)((raw_rpm >> 8) & 0xFF), temp_raw, 0x00, 0x00}};

  /* Tính E2E CRC-8 cho payload Byte 1 đến Byte 7 */
  uint8_t crc = 0xFF;
  uint8_t id_bytes[2] = {(uint8_t)(VEHICLE_DATA_ID & 0xFF),
                         (uint8_t)((VEHICLE_DATA_ID >> 8) & 0xFF)};
  for (int i = 0; i < 2; i++) {
    crc ^= id_bytes[i];
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x80) ? ((crc << 1) ^ 0x2F) : (crc << 1);
  }
  for (int i = 1; i < 8; i++) {
    crc ^= sim_frame.data[i];
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x80) ? ((crc << 1) ^ 0x2F) : (crc << 1);
  }
  sim_frame.data[0] = corrupt_crc ? (crc ^ 0xAA) : (crc ^ 0xFF);

  /* 1. Nạp trực tiếp vào hàng đợi tiếp nhận k_msgq để Worker Thread giải mã và
   * kích hoạt DTC */
  k_msgq_put(&raw_can_msgq, &sim_frame, K_NO_WAIT);

  /* 2. Phát ra đường bus vật lý */
  can_gateway_send_frame(&sim_frame);
}

/* Luồng phát xe chạy tự động 5Hz (Mỗi 200ms) */
static void sim_thread_entry(void *p1, void *p2, void *p3) {
  ARG_UNUSED(p1);
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);
  uint16_t speed = 50;
  int dir = 1;

  while (1) {
    k_msleep(200);
    if (s_auto_sim) {
      speed += dir * 2;
      if (speed >= 115)
        dir = -1;
      else if (speed <= 45)
        dir = 1;

      uint16_t rpm = 1200 + speed * 25; /* RPM: 2325 - 4075 RPM */
      static uint8_t s_auto_cnt = 0;
      send_sim_frame(speed, rpm, 88, false, s_auto_cnt++);
    }
  }
}

K_THREAD_DEFINE(sim_tid, 1024, sim_thread_entry, NULL, NULL, NULL, 7, 0, 0);

/* Lệnh giả lập phát tín hiệu xe hơi thủ công */
static int cmd_can_sim(const struct shell *sh, size_t argc, char **argv) {
  if (argc < 2) {
    shell_print(sh, "Cu phap: can sim <speed_kmh>");
    return -EINVAL;
  }

  uint16_t speed = (uint16_t)atoi(argv[1]);
  uint16_t rpm = 1200 + speed * 25;
  static uint8_t s_manual_cnt = 0;
  send_sim_frame(speed, rpm, 88, false, s_manual_cnt++);
  shell_print(sh, "➔ Da phat 1 goi tin: Toc do = %u km/h, RPM = %u", speed,
              rpm);
  return 0;
}

/* Bật / tắt luồng tự động phát */
static int cmd_can_auto(const struct shell *sh, size_t argc, char **argv) {
  if (argc < 2) {
    shell_print(sh, "Trang thai hien tai: %s. Cu phap: can auto <on|off>",
                s_auto_sim ? "ON (DANG CHAY)" : "OFF (DA DUNG)");
    return 0;
  }

  if (strcmp(argv[1], "on") == 0) {
    s_auto_sim = true;
    shell_print(sh,
                "➔ Da BAT mo phong CAN tu dong! Xe dang van hanh tren duong.");
  } else if (strcmp(argv[1], "off") == 0) {
    s_auto_sim = false;
    shell_print(
        sh,
        "➔ Da TAT mo phong CAN. Mat tin hieu CAN sau 1s se gay loi DTC_U0100!");
  } else {
    shell_print(sh,
                "Tham so khong hop le! Dung 'can auto on' hoac 'can auto off'");
  }
  return 0;
}

/* Bơm lỗi cố tình để kiểm tra an toàn AUTOSAR */
static int cmd_can_inject(const struct shell *sh, size_t argc, char **argv) {
  if (argc < 2) {
    shell_print(sh, "Cu phap: can inject <overheat | overspeed | timeout | "
                    "corrupt | replay | drop>");
    return -EINVAL;
  }

  if (strcmp(argv[1], "overheat") == 0) {
    dbc_decoder_inject_overheat();
    k_msleep(70); /* Chờ 70ms để khung tin được xử lý an toàn */
    shell_print(sh,
                "➔ Da bom loi QUA NHIET (115 degC)! Kiem tra bang 'dtc read'");
  } else if (strcmp(argv[1], "overspeed") == 0) {
    dbc_decoder_inject_overspeed();
    k_msleep(70); /* Chờ 70ms để khung tin được xử lý an toàn */
    shell_print(
        sh, "➔ Da bom loi QUA VONG TUA (6800 RPM)! Kiem tra bang 'dtc read'");
  } else if (strcmp(argv[1], "timeout") == 0) {
    safety_monitor_simulate_timeout();
    shell_print(
        sh, "➔ Da bom loi MAT KET NOI CAN > 1000ms! Kiem tra bang 'dtc read'");
  } else if (strcmp(argv[1], "corrupt") == 0) {
    dbc_decoder_inject_corrupt();
    k_msleep(
        70); /* Chờ 70ms để khung tin bị lỗi được bắt và in cảnh báo hoàn tất */
    VehicleE2EStats_t stats;
    dbc_decoder_get_stats(&stats);
    uint8_t deb = safety_monitor_get_e2e_fault_count();
    if (deb < 3) {
      shell_print(sh,
                  "➔ Da bom goi tin SAI MA CRC-8! (Vi pham E2E lan %u/3, can 3 "
                  "lan de kich hoat DTC U0401)",
                  deb);
    } else {
      shell_print(sh,
                  "➔ Da bom goi tin SAI MA CRC-8! (Vi pham E2E dat nguong %u/3 "
                  "-> Da kich hoat DTC U0401: Du lieu sai lech!)",
                  deb);
    }
  } else if (strcmp(argv[1], "replay") == 0) {
    dbc_decoder_inject_replay();
    k_msleep(
        70); /* Chờ 70ms để khung tin lặp được bắt và in cảnh báo hoàn tất */
    VehicleE2EStats_t stats;
    dbc_decoder_get_stats(&stats);
    uint8_t deb = safety_monitor_get_e2e_fault_count();
    if (deb < 3) {
      shell_print(sh,
                  "➔ Da bom goi tin TRUNG MA COUNTER (Replay)! (Vi pham E2E "
                  "lan %u/3, can 3 lan de kich hoat DTC U0401)",
                  deb);
    } else {
      shell_print(
          sh,
          "➔ Da bom goi tin TRUNG MA COUNTER (Replay)! (Vi pham E2E dat nguong "
          "%u/3 -> Da kich hoat DTC U0401: Du lieu sai lech!)",
          deb);
    }
  } else if (strcmp(argv[1], "drop") == 0) {
    uint8_t drop_count = 2;
    if (argc >= 3) {
      int val = atoi(argv[2]);
      if (val > 14) {
        shell_print(sh, "Loi: Rolling Counter AUTOSAR E2E chi co 4-bit (0-15), "
                        "chi ho tro bom rot tu 1 den 14 frame!");
        shell_print(sh, "Goi y: Neu mat tin hieu tren 14 frame (tren 1 giay), "
                        "dung 'can inject timeout' de kiem tra loi DTC U0100.");
        return -EINVAL;
      } else if (val > 0) {
        drop_count = (uint8_t)val;
      }
    }
    dbc_decoder_inject_drop(drop_count);
    k_msleep(
        (drop_count + 1) *
        25); /* Chờ đủ thời gian để các frame bị rớt và frame tiếp theo tới */
    VehicleE2EStats_t stats;
    dbc_decoder_get_stats(&stats);
    shell_print(sh,
                "➔ Da mo phong ROT %u FRAME tren duong truyen! (Tong so frame "
                "rot tren bus: %u frames)",
                drop_count, stats.lost_drop_frames);
  } else {
    shell_print(sh, "Loi khong ho tro: overheat, overspeed, timeout, corrupt, "
                    "replay, drop [so_frame]");
  }
  return 0;
}

/* Đăng ký các nhóm lệnh vào Zephyr Shell */
SHELL_STATIC_SUBCMD_SET_CREATE(sub_vehicle,
                               SHELL_CMD(status, NULL,
                                         "Hien thi thong so xe hoi truc quan",
                                         cmd_vehicle_status),
                               SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(vehicle, &sub_vehicle, "Lenh theo doi xe hoi", NULL);

SHELL_STATIC_SUBCMD_SET_CREATE(
    sub_dtc,
    SHELL_CMD(read, NULL, "Doc danh sach ma loi chan doan", cmd_dtc_read),
    SHELL_CMD(clear, NULL, "Xoa toan bo ma loi chan doan", cmd_dtc_clear),
    SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(dtc, &sub_dtc, "Lenh chan doan ma loi", NULL);

/* Hiển thị thống kê lưu lượng gói tin và mã lỗi AUTOSAR E2E */
static int cmd_can_stat(const struct shell *sh, size_t argc, char **argv) {
  ARG_UNUSED(argc);
  ARG_UNUSED(argv);

  VehicleE2EStats_t stats;
  dbc_decoder_get_stats(&stats);

  shell_print(sh, "========================================");
  shell_print(sh, "  THONG KE MANG CAN & AN TOAN AUTOSAR   ");
  shell_print(sh, "========================================");
  shell_print(sh, "• Tong frame tiep nhan : %u frames (Burst 3-Mailbox)",
              stats.total_rx_frames);
  shell_print(sh, "• Frame E2E hop le     : %u frames", stats.valid_e2e_frames);
  shell_print(sh, "• Frame bi rot tren bus: %u frames (Lost frames)",
              stats.lost_drop_frames);
  if (stats.total_rx_frames > 0) {
    uint32_t health_pct =
        (stats.valid_e2e_frames * 100) / stats.total_rx_frames;
    shell_print(sh, "• Do tin cay toan ven  : %u%%", health_pct);
  }
  shell_print(sh, "----------------------------------------");
  shell_print(sh, "• CHI TIET VI PHAM AN TOAN AUTOSAR E2E:");
  shell_print(sh,
              "  [-] Frame sai ma CRC-8   : %u frames (Bit-flip / Tampering)",
              stats.crc_errors);
  shell_print(sh, "  [-] Frame bi rot tren bus: %u frames (Nhay coc Counter)",
              stats.lost_drop_frames);
  shell_print(sh, "  [-] Frame bi trung lap   : %u frames (Replay Attack)",
              stats.duplicate_frames);
  shell_print(sh, "----------------------------------------");
  shell_print(sh, "• THONG LUONG BURST 3-MAILBOX (5:2:1):");
  shell_print(sh, "  - [MB0] ID 0x123 (Engine Powertrain - 20ms)   : %u frames",
              stats.id_123_count);
  shell_print(sh, "  - [MB1] ID 0x124 (Transmission Gearbox - 50ms): %u frames",
              stats.id_124_count);
  shell_print(sh, "  - [MB2] ID 0x125 (Chassis & Brake - 100ms)    : %u frames",
              stats.id_125_count);
  shell_print(sh, "========================================");
  return 0;
}

/* Đặt lại thống kê CAN về 0 */
static int cmd_can_stat_reset(const struct shell *sh, size_t argc,
                              char **argv) {
  ARG_UNUSED(argc);
  ARG_UNUSED(argv);

  dbc_decoder_reset_stats();
  shell_print(sh, "➔ Da dat lai toan bo thong ke mang CAN ve 0.");
  return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
    sub_can,
    SHELL_CMD(stat, NULL, "Xem thong ke luong frame va ma loi E2E (can stat)",
              cmd_can_stat),
    SHELL_CMD(stat_reset, NULL, "Reset thong ke mang CAN (can stat_reset)",
              cmd_can_stat_reset),
    SHELL_CMD(sim, NULL, "Gia lap phat 1 goi tin CAN (can sim <speed>)",
              cmd_can_sim),
    SHELL_CMD(auto, NULL,
              "Bat/tat mo phong xe chay tu dong (can auto <on|off>)",
              cmd_can_auto),
    SHELL_CMD(inject, NULL,
              "Bom loi an toan (can inject <overheat|overspeed|corrupt>)",
              cmd_can_inject),
    SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(can, &sub_can, "Lenh mo phong mang CAN", NULL);
