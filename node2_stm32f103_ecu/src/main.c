/**
 * ==============================================================================
 * File: stm32f103_node/src/main.c
 * Target: STM32F103C8T6 (Blue Pill)
 * Purpose: Powertrain ECU Simulator Node (Node 2 for STM32F7 Gateway)
 * Features:
 *  - Clock Config: 72 MHz System Clock, 36 MHz APB1
 *  - On-board LED: PC13 (Toggles on each transmitted CAN packet)
 *  - CAN 2.0B Transmitter: 500 kbps, ID 0x123
 *  - AUTOSAR E2E Profile 1 CRC-8 + Rolling Counter
 *  - Vector DBC Signal Packing (Speed, RPM, Coolant Temp)
 * ==============================================================================
 */

#include "can_f103.h"
#include "e2e_encoder.h"

/* Định nghĩa thanh ghi điều khiển Flash và RCC cho Clock 72 MHz */
#define FLASH_BASE          (0x40022000UL)
#define FLASH_ACR           (*(volatile uint32_t *)(FLASH_BASE + 0x00UL))
#define FLASH_ACR_LATENCY_2 (0x02UL) /* 2 wait states cho 72 MHz */

#define RCC_BASE            (0x40021000UL)
#define RCC_CR              (*(volatile uint32_t *)(RCC_BASE + 0x00UL))
#define RCC_CFGR            (*(volatile uint32_t *)(RCC_BASE + 0x04UL))

#define GPIOC_BASE          (0x40011000UL)
#define GPIOC_CRH           (*(volatile uint32_t *)(GPIOC_BASE + 0x04UL))
#define GPIOC_ODR           (*(volatile uint32_t *)(GPIOC_BASE + 0x0CUL))

#define RCC_APB2ENR         (*(volatile uint32_t *)(RCC_BASE + 0x18UL))
#define RCC_APB2ENR_IOPCEN  (1UL << 4) /* Clock cho Port C */

/* SysTick Timer */
#define SYSTICK_BASE        (0xE000E010UL)
#define SYSTICK_CTRL        (*(volatile uint32_t *)(SYSTICK_BASE + 0x00UL))
#define SYSTICK_LOAD        (*(volatile uint32_t *)(SYSTICK_BASE + 0x04UL))
#define SYSTICK_VAL         (*(volatile uint32_t *)(SYSTICK_BASE + 0x08UL))

static void SysTick_Init(void)
{
    /* Cấu hình SysTick ngắt chu kỳ 1ms tại xung nhịp 72 MHz */
    SYSTICK_LOAD = (72000000UL / 1000UL) - 1UL;
    SYSTICK_VAL  = 0;
    SYSTICK_CTRL = 0x05; /* Bật SysTick, dùng xung Processor Clock, không ngắt */
}

static void Delay_ms(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        SYSTICK_VAL = 0;
        while ((SYSTICK_CTRL & (1UL << 16)) == 0) {
            /* Chờ cờ COUNTFLAG */
        }
    }
}

/**
 * @brief Cấu hình Clock hệ thống STM32F103 lên 72 MHz từ thạch anh ngoài HSE 8 MHz
 * f_HCLK = 72 MHz, f_PCLK1 (APB1) = 36 MHz (Cấp cho bxCAN1), f_PCLK2 (APB2) = 72 MHz
 */
static void SystemClock_Config_72MHz(void)
{
    /* 1. Bật thạch anh ngoài HSE (8 MHz) */
    RCC_CR |= (1UL << 16); /* HSEON */
    while ((RCC_CR & (1UL << 17)) == 0) {
        /* Chờ HSERDY */
    }

    /* 2. Cấu hình Flash Latency: 2 Wait States (cho tần số 48 MHz < f <= 72 MHz) */
    FLASH_ACR |= FLASH_ACR_LATENCY_2;

    /* 3. Cấu hình các bộ chia Bus:
     * - AHB Prescaler = 1 (HCLK = 72 MHz)
     * - APB1 Prescaler = 2 (PCLK1 = 36 MHz) -> Bus cấp cho CAN
     * - APB2 Prescaler = 1 (PCLK2 = 72 MHz)
     * - PLL Source = HSE (8 MHz)
     * - PLL Multiplier = x9 (8 MHz * 9 = 72 MHz)
     */
    RCC_CFGR &= ~((0xFUL << 4) | (0x7UL << 8) | (0x7UL << 11) | (1UL << 16) | (0xFUL << 18));
    RCC_CFGR |=  ((0x0UL << 4) | (0x4UL << 8) | (0x0UL << 11) | (1UL << 16) | (0x7UL << 18));

    /* 4. Bật khối PLL */
    RCC_CR |= (1UL << 24); /* PLLON */
    while ((RCC_CR & (1UL << 25)) == 0) {
        /* Chờ PLLRDY */
    }

    /* 5. Chuyển System Clock sang nguồn PLL */
    RCC_CFGR &= ~(0x3UL);
    RCC_CFGR |= 0x2UL; /* SW = 10b (PLL) */
    while ((RCC_CFGR & (0xCUL)) != 0x8UL) {
        /* Chờ SWS = 10b */
    }
}

/**
 * @brief Cấu hình chân đèn LED tích hợp trên board Blue Pill (Chân PC13, Active Low)
 */
static void LED_Init(void)
{
    RCC_APB2ENR |= RCC_APB2ENR_IOPCEN;

    /* PC13: Output Push-Pull 2MHz (MODE13 = 10b, CNF13 = 00b -> 0x2) */
    GPIOC_CRH &= ~(0xFUL << ((13 - 8) * 4));
    GPIOC_CRH |=  (0x2UL << ((13 - 8) * 4));

    /* Tắt LED ban đầu (PC13 = 1) */
    GPIOC_ODR |= (1UL << 13);
}

static void LED_Toggle(void)
{
    GPIOC_ODR ^= (1UL << 13);
}

int main(void)
{
    /* 1. Khởi tạo xung nhịp 72 MHz và bộ định thời SysTick */
    SystemClock_Config_72MHz();
    SysTick_Init();

    /* 2. Khởi tạo đèn LED báo trạng thái */
    LED_Init();

    /* 3. Khởi tạo phần cứng CAN ở tốc độ 500 kbps */
    CAN1_Init();

    /* Các thông số mô phỏng xe động */
    uint8_t  sim_speed = 40;       /* Vận tốc khởi điểm: 40 km/h */
    uint16_t sim_rpm   = 1500;     /* Vòng tua máy khởi điểm: 1500 RPM */
    int16_t  sim_temp  = 85;       /* Nhiệt độ nước làm mát: 85 độ C */
    int8_t   speed_step = 2;       /* Bước tăng/giảm vận tốc */

    uint8_t  gear = 1;
    uint16_t torque = 150;
    uint8_t  brake = 0;

    /* Khai báo 3 khung tin CAN đại diện cho 3 hệ thống con của xe */
    CAN_Frame_t tx_engine  = { .id = CAN_ID_ENGINE,       .dlc = 8, .is_ext = false, .is_rtr = false };
    CAN_Frame_t tx_trans   = { .id = CAN_ID_TRANSMISSION, .dlc = 8, .is_ext = false, .is_rtr = false };
    CAN_Frame_t tx_chassis = { .id = CAN_ID_CHASSIS,      .dlc = 8, .is_ext = false, .is_rtr = false };

    uint32_t tick_10ms = 0;

    while (1) {
        tick_10ms++;

        /* 1. Cập nhật thông số mô phỏng xe chạy mỗi 100ms */
        if ((tick_10ms % 10) == 0) {
            sim_speed += speed_step;
            if (sim_speed >= 140) {
                speed_step = -2; /* Xe bắt đầu giảm tốc */
            } else if (sim_speed <= 30) {
                speed_step = 2;  /* Xe tăng tốc trở lại */
            }

            sim_rpm = 1000 + (uint16_t)sim_speed * 30;
            sim_temp = (sim_speed > 100) ? 92 : 88;

            gear = 1;
            if (sim_speed > 100) gear = 5;
            else if (sim_speed > 75) gear = 4;
            else if (sim_speed > 50) gear = 3;
            else if (sim_speed > 25) gear = 2;

            torque = 150 + sim_speed;
            brake = (speed_step < 0) ? 35 : 0;
        }

        /* 2. LẬP LỊCH ĐA CHU KỲ THEO CHUẨN Ô TÔ THỰC TẾ (MULTI-RATE SCHEDULING):
         * - ID 0x123 (Engine Powertrain): Chu kỳ nhanh 20ms (50 Hz - Tốc độ, Vòng tua, Nhiệt độ)
         * - ID 0x124 (Transmission):      Chu kỳ trung bình 50ms (20 Hz - Cấp số, Mô-men xoắn)
         * - ID 0x125 (Chassis & Brake):   Chu kỳ tiêu chuẩn 100ms (10 Hz - Áp lực phanh)
         */
        if ((tick_10ms % 2) == 0) {
            e2e_encode_vehicle_frame(sim_speed, sim_rpm, sim_temp, tx_engine.data);
            CAN1_Transmit(&tx_engine);
        }

        if ((tick_10ms % 5) == 0) {
            e2e_encode_transmission_frame(gear, torque, 85, tx_trans.data);
            CAN1_Transmit(&tx_trans);
        }

        if ((tick_10ms % 10) == 0) {
            e2e_encode_chassis_frame(brake, (uint16_t)sim_speed * 10, 65, tx_chassis.data);
            CAN1_Transmit(&tx_chassis);
            /* Nhấp nháy đèn LED PC13 theo chu kỳ 100ms */
            LED_Toggle();
        }

        /* Lắng nghe phản hồi hoặc lệnh từ Node Gateway STM32F7 nếu có */
        CAN_Frame_t rx_frame;
        if (CAN1_Receive(&rx_frame)) {
            /* Đã nhận được bản tin từ STM32F7 Gateway */
        }

        /* Định thời chu kỳ cơ sở 10ms */
        Delay_ms(10);
    }
}
