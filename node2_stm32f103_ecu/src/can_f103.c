/**
 * ==============================================================================
 * File: stm32f103_node/src/can_f103.c
 * Target: STM32F103C8T6 (ARM Cortex-M3 @ 72 MHz)
 * Purpose: Bare-metal Register Implementation of bxCAN on STM32F103
 * Reference: STM32F10xxx Reference Manual (RM0008 Chapter 24: bxCAN)
 * ==============================================================================
 */

#include "can_f103.h"

/* ==============================================================================
 * 1. ĐỊNH NGHĨA THANH GHI PHẦN CỨNG BARE-METAL (MEMORY-MAPPED REGISTERS)
 * RM0008 Section 3.3: Memory Map
 * ============================================================================== */

/* RCC: Reset and Clock Control (Base: 0x40021000) */
#define RCC_BASE            (0x40021000UL)
#define RCC_APB1ENR         (*(volatile uint32_t *)(RCC_BASE + 0x1CUL))
#define RCC_APB2ENR         (*(volatile uint32_t *)(RCC_BASE + 0x18UL))

#define RCC_APB1ENR_CAN1EN  (1UL << 25) /* Cấp clock cho bxCAN1 */
#define RCC_APB2ENR_IOPAEN  (1UL << 2)  /* Cấp clock cho GPIO Port A */
#define RCC_APB2ENR_IOPBEN  (1UL << 3)  /* Cấp clock cho GPIO Port B */
#define RCC_APB2ENR_AFIOEN  (1UL << 0)  /* Cấp clock cho khối AFIO (Alternate Function I/O) */

/* AFIO: Alternate Function I/O (Base: 0x40010000) */
#define AFIO_BASE           (0x40010000UL)
#define AFIO_MAPR           (*(volatile uint32_t *)(AFIO_BASE + 0x04UL))
#define AFIO_MAPR_CAN_REMAP (0x3UL << 13)
#define AFIO_MAPR_CAN_REMAP2 (0x2UL << 13) /* Remap CAN sang PB8 (RX) và PB9 (TX) */

/* GPIOA (Base: 0x40010800) & GPIOB (Base: 0x40010C00) */
#define GPIOA_BASE          (0x40010800UL)
#define GPIOA_CRH           (*(volatile uint32_t *)(GPIOA_BASE + 0x04UL))
#define GPIOA_ODR           (*(volatile uint32_t *)(GPIOA_BASE + 0x0CUL))

#define GPIOB_BASE          (0x40010C00UL)
#define GPIOB_CRH           (*(volatile uint32_t *)(GPIOB_BASE + 0x04UL))
#define GPIOB_ODR           (*(volatile uint32_t *)(GPIOB_BASE + 0x0CUL))

/* CAN1: bxCAN Peripheral (Base: 0x40006400 trên APB1) */
#define CAN1_BASE           (0x40006400UL)
#define CAN1_MCR            (*(volatile uint32_t *)(CAN1_BASE + 0x000UL))
#define CAN1_MSR            (*(volatile uint32_t *)(CAN1_BASE + 0x004UL))
#define CAN1_TSR            (*(volatile uint32_t *)(CAN1_BASE + 0x008UL))
#define CAN1_RF0R           (*(volatile uint32_t *)(CAN1_BASE + 0x00CUL))
#define CAN1_IER            (*(volatile uint32_t *)(CAN1_BASE + 0x014UL))
#define CAN1_ESR            (*(volatile uint32_t *)(CAN1_BASE + 0x018UL))
#define CAN1_BTR            (*(volatile uint32_t *)(CAN1_BASE + 0x01CUL))

/* Mailbox phát (Transmit Mailbox 0) */
#define CAN1_TI0R           (*(volatile uint32_t *)(CAN1_BASE + 0x180UL))
#define CAN1_TDT0R          (*(volatile uint32_t *)(CAN1_BASE + 0x184UL))
#define CAN1_TDL0R          (*(volatile uint32_t *)(CAN1_BASE + 0x188UL))
#define CAN1_TDH0R          (*(volatile uint32_t *)(CAN1_BASE + 0x18CUL))

/* FIFO nhận (Receive FIFO 0) */
#define CAN1_RI0R           (*(volatile uint32_t *)(CAN1_BASE + 0x1B0UL))
#define CAN1_RDT0R          (*(volatile uint32_t *)(CAN1_BASE + 0x1B4UL))
#define CAN1_RDL0R          (*(volatile uint32_t *)(CAN1_BASE + 0x1B8UL))
#define CAN1_RDH0R          (*(volatile uint32_t *)(CAN1_BASE + 0x1BCUL))

/* Bộ lọc (Filter Registers) */
#define CAN1_FMR            (*(volatile uint32_t *)(CAN1_BASE + 0x200UL))
#define CAN1_FM1R           (*(volatile uint32_t *)(CAN1_BASE + 0x20CUL))
#define CAN1_FS1R           (*(volatile uint32_t *)(CAN1_BASE + 0x214UL))
#define CAN1_FFA1R          (*(volatile uint32_t *)(CAN1_BASE + 0x21CUL))
#define CAN1_FA1R           (*(volatile uint32_t *)(CAN1_BASE + 0x220UL))
#define CAN1_F0R1           (*(volatile uint32_t *)(CAN1_BASE + 0x240UL))
#define CAN1_F0R2           (*(volatile uint32_t *)(CAN1_BASE + 0x244UL))

/* Bit definitions */
#define CAN_MCR_INRQ        (1UL << 0)  /* Yêu cầu vào chế độ Init */
#define CAN_MCR_SLEEP       (1UL << 1)  /* Chế độ Sleep */
#define CAN_MCR_ABOM        (1UL << 6)  /* Tự động phục hồi Bus-Off */
#define CAN_MCR_TXFP        (1UL << 2)  /* Ưu tiên truyền theo thứ tự thời gian FIFO */

#define CAN_MSR_INAK        (1UL << 0)  /* Cờ xác nhận đã vào Init Mode */
#define CAN_MSR_SLAK        (1UL << 1)  /* Cờ xác nhận Sleep */

#define CAN_TSR_TME0        (1UL << 26) /* Mailbox 0 rảnh */
#define CAN_TSR_TME1        (1UL << 27) /* Mailbox 1 rảnh */
#define CAN_TSR_TME2        (1UL << 28) /* Mailbox 2 rảnh */
#define CAN_TI0R_TXRQ       (1UL << 0)  /* Kích hoạt gửi Mailbox (bit 0 của TIR) */

#define CAN_RF0R_FMP0       (0x3UL << 0) /* Số lượng bản tin nhận trong FIFO 0 */
#define CAN_RF0R_RFOM0      (1UL << 5)   /* W1C: Giải phóng Mailbox nhận FIFO 0 */

#define CAN_ESR_BOFF        (1UL << 2)   /* Cờ báo lỗi Bus-Off */
#define CAN_FMR_FINIT       (1UL << 0)   /* Chế độ cài đặt Filter */

/* ==============================================================================
 * 2. HÀM KHỞI TẠO CHÂN NGOẠI VI (GPIO PINMUX)
 * ============================================================================== */
static void CAN1_GPIO_Config(void)
{
#if (USE_CAN_REMAP_PB8_PB9 == 1)
    /* Cấu hình Remap: PB8 (RX) và PB9 (TX) */
    RCC_APB2ENR |= (RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN);

    /* Cài đặt thanh ghi AFIO_MAPR: Nạp nhị phân 10b vào trường CAN_REMAP[1:0] */
    AFIO_MAPR = (AFIO_MAPR & ~AFIO_MAPR_CAN_REMAP) | AFIO_MAPR_CAN_REMAP2;

    /* PB8 (RX): Input Pull-Up (MODE8 = 00b, CNF8 = 10b -> 0x8), ODR8 = 1 */
    GPIOB_CRH &= ~(0xFUL << ((8 - 8) * 4));
    GPIOB_CRH |=  (0x8UL << ((8 - 8) * 4));
    GPIOB_ODR |=  (1UL << 8);

    /* PB9 (TX): Alternate Function Output Push-Pull 50MHz (MODE9 = 11b, CNF9 = 10b -> 0xB) */
    GPIOB_CRH &= ~(0xFUL << ((9 - 8) * 4));
    GPIOB_CRH |=  (0xBUL << ((9 - 8) * 4));

#else
    /* Cấu hình mặc định: PA11 (RX) và PA12 (TX) */
    RCC_APB2ENR |= RCC_APB2ENR_IOPAEN;

    /* PA11 (RX): Input Pull-Up (MODE11 = 00b, CNF11 = 10b -> 0x8), ODR11 = 1 */
    GPIOA_CRH &= ~(0xFUL << ((11 - 8) * 4));
    GPIOA_CRH |=  (0x8UL << ((11 - 8) * 4));
    GPIOA_ODR |=  (1UL << 11);

    /* PA12 (TX): Alternate Function Output Push-Pull 50MHz (MODE12 = 11b, CNF12 = 10b -> 0xB) */
    GPIOA_CRH &= ~(0xFUL << ((12 - 8) * 4));
    GPIOA_CRH |=  (0xBUL << ((12 - 8) * 4));
#endif
}

/* ==============================================================================
 * 3. HÀM KHỞI TẠO bxCAN1 (BARE-METAL DRIVER)
 * ============================================================================== */
void CAN1_Init(void)
{
    /* Bước 1: Cấp xung nhịp cho ngoại vi CAN1 trên bus APB1 */
    RCC_APB1ENR |= RCC_APB1ENR_CAN1EN;

    /* Bước 2: Ghép kênh chân GPIO */
    CAN1_GPIO_Config();

    /* Bước 3: Thoát chế độ Sleep và yêu cầu vào chế độ Initialization Mode */
    CAN1_MCR &= ~CAN_MCR_SLEEP; /* Xóa bit SLEEP */
    CAN1_MCR |= CAN_MCR_INRQ;   /* Đặt bit INRQ */

    /* Polling đợi phần cứng xác nhận đã vào Init Mode qua cờ INAK */
    while ((CAN1_MSR & CAN_MSR_INAK) == 0) {
        /* Chờ phần cứng đồng bộ */
    }

    /* Bước 4: Cấu hình chế độ vận hành trong CAN_MCR
     * - ABOM = 1: Tự động phục hồi Bus-Off (Automatic Bus-Off Management)
     * - TXFP = 1: Truyền frame theo thứ tự thời gian nạp vào Mailbox (Chronological FIFO)
     */
    CAN1_MCR |= (CAN_MCR_ABOM | CAN_MCR_TXFP);

    /* Bước 5: Cấu hình Bit Timing trong thanh ghi CAN_BTR
     * --------------------------------------------------------------------------
     * Cơ sở tính toán:
     * - Tần số bus APB1 trên STM32F103 (tối đa): f_PCLK1 = 36 MHz.
     * - Tốc độ mạng mong muốn: Baudrate = 500 kbps (Chu kỳ bit T_bit = 2000 ns).
     * - Chia 1 bit thành N = 18 time quanta (tq) -> tq = 2000 ns / 18 = 111.11 ns.
     * - Hệ số chia Prescaler: BRP = 36 MHz / (500000 * 18) = 4.
     * - Bố trí đoạn bit:
     *   + Sync_Seg = 1 tq
     *   + Prop_Seg + Phase_Seg1 (TS1) = 14 tq (Nạp giá trị: 14 - 1 = 13 = 0x0D)
     *   + Phase_Seg2 (TS2) = 3 tq (Nạp giá trị: 3 - 1 = 2 = 0x02)
     *   + Bước nhảy bù SJW = 1 tq (Nạp giá trị: 1 - 1 = 0)
     * - Điểm lấy mẫu (Sample Point): (1 + 14) / 18 = 15 / 18 = 83.33% (Chuẩn CiA).
     *
     * Giá trị ghi vào CAN_BTR:
     *   BTR = (0 << 24) | (2 << 20) | (13 << 16) | (4 - 1)
     *       = 0x002D0003
     * --------------------------------------------------------------------------
     */
    CAN1_BTR = 0x002D0003UL;

    /* Bước 6: Yêu cầu thoát Initialization Mode để ngoại vi chính thức chạy */
    CAN1_MCR &= ~CAN_MCR_INRQ;

    /* Polling đợi bit INAK xóa về 0 để xác nhận CAN đã hòa mạng thành công */
    while ((CAN1_MSR & CAN_MSR_INAK) != 0) {
        /* Chờ phần cứng hoàn tất */
    }

    /* Mặc định cấu hình Filter 0 nhận tất cả frame để node có thể nghe ngóng */
    CAN1_Filter_Config(0x000, 0x000);
}

/* ==============================================================================
 * 4. HÀM CẤU HÌNH FILTER BANK 0
 * ============================================================================== */
void CAN1_Filter_Config(uint16_t id_filter, uint16_t id_mask)
{
    /* Bước 1: Vào chế độ cấu hình bộ lọc bằng bit FINIT */
    CAN1_FMR |= CAN_FMR_FINIT;

    /* Bước 2: Tạm tắt Filter Bank 0 */
    CAN1_FA1R &= ~(1UL << 0);

    /* Bước 3: Cấu hình quy mô 32-bit cho Filter Bank 0 (FS1R bit 0 = 1) */
    CAN1_FS1R |= (1UL << 0);

    /* Bước 4: Chế độ Id/Mask Mode cho Filter Bank 0 (FM1R bit 0 = 0) */
    CAN1_FM1R &= ~(1UL << 0);

    /* Bước 5: Gán kết quả lọc vào Receive FIFO 0 (FFA1R bit 0 = 0) */
    CAN1_FFA1R &= ~(1UL << 0);

    /* Bước 6: Nạp giá trị ID và Mask (Dịch 21 bit cho Standard Identifier 11-bit) */
    CAN1_F0R1 = ((uint32_t)id_filter << 21);
    CAN1_F0R2 = ((uint32_t)id_mask   << 21);

    /* Bước 7: Kích hoạt Filter Bank 0 */
    CAN1_FA1R |= (1UL << 0);

    /* Bước 8: Thoát chế độ cấu hình bộ lọc */
    CAN1_FMR &= ~CAN_FMR_FINIT;
}

/* ==============================================================================
 * 5. TRUYỀN FRAME QUA MAILBOX 0
 * ============================================================================== */
bool CAN1_Transmit(const CAN_Frame_t *pFrame)
{
    if (pFrame == 0) return false;

    /* 1. Kiểm tra tìm Mailbox rảnh trong 3 Mailbox phần cứng (TME0, TME1, TME2) */
    uint32_t tsr = CAN1_TSR;
    uint8_t mb;

    if (tsr & CAN_TSR_TME0) {
        mb = 0;
    } else if (tsr & CAN_TSR_TME1) {
        mb = 1;
    } else if (tsr & CAN_TSR_TME2) {
        mb = 2;
    } else {
        return false; /* Cả 3 Mailbox đều đang bận truyền khung tin trước */
    }

    /* 2. Tính địa chỉ thanh ghi cho Mailbox đã chọn (Mỗi Mailbox cách nhau 0x10 bytes) */
    volatile uint32_t *pTIR  = (volatile uint32_t *)(CAN1_BASE + 0x180UL + (mb * 0x10UL));
    volatile uint32_t *pTDTR = (volatile uint32_t *)(CAN1_BASE + 0x184UL + (mb * 0x10UL));
    volatile uint32_t *pTDLR = (volatile uint32_t *)(CAN1_BASE + 0x188UL + (mb * 0x10UL));
    volatile uint32_t *pTDHR = (volatile uint32_t *)(CAN1_BASE + 0x18CUL + (mb * 0x10UL));

    /* 3. Nạp Identifier (Chuẩn Standard ID 11-bit tại bit [31:21]) */
    *pTIR = ((pFrame->id & 0x7FFUL) << 21);

    /* 4. Cấu hình độ dài dữ liệu DLC (Tối đa 8 bytes) */
    *pTDTR = (pFrame->dlc & 0x0FUL);

    /* 5. Nạp 4 bytes dữ liệu thấp (Byte 0 -> Byte 3) */
    *pTDLR = ((uint32_t)pFrame->data[0])       |
             ((uint32_t)pFrame->data[1] << 8)  |
             ((uint32_t)pFrame->data[2] << 16) |
             ((uint32_t)pFrame->data[3] << 24);

    /* 6. Nạp 4 bytes dữ liệu cao (Byte 4 -> Byte 7) */
    *pTDHR = ((uint32_t)pFrame->data[4])       |
             ((uint32_t)pFrame->data[5] << 8)  |
             ((uint32_t)pFrame->data[6] << 16) |
             ((uint32_t)pFrame->data[7] << 24);

    /* 7. Đặt bit TXRQ để yêu cầu phần cứng bắt đầu truyền ra đường bus */
    *pTIR |= CAN_TI0R_TXRQ;

    return true;
}

/* ==============================================================================
 * 6. NHẬN FRAME TỪ FIFO 0
 * ============================================================================== */
bool CAN1_Receive(CAN_Frame_t *pFrame)
{
    if (pFrame == 0) return false;

    /* Kiểm tra số lượng bản tin có sẵn trong FIFO 0 (trường FMP0[1:0]) */
    if ((CAN1_RF0R & CAN_RF0R_FMP0) == 0) {
        return false; /* Hàng đợi rỗng */
    }

    /* 1. Đọc ID (Standard ID nằm ở bit [31:21]) */
    pFrame->id = (CAN1_RI0R >> 21) & 0x7FFUL;

    /* 2. Đọc độ dài DLC (Bit [3:0]) */
    pFrame->dlc = (uint8_t)(CAN1_RDT0R & 0x0FUL);

    /* 3. Đọc dữ liệu từ thanh ghi Data Low */
    uint32_t data_low = CAN1_RDL0R;
    pFrame->data[0] = (uint8_t)(data_low & 0xFF);
    pFrame->data[1] = (uint8_t)((data_low >> 8) & 0xFF);
    pFrame->data[2] = (uint8_t)((data_low >> 16) & 0xFF);
    pFrame->data[3] = (uint8_t)((data_low >> 24) & 0xFF);

    /* 4. Đọc dữ liệu từ thanh ghi Data High */
    uint32_t data_high = CAN1_RDH0R;
    pFrame->data[4] = (uint8_t)(data_high & 0xFF);
    pFrame->data[5] = (uint8_t)((data_high >> 8) & 0xFF);
    pFrame->data[6] = (uint8_t)((data_high >> 16) & 0xFF);
    pFrame->data[7] = (uint8_t)((data_high >> 24) & 0xFF);

    /* 5. QUY TẮC BARE-METAL W1C: Giải phóng Mailbox bằng cách ghi bit 1 vào RFOM0 */
    CAN1_RF0R = CAN_RF0R_RFOM0;

    return true;
}

/* ==============================================================================
 * 7. KIỂM TRA TRẠNG THÁI LỖI BUS-OFF
 * ============================================================================== */
bool CAN1_IsBusOff(void)
{
    return (CAN1_ESR & CAN_ESR_BOFF) != 0;
}
