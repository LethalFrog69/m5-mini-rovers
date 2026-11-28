#pragma once
#include <stdint.h>

// Unified 2 KB I2C IAP Bootloader layout (BugC2 STM32F030F4 & RoverC-Pro STM32F030C8)
#define BL_FLASH_BASE        0x08000000U
#define BL_SIZE_BYTES        2048U
#define APP_FLASH_BASE       0x08000800U
#define BL_FLASH_PAGE_SIZE   1024U
#define BL_APP_START_PAGE    2U

// Dedicated 4-byte non-init SRAM mailbox above remapped vector table (0x20000000..0x200000BF)
// and strictly below application/bootloader RAM ORIGIN (0x200000C8).
#define BL_MAGIC_ADDR        0x200000C0U
#define BL_ENTER_MAGIC       0xB00710ADU

// Fixed application metadata block placed immediately after the 192-byte Cortex-M0 vector table
#define APP_META_OFFSET      0x00C0U
#define APP_META_ADDR        (APP_FLASH_BASE + APP_META_OFFSET)
#define APP_META_MAGIC       0x4D354657U  // "M5FW" (little-endian uint32)

#define BOARD_ID_BUGC2       0x42U        // 'B'
#define BOARD_ID_ROVERC_PRO  0x52U        // 'R'

#define APP_FW_SIG           0xA3U
#define BL_FW_SIG            0xB0U
#define BL_PROTO_VER         0x01U

// App-mode I2C trigger (write 0xB0 then 0x07 to 0xFD)
#define REG_BOOTLOADER       0xFDU
#define BL_UNLOCK_1          0xB0U
#define BL_UNLOCK_2          0x07U

// Bootloader-mode I2C read registers (0x38)
#define BL_REG_SIG           0x00U        // 0xB0
#define BL_REG_PROTO_VER     0x01U        // 0x01
#define BL_REG_BOARD_ID      0x02U        // 'B' or 'R'
#define BL_REG_FLASH_KB      0x03U        // 16 or 64
#define BL_REG_APP_PAGE      0x04U        // 2
#define BL_REG_STATUS        0x05U        // BL_STATUS_*
#define BL_REG_LAST_PAGE     0x06U        // Last programmed page index (or 0xFF)
#define BL_REG_FLAGS         0x07U        // Bit 0: app_valid, Bit 1: stay_latched
#define BL_REG_FW_VERSION    0xFEU        // 0xB0 (matches app REG_FW_VERSION address)

// Bootloader-mode I2C write commands
#define BL_CMD_PAGE_DATA     0x10U        // [off_lo, off_hi, data...]
#define BL_CMD_COMMIT_PAGE   0x20U        // [page_idx, crc0, crc1, crc2, crc3]
#define BL_CMD_CLEAR_BUF     0x21U        // Fill 1 KB SRAM staging buffer with 0xFF
#define BL_CMD_CTRL          0xF0U        // [subcmd]

#define BL_CTRL_STAY         0x01U        // Latch bootloader mode (cancels 200 ms cold-boot jump)
#define BL_CTRL_BOOT         0x02U        // Validate app image CRC and reset into app

// Status codes reported in BL_REG_STATUS (0x05)
#define BL_STATUS_OK              0x00U
#define BL_STATUS_BUSY            0x01U
#define BL_STATUS_ERR_CRC         0x02U
#define BL_STATUS_ERR_RANGE       0x03U
#define BL_STATUS_ERR_FLASH       0x04U
#define BL_STATUS_ERR_APP_INVALID 0x05U

// 16-byte application metadata block at offset 0x00C0 (0x080008C0)
typedef struct __attribute__((packed)) {
    uint32_t magic;       // APP_META_MAGIC (0x4D354657)
    uint8_t  board_id;    // BOARD_ID_BUGC2 ('B') or BOARD_ID_ROVERC_PRO ('R')
    uint8_t  fw_sig;      // APP_FW_SIG (0xA3)
    uint16_t reserved;    // 0x0000
    uint32_t image_size;  // Total app binary size in bytes from APP_FLASH_BASE
    uint32_t image_crc32; // IEEE 802.3 CRC-32 over [0..0xCC) + [0xD0..image_size)
} AppMeta_t;
