#include "stm32f0xx.h"
#include "bootloader_proto.h"

#ifdef ROBOT_ROVERC_PRO
  #define BL_BOARD_ID       BOARD_ID_ROVERC_PRO
  #define BL_FLASH_TOTAL_KB 64U
  #define BL_SRAM_END       0x20002000U
  #define BL_I2C            I2C2
  #define BL_I2C_EN_BIT     RCC_APB1ENR_I2C2EN
  #define BL_I2C_RST_BIT    RCC_APB1RSTR_I2C2RST
  #define BL_GPIO           GPIOB
  #define BL_GPIO_EN_BIT    RCC_AHBENR_GPIOBEN
  #define BL_SCL_PIN        10U
  #define BL_SDA_PIN        11U
  #define BL_GPIO_AF        1U
#else
  #define BL_BOARD_ID       BOARD_ID_BUGC2
  #define BL_FLASH_TOTAL_KB 16U
  #define BL_SRAM_END       0x20001000U
  #define BL_I2C            I2C1
  #define BL_I2C_EN_BIT     RCC_APB1ENR_I2C1EN
  #define BL_I2C_RST_BIT    RCC_APB1RSTR_I2C1RST
  #define BL_GPIO           GPIOA
  #define BL_GPIO_EN_BIT    RCC_AHBENR_GPIOAEN
  #define BL_SCL_PIN        9U
  #define BL_SDA_PIN        10U
  #define BL_GPIO_AF        4U
#endif

#define BL_FLASH_END        (BL_FLASH_BASE + ((uint32_t)BL_FLASH_TOTAL_KB * 1024U))
#define BL_APP_MAX_BYTES    (BL_FLASH_END - APP_FLASH_BASE)
#define BL_CATCH_WINDOW_MS  200U

static uint8_t  page_buf[BL_FLASH_PAGE_SIZE];
static uint8_t  commit_buf[5];
static uint8_t  bl_status    = BL_STATUS_OK;
static uint8_t  bl_last_page = 0xFFU;
static uint8_t  bl_stay      = 0U;
static uint8_t  app_ok       = 0U;

static uint8_t  reg_ptr      = 0U;
static uint8_t  got_reg      = 0U;
static uint16_t write_idx    = 0U;
static uint16_t page_off     = 0U;
static uint8_t  commit_pend  = 0U;
static uint8_t  boot_pend    = 0U;
static uint8_t  i2c_active   = 0U;

static uint32_t crc32_update(uint32_t crc, uint8_t b) {
    crc ^= (uint32_t)b;
    for (uint8_t k = 0U; k < 8U; k++) {
        crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
    }
    return crc;
}

static uint32_t crc32_buf(const uint8_t *buf, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < len; i++) {
        crc = crc32_update(crc, buf[i]);
    }
    return ~crc;
}

static uint8_t bl_app_valid(void) {
    uint32_t app_sp    = *(const volatile uint32_t *)(APP_FLASH_BASE);
    uint32_t app_reset = *(const volatile uint32_t *)(APP_FLASH_BASE + 4U);
    if (app_sp < 0x200000C8U || app_sp > BL_SRAM_END || (app_sp & 3U) != 0U) {
        return 0U;
    }
    if (app_reset < (APP_FLASH_BASE + 0xD0U) || app_reset >= BL_FLASH_END || (app_reset & 1U) == 0U) {
        return 0U;
    }

    const AppMeta_t *meta = (const AppMeta_t *)(APP_META_ADDR);
    if (meta->magic != APP_META_MAGIC || meta->board_id != BL_BOARD_ID || meta->fw_sig != APP_FW_SIG) {
        return 0U;
    }
    if (meta->image_size < (APP_META_OFFSET + sizeof(AppMeta_t)) || meta->image_size > BL_APP_MAX_BYTES) {
        return 0U;
    }

    const uint8_t *img = (const uint8_t *)APP_FLASH_BASE;
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < meta->image_size; i++) {
        // Skip image_crc32 field itself (APP_META_OFFSET + 12 .. + 15)
        if (i >= (APP_META_OFFSET + 12U) && i < (APP_META_OFFSET + 16U)) {
            continue;
        }
        crc = crc32_update(crc, img[i]);
    }
    return ((~crc) == meta->image_crc32) ? 1U : 0U;
}

static void fill_page_ff(void) {
    for (uint16_t i = 0U; i < BL_FLASH_PAGE_SIZE; i++) {
        page_buf[i] = 0xFFU;
    }
}

static uint8_t bl_program_page(uint8_t page_idx) {
    if (page_idx < BL_APP_START_PAGE || page_idx >= BL_FLASH_TOTAL_KB) {
        return BL_STATUS_ERR_RANGE;
    }

    uint32_t page_addr = BL_FLASH_BASE + ((uint32_t)page_idx * BL_FLASH_PAGE_SIZE);

    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = FLASH_KEY1;
        FLASH->KEYR = FLASH_KEY2;
    }
    while (FLASH->SR & FLASH_SR_BSY) {}
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_WRPERR | FLASH_SR_PGERR;

    FLASH->CR = FLASH_CR_PER;
    FLASH->AR = page_addr;
    FLASH->CR = FLASH_CR_PER | FLASH_CR_STRT;
    while (FLASH->SR & FLASH_SR_BSY) {}

    uint32_t sr = FLASH->SR;
    FLASH->SR = sr;
    FLASH->CR = 0U;
    if (sr & (FLASH_SR_WRPERR | FLASH_SR_PGERR)) {
        FLASH->CR = FLASH_CR_LOCK;
        return BL_STATUS_ERR_FLASH;
    }

    FLASH->CR = FLASH_CR_PG;
    volatile uint16_t *dst = (volatile uint16_t *)page_addr;
    for (uint16_t i = 0U; i < (BL_FLASH_PAGE_SIZE / 2U); i++) {
        uint16_t hw = (uint16_t)page_buf[i * 2U] | ((uint16_t)page_buf[i * 2U + 1U] << 8);
        dst[i] = hw;
        while (FLASH->SR & FLASH_SR_BSY) {}
        sr = FLASH->SR;
        if (sr & (FLASH_SR_WRPERR | FLASH_SR_PGERR)) {
            FLASH->SR = sr;
            FLASH->CR = 0U;
            FLASH->CR = FLASH_CR_LOCK;
            return BL_STATUS_ERR_FLASH;
        }
    }
    FLASH->CR = 0U;
    FLASH->CR = FLASH_CR_LOCK;

    const volatile uint16_t *chk = (const volatile uint16_t *)page_addr;
    for (uint16_t i = 0U; i < (BL_FLASH_PAGE_SIZE / 2U); i++) {
        uint16_t hw = (uint16_t)page_buf[i * 2U] | ((uint16_t)page_buf[i * 2U + 1U] << 8);
        if (chk[i] != hw) {
            return BL_STATUS_ERR_FLASH;
        }
    }
    return BL_STATUS_OK;
}

static void bl_i2c_init(void) {
    RCC->AHBENR  |= BL_GPIO_EN_BIT;
    RCC->APB1ENR |= BL_I2C_EN_BIT;

    uint32_t s_shift = BL_SCL_PIN * 2U;
    uint32_t d_shift = BL_SDA_PIN * 2U;
    BL_GPIO->MODER   = (BL_GPIO->MODER   & ~((3U << s_shift) | (3U << d_shift))) | ((2U << s_shift) | (2U << d_shift));
    BL_GPIO->OTYPER |= (1U << BL_SCL_PIN) | (1U << BL_SDA_PIN);
    BL_GPIO->PUPDR   = (BL_GPIO->PUPDR   & ~((3U << s_shift) | (3U << d_shift))) | ((1U << s_shift) | (1U << d_shift));
    BL_GPIO->OSPEEDR = (BL_GPIO->OSPEEDR & ~((3U << s_shift) | (3U << d_shift))) | ((3U << s_shift) | (3U << d_shift));

    uint32_t af_s = (BL_SCL_PIN - 8U) * 4U;
    uint32_t af_d = (BL_SDA_PIN - 8U) * 4U;
    BL_GPIO->AFR[1] = (BL_GPIO->AFR[1] & ~((0xFU << af_s) | (0xFU << af_d))) |
                      ((BL_GPIO_AF << af_s) | (BL_GPIO_AF << af_d));

    BL_I2C->CR1     = 0U;
    BL_I2C->TIMINGR = 0x0000020BU; // 400 kHz @ 8 MHz HSI
    BL_I2C->OAR1    = ((0x38U << 1) | I2C_OAR1_OA1EN);
    BL_I2C->CR1     = I2C_CR1_PE;
}

static void bl_jump_to_app(void) {
    uint32_t app_sp    = *(const volatile uint32_t *)(APP_FLASH_BASE);
    uint32_t app_reset = *(const volatile uint32_t *)(APP_FLASH_BASE + 4U);

    BL_I2C->CR1     = 0U;
    RCC->APB1RSTR  |= BL_I2C_RST_BIT;
    RCC->APB1RSTR  &= ~BL_I2C_RST_BIT;
    RCC->APB1ENR   &= ~BL_I2C_EN_BIT;
    SysTick->CTRL   = 0U;
    __disable_irq();
    __set_MSP(app_sp);
    ((void (*)(void))app_reset)();
    while (1) {}
}

static uint8_t bl_read_reg(uint8_t reg) {
    switch (reg) {
        case BL_REG_SIG:        return BL_FW_SIG;
        case BL_REG_PROTO_VER:  return BL_PROTO_VER;
        case BL_REG_BOARD_ID:   return BL_BOARD_ID;
        case BL_REG_FLASH_KB:   return BL_FLASH_TOTAL_KB;
        case BL_REG_APP_PAGE:   return BL_APP_START_PAGE;
        case BL_REG_STATUS:     return bl_status;
        case BL_REG_LAST_PAGE:  return bl_last_page;
        case BL_REG_FLAGS:      return (uint8_t)((app_ok ? 1U : 0U) | (bl_stay ? 2U : 0U));
        case BL_REG_FW_VERSION: return BL_FW_SIG;
        default:                return 0x00U;
    }
}

static void bl_rx_byte(uint8_t b) {
    if (!got_reg) {
        reg_ptr   = b;
        got_reg   = 1U;
        write_idx = 0U;
        return;
    }

    if (reg_ptr == BL_CMD_PAGE_DATA) {
        bl_stay = 1U;
        if (write_idx == 0U) {
            page_off = b;
        } else if (write_idx == 1U) {
            page_off |= ((uint16_t)b << 8);
        } else {
            if (page_off < BL_FLASH_PAGE_SIZE) {
                page_buf[page_off++] = b;
            } else {
                bl_status = BL_STATUS_ERR_RANGE;
            }
        }
        write_idx++;
    } else if (reg_ptr == BL_CMD_COMMIT_PAGE) {
        bl_stay = 1U;
        if (write_idx < 5U) {
            commit_buf[write_idx++] = b;
            if (write_idx == 5U) {
                commit_pend = 1U;
                bl_status   = BL_STATUS_BUSY;
            }
        }
    } else if (reg_ptr == BL_CMD_CLEAR_BUF) {
        bl_stay = 1U;
        fill_page_ff();
        bl_status = BL_STATUS_OK;
    } else if (reg_ptr == BL_CMD_CTRL) {
        if (b == BL_CTRL_STAY) {
            bl_stay   = 1U;
            bl_status = BL_STATUS_OK;
        } else if (b == BL_CTRL_BOOT) {
            boot_pend = 1U;
        }
    }
}

void bl_main(void) {
    volatile uint32_t *magic_slot = (volatile uint32_t *)BL_MAGIC_ADDR;
    uint32_t magic = *magic_slot;
    *magic_slot = 0U;

    app_ok  = bl_app_valid();
    bl_stay = (magic == BL_ENTER_MAGIC || !app_ok) ? 1U : 0U;

    fill_page_ff();
    bl_i2c_init();

    // 1 ms SysTick counter (8 MHz HSI) for 200 ms cold-boot catch window
    SysTick->LOAD = 8000U - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    uint32_t ms = 0U;

    while (1) {
        uint32_t isr = BL_I2C->ISR;

        if (isr & I2C_ISR_ADDR) {
            i2c_active = 1U;
            if (isr & I2C_ISR_DIR) {
                BL_I2C->ISR |= I2C_ISR_TXE;
            } else {
                got_reg   = 0U;
                write_idx = 0U;
            }
            BL_I2C->ICR = I2C_ICR_ADDRCF;
        }
        if (isr & I2C_ISR_RXNE) {
            bl_rx_byte((uint8_t)BL_I2C->RXDR);
        }
        if (isr & I2C_ISR_TXIS) {
            BL_I2C->TXDR = bl_read_reg(reg_ptr++);
        }
        if (isr & I2C_ISR_NACKF) {
            BL_I2C->ICR = I2C_ICR_NACKCF;
        }
        if (isr & (I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR)) {
            BL_I2C->ICR = I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
            i2c_active = 0U;
        }
        if (isr & I2C_ISR_STOPF) {
            BL_I2C->ICR = I2C_ICR_STOPCF;
            i2c_active  = 0U;

            if (commit_pend) {
                commit_pend = 0U;
                uint32_t expected = (uint32_t)commit_buf[1] |
                                    ((uint32_t)commit_buf[2] << 8) |
                                    ((uint32_t)commit_buf[3] << 16) |
                                    ((uint32_t)commit_buf[4] << 24);
                if (crc32_buf(page_buf, BL_FLASH_PAGE_SIZE) != expected) {
                    bl_status = BL_STATUS_ERR_CRC;
                } else {
                    bl_status = bl_program_page(commit_buf[0]);
                    if (bl_status == BL_STATUS_OK) {
                        bl_last_page = commit_buf[0];
                        app_ok = bl_app_valid();
                    }
                    fill_page_ff();
                }
            }

            if (boot_pend) {
                boot_pend = 0U;
                app_ok = bl_app_valid();
                if (app_ok) {
                    for (uint8_t d = 0U; d < 5U;) {
                        if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) d++;
                    }
                    NVIC_SystemReset();
                } else {
                    bl_status = BL_STATUS_ERR_APP_INVALID;
                    bl_stay   = 1U;
                }
            }
        }

        if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) {
            ms++;
            if (!bl_stay && !i2c_active && app_ok && ms >= BL_CATCH_WINDOW_MS) {
                bl_jump_to_app();
            }
        }
    }
}
