#include "i2c_slave.h"
#include "board_pins.h"
#include "registers.h"

I2C_HandleTypeDef hi2c_slave;

static uint8_t rx_byte = 0;
static uint8_t tx_byte = 0;
static uint8_t reg_ptr = 0;
static bool    got_reg = false;

void I2C_Slave_Init(void) {
#ifdef ROBOT_ROVERC_PRO
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
#else
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
#endif

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin       = I2C_SCL_PIN | I2C_SDA_PIN;
    gpio.Mode      = GPIO_MODE_AF_OD;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = I2C_GPIO_AF;
    HAL_GPIO_Init(I2C_GPIO_PORT, &gpio);

    hi2c_slave.Instance              = I2C_INSTANCE;
    hi2c_slave.Init.Timing           = I2C_TIMING_REG;
    hi2c_slave.Init.OwnAddress1      = I2C_SLAVE_ADDR;
    hi2c_slave.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
    hi2c_slave.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
    hi2c_slave.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
    hi2c_slave.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c_slave);

    HAL_NVIC_SetPriority(I2C_IRQ_NUM, 0, 0);
    HAL_NVIC_EnableIRQ(I2C_IRQ_NUM);
    HAL_I2C_EnableListen_IT(&hi2c_slave);
}

void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t dir, uint16_t addr) {
    (void)addr;
    if (dir == I2C_DIRECTION_TRANSMIT) {
        got_reg = false;
        HAL_I2C_Slave_Seq_Receive_IT(hi2c, &rx_byte, 1, I2C_NEXT_FRAME);
    } else {
        tx_byte = Registers_ReadByte(reg_ptr++);
        HAL_I2C_Slave_Seq_Transmit_IT(hi2c, &tx_byte, 1, I2C_NEXT_FRAME);
    }
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (!got_reg) {
        reg_ptr = rx_byte;
        got_reg = true;
    } else {
        Registers_WriteByte(reg_ptr++, rx_byte);
    }
    HAL_I2C_Slave_Seq_Receive_IT(hi2c, &rx_byte, 1, I2C_NEXT_FRAME);
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *hi2c) {
    tx_byte = Registers_ReadByte(reg_ptr++);
    HAL_I2C_Slave_Seq_Transmit_IT(hi2c, &tx_byte, 1, I2C_NEXT_FRAME);
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c) {
    HAL_I2C_EnableListen_IT(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
    __HAL_I2C_CLEAR_FLAG(hi2c, I2C_FLAG_BERR | I2C_FLAG_ARLO | I2C_FLAG_OVR | I2C_FLAG_AF);
    HAL_I2C_EnableListen_IT(hi2c);
}
