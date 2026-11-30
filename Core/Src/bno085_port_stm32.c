#include "bno085_port.h"
#include "main.h"
#include "sh2_err.h"
#include <stdbool.h>

/* DI low selects 0x4A. Set to 0x4B when DI is strapped high. */
#define BNO085_ADDRESS_7BIT 0x4Au
#define HAL_ADDRESS (BNO085_ADDRESS_7BIT << 1)
#define I2C_TIMEOUT_MS 50u
#define BOOT_TIMEOUT_US 4000000u
#define HEADER_SIZE 4u

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim2;

static volatile uint32_t interrupt_us;
static volatile bool interrupt_seen;
static uint16_t next_read_size;
static uint32_t packet_us;
static int port_error;

static uint32_t time_us(sh2_Hal_t *self)
{
    (void)self;
    return __HAL_TIM_GET_COUNTER(&htim2);
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == BNO_INT_Pin) {
        interrupt_us = __HAL_TIM_GET_COUNTER(&htim2);
        interrupt_seen = true;
    }
}

static bool data_ready(void)
{
    return HAL_GPIO_ReadPin(BNO_INT_GPIO_Port, BNO_INT_Pin) == GPIO_PIN_RESET;
}

static void close_port(sh2_Hal_t *self)
{
    (void)self;
    HAL_GPIO_WritePin(BNO_RST_GPIO_Port, BNO_RST_Pin, GPIO_PIN_RESET);
    next_read_size = HEADER_SIZE;
}

static int open_port(sh2_Hal_t *self)
{
    port_error = SH2_OK;
    close_port(self);
    HAL_Delay(10);
    interrupt_seen = false;
    HAL_GPIO_WritePin(BNO_RST_GPIO_Port, BNO_RST_Pin, GPIO_PIN_SET);
    uint32_t start = time_us(self);
    while (!data_ready()) {
        if (time_us(self) - start >= BOOT_TIMEOUT_US) {
            close_port(self);
            port_error = SH2_ERR_TIMEOUT;
            return port_error;
        }
    }
    return SH2_OK;
}

static int read_packet(sh2_Hal_t *self, uint8_t *data, unsigned capacity,
                       uint32_t *timestamp)
{
    if (port_error < 0) return port_error;
    if (!data_ready()) return 0;

    uint16_t size = next_read_size;
    if (size > capacity) {
        port_error = SH2_ERR_BAD_PARAM;
        return port_error;
    }
    if (size == HEADER_SIZE) {
        packet_us = interrupt_seen ? interrupt_us : time_us(self);
    }
    interrupt_seen = false;
    /* BNO085 uses separate I2C transactions. Both reads carry a header.
     * Give both fragments to CEVA in wire order, including their sequence
     * numbers and continuation bits. Never concatenate the two headers.
     */
    if (HAL_I2C_Master_Receive(&hi2c1, HAL_ADDRESS, data, size,
                               I2C_TIMEOUT_MS) != HAL_OK) {
        port_error = SH2_ERR_IO;
        return port_error;
    }
    uint16_t length = ((uint16_t)(data[1] & 0x7Fu) << 8) | data[0];
    if (length == 0 && size == HEADER_SIZE) return 0;
    if (length < HEADER_SIZE || length > capacity || data[2] >= 8u ||
        (size != HEADER_SIZE && length != size)) {
        port_error = SH2_ERR_HUB;
        return port_error;
    }
    next_read_size = size == HEADER_SIZE ? length : HEADER_SIZE;
    *timestamp = packet_us;
    return size;
}

static int write_packet(sh2_Hal_t *self, uint8_t *data, unsigned length)
{
    if (port_error < 0) return port_error;
    if (length == 0 || length > SH2_HAL_MAX_TRANSFER_OUT)
        return SH2_ERR_BAD_PARAM;

    /* Allow the hub to turn around after a read. Retry address NACKs only. */
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        uint32_t start = time_us(self);
        while (time_us(self) - start < 10u) { }
        if (HAL_I2C_Master_Transmit(&hi2c1, HAL_ADDRESS, data, length,
                                    I2C_TIMEOUT_MS) == HAL_OK)
            return (int)length;
        if (HAL_I2C_GetError(&hi2c1) != HAL_I2C_ERROR_AF) break;
    }
    port_error = SH2_ERR_IO;
    return port_error;
}

sh2_Hal_t *bno085_port_hal(void)
{
    static sh2_Hal_t hal = {
        .open = open_port, .close = close_port, .read = read_packet,
        .write = write_packet, .getTimeUs = time_us
    };
    return &hal;
}

int bno085_port_error(void)
{
    return port_error;
}
