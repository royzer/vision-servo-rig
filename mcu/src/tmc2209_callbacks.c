#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include "TMC2209.h"


static const struct device *motor_uart_device = DEVICE_DT_GET(DT_ALIAS(motor_uart));

uint8_t tmc2209_getNodeAddress(uint16_t icID)
{
    ARG_UNUSED(icID);
    return 0; // UART address selected by MS1/MS2.
}

/* Transfer an SDK packet, consuming the local transmit echo. */
bool tmc2209_readWriteUART(uint16_t icID, uint8_t *data,
                           size_t writeLength, size_t readLength)
{
    ARG_UNUSED(icID);
    uint8_t echo;

    k_msleep(1); // Allow bus idle between transactions.

    for (size_t i = 0; i < writeLength; i++)
    {
        uart_poll_out(motor_uart_device, data[i]);
        while (uart_poll_in(motor_uart_device, &echo) != 0)
        {
        }
    }

    for (size_t i = 0; i < readLength; i++)
    {
        while (uart_poll_in(motor_uart_device, &data[i]) != 0)
        {
        }
    }

    return true;
}
