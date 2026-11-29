#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <math.h>
#include "TMC2209.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <pb_encode.h>
#include "motor_command.pb.h"
#include <pb_decode.h>

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

static const struct gpio_dt_spec motor_enable_gpio_pin = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), enable_gpios);

enum
{
    MOTOR_DRIVER_ID = 0,
    MOTOR_MICROSTEPS_16_CODE = 4,
};

static const int TMC2209_CLOCK_HZ = 12000000;      // 12KHz. Page 74 under `18 Clock Oscillator and Input` in TMC2209 datasheet v1.09
static const int MOTOR_STEPS_PER_REVOLUTION = 200; // 1.8 degree step angle as per motor datasheet
static const int MAX_RPM = 335; //  Max RPM without motor stall
static const int MICROSTEPS_PER_STEP = 16; // Set using registers in the initialize_motor() function: CHOPCONF / MRES=4

/**
 * All registers and descriptions are based on datasheet.
 * Motor has 1A peak current limit.
 * Leaves motor outputs disabled; the caller enables them before motion.
 *
 * 1. Disable the motor using motor_enable_gpio_pin
 * 2. Device checks:
 *      1. Read the TMC2209 version using IOIN register and make sure it is 0x21 (based on the chip's datasheet).
 *      2. Read GSTAT register to make sure there are no errors.
 *          1. drv_err
 *          2. uv_cp
 *          * NOTE: The reset flag is expected after power-up. A nonzero value does not automatically mean failure. Handle reset separately from faults.
 * 3. Write to the following configurations.
 *      1. GCONF register: 10 bits @ 0x00
 *          1. [bit 0] I_scale_analog=0. Uses the internal current reference derived from 5VOUT.
 *          2. [bit 1] internal_Rsense=0. Use the 0.110 Ω external resistors from the BTT v1.3 board.
 *          3. [bit 6] pdn_disable=1. Disables the pin’s standstill-current-control function. Must be 1 when using UART.
 *          4. [bit 7] mstep_reg_select=1. Use CHOPCONF / MRES to select microsteps, instead of using MS1/MS2 hardware pins.
 *      2. IHOLD_IRUN register: 14 bits @ 0x10
 *          1. [bits 4..0] IHOLD=11. Energized holding at approximately 52% of running current.
 *          2. [bits 12..8] IRUN=22. Running current.
 *              * Based on 0.110 Ω external resistors and 1A peak current of the motor.
 *              * Refer to `9 Motor Current Control` in page 53 of the datasheet for calculation.
 *          3. [bits 19..16] IHOLDDELAY=1.
 *              * Controls the reduction ramp: approximately 21.8 ms per current decrement, after TPOWERDOWN expires.
 *      3. TPOWERDOWN register: 8 bits @ 0x11. Value=20 (~0.437 seconds at 12 MHz)
 *          * Sets the delay time from stand still (stst) detection to motor current power down.
 *          * Time range is about 0 to 5.6 seconds.
 *          * Value=20: Approximately 0.437 seconds, assuming the nominal 12 MHz clock.
 *      4. CHOPCONF register: 32bits @ 0x6C. Chopper config / Microstep selector.
 *          1. [bits 3..0] TOFF=3. Some Nonzero value to enable the chopper.
 *          2. [bits 27..24] MRES=4. 16 microsteps per full step.
 *          3. [bit 17] vsense=1. High sensitivity for 1A Peak limit.
 *      5. VACTUAL register: 24 bits @ 0x22. Value=0 (Do not move the motor on init). Any non-zero value selects UART-driven motion.
 */
int initialize_motor()
{
    // 1
    gpio_pin_configure_dt(&motor_enable_gpio_pin, GPIO_OUTPUT_INACTIVE);

    // 2
    // 2.1
    uint32_t register_value_ioin = tmc2209_readRegister(MOTOR_DRIVER_ID, TMC2209_IOIN);
    uint32_t version = tmc2209_fieldExtract(register_value_ioin, TMC2209_VERSION_FIELD);
    if (version != 0x21)
    {
        LOG_ERR("Wrong version detected: 0x%08x\n\n", version);
        return -1;
    }

    // 2.2
    uint32_t register_value_gstat = tmc2209_readRegister(MOTOR_DRIVER_ID, TMC2209_GSTAT);
    // 2.2.1
    bool drv_err = tmc2209_fieldExtract(register_value_gstat, TMC2209_DRV_ERR_FIELD);
    if (drv_err)
    {
        LOG_ERR("drv_err: %d\n", drv_err);
        return -1;
    }

    // 2.2.2
    bool uv_cp = tmc2209_fieldExtract(register_value_gstat, TMC2209_UV_CP_FIELD);
    if (uv_cp)
    {
        LOG_ERR("uv_cp: %d\n", uv_cp);
        return -1;
    }

    // 3 - Register initializations
    // 3.1 - GCONF
    // 3.1.1
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_I_SCALE_ANALOG_FIELD, false);
    // 3.1.2
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_INTERNAL_RSENSE_FIELD, false);
    // 3.1.3
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_PDN_DISABLE_FIELD, true);
    // 3.1.4
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_MSTEP_REG_SELECT_FIELD, true);

    // 3.2 - IHOLD_IRUN
    // 3.2.1
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_IHOLD_FIELD, 11);
    // 3.2.2
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_IRUN_FIELD, 22);
    // 3.2.3
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_IHOLDDELAY_FIELD, 1);

    // 3.3 - TPOWERDOWN
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_TPOWERDOWN_FIELD, 20);

    // 3.4 - CHOPCONF
    // 3.4.1
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_TOFF_FIELD, 3);
    // 3.4.2
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_MRES_FIELD, MOTOR_MICROSTEPS_16_CODE);
    // 3.4.3
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_VSENSE_FIELD, 1);

    // 3.5 - VACTUAL
    tmc2209_fieldWrite(MOTOR_DRIVER_ID, TMC2209_VACTUAL_FIELD, 0);

    return 0;
}

int ramp_to_speed(float speed_percentage, int32_t ramp_interval, float ramp_percentage)
{
    /**
     * VACTUAL = round(
     *      RPM × full_steps_per_revolution × microsteps × 2^24
     *      / (60 × TMC2209_clock_hz)
     * )
     */
    int max_vactual_value = round(
        (MAX_RPM * MOTOR_STEPS_PER_REVOLUTION * MICROSTEPS_PER_STEP * pow(2, 24)) / (60 * TMC2209_CLOCK_HZ));

    int vactual_value = (int)round((max_vactual_value * speed_percentage) / 100.0f);

    LOG_DBG("\nCalculated VACTUAL: %d", vactual_value);

    for (float percentage = 0.0f; percentage <= 100.0f; percentage += ramp_percentage)
    {
        int value_to_write =
            (int)round(vactual_value * percentage / 100.0f);

        // LOG_DBG("\nvalue_to_write: %d", value_to_write);
        tmc2209_writeRegister(MOTOR_DRIVER_ID, TMC2209_VACTUAL, value_to_write);
        k_msleep(ramp_interval);
    }

    return 0;
}

/**
 * Host <-> MCU communication
 */
static const struct device *host_uart_device = DEVICE_DT_GET(DT_ALIAS(host_uart));

#define MAX_PAYLOAD_SIZE 128
#define RX_BUFFER_SIZE 64
#define RX_TIMEOUT_US 1000
#define QUEUE_SIZE 8

/* UART DMA buffers */

// Input (Host -> MCU)  - ping-pong DMA buffers and current-buffer pointer
// Refer to https://docs.zephyrproject.org/latest/doxygen/html/group__uart__async.html
static uint8_t rx_buffers[2][RX_BUFFER_SIZE];
static uint8_t next_rx_buffer = 1;

// Output(MCU -> Host)
static uint8_t tx_buffer[MAX_PAYLOAD_SIZE + 1];

/* TX completion synchronization */
K_SEM_DEFINE(tx_done_sem, 0, 1);
static bool is_tx_success;

/* Message frame to collect encoded protobuf message */
struct frame
{
    uint8_t length;
    uint8_t payload[MAX_PAYLOAD_SIZE];
};
static struct frame incoming_frame;
static size_t received_bytes = 0;
static bool expecting_length = true;

/* Queue for message decoding and processing */
K_MSGQ_DEFINE(
    host_rx_queue,
    sizeof(struct frame),
    QUEUE_SIZE,
    4);

/* Handle byte received from UART */
static void process_byte(uint8_t byte)
{
    if (expecting_length)
    {
        // First byte is the length

        if (byte > MAX_PAYLOAD_SIZE)
        {
            LOG_ERR("%d received as length, which is greater than %d", byte, MAX_PAYLOAD_SIZE);
            k_panic();
        }

        incoming_frame.length = byte;
        received_bytes = 0;
        expecting_length = false;
    }
    else
    {
        incoming_frame.payload[received_bytes++] = byte;
    }

    if (received_bytes == incoming_frame.length)
    {
        // Entire message has arrived. Procesed with message processing.
        int queue_write_status = k_msgq_put(&host_rx_queue, &incoming_frame, K_NO_WAIT);

        if (queue_write_status != 0)
        {
            LOG_ERR("Queue write failed: ret=%d, used=%u, free=%u",
                    queue_write_status,
                    k_msgq_num_used_get(&host_rx_queue),
                    k_msgq_num_free_get(&host_rx_queue));
            k_panic();
        }
        expecting_length = true;
        received_bytes = 0;
    }
}

/* Main UART callback that handles ping-pong DMA buffering */
// Refer here for the UART event lifecycle
// https://docs.zephyrproject.org/latest/doxygen/html/group__uart__async.html#:~:text=specified%20by%20user.-,Enumeration%20Type%20Documentation,-%E2%97%86%C2%A0
static void host_uart_callback(
    const struct device *dev,
    struct uart_event *evt,
    void *user_data)
{
    ARG_UNUSED(user_data);

    switch (evt->type)
    {
    case UART_RX_RDY:
    {
        // Some bytes of data are received - handle it.
        const uint8_t *data = evt->data.rx.buf + evt->data.rx.offset;
        size_t length = evt->data.rx.len;

        for (size_t i = 0; i < length; i++)
        {
            process_byte(data[i]);
        }
        break;
    }
    case UART_RX_BUF_REQUEST:
    {
        // New buffer must be provided for seamless DMA-based reception
        if (uart_rx_buf_rsp(host_uart_device, rx_buffers[next_rx_buffer], RX_BUFFER_SIZE) != 0)
        {
            LOG_ERR("UART_RX_BUF_REQUEST: uart_rx_buf_rsp failed");
            k_panic();
        }
        // Switch the buffer pointer
        next_rx_buffer ^= 1;
        break;
    }
    case UART_RX_BUF_RELEASED:
    {
        // Buffer is released. Do nothing.
        break;
    }
    case UART_RX_DISABLED:
    {
        // Receiver is disabled. Re-enable it.
        next_rx_buffer = 1; // This is the initial state
        if (uart_rx_enable(host_uart_device, rx_buffers[0], RX_BUFFER_SIZE, RX_TIMEOUT_US) != 0)
        {
            LOG_ERR("UART reception could not be initialized, after UART_RX_DISABLED");
            k_panic();
        }
        break;
    }
    case UART_RX_STOPPED:
    {
        // Stopped due to an external event. Kernel panic.
        LOG_ERR("UART_RX_STOPPED is received");
        k_panic();
        break;
    }
    case UART_TX_DONE:
    {
        // MCU -> Host TX done
        is_tx_success = true;
        k_sem_give(&tx_done_sem);
        break;
    }
    case UART_TX_ABORTED:
    {
        // MCU -> Host TX aborted
        is_tx_success = false;
        k_sem_give(&tx_done_sem);
        break;
    }
    default:
    {
        break;
    }
    }
}

// TODO: Pass MotorCommand to the motor
static void process_request(const motor_MotorCommand *request, motor_Response *response)
{
    LOG_DBG("speed: %.6f, ramp_interval: %d, ramp_percentage:: %.6f",
            (double)request->speed,
            request->ramp_interval,
            (double)request->ramp_percentage);

    ramp_to_speed(request->speed, request->ramp_interval, request->ramp_percentage);
    response->success = true;
    strcpy(response->reason, "MotorCommand handled successfully");
}

static int send_response(const motor_Response *response)
{
    pb_ostream_t stream = pb_ostream_from_buffer(&tx_buffer[1], MAX_PAYLOAD_SIZE);

    if (!pb_encode(&stream, motor_Response_fields, response))
    {
        return -1;
    }

    // Prepend the actual payload with the payload size
    // This is used in the Host receiver for constructing the message frame
    tx_buffer[0] = (uint8_t)stream.bytes_written;
    k_sem_reset(&tx_done_sem);

    int ret = uart_tx(host_uart_device, tx_buffer, stream.bytes_written + 1, SYS_FOREVER_US);

    if (ret != 0)
    {
        return ret;
    }

    // Sleep until DMA transmission completes
    k_sem_take(&tx_done_sem, K_FOREVER);
    return is_tx_success ? 0 : -1;
}

int main(void)
{
    LOG_DBG("MCU started");

    int init_error = initialize_motor();
    if (init_error)
    {
        LOG_ERR("Initialization error %d", init_error);
        return init_error;
    }
    LOG_DBG("\nInitialization complete\n");

    gpio_pin_configure_dt(&motor_enable_gpio_pin, GPIO_OUTPUT_ACTIVE);

    // ramp_to_speed(50.0f, 10, 2.0f);

    if (!device_is_ready(host_uart_device))
    {
        LOG_ERR("UART device is not ready");
        return -1;
    }

    LOG_DBG("Initializing UART callback...");
    // Register callback for Host -> MCU UART
    if (uart_callback_set(host_uart_device, host_uart_callback, NULL) != 0)
    {
        LOG_ERR("UART callback could not be initialized");
        return -1;
    }
    LOG_DBG("UART callback initialized. Initializing UART reception...");

    // Start Host->MCU UART reception
    if (uart_rx_enable(host_uart_device, rx_buffers[0], RX_BUFFER_SIZE, RX_TIMEOUT_US) != 0)
    {
        LOG_ERR("UART reception could not be initialized");
        return -1;
    }
    LOG_DBG("UART reception initialized");

    struct frame queue_input_frame;

    while (1)
    {
        // Wait for a message in main thread
        k_msgq_get(&host_rx_queue, &queue_input_frame, K_FOREVER);

        motor_MotorCommand motor_command = motor_MotorCommand_init_zero;
        motor_Response response = motor_Response_init_zero;

        // De-serialize request from pb2
        pb_istream_t stream = pb_istream_from_buffer(queue_input_frame.payload, queue_input_frame.length);
        if (!pb_decode(&stream, motor_MotorCommand_fields, &motor_command))
        {
            response.success = false;
            strcpy(response.reason, "Protobuf decoding failed");
            LOG_ERR("Protobuf decoding failed");
        }
        else
        {
            process_request(&motor_command, &response);
        }

        if (send_response(&response) != 0)
        {
            LOG_ERR("Could not send response");
            k_panic();
        }
    }

    return 0;
}