#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/uart.h>
#include "arm_protocol.h"
#include <stdlib.h>


#define OB_LED_ALIAS    DT_ALIAS(ob_led)
#define SERVO0_ALIAS    DT_ALIAS(servo0)
#define LINE_MAX        sizeof(arm_protocol_t)

//******* define device structures from device tree (blackpill_f411ce.dts) and overlay (blackpill_f411ce.overlay) ********************
//on board led
static const struct gpio_dt_spec ob_led = GPIO_DT_SPEC_GET(OB_LED_ALIAS, gpios);

//usart2 connected to esp32 (PA2 = TX, PA3 = RX), carries arm protocol frames
static const struct device *const esp_uart = DEVICE_DT_GET(DT_NODELABEL(usart2));


//UART READ FUNCTIONS AND MESSAGE QUEUE
/*
 * message queue: K_MSGQ_DEFINE
 * ------------------------------
 * creates message queue at compile time for decoded arm protocol frames
 * stores frames received from the esp32 over usart2 into line_q message queue
 *
 * line_q: message queue name
 * LINE_MAX: size of each message in the queue (one decoded arm_protocol_t)
 * 8: maximum number of messages in the queue
 * 4: alignment of the message queue
 *
 * frame_buf: raw bytes of the frame currently being received (FRAME_LEN bytes)
 * frame_pos: number of bytes currently stored in frame_buf
*/
K_MSGQ_DEFINE(line_q, LINE_MAX, 8, 4);
static uint8_t frame_buf[FRAME_LEN];
static uint8_t frame_pos;

/*
 * Function: uart_cb
 * ----------------------------------
 * callback function for uart interrupt
 * discards bytes until FRAME_START_BYTE is received, then collects bytes in frame_buf
 * once FRAME_LEN bytes are collected the frame is decoded (start byte + checksum check)
 * valid frames are stored in line_q message queue for processing in main loop,
 * invalid frames are dropped; either way frame_pos resets to look for the next start byte
 *
 * dev: pointer to the uart device structure
 * user_data: pointer to user data (required for zephyr callback function, not used in this implementation)
 * uint8_t c: variable to store the byte read from uart
 * arm_protocol_t f: decoded frame (count + button bitmask)
*/
static void uart_cb(const struct device *dev, void *user_data)
{
    uint8_t c;

    uart_irq_update(dev);

    if (uart_irq_rx_ready(dev) <= 0) {
        return;
    }
    while (uart_fifo_read(dev, &c, 1) == 1) {
        if (frame_pos == 0 && c != FRAME_START_BYTE) {
            continue; // ignore characters until start byte is received
        }
        frame_buf[frame_pos++] = c; //add byte to frame buffer
        if (frame_pos < FRAME_LEN){
            continue; //wait until frame buffer full
        }

        //full frame received: decode and queue if valid (dropped if queue full)
        arm_protocol_t f;
        if (!arm_frame_decode(frame_buf, &f)) {
            k_msgq_put(&line_q, &f, K_NO_WAIT);
        }

        frame_pos = 0;
    }
}


int main(void){

    int ret = 0;
    arm_protocol_t msg;

    //check if devices are ready
    if (!pwm_is_ready_dt(&servo0)) {
		printk("Error: PWM device %s is not ready\n", servo0.dev->name);
        return 0;
    }
    if (!gpio_is_ready_dt(&ob_led)) {
        printk("Error: LED device %s is not ready\n", ob_led.port->name);
        return 0;
    }
    if (!device_is_ready(esp_uart)) {
        printk("Error: UART device %s is not ready\n", esp_uart->name);
        return 0;
    }


    //configure led pins as output
    //leds will be in opposite stated due to GPIO_OUTPUT_ACTIVE/INACTIVE
    ret = gpio_pin_configure_dt(&ob_led, GPIO_OUTPUT_ACTIVE);
    if (ret < 0) {
        printk("Error %d: failed to configure LED pin %s\n", ret, ob_led.port->name);
        return 0;
    }

    //register uart callback function for interrupt
    ret = uart_irq_callback_user_data_set(esp_uart, uart_cb, NULL);
    if (ret < 0) {
        printk("Error %d: UART callback not set (interrupt-driven UART enabled?)\n", ret);
        return 0;
    }
    uart_irq_rx_enable(esp_uart);

    //set servo to 90 degrees (middle position)
    ret = servo_set_deg(90);
    if (ret < 0) {
        printk("Error %d: failed to set servo position\n", ret);
        return 0;
    }

    printk("ALL DEVICES READY\n");

    while(1) {
        //read decoded frame from message queue
        k_msgq_get(&line_q, &msg, K_FOREVER); // wait for a frame to be received

        //print frame count and button bitmask (bit positions defined in enum button_bits)
        printk("count=%u buttons=0x%04X\n", msg.count, msg.buttons);

    }

    return 0;
}