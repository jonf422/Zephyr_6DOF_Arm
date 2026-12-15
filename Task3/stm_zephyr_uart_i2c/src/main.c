#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/uart.h>
#include <stdlib.h>


#define OB_LED_ALIAS    DT_ALIAS(ob_led)
#define SERVO0_ALIAS    DT_ALIAS(servo0)
#define LINE_MAX        32

//******* define device structures from device tree (blackpill_f411ce.dts) and overlay (blackpill_f411ce.overlay) ********************
//on board led
static const struct gpio_dt_spec ob_led = GPIO_DT_SPEC_GET(OB_LED_ALIAS, gpios);

//usart from console
static const struct device *const console_uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

//servo motor
static const struct pwm_dt_spec servo0 = PWM_DT_SPEC_GET(SERVO0_ALIAS);
static const uint32_t min_pulse = DT_PROP(SERVO0_ALIAS, min_pulse);
static const uint32_t max_pulse = DT_PROP(SERVO0_ALIAS, max_pulse);

//UART READ FUNCTIONS AND MESSAGE QUEUE
/*
 * message queue: K_MSGQ_DEFINE
 * ------------------------------
 * creates message queue at compile time for uart read data
 * stores data read from console uart into line_q message queue
 * 
 * line_q: message queue name
 * LINE_MAX: maximum size of each message in the queue
 * 4: maximum number of messages in the queue
 * 4: alignment of the message queue
*/
K_MSGQ_DEFINE(line_q, LINE_MAX, 4, 4);
static char rx_buf[LINE_MAX];
static int rx_pos;

/* 
 * Function: uart_cb
 * ----------------------------------
 * callback function for uart interrupt
 * collects data from uart and stores in rx_buf until a newline or carriage return is received
 * stores complete lines in line_q message queue for processing in main loop
 * 
 * dev: pointer to the uart device structure
 * user_data: pointer to user data (required for zephyr callback function, not used in this implementation)
 * uint8_t c: variable to store the character read from uart
*/
static void uart_cb(const struct device *dev, void *user_data)
{
    uint8_t c;

    uart_irq_update(dev);

    if (uart_irq_rx_ready(dev) <= 0) {
        return;
    }
    while (uart_fifo_read(dev, &c, 1) == 1) {
        if (c == '\r' || c == '\n') {
            if (rx_pos > 0) {
                rx_buf[rx_pos] = '\0';
                k_msgq_put(&line_q, rx_buf, K_NO_WAIT);  /* dropped if queue full */
                rx_pos = 0;
            }
        } else if (rx_pos < LINE_MAX - 1) {
            rx_buf[rx_pos++] = c;
        }
    }
}


// SERVO CONTROL FUNCTION
/*
 * Function: servo_set_deg
 * ----------------------------
 *  computes pulse width from inputted degree and sets the servo to that position
 * 
 *  deg: degree to set servo to (0-180)
 *  pulse: computed pulse width using min/max pulse width from device tree
 *  returns: 0 on success, negative error code on failure
 */
static int servo_set_deg(int deg){
    uint32_t pulse = min_pulse + (deg*(max_pulse-min_pulse)/180);
    return pwm_set_pulse_dt(&servo0, pulse);
}


int main(void){

    int ret = 0;
    char line[LINE_MAX];

    //check if devices are ready
    if (!pwm_is_ready_dt(&servo0)) {
		printk("Error: PWM device %s is not ready\n", servo0.dev->name);
        return 0;
    }
    if (!gpio_is_ready_dt(&ob_led)) {
        printk("Error: LED device %s is not ready\n", ob_led.port->name);
        return 0;
    }
    if (!device_is_ready(console_uart)) {
        printk("Error: UART device %s is not ready\n", console_uart->name);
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
    ret = uart_irq_callback_user_data_set(console_uart, uart_cb, NULL);
    if (ret < 0) {
        printk("Error %d: UART callback not set (interrupt-driven UART enabled?)\n", ret);
        return 0;
    }
    uart_irq_rx_enable(console_uart);

    //set servo to 90 degrees (middle position)
    ret = servo_set_deg(90);
    if (ret < 0) {
        printk("Error %d: failed to set servo position\n", ret);
        return 0;
    }

    printk("ALL DEVICES READY\nEnter a degree (0-180) to set the servo position:\n");

    while(1) {
        //read from uart
        k_msgq_get(&line_q, line, K_FOREVER); // wait for a line to be received

        char *end;
        long deg = strtol(line, &end, 10); //convert string to long int (base 10)
        if (end == line || *end != '\0' || deg < 0 || deg > 180) { //verify: no leading characters, no junk trailing characters, and within range
            printk("Invalid: \"%s\"\n", line);
            continue;
        }

        //update servo position
        ret = servo_set_deg(deg);
        if (ret < 0) {
            printk("Error %d setting servo\n", ret);
        } else {
            printk("Servo -> %ld deg\n", deg);
            gpio_pin_toggle_dt(&ob_led);        /* blink on each command */
        }
    }

    return 0;
}