#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/uart.h>
#include "arm_protocol.h"
#include <stdlib.h>


#define OB_LED_ALIAS                DT_ALIAS(ob_led)
#define ESP_UART                    DT_ALIAS(esp_uart)
#define SERVO_BASE_ALIAS            DT_ALIAS(servo_base)
#define SERVO_SHOULDER_ALIAS        DT_ALIAS(servo_shoulder)
#define SERVO_ELBOW_ALIAS           DT_ALIAS(servo_elbow)
#define SERVO_WRIST_ROLL_ALIAS      DT_ALIAS(servo_wrist_roll)
#define SERVO_WRIST_PITCH_ALIAS     DT_ALIAS(servo_wrist_pitch)
#define SERVO_GRIPPER_ALIAS         DT_ALIAS(servo_gripper)

#define LINE_MAX        sizeof(arm_protocol_t)

#define CTRL_PERIOD_MS     20          //50 Hz control loop
#define LINK_TIMEOUT_MS    200
#define MAX_VEL_DPS        90.0f       //max joint speed, deg/s
#define MAX_ACC_DPS2       360.0f      //max joint acceleration, deg/s^2

K_TIMER_DEFINE(ctrl_timer, NULL, NULL); //control timer

//******* define device structures from device tree (blackpill_f411ce.dts) and overlay (blackpill_f411ce.overlay) ********************
//on board led
static const struct gpio_dt_spec ob_led = GPIO_DT_SPEC_GET(OB_LED_ALIAS, gpios);

//usart2 connected to esp32 (PA2 = TX, PA3 = RX), carries arm protocol frames
static const struct device *const console_uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
static const struct device *const esp_uart = DEVICE_DT_GET(ESP_UART);

//definition of servo device structures into struct of servos
/*
 * servo motors: struct servo_dt_spec
 * ----------------------------------
 * one entry per "pwm-servo" node in the overlay, all driven by the pca9685 over i2c1
 *
 * pwm: pca9685 channel, period (20 ms) and polarity from the node's pwms property
 * min_pulse: pulse width (ns) for 0 degrees, from the node's min-pulse property
 * max_pulse: pulse width (ns) for 180 degrees, from the node's max-pulse property
*/
struct servo_dt_spec {
    struct pwm_dt_spec pwm;
    uint32_t min_pulse;
    uint32_t max_pulse;
};

//Macro used to get servo node from devicetree
#define SERVO_DT_SPEC_GET(node_id)                      \
    {                                                   \
        .pwm       = PWM_DT_SPEC_GET(node_id),          \
        .min_pulse = DT_PROP(node_id, min_pulse),       \
        .max_pulse = DT_PROP(node_id, max_pulse),       \
    }

//joint index into servos[] (matches pca9685 channel order servo0..servo5)
enum servo_joint {
    SERVO_BASE = 0,
    SERVO_SHOULDER,
    SERVO_ELBOW,
    SERVO_WRIST_ROLL,
    SERVO_WRIST_PITCH,
    SERVO_GRIPPER,
    NUM_SERVOS
};

//Struct of servo motor devicetree specs.
//type static const needs compile-time initializar and not rely on tyical function call, hence a macro is used for this. 
static const struct servo_dt_spec servos[NUM_SERVOS] = { //servos[servo_index] = get device tree specs
    [SERVO_BASE]        = SERVO_DT_SPEC_GET(SERVO_BASE_ALIAS),
    [SERVO_SHOULDER]    = SERVO_DT_SPEC_GET(SERVO_SHOULDER_ALIAS),
    [SERVO_ELBOW]       = SERVO_DT_SPEC_GET(SERVO_ELBOW_ALIAS),
    [SERVO_WRIST_ROLL]  = SERVO_DT_SPEC_GET(SERVO_WRIST_ROLL_ALIAS),
    [SERVO_WRIST_PITCH] = SERVO_DT_SPEC_GET(SERVO_WRIST_PITCH_ALIAS),
    [SERVO_GRIPPER]     = SERVO_DT_SPEC_GET(SERVO_GRIPPER_ALIAS),
};

//Per-joint angle limits, in degrees.
static const struct { float min; float max; } joint_limits[NUM_SERVOS] = {
    [SERVO_BASE]        = { 0.0f, 180.0f },
    [SERVO_SHOULDER]    = { 0.0f, 180.0f },
    [SERVO_ELBOW]       = { 0.0f, 180.0f },
    [SERVO_WRIST_ROLL]  = { 0.0f, 180.0f },
    [SERVO_WRIST_PITCH] = { 0.0f, 180.0f },
    [SERVO_GRIPPER]     = { 0.0f, 180.0f },
};


// SERVO CONTROL FUNCTION
/*
 * Function: servo_set_deg
 * ----------------------------
 *  computes pulse width from inputted degree and sets the selected servo to that position
 *
 *  joint: which servo to move (enum servo_joint)
 *  deg: degree to set servo to (0-180)
 *  pulse: computed pulse width using that servo's min/max pulse width from device tree
 *  returns: 0 on success, negative error code on failure
 */
static int servo_set_deg(enum servo_joint joint, int deg){
    const struct servo_dt_spec *s = &servos[joint];
    uint32_t pulse = s->min_pulse + (deg * (s->max_pulse - s->min_pulse) / 180);
    return pwm_set_pulse_dt(&s->pwm, pulse);
}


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
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (!pwm_is_ready_dt(&servos[i].pwm)) {
            printk("Error: PWM device %s (servo %d) is not ready\n", servos[i].pwm.dev->name, i);
            return 0;
        }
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

    //set all servos to 90 degrees (middle position)
    for (int i = 0; i < NUM_SERVOS; i++) {
        ret = servo_set_deg(i, 90);
        if (ret < 0) {
            printk("Error %d: failed to set servo %d position\n", ret, i);
            return 0;
        }
    }

    printk("ALL DEVICES READY\n");

    const float dt = CTRL_PERIOD_MS / 1000.0f;
    float pos[NUM_SERVOS], vel[NUM_SERVOS];

    int last_cmd[NUM_SERVOS];

    for (int j = 0; j < NUM_SERVOS; j++) {
        pos[j] = 90.0f;
        vel[j] = 0.0f;
        last_cmd[j] = 90;
    }

    uint16_t buttons = 0;
    int64_t  last_rx = 0;
    bool     link_ok = false;

    k_timer_start(&ctrl_timer, K_MSEC(CTRL_PERIOD_MS), K_MSEC(CTRL_PERIOD_MS));

    while(1) {
       k_timer_status_sync(&ctrl_timer);          /* wait for the next 20 ms tick */

        /* 1. Take the newest frame (drain any backlog) */
        while (k_msgq_get(&line_q, &msg, K_NO_WAIT) == 0) {
            buttons = msg.buttons;
            last_rx = k_uptime_get();
        }

        /* 2. Link supervision: no frame for 200 ms -> stop all joints */
        bool ok = (k_uptime_get() - last_rx) < LINK_TIMEOUT_MS;
        if (ok != link_ok) {
            link_ok = ok;
            gpio_pin_set_dt(&ob_led, link_ok);
            printk(link_ok ? "LINK UP\n" : "LINK LOST - holding position\n");
        }
        if (!link_ok) {
            buttons = 0;
        }

        /* 3. Per-joint motion control */
        for (int j = 0; j < NUM_SERVOS; j++) {
            int dir = (int)((buttons >> (2 * j)) & 1) - (int)((buttons >> (2 * j + 1)) & 1);

            /* velocity command, then limit how fast velocity can change */
            float v_target = dir * MAX_VEL_DPS;
            float dv       = CLAMP(v_target - vel[j], -MAX_ACC_DPS2 * dt, MAX_ACC_DPS2 * dt);
            vel[j] += dv;

            /* integrate to position, then enforce joint limits */
            pos[j] += vel[j] * dt;
            if (pos[j] < joint_limits[j].min) { pos[j] = joint_limits[j].min; vel[j] = 0.0f; }
            if (pos[j] > joint_limits[j].max) { pos[j] = joint_limits[j].max; vel[j] = 0.0f; }

            /* only send an I2C write when the commanded angle changes */
            int cmd = (int)(pos[j] + 0.5f);
            if (cmd != last_cmd[j]) {
                ret = servo_set_deg(j, cmd);
                if (ret < 0) {
                    printk("Error %d: servo %d\n", ret, j);
                }
                last_cmd[j] = cmd;
            }
        }
    }

    return 0;
}