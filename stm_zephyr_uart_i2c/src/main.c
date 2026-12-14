#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>

#define SLEEP_MS        250
#define OB_LED_ALIAS    DT_ALIAS(ob_led)
#define LED0_ALIAS      DT_ALIAS(led0)
#define SERVO0_ALIAS    DT_ALIAS(servo0)

//define led and servo device structures from device tree
static const struct gpio_dt_spec ob_led = GPIO_DT_SPEC_GET(OB_LED_ALIAS, gpios);
static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(LED0_ALIAS, gpios);

static const struct pwm_dt_spec servo0 = PWM_DT_SPEC_GET(SERVO0_ALIAS);
static const uint32_t min_pulse = DT_PROP(SERVO0_ALIAS, min_pulse);
static const uint32_t max_pulse = DT_PROP(SERVO0_ALIAS, max_pulse);

int main(void){

    int deg = 0;
    int step = 5;
    int ret;

    //check if devices are ready
    if (!pwm_is_ready_dt(&servo0)) {
		printk("Error: PWM device %s is not ready\n", servo0.dev->name);
        return 0;
    }
    if (!gpio_is_ready_dt(&ob_led)) {
        printk("Error: LED device %s is not ready\n", ob_led.port->name);
        return 0;
    }
    if (!gpio_is_ready_dt(&led0)) {
        printk("Error: LED device %s is not ready\n", led0.port->name);
        return 0;
    }

    //configure led pins as output
    //leds will be in opposite stated due to GPIO_OUTPUT_ACTIVE/INACTIVE
    ret = gpio_pin_configure_dt(&ob_led, GPIO_OUTPUT_ACTIVE);
    if (ret < 0) {
        printk("Error %d: failed to configure LED pin %s\n", ret, ob_led.port->name);
        return 0;
    }
    ret = gpio_pin_configure_dt(&led0, GPIO_OUTPUT_INACTIVE);
    if (ret < 0) {
        printk("Error %d: failed to configure LED pin %s\n", ret, led0.port->name);
        return 0;
    }

    while(1) {
        //calculate pulse width
        uint32_t pw = min_pulse + (deg*(max_pulse-min_pulse)/180);
        ret = pwm_set_pulse_dt(&servo0, pw);
        if (ret < 0) {
            printk("Error %d: failed to set pulse width\n", ret);
            return 0;
        }
        //check servo direction and update degree
        deg += step;
        if(deg >= 180 || deg <= 0) {
            step = -step;
        }
        

        //toggle LEDs
        ret = gpio_pin_toggle_dt(&ob_led);
        if (ret < 0) {
            printk("Error %d: failed to toggle LED pin %s\n", ret, ob_led.port->name);
        }
        ret = gpio_pin_toggle_dt(&led0);
        if (ret < 0) {
            printk("Error %d: failed to toggle LED pin %s\n", ret, led0.port->name);
        }

        //sleep for SLEEP_MS
        k_sleep(K_MSEC(SLEEP_MS));
    }

    return 0;
}