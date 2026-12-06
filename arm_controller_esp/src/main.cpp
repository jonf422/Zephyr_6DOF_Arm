#include <Arduino.h>
#include <BLEGamepadClient.h>

#define LED_PIN 2 //on board led
#define RXD2 16
#define TXD2 17

typedef struct{
  uint8_t dp_u;
  uint8_t dp_d;
  uint8_t dp_l;
  uint8_t dp_r;
  uint8_t bt_a;
  uint8_t bt_b;
  uint8_t bt_x;
  uint8_t bt_y;
  uint8_t lt;
  uint8_t rt;
  uint8_t lb;
  uint8_t rb;
} control_arr_t;

bool led_state = false;

XboxController controller;
control_arr_t control_arr = {0};

void to_control_arr(const XboxControlsState &s, control_arr_t *control_arr){
  //motor 1
  control_arr->dp_l = s.dpadLeft ? 1 : 0;
  control_arr->dp_r = s.dpadRight ? 1 : 0;
  //motor 2
  control_arr->dp_u = s.dpadUp ? 1 : 0;
  control_arr->dp_d = s.dpadDown ? 1 : 0;
  //motor 3
  control_arr->bt_y = s.buttonY ? 1 : 0;
  control_arr->bt_a = s.buttonA ? 1 : 0;
  //motor 4
  control_arr->bt_x = s.buttonX ? 1 : 0;
  control_arr->bt_b = s.buttonB ? 1 : 0;
  //motor 5
  control_arr->lt = s.leftTrigger > 0.5 ? 1 : 0;
  control_arr->rt = s.rightTrigger > 0.5 ? 1 : 0;
  //motor 6
  control_arr->lb = s.leftBumper ? 1 : 0;
  control_arr->rb = s.rightBumper ? 1 : 0;
}

void print_control_arr(const control_arr_t &c){
  Serial.printf(
    "Control Array: dp_u:%d dp_d:%d dp_l:%d dp_r:%d | "
    "bt_a:%d bt_b:%d bt_x:%d bt_y:%d | "
    "lt: %d rt: %d | lb: %d rb: %d\n",
    c.dp_u, c.dp_d, c.dp_l, c.dp_r,
    c.bt_a, c.bt_b, c.bt_x, c.bt_y,
    c.lt, c.rt,
    c.lb, c.rb);
}

void print_controller_in(const XboxControlsState &s){
  Serial.printf(
    "LS: %+.2f,%+.2f %c | RS: %+.2f,%+.2f %c | LT: %.2f RT: %.2f | "
    "LB:%d RB:%d | A:%d B:%d X:%d Y:%d | "
    "D: U%d D%d L%d R%d | View:%d Menu:%d Share:%d Xbox:%d\n",
    s.leftStickX, s.leftStickY, s.leftStickButton ? '*' : ' ',
    s.rightStickX, s.rightStickY, s.rightStickButton ? '*' : ' ',
    s.leftTrigger, s.rightTrigger,
    s.leftBumper, s.rightBumper,
    s.buttonA, s.buttonB, s.buttonX, s.buttonY,
    s.dpadUp, s.dpadDown, s.dpadLeft, s.dpadRight,
    s.viewButton, s.menuButton, s.shareButton, s.xboxButton);
}

void send_controls_uart(const control_arr_t &c){
  //send control_arr_t over uart (Serial2)
  size_t bytes_written = Serial2.write((uint8_t*)&c, sizeof(control_arr_t));
  if(bytes_written != sizeof(control_arr_t)){
    Serial.printf("Error: wrote %d bytes, expected %d\n", bytes_written, sizeof(control_arr_t));
  }
}

void setup() {
  //init led and serial
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);
  while(!Serial && !Serial2){
    delay(10); // Wait for Serial to be ready
  }
  
  // init controller and wait for connection
  controller.begin();
  Serial.println("Waiting for controller to connect...");
  while(!controller.isConnected()){ // Wait for controller to connect
    Serial.print(".");
    led_state = !led_state;
    digitalWrite(LED_PIN, led_state);
    delay(250);
  }
  Serial.println("Controller connected!");
  digitalWrite(LED_PIN, HIGH);

}

void loop() {
  //read controller state and convert to control_arr_t
  static control_arr_t last = {0}; //store last state to detect changes

  if(controller.isConnected()){
    //read controller
    XboxControlsState s;
    controller.read(&s);

    //convert to control_arr_t
    to_control_arr(s, &control_arr);

    if(memcmp(&control_arr, &last, sizeof(control_arr_t)) != 0){ //compare with last state
      Serial.println("Controller state changed:");
      Serial.print("Controller Input: ");
      print_controller_in(s);

      Serial.print("Control Array: ");
      print_control_arr(control_arr);
      send_controls_uart(control_arr);
      Serial.println();
      last = control_arr;
    }

  }

  else{
    Serial.println("controller not connected");
    led_state = !led_state; // Blink LED while disconnected
    digitalWrite(LED_PIN, led_state);
    last = control_arr_t(); // Reset so the first state prints on reconnect
  }
  delay(20);
}
