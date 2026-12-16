#include <Arduino.h>
#include <BLEGamepadClient.h>
#include "arm_protocol.h"

#define LED_PIN 2 //on board led
#define RXD2 16
#define TXD2 17

bool led_state = false;

XboxController controller;
arm_protocol_t arm_frame = {0};
uint8_t frame_count = 0;

uint16_t to_arm_protocol(XboxControlsState *s){

  uint16_t buttons = 0;

  //motor 0
  if(s->dpadLeft)     buttons |= ARM_SET_BUTTON_BIT(DPAD_LEFT);
  if(s->dpadRight)    buttons |= ARM_SET_BUTTON_BIT(DPAD_RIGHT);
  //motor 1
  if(s->dpadUp)       buttons |= ARM_SET_BUTTON_BIT(DPAD_UP);
  if(s->dpadDown)     buttons |= ARM_SET_BUTTON_BIT(DPAD_DOWN);
  //motor 2
  if(s->buttonX)      buttons |= ARM_SET_BUTTON_BIT(BTN_X);
  if(s->buttonB)      buttons |= ARM_SET_BUTTON_BIT(BTN_B);
  //motor 3
  if(s->buttonY)      buttons |= ARM_SET_BUTTON_BIT(BTN_Y);
  if(s->buttonA)      buttons |= ARM_SET_BUTTON_BIT(BTN_A);
  //motor 4
  if(s->leftTrigger > 0.5f) buttons |= ARM_SET_BUTTON_BIT(LT);
  if(s->rightTrigger > 0.5f) buttons |= ARM_SET_BUTTON_BIT(RT);
  //motor 5
  if(s->leftBumper)   buttons |= ARM_SET_BUTTON_BIT(LB);
  if(s->rightBumper)  buttons |= ARM_SET_BUTTON_BIT(RB);

  return buttons;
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

void send_controls_uart(const uint8_t *data, size_t len){
  //send data over uart (Serial2)
  size_t bytes_written = Serial2.write(data, len);
  if(bytes_written != len){
    Serial.printf("Error: wrote %d bytes, expected %d\n", bytes_written, len);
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

  if(controller.isConnected()){
    //read controller
    XboxControlsState s;
    controller.read(&s);

    //convert to arm_protocol_t by mapping the XboxControlsState to the arm_protocol_t structure
    arm_frame = {frame_count++, to_arm_protocol(&s)};

    //create a buffer to hold the encoded frame and encode it
    uint8_t out_buf[FRAME_LEN];
    arm_frame_encode(&arm_frame, out_buf);
    uint16_t checksum = (uint16_t)out_buf[4] | ((uint16_t)out_buf[5] << 8);
    Serial.printf("Sending frame: count=%u, buttons=0x%04X, checksum=0x%04X\n",
              arm_frame.count, arm_frame.buttons, checksum);
    
    
    //send the encoded frame over UART
    send_controls_uart(out_buf, FRAME_LEN);

  }

  else{
    Serial.println("controller not connected");
    led_state = !led_state; // Blink LED while disconnected
    digitalWrite(LED_PIN, led_state);
  }

  delay(20);
}
