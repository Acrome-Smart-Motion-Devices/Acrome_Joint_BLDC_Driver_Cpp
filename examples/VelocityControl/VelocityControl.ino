#include <Acrome-Joint.h>

#define BAUDRATE    115200
#define ID          0

BLDC bldc1(ID, Serial, BAUDRATE);

void setup() {
  bldc1.begin(); 
  bldc1.setOperationMode(VelocityControl); 
  bldc1.setControlParameters(VelocityControl, 5, 1, 0, 0, 10);
  bldc1.torqueEnable(1);
}

void loop() {
  bldc1.setpoint(VelocityControl, 100.0);
  delay(2000);
  bldc1.setpoint(VelocityControl, 0.0);
  delay(2000);
  bldc1.setpoint(VelocityControl, -100.0);
  delay(2000);
  bldc1.setpoint(VelocityControl, 0.0);
  delay(2000);
}