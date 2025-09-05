#include <Acrome-Joint.h>

#define BAUDRATE    115200
#define ID          0

BLDC bldc1(ID, Serial, BAUDRATE); 
float step = 1000.0;

void setup() {
  bldc1.begin(); 
  bldc1.setOperationMode(PositionControl); 
  bldc1.setControlParameters(PositionControl, 10, 0, 1, 0, 5); 
  bldc1.torqueEnable(1);
}

void loop() {
  bldc1.setpoint(PositionControl, 0);
  delay(1000);
  bldc1.setpoint(PositionControl, 3 * step);
  delay(1000);
  bldc1.setpoint(PositionControl, 0);
  delay(1000);
  bldc1.setpoint(PositionControl, -2 * step);
  delay(1000);
}