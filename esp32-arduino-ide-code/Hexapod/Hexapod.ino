#include "hexapod.h"
#include "AppInventor-Bluetooth.h"

void setup() {
  Serial.begin(115200);
  AppInventor_Bluetooth_Init();
  Hexapod_Init();
}


void loop() {
  Hexapod_Run();
}
