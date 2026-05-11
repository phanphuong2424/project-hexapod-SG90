#include "AppInventor-Bluetooth.h"
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

const int data_lenght = 8;
int data_app[data_lenght];
int index_data = -1;
int value = 0;
int datasync = 0;
int read_flag = 0;


void AppInventor_Bluetooth_Init() {
  SerialBT.begin("ESP32test");  //Bluetooth device name
  Serial.println("The device started, now you can pair it with bluetooth!");
}

int Get_AppInventor_Data(int *appInventor_data) {
  if (SerialBT.available() > 0) {
    value = SerialBT.read();

    if (index_data < 0) {
      if (value == 255) {
        index_data = 0;
        datasync = 1;
      }
    }
    if (datasync == 1) {
      data_app[index_data] = value;
      index_data++;
    }

    if (index_data == data_lenght) {
      index_data = -1;
      read_flag = 1;
      for(int i = 0; i < data_lenght; i ++) {
        appInventor_data[i] = data_app[i];
      }
    }
  }
  return read_flag;
}