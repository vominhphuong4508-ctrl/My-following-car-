#ifndef SIEU_AM_H
#define SIEU_AM_H

#include <Arduino.h>

// Hạ áp ECHO 5V -> 3.3V (cầu phân áp 1k + 2k) để bảo vệ ESP32
#define PIN_SIEU_AM_TRIG 33
#define PIN_SIEU_AM_ECHO 36 // input-only

class SieuAm {
private:
  const uint8_t trigPin = PIN_SIEU_AM_TRIG;
  const uint8_t echoPin = PIN_SIEU_AM_ECHO;
  const unsigned long echoTimeoutUs = 3500UL; // ~60 cm, không làm nghẽn chu kỳ 1 ms
  float khoangCachCuoi = 999.0f;

public:
  void  caiDat();
  float doKhoangCach();
  bool  dangBanEcho() const { return digitalRead(echoPin) == HIGH; }
  void  reset() { khoangCachCuoi = 999.0f; }
};

#endif
