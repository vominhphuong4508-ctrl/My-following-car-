#ifndef DONG_CO_H
#define DONG_CO_H

#include <Arduino.h>

class DongCo {
private:
  const uint8_t ain1 = 5;   // Motor Phải
  const uint8_t ain2 = 18;
  const uint8_t pwma = 19;

  const uint8_t bin1 = 16;  // Motor Trái
  const uint8_t bin2 = 17;
  const uint8_t pwmb = 4;

  const bool  daoChieuTrai = false;
  const bool  daoChieuPhai = false;
  const float heSoTrai     = 1.0f;
  const float heSoPhai     = 1.0f;

  void dieuKhienBanh(uint8_t in1, uint8_t in2, uint8_t pwm, int speed, float heSo, bool daoChieu);

public:
  void caiDat();
  void chay(int tocDoTrai, int tocDoPhai); // -255 .. +255
  void phanh();                            // Short Brake
  void dung();                             // Ngắt điện, thả trôi
};

#endif
