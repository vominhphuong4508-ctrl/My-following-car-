#include "dong_co.h"

void DongCo::caiDat() {
  pinMode(ain1, OUTPUT); pinMode(ain2, OUTPUT); pinMode(pwma, OUTPUT);
  pinMode(bin1, OUTPUT); pinMode(bin2, OUTPUT); pinMode(pwmb, OUTPUT);
  dung();
}

void DongCo::dieuKhienBanh(uint8_t in1, uint8_t in2, uint8_t pwm, int speed, float heSo, bool daoChieu) {
  speed = constrain((int)(speed * heSo), -255, 255); // Kẹp trước khi đảo chiều dây
  if (daoChieu) speed = -speed;

  if (speed > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW); analogWrite(pwm, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH); analogWrite(pwm, -speed);
  } else {
    digitalWrite(in1, LOW); digitalWrite(in2, LOW); analogWrite(pwm, 0);
  }
}

void DongCo::chay(int tocDoTrai, int tocDoPhai) {
  dieuKhienBanh(bin1, bin2, pwmb, tocDoTrai, heSoTrai, daoChieuTrai);
  dieuKhienBanh(ain1, ain2, pwma, tocDoPhai, heSoPhai, daoChieuPhai);
}

void DongCo::phanh() {
  digitalWrite(ain1, HIGH); digitalWrite(ain2, HIGH); analogWrite(pwma, 255);
  digitalWrite(bin1, HIGH); digitalWrite(bin2, HIGH); analogWrite(pwmb, 255);
}

void DongCo::dung() {
  digitalWrite(ain1, LOW); digitalWrite(ain2, LOW); analogWrite(pwma, 0);
  digitalWrite(bin1, LOW); digitalWrite(bin2, LOW); analogWrite(pwmb, 0);
}
