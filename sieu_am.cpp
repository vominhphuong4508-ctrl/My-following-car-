#include "sieu_am.h"

void SieuAm::caiDat() {
  pinMode(trigPin, OUTPUT);
  digitalWrite(trigPin, LOW);
  pinMode(echoPin, INPUT);
  khoangCachCuoi = 999.0f;
}

float SieuAm::doKhoangCach() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, echoTimeoutUs);
  if (duration == 0) {
    // Giữ vùng mù <= 5 cm tối đa 1 nhịp rồi xóa để tránh kích hoạt né giả
    float kq = (khoangCachCuoi <= 5.0f) ? 5.0f : 999.0f;
    khoangCachCuoi = 999.0f;
    return kq;
  }

  float distanceCm = (duration * 0.0343f) * 0.5f;
  khoangCachCuoi = distanceCm;
  return distanceCm;
}
