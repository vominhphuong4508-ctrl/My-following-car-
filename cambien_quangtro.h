#ifndef CAMBIEN_QUANGTRO_H
#define CAMBIEN_QUANGTRO_H

#include <Arduino.h>

#define SO_MAT 8

const float TI_LE_NGUONG = 0.35f;
const int   NHO_TRAI     = -3500;
const int   NHO_GIUA     = 0;
const int   NHO_PHAI     = 3500;

class CamBienQuangTro {
private:
  // M1..M8: M1,M3,M5,M7 = ADC1; M2,M4,M6,M8 = ADC2
  const uint8_t chanCamBien[SO_MAT] = {39, 14, 34, 27, 35, 26, 32, 25};
  const long    toaDo[SO_MAT]       = {-3500, -2500, -1500, -500, 500, 1500, 2500, 3500};

  uint16_t giaTri[SO_MAT];
  uint16_t minDen[SO_MAT];
  uint16_t maxTrang[SO_MAT];
  uint16_t nguong[SO_MAT];
  uint16_t doDen[SO_MAT];
  uint8_t  giaTriDigital[SO_MAT];
  uint8_t  sensorMaskByte = 0; // bit 7 = M1 .. bit 0 = M8
  uint8_t  soMatDen       = 0;

  int  currentError = 0;
  int  diemNhoToaDo = NHO_GIUA;
  bool khoaDiemNho  = false;
  bool lineDetected = false;
  bool nhieuADC1    = false;

  uint16_t docADCChongNhieu(uint8_t chan);

public:
  void caiDat();
  void calibrate(unsigned long thoiGianMs = 5000);
  void docGiaTri(bool echoDangCao = false);
  int  docSaiSo(bool echoDangCao = false);

  bool    coLine() const { return lineDetected; }
  bool    dangBiNhieuADC1() const { return nhieuADC1; }
  uint8_t layMask() const { return sensorMaskByte; }
  uint8_t checkMask(uint8_t mask) const { return sensorMaskByte & mask; }
  uint8_t demSoMatDen() const { return soMatDen; }
  uint8_t demSoCumDen() const { return __builtin_popcount((uint8_t)(sensorMaskByte & ~(sensorMaskByte >> 1))); }

  // Giao cắt vuông góc (90°, chữ T, ├, +): đúng 1 cụm >= 3 mắt chạm tới mép biên M1 hoặc M8
  bool laGiaoCatVuongGoc() const { return demSoCumDen() == 1 && soMatDen >= 3 && checkMask(0b10000001) != 0; }
  // Tách nhánh cong (Tổ Ong Y, vòng tròn Olympic): >= 2 cụm hoặc phình >= 3 mắt -> giảm nhẹ tốc độ chống văng
  bool dangTachNhanhCong() const { return demSoCumDen() >= 2 || soMatDen >= 3; }

  int  laySaiSo() const { return currentError; }
  int  layDiemNho() const { return diemNhoToaDo; }
  void khoaBienNho() { khoaDiemNho = true; }
  void datVaKhoaDiemNho(int giaTriNho) { diemNhoToaDo = giaTriNho; khoaDiemNho = true; }
  void moKhoaDiemNho() { khoaDiemNho = false; }
};

#endif
