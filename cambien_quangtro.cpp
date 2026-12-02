#include "cambien_quangtro.h"

void CamBienQuangTro::caiDat() {
  analogReadResolution(12);
  for (uint8_t i = 0; i < SO_MAT; i++) {
    pinMode(chanCamBien[i], INPUT);
    giaTri[i] = 0;
    minDen[i] = 4095;
    maxTrang[i] = 0;
    nguong[i] = 0;
    doDen[i] = 0;
    giaTriDigital[i] = 0;
  }
  sensorMaskByte = 0;
  soMatDen = 0;
  currentError = 0;
  diemNhoToaDo = NHO_GIUA;
  khoaDiemNho = false;
  lineDetected = false;
  nhieuADC1 = false;
}

uint16_t CamBienQuangTro::docADCChongNhieu(uint8_t chan) {
  analogRead(chan); // Xả tụ S&H của ADC trước khi lấy mẫu thật
  return analogRead(chan);
}

void CamBienQuangTro::calibrate(unsigned long thoiGianMs) {
  for (uint8_t i = 0; i < SO_MAT; i++) {
    minDen[i] = 4095;
    maxTrang[i] = 0;
    nguong[i] = 0;
  }

  Serial.print(F(">>> CALIBRATE ("));
  Serial.print(thoiGianMs / 1000);
  Serial.println(F("s): Quet 8 mat qua vach den va nen trang..."));

  unsigned long mocBatDau = millis();
  unsigned long mocQuetCuoi = 0;
  while (millis() - mocBatDau < thoiGianMs) {
    unsigned long now = millis();
    if (now - mocQuetCuoi >= 5) {
      mocQuetCuoi = now;
      for (uint8_t i = 0; i < SO_MAT; i++) {
        uint16_t val = docADCChongNhieu(chanCamBien[i]);
        if (val < minDen[i])   minDen[i] = val;
        if (val > maxTrang[i]) maxTrang[i] = val;
      }
    }
    yield();
  }

  Serial.println(F(">>> CALIBRATE XONG:"));
  for (uint8_t i = 0; i < SO_MAT; i++) {
    int32_t bienDo = (int32_t)maxTrang[i] - (int32_t)minDen[i];
    nguong[i] = (bienDo > 0) ? (minDen[i] + (uint16_t)(bienDo * TI_LE_NGUONG)) : minDen[i];
    Serial.print(F("M")); Serial.print(i + 1);
    Serial.print(F("(G")); Serial.print(chanCamBien[i]);
    Serial.print(F("): Den=")); Serial.print(minDen[i]);
    Serial.print(F(" Trang=")); Serial.print(maxTrang[i]);
    Serial.print(F(" Nguong=")); Serial.print(nguong[i]);
    if (bienDo <= 50) Serial.print(F(" [CANH BAO: MAT LOI / LONG DAY!]"));
    Serial.println();
  }
}

void CamBienQuangTro::docGiaTri(bool echoDangCao) {
  uint8_t dem = 0;
  uint8_t mask = 0;

  for (uint8_t i = 0; i < SO_MAT; i++) {
    uint16_t val = docADCChongNhieu(chanCamBien[i]);
    giaTri[i] = val;
    mask <<= 1;

    int32_t bienDo = (int32_t)maxTrang[i] - (int32_t)minDen[i];
    if (bienDo > 50) {
      if (val < nguong[i]) {
        giaTriDigital[i] = 1;
        mask |= 0x01;
        dem++;
      } else {
        giaTriDigital[i] = 0;
      }
      int32_t valKep = constrain((int32_t)val, (int32_t)minDen[i], (int32_t)maxTrang[i]);
      doDen[i] = (uint16_t)(((int32_t)maxTrang[i] - valKep) * 1000L / bienDo);
    } else {
      giaTriDigital[i] = 0;
      doDen[i] = 0;
    }
  }

  soMatDen = dem;
  sensorMaskByte = mask;
  nhieuADC1 = echoDangCao || (giaTri[0] >= 3500 && (int32_t)giaTri[0] > (int32_t)maxTrang[0] + 400);
}

int CamBienQuangTro::docSaiSo(bool echoDangCao) {
  docGiaTri(echoDangCao);

  long tongTrongSo = 0;
  long tongDoDen = 0;

  if (nhieuADC1) {
    // Khi ECHO gây nhiễu ADC1, chỉ lấy 4 mắt chẵn ADC2 (M2, M4, M6, M8)
    for (uint8_t i = 1; i < SO_MAT; i += 2) {
      if (giaTriDigital[i] == 1 && doDen[i] > 0) {
        tongTrongSo += (long)doDen[i] * toaDo[i];
        tongDoDen   += doDen[i];
      }
    }
  } else {
    // Bám Biên Phải Phổ Quát: luôn lấy tối đa 2 mắt phải nhất của cụm phải nhất
    // -> 1..2 mắt giống hệt trọng tâm thường; >= 2 cụm (Tổ Ong Y / Vòng tròn Olympic) tự bám nhánh Phải
    int8_t cuoiPhai = -1;
    for (int8_t i = SO_MAT - 1; i >= 0; i--) {
      if (giaTriDigital[i] == 1 && doDen[i] > 0) {
        cuoiPhai = i;
        break;
      }
    }
    uint8_t dem = 0;
    for (int8_t i = cuoiPhai; i >= 0 && dem < 2; i--) {
      if (giaTriDigital[i] == 1 && doDen[i] > 0) {
        tongTrongSo += (long)doDen[i] * toaDo[i];
        tongDoDen   += doDen[i];
        dem++;
      } else {
        break; // Dừng ở mắt trắng ngăn cách để cụm Trái không kéo lệch trọng tâm
      }
    }
  }

  if (tongDoDen > 0) {
    lineDetected = true;
    currentError = (int)(tongTrongSo / tongDoDen);
    if (!khoaDiemNho) {
      if (currentError < -500)      diemNhoToaDo = NHO_TRAI;
      else if (currentError > 500)  diemNhoToaDo = NHO_PHAI;
      else                          diemNhoToaDo = NHO_GIUA;
    }
  } else if (!(nhieuADC1 && echoDangCao)) {
    lineDetected = false;
    currentError = diemNhoToaDo;
  }

  return currentError;
}
