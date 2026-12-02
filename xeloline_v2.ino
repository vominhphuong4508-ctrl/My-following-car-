#include <Arduino.h>
#include "cambien_quangtro.h"
#include "dong_co.h"
#include "sieu_am.h"

// Bật (1) / tắt (0) in thông số ra Serial mỗi 100 ms để debug
#define BAT_LOG_SERIAL 0

// shortcut: Bám Biên Phải Phổ Quát — giả định đề cho phép rẽ Phải tại mọi ngã rẽ và đích nối với biên ngoài; tách nhánh riêng nếu đề ép biển báo rẽ Trái

CamBienQuangTro camBien;
DongCo dongCo;
SieuAm sieuAm;

// ================= [CHỈNH TAY 1] THÔNG SỐ PID & TỐC ĐỘ =================
int   baseSpeed          = 170;    // Tốc độ nền đường thẳng / sóng sin / ziczac
int   TOC_DO_TACH_NHANH  = 145;    // PWM tự hạ ngay khi cảm biến đang tách nhánh cong (Tổ Ong / Vòng tròn Olympic)
float Kp                 = 0.045f;
float Ki                 = 0.00f;
float Kd                 = 0.28f;  // dt tính bằng ms
const float GIOI_HAN_TICH_PHAN = 5000.0f;
const int   minSpeed     = 0;
const int   maxSpeed     = 255;

// ================= [CHỈNH TAY 2] GIAO CẮT VUÔNG GÓC 90° / CHỮ T / ├ (XE 16x16 CM, <= 700G) =================
const int           TOC_DO_VOT_QUA         = 140;  // PWM vọt đưa trục bánh vào tâm giao điểm
const unsigned long TG_QUET_GIAO_DIEM      = 45;   // [ms] Chỉ tích lũy mặt cắt ngang trong 45ms đầu (tránh quét dính vạch phía xa)
const unsigned long TG_VOT_QUA             = 155;  // [ms] Chỉnh ±15ms theo thực tế: xoay xong lệch vào trong góc -> tăng; vọt lố -> giảm
const int           TOC_DO_XOAY            = 95;   // PWM bánh đẩy khi xoay compa
const int           XUNG_LUI               = -55;  // PWM bánh trụ lùi (xoay gọn quanh tâm trục bánh)
const unsigned long TG_KHOA_MU_XOAY        = 80;   // [ms] Khóa mù xoay góc 90° thường
const unsigned long TG_KHOA_MU_EP_RE       = 145;  // [ms] Khóa mù rời vạch thẳng cũ khi rẽ Phải ở nút ├/+
const unsigned long TG_PHANH_SAU_XOAY      = 25;   // [ms] Short Brake triệt đà xoay xe <= 700g trước khi tăng tốc 170
const unsigned long COOLDOWN_CUA           = 50;   // [ms] Khóa nhận góc mới sau khi xoay xong
const unsigned long COOLDOWN_DI_THANG      = 35;   // [ms] Khóa ngắn khi vọt qua nhánh rồi đi thẳng tiếp

// ================= [CHỈNH TAY 3] THỜI GIAN CỨU MẤT LINE =================
const unsigned long TG_LOC_MAT_LINE        = 15;   // [ms] Lọc nhiễu trắng thoáng qua
const unsigned long TG_PHANH_MAT_LINE      = 50;   // [ms] Short Brake trước khi xoay tìm line
const unsigned long TG_DI_THANG_VACH_DUT   = 180;  // [ms] Khi biến nhớ = 0 (Giữa): chạy thẳng tối đa 180ms vượt vạch đứt rồi xoay Phải
const unsigned long TIMEOUT_TIM_LINE_MS    = 1200; // [ms] Quá thời gian không thấy vạch -> tự ngắt motor an toàn

// ================= [CHỈNH TAY 4] SIÊU ÂM & NÉ VẬT CẢN 7 BƯỚC (GIỐNG XELOLINE_TONG_HOP) =================
const float         KHOANG_CACH_VAT_CAN    = 11.0f; // [cm] Dưới 11.0cm (2 lần liên tiếp) -> phanh dừng & né ngay
const float         KHOANG_CACH_CANH_BAO   = 15.0f; // [cm] Dưới 15.0cm -> rút chu kỳ quét xuống 25ms
const unsigned long CHU_KY_QUET_CHAM       = 140;   // [ms] Đường trống: quét thưa giảm nhiễu ECHO lên ADC1
const unsigned long CHU_KY_QUET_NHANH      = 25;    // [ms] Khi thấy vật < 15cm: quét nhanh 25ms
const unsigned long COOLDOWN_SA_MS         = 300;   // [ms] Chờ 300ms sau khi né xong mới quét lại siêu âm

const unsigned long TG_DUNG_TRUOC_NE       = 200;   // [ms] B1: Phanh dừng hẳn trước vật cản
const unsigned long TG_DUNG_HAM_NE         = 120;   // [ms] Phanh hãm quán tính trước B4 và B6
const unsigned long TG_XOAY_90_NE          = 1100;  // [ms] B2 & B4: Thời gian xoay 90°
const unsigned long TG_THANG_TACH_LINE     = 800;   // [ms] B3: Đi thẳng thoát ra ngoài vật cản
const unsigned long TG_THANG_VUOT_VC       = 3000;  // [ms] B5: Đi thẳng vượt qua chiều dài vật cản
const unsigned long TG_XOAY_TIM_LINE_NE    = 880;   // [ms] B6: Xoay Trái lần 2 (4/5 góc) trước B7
const unsigned long TG_KHOA_MU_TIM_LINE    = 200;   // [ms] B6: Khóa mù tối thiểu trước khi đón lại line
const unsigned long TIMEOUT_TIM_LINE_NE_MS = 3000;  // [ms] B7: Timeout an toàn dừng hẳn nếu không thấy vạch

const int           TOC_DO_XOAY_NE         = 100;
const int           XUNG_LUI_XOAY_NE       = -45;
const int           TOC_DO_THANG_NE        = 100;

enum TrangThai {
  TT_BAM_PID,
  TT_VOT_GOC_90,
  TT_XOAY_GOC_90,
  TT_PHANH_SAU_XOAY,
  TT_DI_THANG_MAT_LINE,
  TT_PHANH_MAT_LINE,
  TT_XOAY_TIM_LINE,
  TT_NE_VAT_CAN,
  TT_DUNG_AN_TOAN
};

TrangThai trangThai = TT_BAM_PID;

int     lastError          = 0;
float   integral           = 0.0f;
int     leftMotor          = 0;
int     rightMotor         = 0;
bool    daThoatVachCu      = false;
bool    dangDemMatLine     = false;
bool    epKhoaMuDai        = false;
uint8_t maskTichLuy        = 0;

// Biến Siêu âm & Né vật cản
float         khoangCachHienTai  = 999.0f;
unsigned long chuKyQuetSAHienTai = CHU_KY_QUET_CHAM;
uint8_t       demXacNhanVatCan   = 0;
uint8_t       buocVatCan         = 0;

unsigned long lastPIDTimeUs      = 0;
unsigned long mocTrangThaiMs     = 0;
unsigned long mocThoatCuaMs      = 0;
unsigned long cooldownHienTaiMs  = COOLDOWN_CUA;
unsigned long mocBatDauMatLineMs = 0;
unsigned long mocQuetSieuAmMs    = 0;
unsigned long mocThoatVatCanMs   = 0;

void traVePID(int errorMoi, unsigned long nowMs, unsigned long cooldownMs = COOLDOWN_CUA) {
  trangThai = TT_BAM_PID;
  camBien.moKhoaDiemNho();
  lastError = errorMoi; // Triệt tiêu cú giật khâu D ở nhịp bàn giao đầu tiên
  integral = 0.0f;
  mocThoatCuaMs = nowMs;
  cooldownHienTaiMs = cooldownMs;
  dangDemMatLine = false;
  epKhoaMuDai = false;
}

void hoanTatNeVatCanVePID(int errorMoi, unsigned long nowMs) {
  buocVatCan = 0;
  demXacNhanVatCan = 0;
  khoangCachHienTai = 999.0f;
  chuKyQuetSAHienTai = CHU_KY_QUET_CHAM;
  sieuAm.reset();
  mocThoatVatCanMs = nowMs;
  mocQuetSieuAmMs = nowMs;
  traVePID(errorMoi, nowMs);
}

void chayPID(int err, float dt, int tocDoNen) {
  integral = constrain(integral + err * dt, -GIOI_HAN_TICH_PHAN, GIOI_HAN_TICH_PHAN);
  float dTerm = (dt > 0.0f) ? (Kd * (err - lastError) / dt) : 0.0f;
  float pid = (Kp * err) + (Ki * integral) + dTerm;
  lastError = err;

  leftMotor  = constrain(tocDoNen + (int)pid, minSpeed, maxSpeed);
  rightMotor = constrain(tocDoNen - (int)pid, minSpeed, maxSpeed);
  dongCo.chay(leftMotor, rightMotor);
}

int tocDoPIDHienTai(bool nhieuADC1) {
  return (!nhieuADC1 && camBien.dangTachNhanhCong()) ? TOC_DO_TACH_NHANH : baseSpeed;
}

void xoayCompaTheoNho() {
  if (camBien.layDiemNho() < 0) {
    leftMotor  = XUNG_LUI;
    rightMotor = TOC_DO_XOAY;
  } else {
    leftMotor  = TOC_DO_XOAY;
    rightMotor = XUNG_LUI;
  }
  dongCo.chay(leftMotor, rightMotor);
}

void setup() {
  Serial.begin(115200);
  dongCo.caiDat();
  camBien.caiDat();
  sieuAm.caiDat();

  camBien.calibrate(5000);

  Serial.println(F(">>> DAT XE LEN VACH! CHAY SAU 2 GIAY..."));
  delay(2000);

  lastError = camBien.docSaiSo(sieuAm.dangBanEcho());
  lastPIDTimeUs = micros();
  mocThoatCuaMs = millis();
  mocQuetSieuAmMs = mocThoatCuaMs;
  mocThoatVatCanMs = mocThoatCuaMs;
}

void loop() {
  unsigned long nowUs = micros();
  if (nowUs - lastPIDTimeUs < 1000) return;
  float dt = (nowUs - lastPIDTimeUs) / 1000.0f;
  lastPIDTimeUs = nowUs;

  unsigned long nowMs = millis();
  bool echoDangCao = sieuAm.dangBanEcho();
  int error = camBien.docSaiSo(echoDangCao);
  bool nhieuADC1 = camBien.dangBiNhieuADC1();

  // Quét siêu âm ưu tiên cao nhất khi đang bám PID & ECHO đang LOW
  bool choPhepQuetSA = (!echoDangCao) &&
                       (trangThai == TT_BAM_PID) &&
                       (nowMs - mocThoatVatCanMs >= COOLDOWN_SA_MS);
  if (choPhepQuetSA && (nowMs - mocQuetSieuAmMs >= chuKyQuetSAHienTai)) {
    mocQuetSieuAmMs = nowMs;
    khoangCachHienTai = sieuAm.doKhoangCach();
    chuKyQuetSAHienTai = (khoangCachHienTai < KHOANG_CACH_CANH_BAO) ? CHU_KY_QUET_NHANH : CHU_KY_QUET_CHAM;

    if (khoangCachHienTai < KHOANG_CACH_VAT_CAN) {
      demXacNhanVatCan++;
      if (demXacNhanVatCan >= 2) {
        dangDemMatLine = false;
        camBien.moKhoaDiemNho();
        trangThai = TT_NE_VAT_CAN;
        buocVatCan = 1;
        mocTrangThaiMs = nowMs;
        leftMotor = rightMotor = 0;
        dongCo.phanh();
      }
    } else {
      demXacNhanVatCan = 0;
    }
  }

  switch (trangThai) {
    case TT_BAM_PID: {
      if (!nhieuADC1) {
        if ((nowMs - mocThoatCuaMs >= cooldownHienTaiMs) && camBien.laGiaoCatVuongGoc()) {
          maskTichLuy = camBien.layMask();
          // Không khóa biến nhớ trong lúc vọt thẳng để nếu vạch quét sang nhánh Phải (Err > 500) thì Nhớ tự cập nhật theo
          trangThai = TT_VOT_GOC_90;
          mocTrangThaiMs = nowMs;
          dangDemMatLine = false;
          leftMotor = rightMotor = TOC_DO_VOT_QUA;
          dongCo.chay(leftMotor, rightMotor);
          break;
        }

        if (!camBien.coLine()) {
          if (!dangDemMatLine) {
            dangDemMatLine = true;
            mocBatDauMatLineMs = nowMs;
          } else if (nowMs - mocBatDauMatLineMs >= TG_LOC_MAT_LINE) {
            camBien.khoaBienNho();
            dangDemMatLine = false;
            mocTrangThaiMs = nowMs;
            if (camBien.layDiemNho() == NHO_GIUA) {
              trangThai = TT_DI_THANG_MAT_LINE;
              leftMotor = rightMotor = baseSpeed;
              dongCo.chay(leftMotor, rightMotor);
            } else {
              trangThai = TT_PHANH_MAT_LINE;
              leftMotor = rightMotor = 0;
              dongCo.phanh();
            }
            break;
          }
        } else {
          dangDemMatLine = false;
        }
      } else {
        dangDemMatLine = false;
      }

      chayPID(error, dt, tocDoPIDHienTai(nhieuADC1));
      break;
    }

    case TT_VOT_GOC_90: {
      unsigned long daVot = nowMs - mocTrangThaiMs;
      if (!nhieuADC1 && daVot <= TG_QUET_GIAO_DIEM) {
        maskTichLuy |= camBien.layMask();
      }

      if (daVot < TG_VOT_QUA) {
        leftMotor = rightMotor = TOC_DO_VOT_QUA;
        dongCo.chay(leftMotor, rightMotor);
        break;
      }

      // Quy tắc Bàn Tay Phải phổ quát 3 dòng (không cần đếm bài):
      // 1) Có cánh Phải 90° (M7 & M8) -> Xoay Phải; 2) Còn thẳng M2..M7 -> Đi thẳng; 3) Còn lại -> Xoay Trái / nhớ
      bool coNhanhPhai90 = (maskTichLuy & 0b00000011) == 0b00000011;
      bool conDuongThang = (camBien.checkMask(0b01111110) != 0);

      if (coNhanhPhai90) {
        camBien.datVaKhoaDiemNho(NHO_PHAI);
        epKhoaMuDai = conDuongThang;
        trangThai = TT_XOAY_GOC_90;
        mocTrangThaiMs = nowMs;
        daThoatVachCu = !camBien.coLine();
        xoayCompaTheoNho();
      } else if (conDuongThang) {
        traVePID(error, nowMs, COOLDOWN_DI_THANG);
        chayPID(error, dt, tocDoPIDHienTai(nhieuADC1));
      } else {
        // Ưu tiên hướng vạch thực tế mới nhất (layDiemNho) trước mask cũ lúc mới vào góc; mặc định Phải nếu đang ở Giữa
        int huong = (camBien.layDiemNho() != NHO_GIUA)
                      ? camBien.layDiemNho()
                      : (((maskTichLuy & 0b11000000) == 0b11000000) ? NHO_TRAI : NHO_PHAI);
        camBien.datVaKhoaDiemNho(huong);
        epKhoaMuDai = false;
        trangThai = TT_XOAY_GOC_90;
        mocTrangThaiMs = nowMs;
        daThoatVachCu = !camBien.coLine();
        xoayCompaTheoNho();
      }
      break;
    }

    case TT_XOAY_GOC_90: {
      unsigned long daXoay = nowMs - mocTrangThaiMs;
      if (!camBien.coLine()) daThoatVachCu = true;

      bool duDieuKienDon = epKhoaMuDai ? (daXoay >= TG_KHOA_MU_EP_RE) : (daThoatVachCu || daXoay >= TG_KHOA_MU_XOAY);
      if (duDieuKienDon && camBien.checkMask(0b00011000) != 0) {
        trangThai = TT_PHANH_SAU_XOAY;
        mocTrangThaiMs = nowMs;
        leftMotor = rightMotor = 0;
        dongCo.phanh();
      } else if (daXoay >= TIMEOUT_TIM_LINE_MS) {
        trangThai = TT_DUNG_AN_TOAN;
        leftMotor = rightMotor = 0;
        dongCo.dung();
      } else {
        xoayCompaTheoNho();
      }
      break;
    }

    case TT_PHANH_SAU_XOAY: {
      dongCo.phanh();
      if (nowMs - mocTrangThaiMs >= TG_PHANH_SAU_XOAY) {
        traVePID(error, nowMs);
        chayPID(error, dt, tocDoPIDHienTai(nhieuADC1));
      }
      break;
    }

    case TT_DI_THANG_MAT_LINE: {
      if (camBien.coLine()) {
        traVePID(error, nowMs);
        chayPID(error, dt, tocDoPIDHienTai(nhieuADC1));
      } else if (nowMs - mocTrangThaiMs >= TG_DI_THANG_VACH_DUT) {
        camBien.datVaKhoaDiemNho(NHO_PHAI);
        trangThai = TT_XOAY_TIM_LINE;
        mocTrangThaiMs = nowMs;
        xoayCompaTheoNho();
      } else {
        leftMotor = rightMotor = baseSpeed;
        dongCo.chay(leftMotor, rightMotor);
      }
      break;
    }

    case TT_PHANH_MAT_LINE: {
      dongCo.phanh();
      if (nowMs - mocTrangThaiMs >= TG_PHANH_MAT_LINE) {
        trangThai = TT_XOAY_TIM_LINE;
        mocTrangThaiMs = nowMs;
        xoayCompaTheoNho();
      }
      break;
    }

    case TT_XOAY_TIM_LINE: {
      if (camBien.checkMask(0b00111100) != 0) {
        traVePID(error, nowMs);
        chayPID(error, dt, tocDoPIDHienTai(nhieuADC1));
      } else if (nowMs - mocTrangThaiMs >= TIMEOUT_TIM_LINE_MS) {
        trangThai = TT_DUNG_AN_TOAN;
        leftMotor = rightMotor = 0;
        dongCo.dung();
      } else {
        xoayCompaTheoNho();
      }
      break;
    }

    case TT_NE_VAT_CAN: {
      unsigned long dtVatCan = nowMs - mocTrangThaiMs;

      if (buocVatCan == 1) {
        dongCo.phanh();
        if (dtVatCan >= TG_DUNG_TRUOC_NE) {
          buocVatCan = 2;
          mocTrangThaiMs = nowMs;
        }
      } else if (buocVatCan == 2) {
        leftMotor  = TOC_DO_XOAY_NE;
        rightMotor = XUNG_LUI_XOAY_NE;
        dongCo.chay(leftMotor, rightMotor);
        if (dtVatCan >= TG_XOAY_90_NE) {
          buocVatCan = 3;
          mocTrangThaiMs = nowMs;
        }
      } else if (buocVatCan == 3) {
        leftMotor = rightMotor = TOC_DO_THANG_NE;
        dongCo.chay(leftMotor, rightMotor);
        if (dtVatCan >= TG_THANG_TACH_LINE) {
          buocVatCan = 4;
          mocTrangThaiMs = nowMs;
        }
      } else if (buocVatCan == 4) {
        if (dtVatCan < TG_DUNG_HAM_NE) {
          leftMotor = rightMotor = 0;
          dongCo.phanh();
        } else {
          leftMotor  = XUNG_LUI_XOAY_NE;
          rightMotor = TOC_DO_XOAY_NE;
          dongCo.chay(leftMotor, rightMotor);
          if (dtVatCan >= TG_DUNG_HAM_NE + TG_XOAY_90_NE) {
            buocVatCan = 5;
            mocTrangThaiMs = nowMs;
          }
        }
      } else if (buocVatCan == 5) {
        leftMotor = rightMotor = TOC_DO_THANG_NE;
        dongCo.chay(leftMotor, rightMotor);
        if (dtVatCan >= TG_THANG_VUOT_VC) {
          buocVatCan = 6;
          mocTrangThaiMs = nowMs;
        }
      } else if (buocVatCan == 6) {
        if (dtVatCan < TG_DUNG_HAM_NE) {
          leftMotor = rightMotor = 0;
          dongCo.phanh();
        } else {
          bool hetKhoaMu = (dtVatCan >= TG_DUNG_HAM_NE + TG_KHOA_MU_TIM_LINE);
          // Bất kỳ mắt M1..M8 nào nhận line -> bàn giao ngay cho PID xử lý
          if (hetKhoaMu && camBien.coLine()) {
            hoanTatNeVatCanVePID(error, nowMs);
            chayPID(error, dt, tocDoPIDHienTai(nhieuADC1));
          } else if (dtVatCan >= TG_DUNG_HAM_NE + TG_XOAY_TIM_LINE_NE) {
            buocVatCan = 7;
            mocTrangThaiMs = nowMs;
          } else {
            leftMotor  = XUNG_LUI_XOAY_NE;
            rightMotor = TOC_DO_XOAY_NE;
            dongCo.chay(leftMotor, rightMotor);
          }
        }
      } else if (buocVatCan == 7) {
        // Tiến thẳng đón vạch — bất kỳ mắt nào nhận line -> trả PID ngay
        if (camBien.coLine()) {
          hoanTatNeVatCanVePID(error, nowMs);
          chayPID(error, dt, tocDoPIDHienTai(nhieuADC1));
        } else if (dtVatCan >= TIMEOUT_TIM_LINE_NE_MS) {
          buocVatCan = 0;
          trangThai = TT_DUNG_AN_TOAN;
          leftMotor = rightMotor = 0;
          dongCo.dung();
        } else {
          leftMotor = rightMotor = TOC_DO_THANG_NE;
          dongCo.chay(leftMotor, rightMotor);
        }
      }
      break;
    }

    case TT_DUNG_AN_TOAN: {
      dongCo.dung();
      break;
    }
  }

#if BAT_LOG_SERIAL
  static unsigned long lastLogMs = 0;
  if (nowMs - lastLogMs >= 100) {
    lastLogMs = nowMs;
    Serial.print(F("TT:")); Serial.print((int)trangThai);
    Serial.print(F(" KC:")); Serial.print(khoangCachHienTai, 1);
    Serial.print(F(" Mask:")); Serial.print(camBien.layMask(), BIN);
    Serial.print(F(" Err:")); Serial.print(error);
    Serial.print(F(" Nho:")); Serial.print(camBien.layDiemNho());
    Serial.print(F(" L:")); Serial.print(leftMotor);
    Serial.print(F(" R:")); Serial.println(rightMotor);
  }
#endif
}
