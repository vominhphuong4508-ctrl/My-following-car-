# Hướng Dẫn Điều Chỉnh Thông Số `xeloline_v2` (Bản Hợp Nhất)

Tài liệu này hướng dẫn cách chỉnh thông số thực tế trên xe `16 x 16 cm`, khối lượng `<= 700 g`, sử dụng 8 quang trở, driver `TB6612` và siêu âm `HC-SR04`.

> **Mẹo debug trước khi chạy:** Đổi `#define BAT_LOG_SERIAL 1` ở [xeloline_v2.ino](xeloline_v2.ino#L7) để xem trạng thái `TT`, khoảng cách `KC`, mẫu `Mask`, sai số `Err`, biến nhớ `Nho` và xung motor `L/R` qua Serial Monitor (`115200` baud). Khi chạy thi đấu nhớ trả về `0`.

---

## 1. Thứ tự tinh chỉnh chuẩn trên sa bàn (5 bước)

### Bước 1 — Kiểm tra chiều quay & độ cân 2 bánh (`dong_co.h`)
Chỉnh trong [dong_co.h](dong_co.h#L16-L19):

| Biến | Mặc định | Cách chỉnh thực tế |
| :--- | :---: | :--- |
| `daoChieuTrai` / `daoChieuPhai` | `false` | Bánh nào quay ngược chiều tiến thì đổi thành `true` (không cần rút đổi dây motor). |
| `heSoTrai` / `heSoPhai` | `1.0f` | Nếu 2 bánh cùng tốc độ PWM mà xe bị rít/lệch nhẹ 1 bên, giảm bên khỏe xuống `0.90f..0.97f` hoặc tăng nhẹ bên yếu. |

### Bước 2 — Kiểm tra Calibrate & ngưỡng cảm biến (`cambien_quangtro.h`)
Chỉnh trong [cambien_quangtro.h](cambien_quangtro.h#L8):

* Khi vừa cấp nguồn, quét đều cả 8 mắt qua **vạch đen** và **nền trắng** trong `5 giây` (nên giữ `calibrate(5000)` ở [xeloline_v2.ino](xeloline_v2.ino#L173)).
* Nếu Serial hiện `[CANH BAO: MAT LOI / LONG DAY!]`, kiểm tra lại dây cắm hoặc biến trở của mắt đó ngay trước khi chạy.
* **`TI_LE_NGUONG = 0.35f`:**
  * Nền trắng hơi tối / bóng đèn gắt làm mắt nhận nhầm đen -> **giảm** xuống `0.25f..0.30f`.
  * Mắt bắt vạch đen kém (đứt nét trên Serial `Mask`) -> **tăng** lên `0.40f..0.48f`.

---

## 2. Chỉnh thông số PID & tốc độ (`[CHỈNH TAY 1]`)
Vị trí: [xeloline_v2.ino](xeloline_v2.ino#L15-L23)

| Thông số | Mặc định | Tác dụng & quy tắc chỉnh |
| :--- | :---: | :--- |
| `baseSpeed` | `170` | Tốc độ nền đường thẳng / sóng sin / ziczac. Tăng dần khi xe đã bám êm; nếu test ban đầu bị văng hãy hạ tạm xuống `130..145`. |
| `TOC_DO_TACH_NHANH` | `145` | Tự hạ tốc độ khi tách nhánh cong (Tổ Ong Chữ Y, 5 Vòng Tròn Olympic). Xe văng ở tiếp điểm vòng tròn -> giảm `120..130`; bám chắc -> tăng `150..160`. |
| `Kp` | `0.045f` | Độ gắt bẻ lái theo độ lệch. Ôm cua cong không kịp -> **tăng** mỗi bước `+0.005f..+0.01f`. Xe rung lắc liên tục dù `Kd` lớn -> **giảm** `-0.005f`. |
| `Kd` | `0.28f` | Lực hãm quán tính chống lắc đuôi (tính theo `dt` mili-giây). Xe lắc trái–phải trên đường thẳng/sóng sin -> **tăng** `+0.05f`; phản ứng lái bị ì/giật cục -> **giảm**. |
| `Ki` | `0.00f` | Giữ `0.00f` khi chạy tốc độ cao. Chỉ tăng rất nhỏ (`0.0001f`) nếu xe bị lệch cố định 1 phía; đã có `GIOI_HAN_TICH_PHAN = 5000.0f` chống tràn. |

---

## 3. Chỉnh thông số giao cắt 90° / Chữ T / Ngã tư (`[CHỈNH TAY 2]`)
Vị trí: [xeloline_v2.ino](xeloline_v2.ino#L25-L35)

> **Quan trọng với khung `16 x 16 cm` (`<= 700 g`):** `TG_VOT_QUA` dùng để đưa **trục bánh xe** từ vị trí sau thanh cảm biến lên đúng đỉnh góc trước khi xoay.

| Thông số | Mặc định | Triệu chứng & cách chỉnh |
| :--- | :---: | :--- |
| `TOC_DO_VOT_QUA` | `140` | Tốc độ pha tiến vào đỉnh góc. Giảm xuống `115..125` nếu xe nặng trớn bị trượt quá góc. |
| `TG_QUET_GIAO_DIEM` | `45 ms` | Chỉ tích lũy `maskTichLuy` trong `45 ms` đầu lúc thanh cảm biến cắt ngang ngã rẽ. **Không nên tăng quá `60 ms`** tránh quét dính vạch khác phía xa. |
| `TG_VOT_QUA` | `155 ms` | Chỉnh từng bước **±15 ms**:<br>• Xoay xong thân xe nằm **lệch vào trong góc** (chưa tới đỉnh đã xoay) -> **Tăng** `+15 ms`.<br>• Xoay xong thân xe **vọt lố ra ngoài góc** -> **Giảm** `-15 ms`. |
| `TOC_DO_XOAY` / `XUNG_LUI` | `95` / `-55` | Tốc độ 2 bánh xoay compa. Nếu bánh trụ lùi yếu hoặc xoay chậm -> tăng lực âm `XUNG_LUI` (`-60`); xoay quá gắt trượt bánh -> giảm xuống `-40..-45`. |
| `TG_KHOA_MU_XOAY` | `80 ms` | Khóa mù xoay góc 90° thường. Nếu vừa bắt đầu xoay đã dừng ngay trên vạch cũ -> **tăng** lên `100..110 ms`. |
| `TG_KHOA_MU_EP_RE` | `145 ms` | Khóa mù khi rẽ Phải tại nút `├` / `+` (còn vạch thẳng phía trước). Xe dừng xoay quá sớm ngay trên vạch thẳng cũ -> **tăng** `+20 ms`; xoay lố qua hẳn vạch Phải -> **giảm** `-15 ms`. |
| `TG_PHANH_SAU_XOAY` | `25 ms` | Short Brake triệt đà xoay ngay khi `M4/M5` bắt trúng tâm. Thoát cua 90° đầu xe còn văng qua phía đối diện -> **tăng** `30..40 ms`. |
| `COOLDOWN_CUA` | `50 ms` | Khóa nhận diện góc mới sau khi thoát cua. Hai góc rất sát bị bỏ lọt góc 2 -> **giảm** `35..40 ms`; góc 1 bị kích hoạt 2 lần -> **tăng** `70..80 ms`. |
| `COOLDOWN_DI_THANG` | `35 ms` | Khóa ngắn sau khi vọt qua nhánh rồi đi thẳng tiếp. Chỉnh tương tự `COOLDOWN_CUA`. |

---

## 4. Chỉnh thông số cứu mất line (`[CHỈNH TAY 3]`)
Vị trí: [xeloline_v2.ino](xeloline_v2.ino#L37-L41)

| Thông số | Mặc định | Cách chỉnh |
| :--- | :---: | :--- |
| `TG_LOC_MAT_LINE` | `15 ms` | Lọc chớp trắng do nhiễu/mép băng keo. Tăng `20..25 ms` nếu hay nhảy cứu line nhầm trên đường thẳng. |
| `TG_PHANH_MAT_LINE` | `50 ms` | Phanh ngắn trước khi xoay tìm line khi biến nhớ là Trái/Phải (`±3500`). |
| `TG_DI_THANG_VACH_DUT` | `180 ms` | Khi biến nhớ `0` (Giữa), chạy thẳng tối đa `180 ms` để băng qua khe vạch đứt trước khi quay Phải tìm line. |
| `TIMEOUT_TIM_LINE_MS` | `1200 ms` | Quá thời gian không thấy vạch thì tự ngắt motor (`TT_DUNG_AN_TOAN`). |

---

## 5. Chỉnh thông số siêu âm & né vật cản (`[CHỈNH TAY 4]` & `sieu_am.h`)
Vị trí: [xeloline_v2.ino](xeloline_v2.ino#L43-L61) và [sieu_am.h](sieu_am.h#L14)

| Thông số | Mặc định | Cách chỉnh theo thực tế sa bàn |
| :--- | :---: | :--- |
| `KHOANG_CACH_VAT_CAN` | `11.0f cm` | Khoảng cách kích hoạt né (xác nhận 2 lần liên tiếp). Xe phanh sát quá chạm gạch -> **tăng** `13..15 cm`; né quá sớm -> **giảm** `9..10 cm`. |
| `KHOANG_CACH_CANH_BAO` | `15.0f cm` | Luôn lớn hơn `KHOANG_CACH_VAT_CAN` khoảng `4..5 cm` để rút chu kỳ quét về `25 ms` kịp phanh. |
| `CHU_KY_QUET_CHAM` / `NHANH` | `140` / `25 ms` | Quét thưa `140 ms` giảm nhiễu `ECHO` lên `ADC1`. Không nên đặt `CHU_KY_QUET_CHAM` dưới `80 ms`. |
| `TG_DUNG_TRUOC_NE` | `200 ms` | Phanh hãm quán tính ở B1 trước khi xoay Phải né gạch. |
| `TG_XOAY_90_NE` | `1100 ms` | Thời gian xoay đúng `90°` ở B2 (Phải) và B4 (Trái) với tốc độ `TOC_DO_XOAY_NE = 100`, `XUNG_LUI_XOAY_NE = -45`. |
| `TG_THANG_TACH_LINE` | `800 ms` | B3: khoảng hở ngang tránh hông vật cản. Chạm cạnh bên gạch -> **tăng**; đi vòng quá rộng -> **giảm**. |
| `TG_THANG_VUOT_VC` | `3000 ms` | B5: chiều dài đi ngang qua vật cản ở `TOC_DO_THANG_NE = 100`. Chỉnh trực tiếp theo kích thước viên gạch thi đấu. |
| `TG_XOAY_TIM_LINE_NE` | `880 ms` | B6: xoay Trái tối đa `~4/5` góc `90°` để quay đầu đón line trước khi chuyển sang B7 chạy thẳng vào vạch. |
| `TG_KHOA_MU_TIM_LINE` | `200 ms` | Khóa mù đầu B6 để tránh bắt nhầm lại vạch cũ lúc mới bắt đầu xoay. |
| `TIMEOUT_TIM_LINE_NE_MS` | `3000 ms` | B7: chạy thẳng quá 3s không thấy line -> tự ngắt motor an toàn. |
