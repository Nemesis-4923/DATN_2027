# Con lắc ngược trên xe đẩy – So sánh PID và LQR

**Cart–Inverted Pendulum: Design, Fabrication and Comparison of PID and LQR Controllers**

Đồ án tốt nghiệp kỹ sư – Đại học Bách khoa Hà Nội (HUST)
Thời gian thực hiện: 10/2026 – 02/2027

![Status](https://img.shields.io/badge/status-in%20progress-orange)
![Platform](https://img.shields.io/badge/MCU-Arduino%20Mega%202560-blue)
![Control](https://img.shields.io/badge/control-PID%20%7C%20LQR-green)
![License](https://img.shields.io/badge/license-MIT-lightgrey)

<!-- Thay bằng ảnh mô hình thật khi hoàn thiện -->
<!-- ![Mô hình hoàn chỉnh](docs/images/system_overview.jpg) -->

---

## 1. Giới thiệu

Dự án thiết kế, chế tạo một hệ **con lắc ngược trên xe đẩy** (cart–inverted pendulum) và triển khai hai bộ điều khiển trên phần cứng thật:

- **PID hai vòng** (vòng góc con lắc + vòng vị trí xe)
- **LQR** (phản hồi trạng thái tối ưu)

Hai bộ điều khiển được so sánh **dưới cùng điều kiện**: cùng chu kỳ lấy mẫu, cùng cách ước lượng vận tốc, cùng giới hạn điện áp.

### Phạm vi

| Hạng mục | Nội dung |
|---|---|
| Bài toán | Giữ cân bằng (balancing). Con lắc được đặt tay gần thẳng đứng rồi thả |
| Yêu cầu | Giữ cân bằng ổn định; phục hồi về vị trí thẳng đứng sau tác động nhẹ; xe nằm trong giới hạn hành trình |
| Ngoài phạm vi hiện tại | Swing-up, điều khiển phi tuyến, bộ quan sát/Kalman (hướng phát triển) |

---

## 2. Cấu trúc hệ thống

```
           ┌──────────────┐   x, θ    ┌──────────────────┐
           │  2 encoder   │──────────▶│   Vi điều khiển   │
           │  quang tăng  │           │  (PID hoặc LQR)  │
           │  dần         │           └────────┬─────────┘
           └──────▲───────┘                    │ PWM, DIR
                  │                            ▼
┌─────────────────┴──────┐  dây đai  ┌──────────────────┐
│ Xe + con lắc trên ray  │◀──────────│ Driver cầu H +   │
│ (trục Ø8, SCS8UU)      │   GT2     │ động cơ DC hộp số│
└────────────────────────┘           └──────────────────┘
```

### 2.1 Cơ khí

| Cụm | Thiết kế | Trạng thái |
|---|---|---|
| Khung đế | Nhôm định hình 2020, 740 × 160 × 100 mm; ghép bằng ke L + T-nut M5 + vít M5×10, **không khoan/taro** | Đã mua, đang lắp |
| Dẫn hướng | 2 trục Ø8 + gối SK08 + con trượt SCS8UU | Con trượt đã có; chiều dài trục đang chốt (600/700 mm) |
| Truyền động | Puli GT2 + dây đai | Số răng puli chờ chốt cùng động cơ |
| Con lắc | Thanh thép Ø6, dài 400 mm, 87,2 g | Đã có |
| Chi tiết in 3D | Tấm xe (gantry), giá động cơ, giá encoder, khối gá pivot (FDM) | Đang thiết kế |

CAD: Autodesk Fusion (xem thư mục `cad/`).

### 2.2 Điện – điều khiển

| Khối | Thiết bị | Trạng thái |
|---|---|---|
| Encoder góc con lắc | Encoder quang có trục E6B2-CWZ6C, 2000 P/R, NPN cực thu hở, gắn trên trục pivot | Đã chốt |
| Encoder vị trí xe | Encoder quang 600 P/R (E6B2-CWZ6C 600 P/R; dự phòng LPD3806-600), puli GT2 gắn trực tiếp trên trục encoder | Đang chốt |
| Động cơ | Động cơ DC + hộp số | Đang chọn |
| Driver | Driver cầu H (PWM) | Đang chọn |
| Vi điều khiển | Arduino Mega 2560 (dự kiến) | Đang chốt |
| Nguồn | 12 V hoặc 24 V cho động cơ; 5 V riêng cho encoder | Đang chốt |

### 2.3 Sơ đồ chân (dự kiến)

| Tín hiệu | Chân Arduino Mega | Ghi chú |
|---|---|---|
| Encoder góc A/B | D2, D3 | Ngắt ngoài; kéo lên 2,2–4,7 kΩ về 5 V |
| Encoder vị trí A/B | D18, D19 | Ngắt ngoài; để dành D20, D21 cho I²C |
| PWM / DIR động cơ | _chờ chốt driver_ | |

---

## 3. Mô hình và phương pháp điều khiển

### 3.1 Mô hình đối tượng

Biến trạng thái: vị trí xe $x$, góc con lắc $\theta$ (so với phương thẳng đứng) và đạo hàm của chúng.

$$
\mathbf{x} = \begin{bmatrix} x & \dot{x} & \theta & \dot{\theta} \end{bmatrix}^T,\qquad
\dot{\mathbf{x}} = A\mathbf{x} + Bu
$$

Đầu vào điều khiển là **điện áp động cơ** $V$; lực kéo xe được mô hình hóa:

$$
F = \alpha V - \beta \dot{x}
$$

với $\alpha, \beta$ phụ thuộc thông số động cơ, hộp số và bán kính puli (bỏ qua điện cảm cuộn dây – giả định, kiểm chứng ở bước nhận dạng).

### 3.2 Thông số đã đo / tính

| Đại lượng | Ký hiệu | Giá trị | Nguồn |
|---|---|---|---|
| Chiều dài thanh | $L$ | 400 mm | Đo |
| Khối lượng thanh | $m$ | 87,2 g | Đo |
| Khoảng cách trục quay → trọng tâm | $l_c$ | 0,200 m | Tính ($s_0 = 0$) |
| Mômen quán tính quanh trục quay | $I_p$ | 4,65 × 10⁻³ kg·m² | Tính |
| Cực không ổn định (trục cố định) | $p$ | 6,07 rad/s | Tính |
| Hằng số thời gian mất ổn định | $\tau = 1/p$ | ≈ 165 ms | Tính |
| Khối lượng xe (giá trị thiết kế) | $M$ | 0,50 kg | Ước lượng – thay bằng số cân thực tế |
| Ma sát xe, ma sát pivot | $b$, $T_{ms}$ | — | Đo sau khi lắp |

### 3.3 Bộ điều khiển

| | PID hai vòng | LQR |
|---|---|---|
| Cấu trúc | Vòng góc $\theta$ + vòng vị trí $x$, dạng song song | $u = -K\mathbf{x}$, $K$ từ bài toán tối ưu toàn phương |
| Chỉnh định | Theo mô phỏng rồi tinh chỉnh trên phần cứng | Chọn $Q$, $R$ (khởi đầu theo quy tắc Bryson) |
| Triển khai số | Rời rạc hóa với chu kỳ $T_s$ | Rời rạc hóa mô hình (ZOH) rồi giải LQR rời rạc |

Hàm mục tiêu LQR:

$$
J = \sum_{k=0}^{\infty} \left( \mathbf{x}_k^T Q \mathbf{x}_k + u_k^T R u_k \right)
$$

**Ước lượng trạng thái (chung cho cả hai):** $x$, $\theta$ đo trực tiếp bằng encoder; $\dot{x}$, $\dot{\theta}$ lấy bằng vi phân số + lọc thông thấp.

**Bảo vệ:** ngắt khi $|\theta|$ vượt ngưỡng, giới hạn mềm hành trình, watchdog, công tắc hành trình và đệm cao su cuối ray.

---

## 4. Cấu trúc thư mục

```
.
├── firmware/          # Mã nguồn vi điều khiển (Arduino)
│   ├── pid/           # Bộ điều khiển PID hai vòng
│   ├── lqr/           # Bộ điều khiển LQR
│   └── tests/         # Sketch kiểm tra encoder, động cơ, nguồn
├── matlab/            # Mô hình Simulink, thiết kế PID/LQR, mô phỏng so sánh
├── cad/               # File CAD (Fusion), bản vẽ, STL chi tiết in 3D
├── data/              # Dữ liệu thực nghiệm (CSV) và script xử lý
├── docs/              # Ảnh, sơ đồ đấu dây, datasheet, báo cáo
└── README.md
```

---

## 5. Bắt đầu

### Yêu cầu phần mềm

- Arduino IDE 2.x
- Thư viện [Encoder](https://github.com/PaulStoffregen/Encoder) (Paul Stoffregen)
- MATLAB/Simulink (Control System Toolbox)

### Chạy mô phỏng

```matlab
cd matlab
% mở và chạy script thiết kế bộ điều khiển
```

### Nạp firmware

1. Lắp phần cứng và đấu dây theo mục 2.3.
2. Chạy các sketch trong `firmware/tests/` để kiểm tra encoder và động cơ.
3. Nạp `firmware/pid/` hoặc `firmware/lqr/`.
4. Đưa xe về giữa ray (homing), đặt con lắc gần thẳng đứng rồi thả.

> ⚠️ Luôn để sẵn công tắc ngắt nguồn động cơ khi thử nghiệm. Xe có thể tăng tốc đột ngột khi bộ điều khiển mất ổn định.

---

## 6. Tiến độ

- [x] Phân tích mô hình cũ (Đồ án thiết kế II) và lập yêu cầu hệ thống
- [x] Mô hình MATLAB/Simulink ban đầu
- [x] Thiết kế và mua khung nhôm 2020
- [x] Chốt encoder góc con lắc
- [x] Chọn động cơ, driver, puli; chốt vi điều khiển và nguồn
- [x] Hoàn thiện chi tiết in 3D (gantry, pivot, giá encoder, giá động cơ)
- [x] Lắp ráp cơ khí và điện
- [ ] Kiểm định phần cứng, nhận dạng tham số mô hình
- [ ] Thiết kế và mô phỏng PID, LQR
- [ ] Triển khai thực nghiệm, cân bằng được trên mô hình thật
- [ ] So sánh PID và LQR theo kịch bản thử nghiệm

---

## 7. Kết quả

_Cập nhật sau khi có dữ liệu thực nghiệm: đồ thị đáp ứng góc và vị trí, bảng so sánh chỉ tiêu (dao động góc, hành trình xe, khả năng phục hồi sau nhiễu, điện áp điều khiển)._

---

## 8. Tài liệu tham khảo

- Messner, W., Tilbury, D. – *Control Tutorials for MATLAB and Simulink (CTMS)*: Inverted Pendulum.
- Åström, K. J., Murray, R. M. – *Feedback Systems: An Introduction for Scientists and Engineers*, 2nd ed., Princeton University Press, 2021.
- Åström, K. J., Hägglund, T. – *Advanced PID Control*, ISA, 2006.
- Anderson, B. D. O., Moore, J. B. – *Optimal Control: Linear Quadratic Methods*, Dover, 2007.
- Open-Source Inverted Pendulum (Hackster.io) – tham khảo cấu hình khung 2020 + trục Ø8.

---

## 9. Tác giả

**Đạt** – Sinh viên Đại học Bách khoa Hà Nội
Giảng viên hướng dẫn: _[tên GVHD]_

## Giấy phép

Phát hành theo giấy phép [MIT](LICENSE).
