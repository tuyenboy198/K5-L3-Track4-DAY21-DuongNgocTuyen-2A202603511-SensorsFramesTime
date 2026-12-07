# Stretch (bài làm thêm)

Họ tên: Dương Ngọc Tuyên · MSHV: 2A202603511

| Mã | Trạng thái | Mã nguồn | Minh chứng |
|---|---|---|---|
| ST1 nuScenes-mini | **Không làm**: cần tải bộ dữ liệu nuScenes v1.0-mini (đăng ký tài khoản, giấy phép CC BY-NC-SA) và cài thêm `nuscenes-devkit`, không có trong môi trường lab | `stretch/nuscenes_project.py` (giữ nguyên khung) | — |
| ST2 τ bằng cross-correlation | Đã làm | `stretch/xcorr_offset.py` | `results/stretch_ST2.json`, `results/stretch_ST2.png` |
| ST3 độ phủ bàn cờ | Đã làm | `stretch/calib_coverage.py` | `results/stretch_ST3.json`, `results/stretch_ST3.png` |

Chạy lại: `python stretch/xcorr_offset.py` và `python stretch/calib_coverage.py` (khoảng 2 phút, 20 lần thử).

## ST2 · Ước lượng τ bằng cross-correlation yaw rate (không dùng camera)

**Cách làm.**
1. Với mỗi vòng quét LiDAR, lấy các điểm tường (label 0), đưa sang {B} bằng ᴮT_L đã sửa (`results/calib_corrected.json`), fit đường thẳng bằng PCA. Tường cố định trong {W} và song song trục x của {W}, nên hướng tường trong {B} là α = −ψ (mod π). Từ đó suy ra yaw ψ_L của robot (unwrap với chu kỳ π), gắn với thời điểm thô t_raw = scan_stamp + trung bình t_rel của các điểm tường (chưa trừ τ).
2. Yaw rate LiDAR ω_L,k = Δψ_L / Δt_raw giữa hai vòng liên tiếp.
3. Yaw rate odom trên đúng các khoảng đó nhưng dời đi s: ω_O,k(s) = [ψ_O(t_raw,k+1 − s) − ψ_O(t_raw,k − s)] / Δt_raw. Vì điểm LiDAR thật được đo lúc scan_stamp − τ + t_rel, hai chuỗi khớp nhau khi s = τ.
4. Quét s từ −50 đến 250 ms (bước 1 ms, rồi mịn 0,1 ms) trên cửa sổ [S3.t0 − 1 s, S3.t1 + 1 s] = [16,35; 21,65] s, chọn s cho hệ số tương quan lớn nhất.

**Kết quả trên log của tôi** (`results/stretch_ST2.json`):

| Phương pháp | τ (ms) |
|---|---|
| `estimate_tau` (camera ↔ LiDAR, CP5) | 130,5 |
| Cross-correlation yaw rate odom ↔ LiDAR (ST2) | 128,3 |
| Chênh lệch | −2,2 |

Hệ số tương quan cực đại 0,9928 trên 45 khoảng. Tôi kiểm chứng thuật toán (không chỉnh tham số theo đáp án) trên hai log công khai: P1 cho 112,2 ms (đáp án 100 ms, lệch +12,2 ms), P2 cho 79,7 ms (đáp án 80 ms). Như vậy độ chính xác cỡ 2–12 ms, kém hơn `estimate_tau` (sai 0,0 ms trên P1/P2 khi chấm thử).

**Vì sao cách này chỉ dùng được khi robot quay.** Thông tin thời gian nằm hoàn toàn ở chỗ yaw rate **thay đổi**: trong hình `results/stretch_ST2.png` (trái), hai chuỗi chỉ lệch nhau rõ ở sườn tăng tốc độ quay quanh t ≈ 17,1–17,4 s (và sườn giảm ở cuối log). Trong lúc quay đều 90°/s, dời s không làm đổi yaw rate; khi đứng yên (S0) hay chạy thẳng (S1, S2) yaw rate ≈ 0 ở cả hai nguồn nên chỉ còn nhiễu. Hình phải: đường tương quan của cửa sổ S1 (chạy thẳng) dao động ngẫu nhiên trong khoảng −0,3…0,4, không có cực đại ở τ, còn cửa sổ quanh S3 có cực đại tại 128,3 ms. Ngoài ra, đường tương quan quanh S3 khá thoải (0,88 ở −50 ms, 0,99 ở 128 ms) vì chỉ có hai sườn chuyển tiếp, mỗi sườn vài vòng quét — đó là lý do kết quả nhạy với nhiễu (P1 lệch 12 ms). Muốn tốt hơn cần log có nhiều lần đổi tốc độ quay (quay trái/phải xen kẽ, tốc độ thay đổi liên tục).

**Nguồn sai số.** (a) Hướng tường fit trên cả vòng quét bị méo khi quay (9° mỗi vòng), nên ψ_L không đúng tại đúng thời điểm trung bình t_rel; trong hình trái, ω_L lệch khỏi 90°/s quanh t ≈ 19,3–20,6 s khi phần tường nhìn thấy thay đổi. (b) Yaw rate LiDAR chỉ có 10 Hz. Ưu điểm: không cần camera, không phụ thuộc K và ᴮT_C, và gần như không phụ thuộc lệch xoay θ của LiDAR (θ chỉ cộng một hằng số vào ψ_L, bị triệt tiêu khi lấy hiệu).

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng

**Cách làm.** Mô phỏng hiệu chuẩn camera bằng bàn cờ 9×6 góc (ô 5 cm). Camera thật: 1280×720, fx = fy = 800, (cx, cy) = (640, 360), méo xuyên tâm k1 = −0,12 (dùng `starter.camera.distort`), nhiễu phát hiện góc 0,3 px. Hai kịch bản, mỗi kịch bản 12 ảnh:
- **center**: bàn cờ chỉ ở vùng giữa ảnh, gần song song mặt ảnh (nghiêng ≤ 5°), cách 2,4–2,6 m;
- **full**: bàn cờ phủ cả ảnh tới các góc, nghiêng tới 40°, cách 0,8–2,0 m.

Ước lượng (fx, fy, cx, cy, k1) và pose từng ảnh bằng Levenberg–Marquardt viết bằng numpy (Jacobian số); f khởi tạo lệch ±5–10 %, pose khởi tạo bằng pose thật cộng nhiễu (thay cho bước khởi tạo bằng homography của Zhang). Lặp 20 lần với seed khác nhau. Đánh giá thêm trên 6 ảnh kiểm tra độc lập phủ đều toàn ảnh (giữ tham số trong cố định, chỉ tối ưu lại pose).

**Kết quả** (`results/stretch_ST3.json`, trung vị trên 20 lần thử):

| Kịch bản | RMS tái chiếu trên ảnh hiệu chuẩn (px) | RMS trên ảnh kiểm tra phủ đều (px) | \|Δf\| (px) | \|Δf\| (%) | \|Δk1\| | Lệch tâm ảnh (px) | σ_f ước lượng (px) |
|---|---|---|---|---|---|---|---|
| center | 0,408 | 0,633 | 81,9 (max 434,3) | 10,2 | 0,0438 | 19,3 | 100,2 |
| full | 0,408 | 0,416 | 2,9 (max 6,4) | 0,36 | 0,0010 | 4,2 | 3,9 |

**Nhận xét.**
- RMS tái chiếu trên chính ảnh hiệu chuẩn **như nhau** ở hai kịch bản (0,408 px ≈ 0,3·√2, đúng bằng mức nhiễu), nhưng sai số f khác nhau gần 30 lần (81,9 so với 2,9 px). RMS thấp chỉ nói mô hình khớp được dữ liệu đã dùng để fit, không nói tham số đúng (hình `results/stretch_ST3.png`, trái: các điểm đỏ RMS ~0,40–0,43 px nhưng |Δf| từ 3 đến 434 px).
- Lý do: khi bàn cờ song song mặt ảnh, nhân f và khoảng cách Z cùng một hệ số cho cùng một ảnh (u = f·X/Z), nên f và Z không tách được; σ_f ước lượng từ ma trận hiệp phương sai lên tới ~100 px. Bàn cờ nghiêng tạo ra phối cảnh (độ sâu thay đổi trong ảnh), phá vỡ sự nhập nhằng này. Ở vùng giữa ảnh, r² nhỏ nên k1 hầu như không quan sát được (sai 0,044 so với thật −0,12) và tâm ảnh lệch ~19 px.
- Ngay cả RMS trên ảnh kiểm tra cũng chỉ tăng nhẹ (0,63 px) vì khi tối ưu lại pose, sai f lại được bù bằng sai Z. Muốn phát hiện sai f cần phép kiểm có thước đo mét (ví dụ khoảng cách đã biết, hoặc phép chiếu LiDAR lên ảnh như CP4) và ảnh phủ tới các góc.
- Liên hệ với lab: ở CP4, RMS tái chiếu sau sửa còn 0,032 px — chỉ có ý nghĩa vì có các cọc ở nhiều khoảng cách (5,7–29,7 m); nếu mọi cọc ở cùng khoảng cách thì lệch xoay và lệch tịnh tiến cũng không tách được (giống f và Z ở đây).
