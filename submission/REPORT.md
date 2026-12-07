# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

Họ tên: Dương Ngọc Tuyên · MSHV: 2A202603511

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số lắp đặt LiDAR (extrinsics ᴮT_L sai): LiDAR bị xoay lệch một góc nhỏ quanh trục đứng và/hoặc dịch ngang so với giá trị trong calib. Robot đứng yên nên thời gian không gây lệch; chỉ còn hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Độ lệch thời gian τ: timestamp của LiDAR trễ hơn thời điểm đo thật, nên khi ghép với pose/ảnh ta dùng sai vị trí robot; cọc bị đẩy theo hướng chạy một đoạn ≈ v·τ. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: Δu ≈ f·d/Z, giảm theo 1/Z (cọc gần lệch nhiều, cọc xa gần như không). Lệch xoay θ cho Δu ≈ f·tanθ gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do thời gian τ: độ dịch ≈ v·τ, tỉ lệ thuận với vận tốc (0,75 m/s chỉ còn khoảng một nửa so với 1,5 m/s); đứng yên thì bằng 0. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ 90°/s): khi quay, một sai số thời gian nhỏ làm cọc ở mọi khoảng cách quét ngang ảnh rất nhanh (≈ f·ω·τ px), nên cost theo τ có đáy nhọn nhất. S0 không đo được τ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry bánh xe): sai số chỉ tăng tuyến tính theo quãng đường; IMU tích phân hai lần nên trôi theo t²; giữ mẫu GNSS cuối thì sai cả quãng đường đã đi (~45 m). |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,00 (chu kỳ trung vị 33,33 ms, jitter p95 0,60 ms) | 2 khoảng: t = 3,240 s dài 0,067 s; t = 9,907 s dài 0,067 s (mỗi chỗ mất 1 khung) | — |
| LiDAR | 10,00 (chu kỳ 100,01 ms) | không có | 97,0 |
| odom | 100,0 | không có | 9,8 |
| GNSS | 10,0 | 1 khoảng: t = 11,95 s dài 3,10 s (đi dưới mái che) | 2052,0 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 29,83, encoder 0,37, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc kế có bias b không đổi. Tích phân lần 1 cho sai số vận tốc b·t (tăng tuyến tính), tích phân lần 2 cho sai số vị trí ½·b·t² — gấp đôi thời gian thì sai số gấp 4 (test `dead_reckon` kiểm p(60 s)/p(30 s) = 4). Trên log của tôi: 29,83 m sau 30 s ứng với bias ≈ 2·29,83/30² ≈ 0,066 m/s². Encoder chỉ sai theo hệ số tỉ lệ bánh xe nên sai số tăng tuyến tính theo quãng đường (0,37 m / 45 m ≈ 0,8 %). Giữ mẫu GNSS cuối thì sai đúng bằng quãng đường đã đi (45 m). Tương tự, gyro có bias −0,00743 rad/s khi đứng yên (`drift.gyro_bias_est_rad_s`), tích phân 60 s sẽ trôi −25,5° yaw.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 16–23 px theo u (RMS 18,5 px), dv < 0,15 px | Sai extrinsics ᴮT_L: LiDAR lắp lệch xoay quanh trục đứng **và** lệch ngang (kind = "both") | Đoạn S0 (đứng yên, τ không gây lệch). So Δu ở cọc gần và cọc xa, fit du = a + b/Z (`fig_cp4_du_vs_Z.png`): phần không đổi a là lệch xoay, phần b/Z là lệch tịnh tiến. Cọc #1 (Z = 5,7 m) du = −22,96 px; cọc #5 (Z = 29,7 m) du = −16,03 px → có cả hai thành phần: a = −14,37 px, b = −49,08 px·m | θ = −1,027°, d = −5,36 cm (classify sơ bộ: −1,029°, −6,14 cm; d sơ bộ lệch vì bỏ qua 0,3 m giữa camera và LiDAR); RMS tái chiếu trước/sau khi sửa: 18,52 / 0,032 px | Quét lưới (θ, d) cực tiểu RMS pixel trên S0, ghi ᴮT_L_mới = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)), giữ ᴮT_C | Tệp calib: `T_B_L` trong `calib.json` → `results/calib_corrected.json` (không sửa code, không sửa driver) |
| Khi chạy: lệch 0,196 m ở 1,5 m/s và 0,097 m ở 0,75 m/s (theo hướng chạy, khi dùng τ = 0); S3 quay: RMS 216,6 px | Độ lệch thời gian τ của LiDAR: driver gắn `scan_stamp` trễ hơn thời điểm đo thật, nên pipeline lấy pose robot ở thời điểm sai | So độ dịch ở 1,5 m/s và 0,75 m/s: tỉ số 2,03 ≈ tỉ số vận tốc 2,00 → lệch ∝ v, tức là lệch thời gian chứ không phải hình học. So đường cost theo τ ở S0 và S3 (`fig_cp5_cost.png`): S0 phẳng (0,82–0,94 px trên toàn dải) nên không phải do hình học; S3 có đáy nhọn tại 130 ms | τ = 130,5 ms; độ dịch ở S1/S2 = 0,196 / 0,097 m (ratio 2,03; suy ra τ_S1 = 130,4 ms, τ_S2 = 128,8 ms); sau khi bù τ: độ dịch còn 0,00004 / −0,0011 m, RMS S1/S2/S3 = 0,92 / 1,19 / 0,90 px | Ghép LiDAR với pose/ảnh theo t_point = scan_stamp − τ + t_rel, nội suy pose tại đúng thời điểm đó; deskew từng vòng quét | Driver gắn timestamp (trừ τ ngay tại nguồn, hoặc dùng timestamp phần cứng/PTP); trong pipeline: bước nội suy pose dùng t_point đã bù τ, ghép camera theo `t_meas` (B4) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Số đo chỉ so điểm LiDAR với pixel camera, tức là chỉ phụ thuộc tích ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Nếu cả ᴮT_L và ᴮT_C cùng bị nhân thêm một phép biến đổi G bên trái (G·ᴮT_L, G·ᴮT_C — tức là cả hai cảm biến cùng lệch so với đế), thì (G·ᴮT_C)⁻¹·G·ᴮT_L = ᶜT_L không đổi: mọi pixel giữ nguyên. Vậy có vô số cặp (ᴮT_L, ᴮT_C) cho cùng dữ liệu. Muốn tách được cần một tham chiếu gắn với {B} (ví dụ odometry khi quay/chạy để hiệu chuẩn hand-eye, hoặc mốc đo trên thân xe). Vì vậy lab quy ước giữ ᴮT_C, sửa ᴮT_L.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Cost đo độ lệch pixel khi lấy pose ở thời điểm sai một lượng Δτ; độ lệch này ≈ (chuyển động của robot trong Δτ) chiếu lên ảnh. S0 đứng yên: pose không đổi theo thời gian nên `curves.S0` nằm ngang 0,82–0,94 px trên toàn dải −50…250 ms, chỉ còn nhiễu → không đo được τ. S2 (0,75 m/s, thẳng): robot đã đi qua các cọc gần, các cọc còn lại ở xa (7–20 m) và gần trục quang; tiến thẳng chủ yếu đẩy cọc dọc theo tia nhìn (đổi Z) nên Δu rất nhỏ: `curves.S2` chỉ đi từ 1,83 px (τ = −50) xuống ~1,16 px gần 110–130 ms rồi lên 1,50 px (τ = 250) — đáy rất thoải, khó định vị cực tiểu. S1 (1,5 m/s, cọc gần hơn) dốc hơn: 12,58 px ở τ = 0, 0,92 px ở 130 ms. S3 quay 90°/s: quay làm mọi cọc trượt ngang ảnh ≈ f·ω·Δτ ≈ 800·1,57·Δτ px bất kể khoảng cách, nên `curves.S3` = 216,6 px ở τ = 0, 1,26 px ở 130 ms và tăng vọt hai bên → đáy nhọn, quyết định gần như toàn bộ cực tiểu τ = 130,5 ms.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Từ log đứng yên tìm được extrinsics hình học giữa LiDAR và camera (θ, d — ở đây θ = −1,027°, d = −5,36 cm, RMS còn 0,03 px), cùng bias gyro/IMU khi đứng yên. Không tìm được τ (đường S0 phẳng), không kiểm được deskew, và không tách được lỗi ᴮT_L với ᴮT_C. Muốn hiệu chuẩn lại sau va chạm, log cần: (a) đoạn đứng yên đủ dài trước các cọc ở nhiều khoảng cách (gần và xa, để tách xoay với tịnh tiến); (b) đoạn quay tại chỗ (hoặc quay cả hai chiều) để đo τ chính xác; (c) đoạn chạy thẳng ở ít nhất hai vận tốc khác nhau để kiểm lại τ qua tỉ lệ độ dịch ∝ v; nếu muốn tách ᴮT_L với ᴮT_C, thêm đoạn chuyển động có quay để hiệu chuẩn mỗi cảm biến với odometry.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 145,75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 15,25 ms. Giải thích kết quả: khi chưa sửa ᴮT_L, cọc LiDAR đã lệch sẵn ~16–23 px theo u. Ở S3 robot quay với ω = 90°/s, nên một lệch xoay θ trông giống hệt một lệch thời gian Δτ = θ/ω ≈ 1,03°/(90°/s) ≈ 11,4 ms; phần lệch tịnh tiến d thêm vài ms nữa. Bộ ước lượng τ bù lệch hình học bằng cách dịch τ, nên τ theo calib ban đầu lệch +15,25 ms so với τ theo calib đã sửa (130,5 ms). Bài học: phải sửa extrinsics (CP4, trên S0) **trước**, rồi mới ước lượng τ; nếu không, sai số hình học "rò" sang τ.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)"; (720, 400) cho (0,45; −0,3) thay vì (0,1; 0,05) | Lấy cx từ `K[1, 2]` và cy từ `K[0, 2]` (đảo vị trí). Với ảnh vuông cx = cy nên test ảnh vuông không phát hiện được | `x = (u − K[0, 2]) / K[0, 0]`, `y = (v − K[1, 2]) / K[1, 1]` |
| B2 `frames.chain` | `test_chain_order_b2`: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)" | Vòng lặp nhân `out = T @ out` nên kết quả là C @ B @ A (ngược thứ tự). Phép nhân ma trận không giao hoán | `out = out @ T`, để chain(A, B, C) = A @ B @ C |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)"; kết quả (10; 1; −0,5) | Hàng thứ hai ghi y_B = +x_C thay vì −x_C; ma trận có định thức −1 (phép phản xạ, không phải phép xoay) | Hàng 2 = `[-1, 0, 0]`; kiểm lại det = +1 |
| B4 `timing.camera_time` | `test_camera_time_b4`: "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)"; trả [1,03; 2,03] thay vì [1,0; 2,0] | Trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì `t_meas` (giữa phơi sáng). Ghép theo `t_recv` làm τ ước lượng lệch thêm đúng độ trễ truyền 30 ms | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Dự đoán: sai extrinsics ᴮT_L. Ở S0 đứng yên lệch 16–23 px, sau khi chỉ sửa ᴮT_L (θ = −1,027°, d = −5,36 cm) RMS giảm từ 18,52 px xuống 0,032 px, và đường cost S0 phẳng theo τ (0,82–0,94 px) → lệch đứng yên hoàn toàn do hình học. Tôi chỉ đoán chung "xoay và/hoặc dịch"; số đo cho thấy có **cả hai** (kind = "both"), và dấu âm: LiDAR quay theo chiều kim đồng hồ ~1° và lệch sang phải ~5,4 cm.
2. **Đúng.** Dự đoán: độ lệch thời gian τ. τ = 130,5 ms; với τ = 0 cọc bị đẩy 0,196 m theo hướng chạy ở 1,5 m/s ≈ v·τ = 1,5·0,1305 = 0,196 m; bù τ xong độ dịch còn < 1,1 mm.
3. **Đúng.** Dự đoán: lệch tịnh tiến ∝ 1/Z, lệch xoay không đổi. Fit du = a + b/Z cho a = −14,37 px (phần hằng số, θ) và b = −49,08 px·m (phần 1/Z, d); cọc gần (5,7 m) lệch −22,96 px, cọc xa (29,7 m) lệch −16,03 px, tiến dần về a.
4. **Đúng.** Dự đoán: lệch thời gian ∝ v. Độ dịch 0,196 m ở 1,50 m/s và 0,097 m ở 0,75 m/s, tỉ số 2,03 ≈ 2,00; hai đoạn cho τ suy ra 130,4 ms và 128,8 ms, khớp nhau.
5. **Đúng.** Dự đoán: S3. `curves.S3` đi từ 216,6 px (τ = 0) xuống 1,26 px tại 130 ms, đáy nhọn nhất; S1 đáy vừa; S2 gần như phẳng (1,16–1,83 px). Điều tôi chưa đoán trước: S2 thoải hơn hẳn S1 không chỉ vì chậm gấp đôi mà còn vì lúc đó robot đã qua các cọc gần, các cọc còn lại xa và gần trục quang nên chuyển động tiến thẳng gần như không làm đổi u.
6. **Đúng.** Dự đoán: encoder. Sai số sau 30 s: encoder 0,37 m < IMU 29,83 m < giữ GNSS cuối 45,00 m. Lấy trung bình IMU và encoder còn tệ hơn (15,10 m), vì IMU trôi theo t² kéo kết quả đi xa.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1412 / 0,0164 m (`results/cp5_deskew.json`, đoạn S3, trung vị trên 32 vòng quét).

Deskew sửa được gì, không sửa được gì: deskew đưa mọi điểm của **một** vòng quét về cùng hệ {B} tại thời điểm bắt đầu vòng (t0 = scan_stamp − τ), dùng pose nội suy tại thời điểm đo của từng điểm. Nó sửa được méo do robot chuyển động/quay trong 100 ms của vòng quét (ở S3 quay 90°/s, trong một vòng robot quay 9°, làm tường bị cong/gãy; sau deskew tường thẳng lại, RMS giảm ~8,6 lần). Deskew không sửa được: (a) sai extrinsics ᴮT_L (lệch hình học vẫn còn nguyên); (b) sai τ — deskew phụ thuộc τ, nếu τ sai thì pose dùng để bù cũng sai; (c) độ lệch giữa các vòng quét với nhau hay giữa LiDAR với camera (cần ghép theo thời gian ở bước nội suy); (d) sai số của chính odometry và vật thể tự chuyển động (người đi bộ) trong vòng quét; (e) nhiễu đo của LiDAR (phần RMS 1,6 cm còn lại).

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? (1) Odometry được coi là pose chuẩn (nhiễu 2 mm, 0,03°); trên robot thật odometry trượt bánh và trôi, nên τ và deskew sẽ kém chính xác hơn, nhất là khi quay tại chỗ (S3 lại là đoạn trượt bánh nhiều nhất). (2) Điểm LiDAR đã được phân đoạn sẵn và cọc là trụ biết bán kính; thực tế phải tự phân đoạn và fit, nhiễu tâm cọc lớn hơn, có thể lấy sai điểm. (3) τ được giả định là hằng số; driver thật có jitter và τ có thể trôi theo tải CPU, nên cần ước lượng định kỳ. (4) Sai số lắp đặt chỉ có yaw và lệch ngang y; thực tế có cả pitch, roll, lệch x, z, và méo ống kính (ở đây `dist` = 0), nên quét lưới 2 chiều không đủ, cần tối ưu 6 bậc tự do. (5) Camera dùng phát hiện cọc hoàn hảo đã cho sẵn, trục quang song song mặt đất, mặt đất phẳng; detector thật có sai số vài pixel, làm RMS sau sửa không thể xuống 0,03 px. (6) Vật thể đứng yên; người đi bộ thật tự chuyển động nên không thể dùng làm mốc hiệu chuẩn thời gian. Kết luận định tính (lệch đứng yên = hình học, lệch ∝ v = thời gian, quay đo τ tốt nhất, phải sửa calib trước khi đo τ) vẫn đúng, nhưng các con số cụ thể chỉ đúng cho log mô phỏng của MSHV 2A202603511.
