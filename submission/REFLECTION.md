# Tự đánh giá (Reflection)

Họ tên: Dương Ngọc Tuyên · MSHV: 2A202603511

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (mô hình Claude Opus 5.5, Anthropic) | Đọc đề (README, GUIDE, CHECKPOINTS, docs/), viết 21 TODO trong `starter/`, tìm và sửa 4 lỗi cài sẵn B1–B4 dựa trên thông báo của test, chạy `run.py check`, `run.py all`, `evaluate.py`, soạn nháp báo cáo từ số trong `results/`, và viết phần stretch ST2, ST3 (`stretch/`, `submission/STRETCH.md`). Không đưa `tests/fixtures/` hay log của người khác cho AI để lấy đáp án; chỉ dùng log của MSHV 2A202603511. | Không thấy gợi ý sai về kết quả số: mọi test công khai qua, chấm thử 70/70. Điểm phải cân nhắc: docstring yêu cầu `project_center_at_camera_time` dùng `interp_pose` (ném `ExtrapolationError` khi ngoài khoảng odom). Nếu để lỗi lan ra, `tau_cost` trên S0 (bắt đầu ở 0,2 s) với τ lớn sẽ truy vấn pose trước khi odom bắt đầu và làm hỏng cả lượt quét τ. Bản nộp lọc các điểm ngoài khoảng odom và trả NaN cho riêng các điểm đó (`tau_cost` đã bỏ qua NaN), còn `interp_pose` vẫn ném lỗi đúng hợp đồng. Ngoài ra, lần chạy `gen-data` đầu tiên bị lỗi `UnicodeEncodeError` do console Windows dùng cp1252; sửa bằng biến môi trường `PYTHONIOENCODING=utf-8`, không đụng vào tệp bị khoá. |

Một kết quả tự kiểm chứng: τ = 130,5 ms tìm bằng đường cost pixel (`estimate_tau`) được kiểm lại bằng một phép đo **độc lập** trong hệ {W}: với τ = 0, cọc đứng yên bị dời 0,196 m ở S1 (1,50 m/s) và 0,097 m ở S2 (0,75 m/s). Chia cho vận tốc cho τ = 130,4 ms và 128,8 ms, khớp với 130,5 ms; tỉ số độ dời 2,03 ≈ tỉ số vận tốc 2,00. Khi đưa τ = 130,5 ms vào, độ dời còn 0,00004 m và −0,0011 m. Tương tự, θ và d của CP4 được kiểm bằng RMS tái chiếu giảm từ 18,52 px xuống 0,032 px, và trên log công khai P1/P2 sai số so với đáp án là |Δθ| ≤ 0,004°, |Δd| ≤ 0,07 cm (`evaluate.py`).

## Việc tốn nhiều thời gian nhất

Giữ đúng quy ước hệ toạ độ và thứ tự nhân ma trận trong chuỗi slide 49: {L} → {B} (ᴮT_L) → {W} (pose lúc LiDAR đo, t_point = scan_stamp − τ + t_rel) → {B} (nghịch đảo pose lúc camera chụp, `t_meas`) → {C} ((ᴮT_C)⁻¹) → pixel. Chỉ cần nhầm một chiều (ví dụ dùng Rᵀ thay vì R, hay ghép camera theo `t_recv` như lỗi B4) là τ lệch hàng chục ms. Phần thứ hai là giải thích đường cost: vì sao S2 gần như phẳng còn S1 thì không — phải nhìn vị trí robot so với các cọc mới thấy ở S2 các cọc còn lại đều xa và gần trục quang, nên chạy thẳng hầu như không làm đổi u.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Đo τ của LiDAR (và độ trễ camera `t_recv − t_meas`) bằng một đoạn quay tại chỗ trước mặt vài mốc đứng yên, **sau khi** đã hiệu chuẩn extrinsics ở trạng thái đứng yên. Trên log này, nếu bỏ qua bước sửa extrinsics thì τ lệch thêm 15,25 ms (145,75 so với 130,5 ms) vì lệch xoay θ ≈ 1° trông giống lệch thời gian θ/ω khi robot quay. Trên robot thật tôi cũng sẽ kiểm xem driver gắn timestamp ở đầu, giữa hay cuối vòng quét, và odometry có bị trượt bánh khi quay tại chỗ không.
