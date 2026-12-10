# Báo cáo Day 24 · Robot

- **Họ tên:** Dương Ngọc Tuyên · **MSSV:** 2A202603511 · **Nhánh chính:** Robot
- **Môi trường:** Python 3.12.10, NumPy 2.5.5, pytest 9.2.0 (venv trong `src/robot/.venv`, Windows 11).
- **Commit khi chạy thí nghiệm:** `4a4051f` (HEAD của starter, lời giải trong working tree có fingerprint `solution_sha = 3f0e0bc35f9f`, xem cột `solution_sha` trong `results/runs.csv`).
- **Commit chẩn đoán trước reveal:** `be6b48f` (`docs: record diagnosis before reveal`, 2026-12-10 11:40:43 +07:00), chứa `robot_lab/solution.py`, `results.json` (đã có `diagnose`, chưa có `reveal`) và `results/`.
- **Mốc thời gian (từ `results.json`):** predict A 11:27:27 → predict B 11:30:22 → predict C 11:33:53 → lượt `all` (A 11:36:45, B 11:40:11, C 11:40:25) → diagnose 11:40:36 → reveal 11:40:57.
- **Tệp kết quả:** `src/robot/results.json`, `src/robot/results/A.csv`, `B.csv`, `C.csv`, `runs.csv`.
- **Verifier:** `python verify.py --mssv 2A202603511 --rerun` → **56/56 PASS**, không có `FAIL` hay `WARN` (chi tiết ở mục cuối).

Chỉ số tổng hợp mà verifier dùng (eval, cấu hình đã chốt trên tuning; lấy giá trị **xấu nhất** trên 4 seed eval, riêng độ đúng chẩn đoán lấy trung bình):

| Chỉ số | Kết quả | Ngưỡng | Đạt |
|---|---:|---:|:---:|
| ATE (m, max) | 0.0555 | ≤ 0.093 | ✓ |
| NEES trong dải 95 % (min) | 0.497 | ≥ 0.211 | ✓ |
| NIS trong dải 95 % (min) | 0.941 | ≥ 0.743 | ✓ |
| FDE CV (m, max) | 1.860 | ≤ 2.248 | ✓ |
| HOTA (min) | 0.303 | ≥ 0.204 | ✓ |
| IDF1 (min) | 0.339 | ≥ 0.207 | ✓ |
| Độ đúng chẩn đoán | 1.00 (4/4) | ≥ 0.40 | ✓ |
| Trễ phát hiện (s, max) | 10.61 | ≤ 19.477 | ✓ |
| Báo giả (lần/phút, max) | 1.92 | ≤ 4.006 | ✓ |

## Tóm tắt lời giải

| TODO | Cách làm chính |
|---|---|
| 1 `ekf_predict` | Mô hình Euler, Jacobian F theo trạng thái và G theo (Δs, Δθ), P' = FPFᵀ + GQGᵀ, wrap hướng về [−π, π), đối xứng hoá P. |
| 2 `beacon_update` | Range–bearing, wrap innovation bearing, K = PHᵀS⁻¹ bằng `solve`, cập nhật dạng Joseph; báo lỗi khi beacon trùng pose. NIS/NEES dùng đủ hiệp phương sai (NEES wrap sai số hướng). |
| 3 `fuse_gyro` | Tích phân hình thang trên [t−dt, t] với hai đầu nội suy tuyến tính; mỗi giá trị được biểu diễn là tổ hợp tuyến tính các mẫu gyro, gộp trọng số theo mẫu rồi mới tính phương sai `var·Σwₖ²`. |
| 4 `interpolate_pose`, `estimate_time_offset` | Nội suy vị trí tuyến tính, hướng theo cung ngắn, kẹp ngoài miền. Offset: quét 21 giá trị τ ∈ [0; 0,2] s (bước 10 ms), chạy lại EKF chỉ với odometry + beacon trước giây 18, chọn τ có NIS trung bình nhỏ nhất. |
| 5 `gate_and_associate` | Cổng χ² (≤ 9,21) rồi Hungarian trên ma trận mở rộng n × (m + n): mỗi hàng có dummy riêng chi phí 0, mỗi cặp hợp lệ được thưởng M lớn hơn tổng mọi chi phí hợp lệ ⇒ tối đa số cặp trước, rồi tối thiểu tổng NIS. |
| 6 Dự đoán | CV, CTRV dạng đóng (dùng (1 − cos a)/ω = 2 sin²(a/2)/ω cho ổn định số, ω → 0 trùng CV), static; ω hồi quy tuyến tính trên góc vận tốc đã unwrap trong 2 s cuối của track, bỏ mẫu tốc độ < 0,1 m/s. Miss khi FDE > 0,5 m. |
| 7 Chẩn đoán | Whiteness: tự tương quan chuẩn hoá theo từng kênh, dải ±1,96/√N, FAIL khi ≥ 20 % lag vượt dải. CUSUM một phía `g ← max(0, g + s − ν)`. `diagnose`: xem mục C. |
| Bonus | `ci_heading` (CI vô hướng, w* ở biên, nội suy cung ngắn), `retrodict` (khôi phục moment cũ từ F, Q rồi cập nhật trực tiếp bằng hiệp phương sai chéo F·P_cũ·Hᵀ), `cusum_delay`. Cả 3 test bonus PASS. |

## A · Offset thời gian

**Dự đoán (ghi lúc 11:27:27, trước mọi lần chạy A):** khi offset LiDAR tăng 0 → 200 ms, nearest và interpolated không bù sẽ có ATE tăng gần tuyến tính theo v·Δt (≈ 0,05 m mỗi 100 ms ở 0,5 m/s), NEES trong dải giảm mạnh vì EKF gán số đo sai thời điểm nhưng vẫn tin hiệp phương sai, đoạn rẽ nhạy hơn do ω·Δt·r; interpolated gần như trùng nearest; compensated ước lượng τ sai < 20 ms và giữ ATE phẳng nên được chọn; gyro giúp ít.

**Tiêu chí chọn:** runner chọn (mode, use_gyro) có **ATE trung bình nhỏ nhất trên 4 seed tuning × 5 offset**. Kết quả: `compensated`, `use_gyro = False`. Eval chỉ chạy cấu hình này.

Bảng `results/A.csv`, trung bình 4 seed mỗi ô (ATE tính bằng m, RMS vị trí trên cả lượt 60 s; NEES/NIS trong dải là tỉ lệ mẫu nằm trong dải χ² hai phía 95 %):

| Split | Cấu hình | Offset 0 | 0,05 s | 0,10 s | 0,15 s | 0,20 s | NEES dải (0 → 0,2 s) | NIS TB (0 → 0,2 s) |
|---|---|---:|---:|---:|---:|---:|---|---|
| tuning | nearest, không gyro | 0.0258 | 0.0376 | 0.0594 | 0.0807 | 0.1061 | 0.810 → 0.007 | 2.10 → 2.78 |
| tuning | interpolated, không gyro | 0.0264 | 0.0383 | 0.0596 | 0.0827 | 0.1062 | 0.810 → 0.007 | 2.10 → 2.77 |
| tuning | nearest, gyro | 0.0313 | 0.0432 | 0.0660 | 0.0882 | 0.1150 | 0.641 → 0.006 | 3.98 → 13.32 |
| tuning | interpolated, gyro | 0.0319 | 0.0441 | 0.0661 | 0.0903 | 0.1150 | 0.639 → 0.006 | 4.06 → 13.37 |
| tuning | compensated, gyro | 0.0322 | 0.0322 | 0.0322 | 0.0322 | 0.0325 | 0.626 → 0.636 | 4.07 → 4.06 |
| tuning | **compensated, không gyro** | **0.0268** | **0.0268** | **0.0268** | **0.0268** | **0.0269** | 0.802 → 0.811 | 2.10 → 2.10 |
| **eval** | **compensated, không gyro** | **0.0284** | **0.0287** | **0.0287** | **0.0287** | **0.0289** | 0.761 → 0.782 | 2.11 → 2.11 |

Trung bình ATE trên cả 5 offset ở tuning: nearest 0.0619 / 0.0687 m (không gyro / gyro), interpolated 0.0626 / 0.0695 m, compensated 0.0268 / 0.0323 m. Offset ước lượng trên eval lệch tối đa 10 ms so với offset thật ở mọi seed và offset (ví dụ offset 0,10 s → ước lượng 0,10 / 0,11 / 0,11 / 0,09 s). Vì dữ liệu ở mỗi offset chỉ khác nhau ở timestamp LiDAR, khi τ ước lượng bám đúng offset thì EKF thấy cùng một bài toán, nên ATE compensated gần như hằng theo offset.

**Phép tính minh hoạ.** Chọn hàng tuning `nearest`, không gyro, offset Δt = 0,10 s: ATE = 0.0594 m so với 0.0258 m khi offset 0.

- Thành phần tịnh tiến: v·Δt = 0,5 m/s × 0,10 s = **0,05 m**. Giả định robot đi thẳng ở tốc độ tối đa 0,5 m/s của `drive_command`.
- Thành phần quay: ω·Δt·r. Giả định ω = 0,4 rad/s, beacon cách r = 3 m ⇒ 0,4 × 0,10 × 3 = **0,12 m** dịch ngang tại beacon (tương đương sai bearing ω·Δt = 0,04 rad, gấp 2 lần độ lệch chuẩn bearing 0,02 rad). Ở góc cua, `drive_command` cho ω tới 1,5 rad/s (đo trên quỹ đạo thật của một seed tuning: trung vị |ω| ≈ 0, phân vị 90 % ≈ 0,24 rad/s, max 1,5 rad/s), khi đó ω·Δt·r = 0,45 m.
- Vì vậy đoạn quay nhạy hơn đoạn thẳng: cùng Δt nhưng sai lệch do quay lớn hơn và tỉ lệ với khoảng cách beacon. Trên đoạn thẳng, sai số chủ yếu là tịnh tiến dọc hướng đi.

**Đối chiếu dự đoán:**

- *Đúng:* ATE không bù tăng gần tuyến tính, khoảng 0,04 m mỗi 100 ms (0.0258 → 0.1061 m trên 0 → 0,2 s), thấp hơn một chút so với v·Δt = 0,05 m vì beacon kéo trạng thái về và robot không luôn chạy 0,5 m/s. NEES trong dải sụp từ 0.81 xuống 0.007: EKF quá tự tin. Interpolated chỉ khác nearest ≤ 0,002 m. Compensated ước lượng sai ≤ 10 ms, ATE phẳng ~0,027 m và được chọn.
- *Bất ngờ:* NIS trong dải gần như không đổi khi không bù (0.946 → 0.916, NIS trung bình 2.10 → 2.78), trong khi NEES sụp. Lý do: bộ lọc "hấp thụ" sai lệch thời gian vào trạng thái (pose bị kéo lệch về phía khớp số đo), nên innovation vẫn vừa phải nhưng sai số thật lớn. NIS một mình là phép kiểm yếu cho offset nhỏ, nên `estimate_time_offset` cần so NIS **tương đối giữa các ứng viên** thay vì kiểm NIS/dof ≈ 1.
- *Sai:* gyro không chỉ "giúp ít" mà **làm xấu** (ATE TB 0.0323 so với 0.0268 m). Theo seed (offset 0,10 s, compensated): seed sạch gần như không đổi (0.0147 → 0.0149 m) nhưng NEES dải giảm (0.938 → 0.855); seed gyro_drift xấu rõ (0.0158 → 0.0350 m, NIS TB 1.96 → 6.79). Cơ chế: `fuse_gyro` khai phương sai `var·Σw²` ≈ 3·10⁻⁸ rad² mỗi bước, nhỏ hơn odometry ~100 lần, nhưng mô hình không có trạng thái bias, nên bias tĩnh ±1 mrad/s và lỗi trôi tới 0,03 rad/s bị bộ lọc tin là đúng.
- Seed eval `4523705629897144896` có lidar_jump lúc 31,2 s: τ ước lượng trên 18 s đầu không bắt được bước nhảy +150 ms sau đó, nên ATE của seed này là 0.049–0.056 m (giá trị max 0.0555 m mà verifier dùng) và NEES dải chỉ 0.497–0.504.

## B · Quỹ đạo và quyết định

**Dự đoán (11:30:22, trước B):** CV tốt nhất với người đi đều nhưng sai lớn với người quay đều, nơi CTRV giảm FDE rõ; đi–dừng và đi ngẫu nhiên có miss rất cao ở 3 s, static cạnh tranh với đi–dừng; luật dự đoán giảm dừng thừa nhưng có thể dừng sót nhiều hơn; độ phủ 3σ gần 99,87 % cho người đi đều nhưng thấp rõ cho ba kiểu còn lại; tăng C giảm dừng sót và tăng dừng thừa.

**Chọn trên tuning:** σₐ của tracker CV có FDE (CV) trung bình nhỏ nhất trên tuning: σₐ = 0,5 / 1 / **2** / 4 → FDE 1.765 / 1.669 / **1.605** / 1.656 m (HOTA 0.160 / 0.416 / 0.479 / 0.480). Chốt **σₐ = 2,0 m/s²**. Eval với σₐ = 2: FDE (CV) TB 1.703 m, HOTA TB 0.417, IDF1 TB 0.475, MOTA TB 0.777; theo seed HOTA 0.493 / 0.500 / 0.303 / 0.371.

**Bảng eval (σₐ = 2), FDE bằng m, miss = tỉ lệ FDE > 0,5 m.** Mỗi ô là trung bình có trọng số theo số mẫu `n` của 4 seed eval. Mỗi mẫu là một người tại một thời điểm có track khớp (≤ 0,5 m).

| Kiểu người (n) | Horizon | CV FDE / miss | CTRV FDE / miss | Static FDE / miss |
|---|---:|---|---|---|
| đi đều `cv` (339) | 1 s | **0.42** / 0.26 | 0.47 / 0.36 | 1.18 / 1.00 |
| | 2 s | **0.98** / 0.63 | 1.24 / 0.75 | 2.30 / 1.00 |
| | 3 s | **1.78** / 0.83 | 2.32 / 0.90 | 3.34 / 1.00 |
| quay đều `ctrv` (437) | 1 s | 0.67 / 0.77 | **0.35** / 0.18 | 1.30 / 1.00 |
| | 2 s | 2.02 / 1.00 | **0.63** / 0.53 | 2.43 / 1.00 |
| | 3 s | 3.90 / 1.00 | **0.89** / 0.72 | 3.29 / 1.00 |
| đi–dừng `walk_stop` (317) | 1 s | **0.52** / 0.43 | 0.63 / 0.52 | 0.77 / 0.64 |
| | 2 s | **1.26** / 0.75 | 1.51 / 0.84 | 1.48 / 0.76 |
| | 3 s | 2.18 / 0.95 | 2.47 / 0.97 | **2.15** / 0.88 |
| ngẫu nhiên `random_walk` (373) | 1 s | 0.90 / 0.76 | **0.85** / 0.71 | 1.23 / 1.00 |
| | 2 s | 2.19 / 0.94 | **1.98** / 0.91 | 2.15 / 1.00 |
| | 3 s | 3.59 / 0.98 | 3.03 / 0.97 | **2.77** / 1.00 |

Tuning cho cùng xu hướng (ví dụ 3 s: CV/CTRV/static với người đi đều 1.79/2.38/3.38 m; với người quay 3.74/0.87/3.09 m).

**Nhận định về CV.** Trong điều kiện mô phỏng này (4 người, detection 10 Hz, nhiễu 6 cm, track CV σₐ = 2), CV là mô hình tốt nhất khi giả định của nó đúng (người đi đều: FDE 3 s 1.78 m so với 2.32 m của CTRV) và vẫn là lựa chọn tốt nhất hoặc gần tốt nhất ở horizon 1–2 s cho người đi–dừng. CV thất bại khi chuyển động có cấu trúc quay: với người quay đều, FDE 3 s của CV là 3.90 m, gấp 4,4 lần CTRV (0.89 m), sai số tăng nhanh hơn tuyến tính theo horizon (0.67 → 2.02 → 3.90 m) vì độ lệch hướng tích luỹ. Ở horizon 3 s, người đi–dừng và đi ngẫu nhiên khiến mọi mô hình miss ≥ 88 %. Khi đó static lại có FDE thấp nhất (2.15 và 2.77 m) vì nó không ngoại suy theo vận tốc có thể sắp đổi. Điều này khớp nhận định trong [bài đọc](../../docs/READING.md) dẫn Schöller và cộng sự (2019): CV là baseline rất mạnh cho người đi bộ trên dữ liệu thật, nơi phần lớn quỹ đạo gần thẳng trong vài giây. Nhưng world Robot cố ý có 3/4 kiểu không phải vận tốc đều, nên ưu thế của CV chỉ đúng với người đi đều và horizon ngắn. Kết luận "CV đủ tốt" phụ thuộc phân bố kiểu chuyển động và horizon. CTRV chỉ thắng khi ω ước lượng được ổn định (người quay đều). Với người ngẫu nhiên, CTRV chỉ hơn CV một chút (3.03 so với 3.59 m ở 3 s).

**Luật dừng (eval, 4 seed, n = 1792 mẫu người × thời điểm, 35 mẫu nguy hiểm thật trong 2 s).** Mẫu **thiếu track** (326/1792 = 18,2 %) được xử lý bảo thủ theo `stop_metrics`: luôn dừng. Mẫu đó tính là dừng thừa nếu không nguy hiểm và không bao giờ là dừng sót, nên số dừng thừa dưới đây đã gồm phần do thiếu track.

| C (m) | Luật | Dừng sót | Dừng thừa | Nguy hiểm | Thiếu track | n |
|---:|---|---:|---:|---:|---:|---:|
| 0,1 | worst_case (vₕ = 1,6 m/s, Sₚ = 1,59 m) | 12 | 402 | 35 | 326 | 1792 |
| 0,1 | predictive (CV + 3σ) | 14 | 380 | 35 | 326 | 1792 |
| 1,2 | worst_case (Sₚ = 2,69 m) | 1 | 545 | 35 | 326 | 1792 |
| 1,2 | predictive | 4 | 501 | 35 | 326 | 1792 |

Tuning (n = 1792, nguy hiểm 26, thiếu track 266): C = 0,1: worst 11 sót / 385 thừa, predictive 12 / 338. C = 1,2: worst 4 / 549, predictive 5 / 490.

**Độ phủ 3σ một phía** (sai số dự đoán CV ở τ = 0,65 s chiếu lên đường nối robot–người, so với 3σ cùng phương): eval `cv_right` (người đi đều) **98,82 %** (n = 339), `cv_wrong` (ba kiểu còn lại) **98,94 %** (n = 1127). Tuning 97,87 % (n = 328) và 98,08 % (n = 1198). Cả hai nhóm **thấp hơn mức Gauss lý thuyết 99,87 %**, tức khoảng 1–2 % mẫu có người tiến về robot xa hơn biên 3σ.

**Phân tích rủi ro.** Luật dự đoán đổi khoảng 22 lần dừng thừa (402 → 380, −5 %) lấy thêm 2 lần dừng sót (12 → 14) ở C = 0,1. Ở C = 1,2, nó bớt 44 lần dừng thừa và thêm 3 lần dừng sót. Trong an toàn người–robot, một lần dừng sót đắt hơn nhiều lần dừng thừa, nên mức tiết kiệm can thiệp này không đáng nếu không có thêm biên an toàn. Tăng C từ 0,1 lên 1,2 m (vùng quét ngang theo ISO 13855 §9.3) giảm dừng sót 3,5–12 lần (14 → 4 và 12 → 1) nhưng tăng dừng thừa khoảng 32–36 % (380 → 501 và 402 → 545). Ngay cả worst_case với C = 1,2 vẫn còn 1 lần dừng sót trên eval. Nguyên nhân là người khớp sai track (ID switch: 51 lần trên eval) và quỹ đạo thật lệch khỏi CV. Độ phủ thực nghiệm < 99,87 % cho thấy 3σ từ hiệp phương sai tracker **không** đủ cho mức rủi ro thiết kế: phân bố sai số có đuôi dày do người đổi hướng, dừng đột ngột và track lỗi. Hai luật chỉ là bản rút gọn để dạy học, không phải chứng nhận an toàn.

**Đối chiếu dự đoán B:** đúng ở thứ hạng mô hình theo kiểu chuyển động, miss cao ở 3 s, static cạnh tranh với đi–dừng (thậm chí tốt nhất ở 3 s), luật dự đoán ít dừng thừa nhưng sót nhiều hơn, tác động của C. **Sai** ở độ phủ: tôi dự đoán `cv_wrong` thấp rõ hơn `cv_right`, nhưng thực tế hai nhóm gần bằng nhau (98,94 % so với 98,82 %). Lý do: horizon τ = 0,65 s ngắn nên sai mô hình chưa kịp lớn, σₐ = 2 làm hiệp phương sai đủ rộng, và phép kiểm một phía chỉ phạt sai số theo hướng người tiến lại gần.

## C · Chẩn đoán

**Dự đoán (11:33:53, trước C):** CUSUM theo từng kênh residual báo sớm hơn NIS cửa sổ. lidar_jump được CUSUM báo < 1 s qua khoảng cách timestamp. wheel_slip gần như không làm tăng NIS beacon nên NIS cửa sổ bỏ sót, còn CUSUM trên residual tốc độ bánh xe báo sau vài giây. gyro_drift tăng dần nên cả hai báo muộn 8–15 s, CUSUM sớm hơn một chút. h = 5 trễ hơn h = 4 một chút và ít báo giả hơn. Báo giả trên tuning < 1 lần/phút.

**Thiết kế `diagnose`** (chỉ dùng residual quan sát, không đọc nhãn):

1. Mức nền từng kênh: median/MAD trên 10 s đầu (tối đa 1/3 lượt), bỏ các mẫu khởi động bằng đúng 0 (chưa đủ dây cung 1 s). Sàn thang đo theo đơn vị vật lý: 1 mm/s cho bánh xe, 0,1 mrad/s cho gyro, 1 ms cho thời gian.
2. Khi khảo sát trên seed tuning (gồm cả 2 seed nhiễu phụ, không dùng eval), tôi thấy residual gyro tự tương quan mạnh (ρ₁ ≈ 0,89) vì là trung bình trên cửa sổ 1 s chồng lấn. Độ lệch chuẩn dài hạn vì vậy lớn gấp ~3,7 lần độ lệch chuẩn từng mẫu, và CUSUM từng mẫu sẽ báo giả liên tục. Residual bánh xe gần trắng (ρ₁ ≈ 0,12). Vì thế mỗi kênh bánh xe/gyro được lấy trung bình trượt 10 mẫu (= dây cung 1 s), chuẩn hoá lại bằng MAD của chính trung bình trượt trên baseline (thang đo đã gồm tự tương quan), rồi tích luỹ CUSUM với bước chia 10, để mỗi khối 1 s đóng góp một đơn vị, ν = 0,5. Kênh thời gian là xung, dùng từng mẫu.
3. Kênh gyro dùng `min(residual gyro, NIS beacon)` đã chuẩn hoá. Lý do: gyro trôi làm sai hướng tích luỹ giữa các lần cập nhật nên NIS cũng tăng, còn các dao động ngẫu nhiên của residual gyro thì không. Trên 3 lượt sạch của tuning, chỉ dùng residual gyro cho 2/3 lượt báo giả. Khi thêm điều kiện NIS, báo giả còn 0 và độ trễ gyro gần như không đổi.
4. Phân loại: chọn sự kiện báo động có đỉnh `g/h` lớn nhất. Onset là thời điểm bắt đầu đợt báo động đó (thời điểm báo, không phải thời điểm lỗi thật). Phương pháp `window`: báo khi NIS trung bình 20 mẫu > h (NIS 2 bậc tự do, kỳ vọng 2), định vị cảm biến bằng thống kê CUSUM tích luỹ của từng kênh tại thời điểm báo.

**So sánh trên tuning** (`results/C.csv`, cùng 4 seed, lỗi công khai onset 25 s; trễ bằng giây; báo giả tính bằng lần/phút trước onset):

| Seed tuning (lỗi) | window h=4 | window h=5 | **cusum h=4** | cusum h=5 |
|---|---|---|---|---|
| …7509 (none) | đúng, 0 báo giả | đúng, 0 | đúng, 0 | đúng, 0 |
| …6137 (wheel_slip) | **không phát hiện**, `delay_censored`, trễ 35,0 | không phát hiện, 35,0 | **4,30** | 4,70 |
| …6476 (gyro_drift) | 10,79 | 11,99 | **9,19** | 9,79 |
| …9383 (lidar_jump) | 2,75 | 2,75 | **0,15** | 0,15 |
| Đúng / báo giả / loss TB | 3/4, 0, 19,64 | 3/4, 0, 19,94 | **4/4, 0, 3,41** | 4/4, 0, 3,66 |

Runner chọn **cusum, h = 4** theo loss trung bình nhỏ nhất (loss = trễ + 30·sai + 10·báo giả).

**Eval với cấu hình đã chốt** (chẩn đoán ghi lúc 11:40:36 trong commit `be6b48f`, reveal lúc 11:40:57):

| Seed eval | Chẩn đoán (trước reveal) | Ground truth (sau reveal) | Đúng | Trễ (s) | Báo giả/phút |
|---|---|---|:---:|---:|---:|
| 16286475051702847654 | wheel_slip @ 34,91 s | wheel_slip @ 31,05 s, ×1,118 | ✓ | 3,86 | 0 |
| 4488780988951942899 | wheel_slip @ 34,09 s | wheel_slip @ 30,81 s, ×1,125 | ✓ | 3,28 | 0 |
| 4523705629897144896 | lidar_jump @ 31,34 s | lidar_jump @ 31,17 s, +0,15 s | ✓ | 0,17 | 1,92 |
| 16156517822926670211 | gyro_drift @ 33,01 s | gyro_drift @ 22,40 s | ✓ | 10,61 | 0 |

Độ đúng 4/4. Trễ max 10,61 s. Không lượt nào bị `delay_censored`. Một báo giả ở seed `4523705629897144896`: kênh bánh xe báo lúc 19,79 s, trước bước nhảy LiDAR 31,17 s (1 sự kiện / (31,17 s / 60) = 1,92 lần/phút). Chẩn đoán cuối vẫn đúng vì đỉnh `g/h` của kênh thời gian lớn hơn nhiều.

**Đối chiếu dự đoán C:** đúng ở cả 5 điểm trên tuning. CUSUM báo sớm hơn window ở mọi lỗi (lidar 0,15 so với 2,75 s, gyro 9,19 so với 10,79 s). Window bỏ sót wheel_slip hoàn toàn vì beacon liên tục kéo vị trí về nên NIS không tăng. gyro_drift muộn ~9–12 s. h = 5 làm trễ thêm 0–1,2 s. Báo giả tuning = 0. Điểm dự đoán chưa trọn là báo giả trên eval: có 1 báo giả ở kênh bánh xe (1,92 lần/phút), nghĩa là ngưỡng h = 4 chọn trên tuning chưa loại hết dao động ngẫu nhiên của residual bánh xe (4 seed tuning là quá ít để ước lượng tỉ lệ báo giả). Độ trễ gyro (≈ 9–11 s) bị chặn dưới bởi độ dốc: bias chỉ đạt 0,015 rad/s ≈ 1σ residual 1 s sau khoảng 10 s ramp.

## Giới hạn và tái lập

**Giới hạn và điều kiện áp dụng:**

- Mọi kết quả là **mô phỏng 2D** (world NumPy), 4 seed tuning + 4 seed eval. Beacon biết trước vị trí, nhiễu Gauss, lỗi được nén để xuất hiện trong 60 s. Không suy ra cho robot thật.
- `estimate_time_offset` giả định offset hằng và chỉ dùng 18 s đầu. Bước nhảy timestamp sau đó không được bù (seed lidar_jump trên eval: ATE 0,056 m, NEES dải 0,50). Cần ước lượng offset trực tuyến hoặc reset khi `diagnose` báo lidar_jump.
- Fuse gyro không có trạng thái bias nên tự tin quá mức (TN A). Kết luận "không dùng gyro" chỉ đúng cho mô hình nhiễu này.
- `diagnose` giả định 10 s đầu sạch để lấy mức nền, mỗi lượt có tối đa một lỗi, và nhận dạng gyro_drift nhờ NIS beacon, nên sẽ kém khi ít beacon nhìn thấy. Các tham số ν = 0,5, khối 10 mẫu, cửa sổ ω 2 s là lựa chọn thiết kế, khảo sát trên seed tuning (gồm seed nhiễu phụ 1, 2), không trên eval.
- Luật dừng và khoảng cách bảo vệ là bản rút gọn để dạy học. Độ phủ 3σ thực nghiệm (98,8–98,9 %) thấp hơn 99,87 %.
- Số mẫu nhỏ: 35 tình huống nguy hiểm trên eval, nên chênh lệch 1–3 lần dừng sót chưa có ý nghĩa thống kê.

**Tái lập:**

```bash
cd src/robot
python -m venv .venv && .venv/Scripts/python.exe -m pip install -r requirements.txt   # Windows
set PYTHONUTF8=1        # console Windows cần UTF-8 để in tiếng Việt
python -m pytest -q tests                       # 56 passed, 1 skipped (test so khớp TRACK4_SIM)
python verify.py --mssv 2A202603511 --rerun
```

`results/runs.csv` giữ cả dòng lỗi đầu tiên: lệnh `check` lỗi do console Windows mặc định không mã hoá được tiếng Việt (`'charmap' codec`). Lệnh này chạy lại thành công với `PYTHONUTF8=1`, không ảnh hưởng kết quả.

**Kết quả verifier (`--rerun`, sau reveal):** 56/56 mục PASS. Các mục gồm danh tính/seed, dự đoán A/B/C trước khi chạy, chọn trên tuning, CSV khớp JSON, commit chẩn đoán trước reveal, reveal khớp ground truth, 9 ngưỡng (không `WARN`), pytest, chạy lại A/B/C và diagnose khớp dung sai 1e-4.

**Bằng chứng bonus:**

- `ci_heading`: hai heading 179° và −179° cùng phương sai 0,04 → θ = −π (đúng cung ngắn qua ±π), phương sai 0,04, không giả định độc lập. Với phương sai 0,01 và 0,04 → chọn nguồn chính xác hơn (θ = 0,1, phương sai 0,01), vì det P_CI tuyến tính phân thức theo w nên cực tiểu nằm ở biên.
- `retrodict`: test so với phát lại (replay) số đo trễ trên mô hình tuyến tính khớp tới 1e-10 cả trạng thái và hiệp phương sai. Công thức K = F·P_cũ·Hᵀ·S⁻¹, P_mới = P − K·S·Kᵀ.
- `cusum_delay(slopes, seed=0)` (residual chuẩn hoá, lỗi trôi tuyến tính từ 10 s, 10 Hz, 120 s, ν = 0,5, h = 4,5, dùng chung nhiễu): độ dốc 0,01 / 0,02 / 0,03 / 0,05 / 0,1 / 0,2 σ/s → trễ 34,3 / 25,9 / 14,7 / 7,4 / 7,0 / 2,1 s. Trễ giảm đơn điệu theo độ dốc: với lỗi trôi tuyến tính, CUSUM chỉ bắt đầu tích luỹ khi slope·Δt vượt ν, nên dốc nhỏ phải chờ lâu. Với seed nhiễu này có 1 báo giả trước onset ở mọi độ dốc (cùng nhiễu), phù hợp ARL₀ hữu hạn của CUSUM (ν = 0,5, h = 4,5) ở 10 Hz. Đây là cùng hiện tượng khiến bản chẩn đoán thật phải chuẩn hoá theo khối 1 s.

**Dùng AI:** Tôi dùng Claude Code (Anthropic) để hỗ trợ viết mã các TODO/bonus, khảo sát tín hiệu chẩn đoán trên seed tuning, chạy quy trình CLI và soạn báo cáo. Trong lúc phát triển, có các lượt chạy thử nhanh trên seed tuning (không chạm eval) trước khi ghi `predict`. Vì vậy một số dự đoán đã có định hướng từ các lần chạy thử đó, và tôi giữ nguyên các điểm dự đoán sai để đối chiếu. Mọi số liệu trong báo cáo trích từ `results.json`/CSV do CLI sinh. Tôi chịu trách nhiệm giải thích lời giải và kết quả.
