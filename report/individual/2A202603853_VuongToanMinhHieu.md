# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Vương Toàn Minh Hiếu
- MSSV: 2A202603853
- Repo: https://github.com/HieuVuong145/K5-L3-Track4-DAY25-VuongToanMinhHieu-2A202603853-AV

Mọi số đo thực nghiệm trong báo cáo được lấy trực tiếp từ `src/av/results.json` và `src/av/results/*.csv` do code nộp sinh ra. Mọi kết quả đều là kết quả **mô phỏng** trong AI20K-AV-SIM (với hàng đợi trễ actuator bọc ngoài qua `av_lab/delay.py`, không phải tính năng của AV-SIM gốc), không suy ra cho xe thật.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | 3/3 bãi đỗ sẽ có đường hợp lệ với độ cong <= 0.40 1/m và xe bám tới đích không va chạm, vì plan_parking tự hạ biên làm phồng khi lối đi hẹp, fillet bán kính 3 m giữ độ cong quanh 0.33 1/m, và biên an toàn 0.3 m đủ bù cho việc bán kính quay tối thiểu của xe (~4.57 m) lớn hơn bán kính bo góc 3 m ở tốc độ thấp 1.5 m/s. | 3/3 bãi có đường hợp lệ và đạt ngưỡng độ cong ≤ 0,40 1/m (`max_curvature` từ 0,222 đến 0,392 1/m), nhưng chỉ **2/3 bãi** xe bám tới đích không va chạm (tốc độ bám 1,5 m/s). | Sai một phần | Dự đoán đúng ở việc cả 3/3 bãi đều tìm được đường hợp lệ với độ cong ≤ 0,40 1/m, nhưng quá lạc quan về biên 0,3 m ở bãi 3 (`4931736335936568254`): có đảo chắn ngay trước cửa ô đỗ khiến cung bo vào ô bị ép hẹp (`max_curvature = 0,392 1/m`), lớn hơn nhiều so với độ cong quay cực đại thực tế của xe (`0,219 1/m`), nên xe không kịp ôm cua và va chạm. |
| A | Stanley sẽ mất ổn định và hỏng trước Pure Pursuit ở tốc độ cao (23-30 m/s) và trễ lớn (0.2-0.3 s), vì Stanley đo sai số ngay tại trục trước (nhìn trước ~0 m) nên khi trễ làm xe đi thêm v*tau (tới 9 m ở 30 m/s, 0.3 s), lệnh sửa sai đến muộn gây dao động phân kỳ; còn Pure Pursuit có khoảng nhìn trước l_d = max(4, 0.5*v) (15 m ở 30 m/s) lớn hơn v*tau nên giảm chấn pha tốt hơn. | Ở tốc độ 23 m/s và 30 m/s tại trễ 0,2 s, **Stanley** hỏng (`completed = 0`, `off_road`), trong khi **Pure Pursuit** vẫn hoàn thành (`completed = 1`, CTE rms 0,023 m và 0,027 m). Ở trễ 0,3 s, cả hai luật đều `off_road` ở mọi tốc độ 15, 23, 30 m/s. | Đúng | Cơ chế hình học dự đoán khớp với kết quả đo: ở 23 m/s và 30 m/s, trễ 0,2 s làm xe đi thêm 4,6 m và 6,0 m trước khi lệnh lái tác dụng; Stanley đo sai số tại trục trước nên trễ pha gây dao động phân kỳ, còn Pure Pursuit nhìn trước 11,5 m và 15,0 m nên vẫn ổn định tới trễ 0,2 s. |
| B | Tham số (k_lat, k_soft) chọn trên seed tuning ở trễ 0.1 s sẽ hoàn thành 4/4 seed eval với CTE thấp ở trễ 0 và 0.1 s, nhưng sẽ giảm mạnh tỉ lệ hoàn thành và mất ổn định (dao động văng làn) ở trễ 0.2 và 0.3 s, vì Controller dùng luật lái Stanley đo sai số tại trục trước nên khi trễ tăng lên 0.2-0.3 s (quãng v*tau ~ 4.6-6.9 m ở 23 m/s), độ lợi chọn cho 0.1 s sẽ gây sửa sai muộn và dao động phân kỳ, tương tự cơ chế TN A. | Trên 4 seed eval (tốc độ đặt 23 m/s): ở trễ 0 s và 0,1 s hoàn thành **4/4** (CTE rms trung vị 0,244 m và 0,243 m); ở trễ 0,2 s và 0,3 s chỉ hoàn thành **0/4** (`off_road`, CTE rms trung vị 1,025 m và 1,004 m). | Đúng | Tham số tối ưu trên seed tuning ở trễ 0,1 s là `k_lat = 2,5`, `k_soft = 1,0` (độ lợi cao để giảm CTE ở trễ nhỏ). Khi trễ tăng lên 0,2–0,3 s ở tốc độ 23 m/s, độ lợi lớn của Stanley khuếch đại sai số quá khứ thành dao động văng làn ngay trong 5–8% đầu quãng đường. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở $\delta_{\max} = 0,55\text{ rad}$, trục cơ sở $L = 2,8\text{ m}$:
  $$R_{\min} = \frac{L}{\tan(\delta_{\max})} = \frac{2,8}{\tan(0,55)} \approx \frac{2,8}{0,6131} \approx 4,567\text{ m}$$
  tức độ cong cực đại xe quay được là $\kappa_{\max} = 1 / R_{\min} \approx 0,219\text{ m}^{-1}$.
- So với bán kính bo góc mặc định `radius = 3,0 m` của `plan_parking` ($\kappa = 1 / 3,0 \approx 0,333\text{ m}^{-1}$) và giới hạn độ cong `0,40 1/m` của `check_path`: đường quy hoạch dùng `fillet` đạt yêu cầu `check_path` ($\le 0,40\text{ m}^{-1}$), nhưng vì $R_{\min} \approx 4,567\text{ m} > 3,0\text{ m}$ nên ở những góc cua bị ép hẹp hơn 4,57 m, xe không thể bám sát tâm cung mà sẽ bị chệch ra ngoài. Trong `plan_parking`, tôi nâng bán kính bo mục tiêu lên `max(radius, 4.5)` để khi có khoảng trống, cung bo khớp với khả năng quay của xe.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| `12521075627617787249` | Có (1) | 0,222 | 33,404 | Có (1), không va chạm |
| `12829881126517112622` | Có (1) | 0,338 | 44,321 | Có (1), không va chạm |
| `4931736335936568254` | Có (1) | 0,392 | 40,141 | Không (0), va chạm |

Nhận xét: Kết quả đo trên 3 bãi đỗ mô phỏng ở tốc độ bám 1,5 m/s cho thấy cả 3/3 đường đều hợp lệ (`valid = 1`) và thỏa giới hạn độ cong $\le 0,40\text{ m}^{-1}$, trong đó **2/3 bãi** (`12521075627617787249` với `max_curvature = 0,222 1/m` và `12829881126517112622` với `max_curvature = 0,338 1/m`) bám tới đích không va chạm. Riêng bãi `4931736335936568254` có `max_curvature = 0,392 1/m` (gần gấp đôi giới hạn động học `0,219 1/m` của xe) do có đảo vật cản nằm ngay trước cửa ô đỗ, khiến xe khi bám đường ở tốc độ 1,5 m/s bị trượt rộng cua và chạm biên. Điều này cho thấy một đường vượt qua kiểm tra hình học `check_path` vẫn có thể không lái được trong vòng kín nếu độ cong cục bộ vượt quá $\kappa_{\max}$ của mô hình xe đạp.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (`results/delay_sweep.csv`).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | 1 / 0,015 | 1 / 0,015 | 1 / 0,015 | 0 / 0,378 |
| pure pursuit | 23 | 1 / 0,023 | 1 / 0,023 | 1 / 0,023 | 0 / 0,443 |
| pure pursuit | 30 | 1 / 0,029 | 1 / 0,027 | 1 / 0,027 | 0 / 0,504 |
| Stanley | 15 | 1 / 0,057 | 1 / 0,057 | 1 / 0,058 | 0 / 0,301 |
| Stanley | 23 | 1 / 0,083 | 1 / 0,083 | 0 / 0,389 | 0 / 0,322 |
| Stanley | 30 | 1 / 0,098 | 1 / 0,098 | 0 / 0,331 | 0 / 0,366 |

- **Luật hỏng trước:** **Stanley** hỏng trước Pure Pursuit theo metric `completed` (và `cte_rms`) ở tốc độ **23 m/s** và **30 m/s** tại mức trễ **0,2 s** (Stanley đều `completed = 0`, `off_road`, CTE rms lần lượt `0,389 m` và `0,331 m`; trong khi ở cùng tốc độ 23 m/s và 30 m/s tại trễ 0,2 s, Pure Pursuit vẫn đạt `completed = 1` với CTE rms chỉ `0,023 m` và `0,027 m`). Ở tốc độ 15 m/s và trễ 0,2 s, cả hai luật đều hoàn thành, nhưng Pure Pursuit có CTE rms nhỏ hơn (`0,015 m` so với `0,058 m` của Stanley) và độ êm tốt hơn (`jerk_max_settled = 1,301 m/s³` so với `5,964 m/s³` của Stanley). Ở trễ 0,3 s, cả hai luật đều hỏng (`completed = 0`, `off_road`) tại mọi tốc độ 15, 23 và 30 m/s.
- **Cơ chế:**
  - Quãng xe đi trong thời gian trễ $v \cdot \tau$: tại tốc độ $23\text{ m/s}$, trễ $0,2\text{ s}$ thì $v \cdot \tau = 23 \times 0,2 = 4,6\text{ m}$; tại tốc độ $30\text{ m/s}$, trễ $0,2\text{ s}$ thì $v \cdot \tau = 30 \times 0,2 = 6,0\text{ m}$; còn tại tốc độ $30\text{ m/s}$, trễ $0,3\text{ s}$ thì $v \cdot \tau = 30 \times 0,3 = 9,0\text{ m}$.
  - Khoảng nhìn trước của Pure Pursuit là $l_d = \max(4,\; 0,5 v)$: bằng `7,5 m` ở 15 m/s, `11,5 m` ở 23 m/s, và `15,0 m` ở 30 m/s.
  - Stanley đo sai số ngang $e$ ngay tại **trục trước** (tức khoảng nhìn trước bằng 0 m so với trục trước).
  - Vì vậy, khi có trễ actuator $\tau$, lệnh lái tác dụng ở thời điểm hiện tại thực chất được tính từ sai số ở quãng đường $v \cdot \tau$ phía sau. Với Stanley, do không có khoảng nhìn trước để giảm chấn pha và độ lợi phản hồi góc ngang tác dụng trực tiếp lên sai số tức thời, khi $v \cdot \tau$ đạt 4,6–6,0 m (ở 23–30 m/s, trễ 0,2 s), lệnh đánh lái sửa sai đến muộn bị lệch pha quá ngưỡng ổn định, làm xe đánh lái quá đà qua tâm làn rồi sửa ngược lại mạnh hơn thành dao động phân kỳ (`off_road`). Ngược lại, Pure Pursuit nhắm tới điểm cách $l_d = 11,5\text{–}15,0\text{ m} > v \cdot \tau$ phía trước nên phản ứng mượt hơn, giảm độ lợi hiệu dụng và trụ được đến trễ 0,2 s; tuy nhiên tới trễ 0,3 s ($v \cdot \tau$ lên tới 4,5–9,0 m), độ trễ pha của cả vòng kín vượt giới hạn ổn định khiến Pure Pursuit cũng dao động mạnh (`jerk_max_settled` vọt lên 169,7–416,3 m/s³) và `off_road`.
- **Độ êm:** Cần so độ êm bằng `jerk_max_settled` (bỏ 1 giây đầu), không bằng `jerk_max` cả lượt, vì khi có hàng đợi trễ FIFO dài $n = \text{round}(\tau / 0,05)$ bước, trong $n$ bước đầu hàng đợi còn rỗng nên xe nhận lệnh lái/gia tốc bằng 0, sau đó lệnh thực đầu tiên tới đột ngột như một bước nhảy (step), khiến `jerk_max` cả lượt luôn nhảy lên khoảng 36–40 m/s³ cho mọi luật lái và không phản ánh độ êm ổn định của bộ điều khiển.

## 3. Controller cao tốc (TN B)

Ghi chú nhật ký `results/runs.csv`: `tune` và `eval` chỉ chạy đúng **1 lần duy nhất** theo đúng thứ tự `predict B → tune → eval`. Sau khi hoàn thiện TODO 7, tôi chỉ chạy lại `park` và `sweep-delay` để đồng bộ mã hash `solution_sha` của toàn bộ `results.json` với `solution.py` hiện tại, không thay đổi tham số hay chạy lại `tune`/`eval`.

- **Tham số chọn trên seed tuning ở trễ 0,1 s:** `k_lat = 2,5`, `k_soft = 1,0`. Lý do (theo `results/tune.csv`, ở tốc độ đặt 23 m/s, trễ 0,1 s): cả 9 cặp trong lưới đều hoàn thành 4/4 seed tuning (tiến độ trung bình 1,000), trong đó `(k_lat = 2,5; k_soft = 1,0)` đạt CTE rms trung vị nhỏ nhất là `0,2424 m` (nhỏ hơn `0,2427 m` ở `(2,5; 2,0)`, `0,2462 m` ở `(1,5; 1,0)` và `0,2594 m` ở `(0,8; 1,0)`).
- **Seed eval ở trễ 0 s (trung vị 4 seed, tốc độ đặt 23 m/s, từ `eval.quality.medians`):**

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms (m) | 0,244 | ≤ 0,30 | Có |
| `jerk_max_settled` (m/s³) | 6,341 | ≤ 8 | Có |
| Gia tốc ngang lớn nhất (m/s²) | 1,095 | ≤ 3,0 | Có |
| Thời gian hoàn thành (s) | 51,375 | | |

- **Ở trễ 0,1 / 0,2 / 0,3 s trên 4 seed eval (tốc độ đặt 23 m/s, `results/eval.csv`):**
  - Trễ `0,1 s`: hoàn thành **4/4**, tiến độ trung bình `1,000`, CTE rms trung vị `0,243 m`, `jerk_max_settled` trung vị `6,530 m/s³`.
  - Trễ `0,2 s`: hoàn thành **0/4** (`off_road`), tiến độ trung bình `0,078`, CTE rms trung vị `1,025 m`, `jerk_max_settled` trung vị `513,713 m/s³`.
  - Trễ `0,3 s`: hoàn thành **0/4** (`off_road`), tiến độ trung bình `0,057`, CTE rms trung vị `1,004 m`, `jerk_max_settled` trung vị `506,024 m/s³`.
  - **Vì sao:** Bộ tham số `(k_lat = 2,5; k_soft = 1,0)` tối ưu cho trễ 0,1 s (độ lợi lớn giúp kéo CTE rms trung vị xuống 0,243 m ở trễ 0,1 s), nhưng Controller sử dụng luật lái Stanley đo sai số tại trục trước. Theo đúng cơ chế mục 2, ở tốc độ 23 m/s khi trễ tăng lên 0,2 s ($v \cdot \tau = 4,6\text{ m}$) và 0,3 s ($v \cdot \tau = 6,9\text{ m}$), độ lợi lớn `k_lat = 2,5` kết hợp với trễ pha làm lệnh lái sửa sai đến muộn trở thành phản hồi dương, gây dao động biên độ tăng dần và khiến xe văng khỏi đường chỉ sau 5,7–7,8% quãng đường.

## 4. Giới hạn

1. **Kết quả chỉ là mô phỏng đơn giản hóa:** Mọi thí nghiệm chạy trong AI20K-AV-SIM với mô hình động học xe đạp (không xét trượt ngang lốp phi tuyến, độ bám mặt đường, khối lượng/quán tính thân xe) và trễ actuator mô hình hóa bằng hàng đợi FIFO rời rạc bọc ngoài (`av_lab/delay.py`), không phải trễ điện-thủy lực thực tế; do đó không thể suy ra trực tiếp các ngưỡng ổn định cho xe thật.
2. **TN A chỉ khảo sát trên một seed đường trống:** Toàn bộ 24 lượt của `sweep-delay` chạy trên một seed đường duy nhất (seed tuning đầu tiên) và không có phương tiện khác, nên các giá trị CTE rms và mức trễ hỏng chưa phản ánh đầy đủ trường hợp đường có độ cong thay đổi đột ngột hơn hoặc khi phải đổi làn liên tục.
3. **Lập kế hoạch đỗ xe TN C chỉ đi tiến (không có số lùi / Hybrid A\*):** Vì `plan_parking` chỉ dùng A* trên lưới 2D kết hợp `fillet` tiến thẳng, khi gặp cấu hình có đảo chắn ngay trước cửa ô đỗ như seed `4931736335936568254` (`max_curvature = 0,392 1/m > 0,219 1/m`), xe không thể thực hiện thao tác lùi chỉnh góc để vào ô an toàn.

**Thảo luận diffusion planner:**
Nếu thay planner viết tay bằng diffusion planner học từ dữ liệu, quỹ đạo sinh ra vẫn phải đi qua controller vòng kín để bám theo, nên hiện tượng mất ổn định do trễ actuator trong TN A về bản chất **không thay đổi** nếu giữ nguyên controller bám đường (như Stanley hoặc Pure Pursuit không bù trễ), vì trễ pha nằm ở vòng điều khiển chấp hành chứ không chỉ ở khâu lập kế hoạch (trừ trường hợp mô hình sinh trực tiếp chuỗi hành động có tính đến trễ hệ thống). Ngoài ra, vì diffusion planner sinh quỹ đạo mang tính xác suất và không tự đảm bảo ràng buộc cứng như A*/đa thức bậc 5, trước khi gửi quỹ đạo cho xe cần một tầng kiểm định/lọc an toàn tường minh: kiểm tra va chạm thân xe theo biên an toàn, kiểm tra giới hạn độ cong ($\kappa \le \kappa_{\max}$), gia tốc ngang, jerk, và kết hợp safety filter (như CBF-QP) để chặn lệnh mất an toàn.

## Ghi nhận hỗ trợ

- Sử dụng trợ lý AI (Antigravity) tóm tắt yêu cầu lab, giải thích công thức toán học của các TODO 1–7. Gợi ý code trong `solution.py` để tôi implement và các con số thực nghiệm đã được tôi tự đọc hiểu, kiểm chứng lại qua `pytest` và `verify.py`.
