# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Lê Sông Thao
- MSSV: 2A202603534
- Repo: https://github.com/lesongthao/K5-L3-Track4-DAY25-LeSongThao-2A202603534-AV

Mọi số đo thực nghiệm trong báo cáo này được trích trực tiếp từ `src/av/results.json` và `src/av/results/*.csv` sinh ra từ mã nguồn `src/av/av_lab/solution.py`. Toàn bộ kết quả là **mô phỏng** trên nền **AI20K-AV-SIM** (trễ actuator được bọc ngoài qua `av_lab/delay.py`), không suy ra trực tiếp cho xe thật.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Mình đoán cả 3 bãi đỗ sẽ tìm được đường hợp lệ, xe tới đích không va chạm và độ cong lớn nhất <= 0,40 1/m, vì bán kính quay nhỏ nhất ở góc lái 0,55 rad là 2,8/tan(0,55) ~ 4,56 m (độ cong ~ 0,22 1/m), cung bo góc fillet bán kính 3 m có độ cong ~ 0,33 1/m nằm dưới ngưỡng 0,40 1/m và plan_parking tự giảm biên làm phồng khi lối hẹp. | 3/3 bãi đỗ hợp lệ, tới đích, không va chạm; độ cong lớn nhất lần lượt 0,333 / 0,334 / 0,333 1/m (đều ≤ 0,40 1/m). | Đúng | Cung bo góc `fillet` bán kính 3 m khống chế độ cong xấp xỉ $1/3 \approx 0,333\text{ m}^{-1}$; dù lớn hơn độ cong tối đa của xe (0,219 1/m) khiến `max_cte` đạt 0,326–0,352 m, biên an toàn `margin = 0,3 m` và bước làm phồng lưới giúp thân xe không chạm vật cản. |
| A | Mình đoán Stanley sẽ hỏng trước pure pursuit ở tốc độ 30 m/s và trễ 0,2-0,3 s (CTE rms tăng vọt hoặc mất ổn định), vì quãng đường xe đi trong thời gian trễ v*tau = 30*0,3 = 9 m lớn gấp nhiều lần khoảng cách trục trước L/2 = 1,4 m nên Stanley phản ứng trễ pha với sai số quá khứ, còn pure pursuit nhìn trước l_d = max(4, 0,5*v) = 15 m giúp lọc nhiễu và giảm trễ pha. | Stanley hỏng (`off_road`) trước Pure Pursuit ngay từ trễ 0,2 s ở tốc độ 23 m/s (CTE rms 0,324 m) và 30 m/s (CTE rms 0,383 m); trong khi ở trễ 0,2 s Pure Pursuit hoàn thành cả 3 tốc độ 15 / 23 / 30 m/s (CTE rms 0,015 / 0,023 / 0,027 m) và chỉ hỏng ở trễ 0,3 s. | Đúng | Stanley đo sai số tại trục trước (cách trọng tâm 1,4 m), nhỏ hơn nhiều so với quãng đường trễ $v \cdot \tau = 4,6\text{ m}$ (23 m/s, 0,2 s) và $6,0\text{ m}$ (30 m/s, 0,2 s), gây trễ pha và dao động phân kỳ sớm hơn Pure Pursuit có khoảng nhìn trước $l_d = 11,5\text{–}15,0\text{ m}$. |
| B | Mình đoán tham số (k_lat, k_soft) chọn trên seed tuning ở trễ 0,1 s sẽ hoàn thành 4/4 trên seed eval ở trễ 0 s và 0,1 s (CTE rms <= 0,30 m), nhưng sẽ tăng mạnh CTE rms và hỏng (off_road) ở trễ 0,2-0,3 s vì Controller bám bằng Stanley tại trục trước nên khi trễ pha tăng, hệ số k_lat tối ưu cho 0,1 s trở nên quá nhạy gây dao động. | Chọn `k_lat = 2,5`, `k_soft = 1,0`. Trên 4 seed eval: hoàn thành 4/4 ở trễ 0,0 s (CTE rms trung vị 0,243 m) và 0,1 s (0,242 m); hỏng 0/4 ở trễ 0,2 s (CTE rms trung vị 1,059 m) và 0,3 s (0,931 m). | Đúng | Tham số `k_lat = 2,5` đạt sai số bám nhỏ nhất ở trễ 0,1 s nhưng có độ lợi phản hồi lớn; khi trễ tăng lên 0,2–0,3 s, biên độ trễ pha vượt giới hạn ổn định vòng kín của Stanley khiến xe dao động mạnh và trượt khỏi đường sớm (tiến độ trung bình chỉ 0,076 và 0,058). |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở $\delta_{\max} = 0,55\text{ rad}$, trục cơ sở $L = 2,8\text{ m}$:
  $$R = \frac{L}{\tan(\delta_{\max})} = \frac{2,8}{\tan(0,55)} \approx \frac{2,8}{0,6131} \approx 4,567\text{ m}, \quad \kappa_{\max,\text{xe}} = \frac{1}{R} \approx 0,219\text{ m}^{-1}.$$
- So với bán kính fillet 3 m của `plan_parking` ($\kappa = 1/3 \approx 0,333\text{ m}^{-1}$) và giới hạn độ cong `0,40 1/m` của bãi đỗ: cung bo bán kính 3 m có độ cong `0,333 1/m` nhỏ hơn ngưỡng `0,40 1/m` nên qua bài kiểm `check_path`, nhưng vẫn gắt hơn độ cong tối đa hình học của xe (`0,219 1/m`). Vì vậy khi bám đường ở tốc độ 1,5 m/s, xe sẽ hơi lệch khỏi tâm cung bo ở các góc cua gấp, nhưng khoảng lệch nhỏ (`max_cte` ≤ 0,352 m) vẫn nằm trong vùng an toàn nhờ bước làm phồng lưới và biên `margin = 0,3 m`.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---:|---:|---|
| `11395665659121111317` | Có (`True`) | 0,333 | 41,02 | Có (`True`, `max_cte = 0,326 m`, 27,40 s) |
| `10031179428558747701` | Có (`True`) | 0,334 | 41,48 | Có (`True`, `max_cte = 0,352 m`, 27,50 s) |
| `14171736016273431680` | Có (`True`) | 0,333 | 35,54 | Có (`True`, `max_cte = 0,341 m`, 23,75 s) |

Nhận xét: Cả 3/3 bãi đỗ đều đạt yêu cầu (hợp lệ, không va chạm, tới đích) với độ cong lớn nhất nằm trong khoảng 0,333–0,334 1/m (đạt ngưỡng ≤ 0,40 1/m) và chiều dài quỹ đạo 35,54–41,48 m. Việc kết hợp rút gọn đường thẳng có kiểm tra biên ngang `margin = 0,3 m`, bo góc `fillet` bán kính 3 m và lấy mẫu lại mỗi 0,25 m giúp bộ bám Pure Pursuit ở 1,5 m/s giữ sai số `max_cte` chỉ 0,326–0,352 m mà không va chạm.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (`17658199981418029399`).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---:|---|---|---|---|
| pure pursuit | 15 | `ok` / 0,015 | `ok` / 0,015 | `ok` / 0,015 | `off_road` / 0,371 |
| pure pursuit | 23 | `ok` / 0,023 | `ok` / 0,023 | `ok` / 0,023 | `off_road` / 0,443 |
| pure pursuit | 30 | `ok` / 0,028 | `ok` / 0,027 | `ok` / 0,027 | `off_road` / 0,489 |
| Stanley | 15 | `ok` / 0,058 | `ok` / 0,058 | `ok` / 0,058 | `off_road` / 0,318 |
| Stanley | 23 | `ok` / 0,083 | `ok` / 0,083 | `off_road` / 0,324 | `off_road` / 0,326 |
| Stanley | 30 | `ok` / 0,097 | `ok` / 0,097 | `off_road` / 0,383 | `off_road` / 0,367 |

- **Luật hỏng trước:** Xét theo metric `completed` trên đường trống, **Stanley** hỏng trước (`off_road`) tại tốc độ **23 m/s** và **30 m/s** ở mức trễ **0,2 s** (CTE rms lần lượt 0,324 m và 0,383 m, `jerk_max_settled` 476,3 và 478,0 m/s³). Ở cùng mức trễ 0,2 s và tốc độ 23 m/s, 30 m/s, **Pure Pursuit** vẫn hoàn thành (`ok`) với CTE rms chỉ 0,023 m (23 m/s) và 0,027 m (30 m/s); Pure Pursuit chỉ hỏng (`off_road`) khi trễ đạt 0,3 s ở cả ba tốc độ 15 / 23 / 30 m/s.
- **Cơ chế:** Quãng đường xe đi trong thời gian trễ ở tốc độ 23 m/s, trễ 0,2 s là $v \cdot \tau = 23 \times 0,2 = 4,6\text{ m}$ (tại 30 m/s, trễ 0,2 s là $30 \times 0,2 = 6,0\text{ m}$; tại 30 m/s, trễ 0,3 s là $9,0\text{ m}$). Khoảng nhìn trước của Pure Pursuit là $l_d = \max(4, 0,5 v) = 11,5\text{ m}$ ở 23 m/s và $15,0\text{ m}$ ở 30 m/s — lớn hơn gấp 2,5 lần quãng trễ ở $\tau = 0,2\text{ s}$, nhờ đó góc lái được làm trơn theo hình học dây cung và biên độ trễ pha nhỏ hơn. Ngược lại, Stanley đo sai số ngang trực tiếp tại **trục trước** (cách trọng tâm $L/2 = 1,4\text{ m}$, nhỏ hơn 3–4 lần so với $v \cdot \tau$ ở 23–30 m/s, trễ 0,2 s); lệnh lái phản hồi theo sai số của quá khứ đến muộn đúng lúc xe đã quay sang phía đối diện, cộng hưởng pha tạo dao động ngang tăng dần biên độ cho tới khi trượt khỏi mặt đường (`off_road`).
- **Độ êm:** So sánh độ êm bằng `jerk_max_settled` (bỏ 1 giây đầu) thay vì `jerk_max` cả lượt, vì khi có trễ actuator $\tau > 0$, hàng đợi FIFO rỗng trong $n = \text{round}(\tau / 0,05)$ bước đầu tiên khiến xe chạy thẳng không lái rồi đột ngột nhận lệnh đầu tiên như một xung bậc thang; điều này làm `jerk_max` toàn lượt luôn vọt lên khoảng 36–40 m/s³ với mọi luật lái và che lấp khác biệt thực sự ở chế độ bám đường xác lập.

![TN A · CTE rms theo độ trễ actuator](../../src/av/figures/delay_sweep_cte.png)

## 3. Controller cao tốc (TN B)

- Tham số chọn trên 4 seed tuning ở trễ 0,1 s: `k_lat = 2,5`, `k_soft = 1,0`. Lý do (theo `results/tune.csv`): cả 9 tổ hợp trong lưới đều hoàn thành 4/4 trên 4 seed tuning ở trễ 0,1 s, nhưng `(k_lat = 2,5, k_soft = 1,0)` đạt CTE rms trung vị nhỏ nhất là **0,251 m** (nhỏ hơn 0,255–0,257 m của `k_lat = 1,5` và 0,271–0,276 m của `k_lat = 0,8`).
- Seed eval ở trễ 0 s (trung vị 4 seed từ `eval.quality.medians`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---:|---:|---|
| Hoàn thành | 4/4 | 4/4 | Đạt (`True`) |
| CTE rms (m) | 0,243 | ≤ 0,30 | Đạt (`True`) |
| `jerk_max_settled` (m/s³) | 6,349 | ≤ 8,0 | Đạt (`True`) |
| Gia tốc ngang lớn nhất (m/s²) | 1,117 | ≤ 3,0 | Đạt (`True`) |
| Thời gian hoàn thành (s) | 51,65 | — | — |

- **Ở trễ 0,1 / 0,2 / 0,3 s (4 seed eval, tốc độ đặt `v_set = 23 m/s`, không có safety filter):**
  - Trễ **0,1 s**: hoàn thành **4/4**, tiến độ trung bình **1,000**, CTE rms trung vị **0,242 m**, `jerk_max_settled` trung vị **6,59 m/s³**, gia tốc ngang lớn nhất trung vị **1,231 m/s²**.
  - Trễ **0,2 s**: hoàn thành **0/4**, tiến độ trung bình **0,076**, CTE rms trung vị **1,059 m**, `jerk_max_settled` trung vị **300,20 m/s³**, gia tốc ngang lớn nhất trung vị **72,305 m/s²**.
  - Trễ **0,3 s**: hoàn thành **0/4**, tiến độ trung bình **0,058**, CTE rms trung vị **0,931 m**, `jerk_max_settled` trung vị **336,28 m/s³**, gia tốc ngang lớn nhất trung vị **78,754 m/s²**.
- **Nguyên nhân:** `Controller` dùng luật Stanley với độ lợi cao `k_lat = 2,5` và `k_soft = 1,0` (tối ưu cho trễ 0,1 s). Khi trễ tăng lên 0,2 s và 0,3 s, tương tự cơ chế mục 2, quãng trễ $v \cdot \tau \approx 4,0\text{–}6,9\text{ m}$ lớn hơn nhiều so với vị trí trục trước $1,4\text{ m}$; độ lợi `k_lat = 2,5` làm khuếch đại phản hồi trễ pha mạnh hơn cả Stanley mặc định (`k = 1,2`) ở TN A, khiến xe dao động phân kỳ và rời khỏi đường ngay trong 6–8% quãng đường đầu tiên.

## 4. Giới hạn

1. **Chỉ là mô phỏng động học lý tưởng:** AV-SIM dùng mô hình xe đạp động học không xét trượt lốp ngang, giới hạn ma sát mặt đường, hệ thống treo hay động học cơ cấu lái bậc nhất/bậc hai; do đó các con số CTE rms, gia tốc ngang và ngưỡng trễ hỏng 0,2 s chỉ có giá trị trong môi trường mô phỏng, không suy ra trực tiếp cho xe thật.
2. **TN A chỉ chạy trên một hình học đường và không có giao thông:** Quét trễ ở TN A đánh giá trên một đường cong duy nhất (`seed = 17658199981418029399`) và không có xe cắt làn (`traffic = False`), nên chưa phản ánh đầy đủ trường hợp đánh lái gấp tránh vật cản khi có nhiễu nhận thức và trễ đồng thời.
3. **Mô hình trễ actuator là hàng đợi FIFO hằng số ngoài AV-SIM:** `av_lab/delay.py` giữ độ trễ rời rạc cố định theo bước 0,05 s, trong khi trên xe thực độ trễ truyền thông CAN và cơ cấu trợ lực lái có dao động (jitter) và giới hạn tốc độ góc lái phụ thuộc tải.

**Thảo luận diffusion planner:**
- Nếu thay planner viết tay bằng *diffusion planner* học từ dữ liệu, kết quả thí nghiệm trễ actuator (TN A) về bản chất **không thay đổi** nếu tầng dưới vẫn dùng cùng bộ bám đường (Pure Pursuit hay Stanley) ở cùng tốc độ và mức trễ: trễ actuator nằm giữa lệnh lái và cơ cấu chấp hành trong vòng kín bám quỹ đạo, nên sự mất ổn định trễ pha ở $\tau = 0,2\text{–}0,3\text{ s}$ vẫn xảy ra trừ khi bản thân bộ điều khiển có cơ chế dự đoán bù trễ (như MPC bù trễ) hoặc mô hình học trực tiếp hành động có tính đến trễ.
- Trước khi gửi quỹ đạo sinh ra từ diffusion xuống xe, cần qua tầng kiểm tra xác định (deterministic verifier) và lọc an toàn: kiểm tra va chạm với lưới/vật cản dự đoán, kiểm tra độ cong $\kappa \le \kappa_{\max}$ cùng giới hạn gia tốc/jerk ngang, và chặn đầu ra bằng bộ lọc an toàn (ví dụ CBF-QP có tính tới trễ) kèm quỹ đạo dự phòng (fallback trajectory) khi kiểm tra thất bại.

## 5. Bonus

### 5.1. MPC (có và không bù trễ) trong TN A

So sánh trên đường trống (TN A, seed `17658199981418029399`) theo metric `completed` / CTE rms (m) / `jerk_max_settled` (m/s³):

| Luật | Tốc độ (m/s) | τ = 0,0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---:|---|---|---|---|
| MPC (không bù trễ) | 15 | `ok` / 0,011 / 4,2 | `ok` / 0,011 / 3,9 | `off_road` / 0,293 / 116,1 | `off_road` / 0,284 / 97,5 |
| MPC (không bù trễ) | 23 | `ok` / 0,013 / 7,9 | `ok` / 0,014 / 7,2 | `off_road` / 0,332 / 269,3 | `off_road` / 0,360 / 233,3 |
| MPC (không bù trễ) | 30 | `ok` / 0,015 / 8,0 | `ok` / 0,017 / 8,1 | `off_road` / 0,385 / 299,9 | `off_road` / 0,402 / 314,4 |
| MPC (+bù trễ `comp_delay = τ`) | 15 | — | `ok` / 0,014 / 4,8 | `ok` / 0,017 / 5,9 | `ok` / 0,020 / 6,4 |
| MPC (+bù trễ `comp_delay = τ`) | 23 | — | `ok` / 0,018 / 9,4 | `ok` / 0,022 / 10,7 | `ok` / 0,027 / 12,0 |
| MPC (+bù trễ `comp_delay = τ`) | 30 | — | `ok` / 0,020 / 8,3 | `ok` / 0,025 / 9,9 | `ok` / 0,030 / 10,8 |

- **Ở trễ 0,0 s và 0,1 s:** Xét theo CTE rms ở cả 3 tốc độ 15 / 23 / 30 m/s, **MPC không bù trễ** bám sát tâm làn nhất (0,011–0,017 m), tốt hơn Pure Pursuit (0,015–0,028 m) và tốt hơn hẳn Stanley (0,058–0,097 m). Tuy nhiên ở 15 và 23 m/s (trễ 0–0,1 s), Pure Pursuit và Stanley êm hơn theo `jerk_max_settled` (0,9–1,3 m/s³ so với 3,9–7,9 m/s³ của MPC).
- **Ở trễ 0,2 s và 0,3 s:** **MPC không bù trễ** hỏng (`off_road`) ở cả 3 tốc độ 15 / 23 / 30 m/s vì mô hình dự đoán bên trong giả định lệnh tác dụng tức thời. Ngược lại, **MPC + bù trễ** (lan truyền trạng thái qua hàng đợi lệnh đã gửi trong $\tau$ giây trước khi giải tối ưu) hoàn thành **100%** ở mọi tốc độ 15 / 23 / 30 m/s và mọi mức trễ 0,1 / 0,2 / 0,3 s, giữ CTE rms chỉ **0,014–0,030 m** — vượt xa cả Pure Pursuit lẫn Stanley (đều `off_road` ở trễ 0,3 s).

### 5.2. Safety filter trong TN B

So sánh `Controller` (`k_lat = 2,5`, `k_soft = 1,0`, `v_set = 23 m/s`) có và không có `safety_filter` trên 4 seed eval (trung vị):

| Trễ τ (s) | Cấu hình | Hoàn thành | CTE rms (m) | `jerk_max_settled` (m/s³) | Gia tốc ngang max (m/s²) | Bước kẹp lái (`lat_steps`) |
|---:|---|---:|---:|---:|---:|---:|
| 0,0 | Controller gốc | 4/4 | 0,243 | 6,35 | 1,117 | 0 |
| 0,0 | Controller + Safety | 4/4 | 0,243 | 6,35 | 1,117 | 0 |
| 0,1 | Controller gốc | 4/4 | 0,242 | 6,59 | 1,231 | 0 |
| 0,1 | Controller + Safety | 4/4 | 0,242 | 6,59 | 1,231 | 0 |
| 0,2 | Controller gốc | 0/4 | 1,059 | 300,20 | 72,305 | 0 |
| 0,2 | Controller + Safety | 4/4 | 0,340 | 47,75 | 3,203 | 672 |
| 0,3 | Controller gốc | 0/4 | 0,931 | 336,28 | 78,754 | 0 |
| 0,3 | Controller + Safety | 4/4 | 0,502 | 67,68 | 3,334 | 871 |

- **An toàn đổi lấy gì:** Ở trễ 0,0 s và 0,1 s, bộ lọc hầu như không can thiệp (`lat_steps = 0`, `brake_steps = 0`) nên các chỉ số giữ nguyên. Ở trễ 0,2 s và 0,3 s, `safety_filter` cứu tỉ lệ hoàn thành từ **0/4 lên 4/4** bằng cách kẹp góc lái theo giới hạn gia tốc ngang `a_lat_max = 3,0 m/s²` (can thiệp trung vị 672 và 871 bước), chặn biên độ dao động nổ bung. Cái giá phải trả là **độ êm giảm mạnh** (`jerk_max_settled` ở 47,75 m/s³ tại trễ 0,2 s và 67,68 m/s³ tại trễ 0,3 s do lệnh lái dao động đập vào hai biên kẹp, dù đã giảm 5–6 lần so với 300–336 m/s³ lúc mất ổn định) và **sai số bám tăng** (CTE rms tăng lên 0,340 m ở trễ 0,2 s và 0,502 m ở trễ 0,3 s, vượt ngưỡng 0,30 m). Lưu ý gia tốc ngang thực tế hơi nhỉnh hơn 3,0 m/s² (3,203 và 3,334 m/s²) vì bộ lọc đơn giản này chưa tính tới trễ actuator — đây cũng là điểm một CBF-QP không xét trễ có thể vi phạm biên an toàn tạm thời khi có trễ.

![TN B · So sánh Controller gốc và Controller + Safety Filter](../../src/av/figures/eval_safety_comparison.png)

## Ghi nhận hỗ trợ

Sử dụng trợ lý AI (Antigravity) để rà soát cấu trúc đề bài, kiểm tra công thức động học/MPC/CBF, viết script vẽ biểu đồ `src/av/figures/plot.py` và kiểm chứng khớp số liệu báo cáo. Toàn bộ mã nguồn trong `src/av/av_lab/solution.py`, quy trình thí nghiệm và kết luận đều đã được đọc hiểu và kiểm thử độc lập qua `pytest` và `verify.py --rerun`.
