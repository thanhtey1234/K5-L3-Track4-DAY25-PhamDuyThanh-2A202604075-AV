# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: **Phạm Duy Thành**.
- MSSV/MSHV: **2A202604075**.
- Nhánh chính: **AV**, lớp dùng trong tên fork: **L3**; nhánh phụ: Robot.
- Repo: https://github.com/thanhtey1234/K5-L3-Track4-DAY25-PhamDuyThanh-2A202604075-AV
- Ngày thực hiện: 11/12/2026, giờ Việt Nam (UTC+7).

Số liệu lấy từ `src/av/results.json` và các CSV do runner của đề sinh ra. Các seed dùng mã `CS10` và MSSV trên, không thay lưới quét hay ngưỡng chấm. TN A dùng đường trống; TN B có xe cut-in, xe vượt và xe tải dừng. `v_set` là tốc độ đặt, tốc độ thực còn chịu giới hạn trong cua và ACC. Mọi kết quả AV là mô phỏng AV-SIM; FIFO trễ actuator thuộc lớp bọc `av_lab/delay.py` của lab.

## 0. Dự đoán so với kết quả

Ba dự đoán dưới đây chép nguyên văn từ `results.json`, ghi lúc 11:23:36–11:23:37 trước thí nghiệm đầu tiên lúc 11:31:20. Giữ nguyên dự đoán khi kết quả khác dự kiến.

| TN | Dự đoán | Kết quả đo | Đúng / sai | Giải thích |
|---|---|---|---|---|
| C | Dự đoán: A* tránh được các ô chặn nhưng cung bo 3 m gắt hơn bán kính quay tối thiểu khoảng 4.57 m, nên đường hợp lệ chưa chắc bám được. Tăng biên làm phồng giúp giữ khoảng hở nhưng có thể làm mất lối qua khe hẹp. | Lần 1: đường hợp lệ 3/3 nhưng đỗ được 2/3. Sau sửa biên dự phòng bám đường: 3/3 đỗ được; độ cong lớn nhất ba đường là 0.669, 0.334, 0.203 1/m. | Đúng về khác biệt giữa hợp lệ hình học và bám được. | Một góc bo còn gắt; kiểm tra chạy xe mới xác nhận được va chạm. Kết quả 3/3 cuối cùng không chứng minh đường có giới hạn độ cong toàn cục. |
| A | Dự đoán: Stanley bắt đầu dao động và có thể rời đường trước pure pursuit ở 30 m/s, trễ 0.2 hoặc 0.3 s. Quãng đi muộn 6-9 m lớn hơn khoảng trục trước 1.4 m; pure pursuit nhìn trước 15 m nên bớt nhạy với sai số tức thời. | Ở 30 m/s, Stanley rời đường từ 0.2 s; pure pursuit hoàn thành ở 0.2 s và rời đường ở 0.3 s. Stanley cũng hỏng từ 23 m/s, 0.2 s. | Đúng, nhưng phạm vi hỏng xuất hiện cả ở 23 m/s. | Phản hồi cục bộ tác động lên trạng thái đã thay đổi; khoảng nhìn trước của pure pursuit giúp đến một mức trễ hữu hạn. |
| B | Dự đoán: cấu hình chọn trên tuning ở trễ 0.1 s hoàn thành 4/4 ở trễ 0, nhưng tăng lên 0.2 và 0.3 s có thể làm CTE, jerk tăng và giảm số lượt hoàn thành. Gain lớn sửa nhanh ở trễ nhỏ nhưng phản ứng quá mức khi sai số đã thay đổi. | Không filter: 4/4 ở 0 và 0.1 s; 0/4 ở 0.2 và 0.3 s. CTE trung vị lần lượt 0.240, 0.239, 0.859, 1.020 m. | Đúng xu hướng; CTE không tăng đơn điệu từ 0 sang 0.1 s. | Mức trễ nhỏ vẫn ổn định; ở mức lớn, phản hồi và giới hạn actuator gây dao động tăng dần. Không suy luận mọi mức trễ đều làm mọi metric tăng. |

## 1. Động học và đỗ xe (TN C)

Mô hình tâm xe dùng `beta = atan(0.5 tan(delta))`; vận tốc tâm hướng theo `yaw + beta`. `bicycle_step` tích phân Euler và chặn vận tốc không âm, còn engine tích phân midpoint nên có sai khác tích phân nhỏ.

Bán kính trục sau nhỏ nhất theo công thức của bài là `R = L/tan(delta_max) = 2.8/tan(0.55) = 4.567 m`, tương ứng `1/R = 0.219 1/m`. Fillet 3 m có độ cong lý tưởng `1/3 = 0.333 1/m`: thấp hơn ngưỡng kiểm hình học 0.40 1/m nhưng lớn hơn khả năng quay trục sau. Hàm fillet còn giảm bán kính khi đoạn quá ngắn hoặc thiếu khoảng hở, nên không đảm bảo mọi góc đều đạt 0.40 1/m.

Lời giải dùng A* 8 hướng với chi phí 1 và sqrt(2), heuristic Euclidean, cấm xuyên chéo giữa hai ô chặn. Sau làm phồng và nới dần nếu không có đường, ghim chính xác đầu/cuối, rút waypoint bằng kiểm footprint, bo góc rồi lấy mẫu 0.25 m. Biên kiểm footprint cuối cùng là `margin + 0.2 = 0.5 m`; phần thêm 0.2 m dành cho sai số bám đường, không đổi grid của môi trường.

| Seed parking | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích | Va chạm | CTE lớn nhất (m) |
|---|---|---|---|---|---|---|
| 1340223476740751092 | Có | 0.669 | 44.475 | Có | Không | 1.208 |
| 16777849855547500364 | Có | 0.334 | 35.572 | Có | Không | 0.343 |
| 10180116503441279829 | Có | 0.203 | 33.586 | Có | Không | 0.204 |

Kết quả theo tiêu chí `valid AND reached AND NOT collision` là **3/3**. Bãi đầu có `curvature_ok=False`, CTE lớn nhất 1.208 m; follower đi lệch tham chiếu nhưng vẫn còn khoảng hở để tới đích. Đây là giới hạn thực tế của chuỗi A*–shortcut–fillet; không coi việc vượt qua follower trên ba bãi là chứng minh tính khả thi động học cho mọi đường.

## 2. Trễ actuator (TN A)

Đường trống, seed tuning đầu tiên `17174350532283990409`. Mỗi ô là **hoàn thành / CTE rms (m)**; thất bại trong bảng đều do `off_road`. Số CTE của lượt thất bại chỉ tính tới lúc dừng, vì vậy không dùng CTE thấp để xếp nó hơn lượt hoàn thành.

| Luật | v_set (m/s) | 0 s | 0.1 s | 0.2 s | 0.3 s |
|---|---:|---|---|---|---|
| Pure pursuit | 15 | Có / 0.015 | Có / 0.015 | Có / 0.015 | Không / 0.374 |
| Pure pursuit | 23 | Có / 0.023 | Có / 0.023 | Có / 0.023 | Không / 0.440 |
| Pure pursuit | 30 | Có / 0.028 | Có / 0.027 | Có / 0.027 | Không / 0.503 |
| Stanley | 15 | Có / 0.004 | Có / 0.004 | Có / 0.060 | Không / 0.342 |
| Stanley | 23 | Có / 0.004 | Có / 0.005 | Không / 0.288 | Không / 0.321 |
| Stanley | 30 | Có / 0.004 | Có / 0.005 | Không / 0.384 | Không / 0.369 |

Xét metric hoàn thành tại cùng v_set 23 hoặc 30 m/s, Stanley hỏng ở 0.2 s trước pure pursuit ở 0.3 s. Ở 15 m/s, cả hai hỏng ở 0.3 s. Trước khi hỏng, Stanley tại 15 m/s, 0.2 s đã có `jerk_max_settled = 70.7 m/s³`, so với pure pursuit 1.4 m/s³ ở cùng điều kiện; hoàn thành không đồng nghĩa êm.

Tại 30 m/s, xe đi `v*tau = 30*0.2 = 6 m` hoặc `30*0.3 = 9 m` trong thời gian trễ. Pure pursuit dùng `ld=max(4,0.5v)=15 m`; ở 15 và 23 m/s, khoảng nhìn trước lần lượt 7.5 và 11.5 m. Stanley đo sai số tại tâm trục trước cách tâm xe `L/2=1.4 m`, dùng sai lệch hướng và thành phần `atan2(-k*e, v+k_soft)`. Trong `LaneKeeper`, feed-forward độ cong có hiệu chỉnh vị trí tâm và góc slip của bicycle. Khi lệnh tới muộn, sai số vừa đo không còn là sai số hiện tại; độ trễ tạo thêm lệch pha và có thể làm dao động mất ổn định. Các quãng 6–9 m dùng tốc độ đặt để minh họa; xe thực có thể chậm hơn khi ACC/giới hạn cua tác động.

So độ êm bằng `jerk_max_settled`, bỏ giây đầu theo runner. FIFO lúc đầu phát lệnh 0 rồi nhận lệnh thật thành bước nhảy, khiến `jerk_max` toàn lượt có thể khoảng 36–40 m/s³ chỉ do khởi động. `jerk` ở đây là đạo hàm vector gia tốc, bao gồm đổi hướng; không chỉ là đạo hàm của lệnh ga.

![CTE theo trễ, có ký hiệu lượt hỏng](../../src/av/figures/delay_cte.png)

## 3. Controller cao tốc (TN B)

Controller giữ trạng thái làn đích, dùng quan sát actor qua scaffold, chỉ đổi sang làn an toàn khi cần và trở về phải khi phù hợp. Kế hoạch ngang là đa thức bậc 5, liên tục vị trí/vận tốc/gia tốc tại biên; thời gian tối thiểu từ `max(sqrt((10/sqrt(3))*abs(D)/a_max), cbrt(60*abs(D)/j_max))`. Thời gian đổi làn dùng `max(t_lc, min_duration)`. Bộ bám Stanley đi theo đường dự kiến, cộng feed-forward; ACC và giới hạn jerk dọc lấy từ scaffold.

Chọn trên **4 seed tuning**, trễ **0.1 s**, v_set **23 m/s**, đúng lưới 3×3. Cả 9 cấu hình hoàn thành 4/4; runner phá hòa theo CTE trung vị chưa làm tròn, rồi tiến độ. Cấu hình chọn là **k_lat=0.8, k_soft=4.0**.

| k_lat \ k_soft | 1.0 | 2.0 | 4.0 |
|---|---:|---:|---:|
| 0.8 | 0.239596 | 0.239579 | **0.239551** |
| 1.5 | 0.239885 | 0.239866 | 0.239830 |
| 2.5 | 0.240041 | 0.240035 | 0.240019 |

Các ô là CTE rms trung vị (m) của lượt tuning hoàn thành. Khác biệt rất nhỏ, không coi đây là ưu thế có ý nghĩa thống kê.

Trung vị trên **4 seed eval**, trễ **0 s**, v_set **23 m/s**, không safety filter:

| Metric | Đo được | Ngưỡng của đề | Đạt |
|---|---:|---:|---|
| Hoàn thành | 4/4 | 4/4 | Có |
| CTE rms (m) | 0.2403479167626471 | ≤ 0.30 | Có |
| jerk_max_settled (m/s³) | 6.12438076661516 | ≤ 8.0 | Có |
| Gia tốc ngang lớn nhất (m/s²) | 1.0763168839763488 | ≤ 3.0 | Có |
| Thời gian hoàn thành (s) | 51.700 | Không đặt ngưỡng ở mục này | — |
| Khoảng cách bumper nhỏ nhất (m), trung vị | 1.500 | Không đặt ngưỡng ở mục này | — |

| Trễ (s) | Hoàn thành | Tiến độ trung vị | CTE rms trung vị (m) | Jerk settled trung vị (m/s³) | Gia tốc ngang max, trung vị (m/s²) |
|---:|---:|---:|---:|---:|---:|
| 0.0 | 4/4 | 1.000 | 0.240 | 6.124 | 1.076 |
| 0.1 | 4/4 | 1.000 | 0.239 | 6.114 | 1.088 |
| 0.2 | 0/4 | 0.141 | 0.859 | 311.494 | 71.524 |
| 0.3 | 0/4 | 0.076 | 1.020 | 228.595 | 49.619 |

Ở 0.2 và 0.3 s, cả 4 lượt rời đường, không có va chạm actor. Jerk ở 0.3 s thấp hơn 0.2 s vì lượt chạy dừng sớm hơn; không diễn giải thành cải thiện độ êm. CTE theo đề là khoảng cách tới **tâm làn gần nhất**, nên cả quá trình đổi làn chủ động cũng làm CTE tăng; không đồng nhất metric này với sai số so với kế hoạch quintic.

**Nhật ký chạy lại và nguyên tắc chọn tham số.** AV `park`, `sweep-delay --mpc`, `tune` có hai lượt. Lượt đầu phát hiện bãi đỗ hợp lệ nhưng follower va chạm. Sau chẩn đoán trên các bãi parking và test, thêm 0.2 m biên footprint để dành cho sai số bám; không sửa controller theo seed eval. Vì toàn bộ `solution.py` đổi hash, chạy lại tất cả phần đã chạy bằng `all --mpc --safety`. Lượt `tune` thứ hai vẫn chọn 0.8/4.0, rồi mới chạy **eval lần đầu**; không dùng kết quả eval để điều chỉnh code hay chọn lại gain. Kết quả cuối AV mang `solution_sha=b7810e3828e1`; nhật ký cũ và dự đoán vẫn giữ nguyên trong `results/runs.csv`.

## 4. Giới hạn

1. Mô hình bicycle 20 Hz, giới hạn lái/ga và đường mô phỏng chưa có động lực học lốp, thời tiết hay độ trễ biến thiên. Mức trễ chỉ quét 0, 0.1, 0.2, 0.3 s; không ngoại suy ngưỡng ổn định liên tục hay xe thật.
2. TN A chỉ có một hình học đường trống, seed không đổi hình học khi tắt traffic. TN B chỉ có 4 seed eval với traffic được lập kịch bản, không phản ứng với ego; 4/4 không ước lượng đáng tin cậy xác suất an toàn thực tế. Khoảng hở khoảng 1.5 m cần đọc trong ngữ cảnh mô phỏng này.
3. Fillet không có ràng buộc độ cong toàn cục; một bãi có 0.669 1/m và CTE max 1.208 m. MPC tuyến tính cũng lệch mô hình bicycle tâm xe; safety filter áp trên lệnh trước FIFO nên không bảo đảm gia tốc ngang thực ≤3 m/s² khi có trễ.

CBF-QP thiết kế cho hệ không trễ cũng không tự giữ bảo đảm khi thêm FIFO 0.2 s: chứng minh ban đầu giả sử lệnh tác động ngay, trong khi xe còn đi khoảng 4.6 m tại 23 m/s trước khi nhận lệnh. Muốn bảo đảm cần đưa trạng thái hàng đợi/ước lượng trễ vào mô hình, hoặc thiết kế biên robust và chứng minh lại tính khả thi. Filter kẹp lệnh của lab chưa thực hiện bước đó.

Diffusion planner có thể học đường có khoảng hở và độ cong tốt hơn, nhưng vẫn cần bộ bám và actuator. Nếu giữ nguyên đường TN A, controller và FIFO thì chỉ đổi tên planner không đổi số đo. Nếu đường tham chiếu thay đổi, phải đo lại dưới cùng tốc độ/trễ, kiểm footprint và giới hạn độ cong; không khẳng định mô hình học tự loại bỏ mất ổn định do trễ.

## 5. Bonus

**MPC.** Dùng mô hình tuyến tính của đề với horizon 15 bước, dt=0.1 s, cost vị trí/hướng/lái/tốc độ đổi lái; giải projected gradient và chặn cả biên lái lẫn tốc độ đổi lái. Bù trễ dự đoán trạng thái qua các lệnh đã gửi trong FIFO, không thay đổi `delay.py`.

Bảng sau trên đường trống, **v_set=23 m/s**, cùng seed TN A. Mỗi ô là **hoàn thành / CTE rms (m) / jerk_max_settled (m/s³)**.

| Luật | 0.1 s | 0.2 s | 0.3 s |
|---|---|---|---|
| Pure pursuit | Có / 0.023 / 1.2 | Có / 0.023 / 1.3 | Không / 0.440 / 297.9 |
| Stanley | Có / 0.005 / 12.3 | Không / 0.288 / 493.5 | Không / 0.321 / 336.1 |
| MPC không bù | Có / 0.014 / 7.1 | Không / 0.305 / 248.8 | Không / 0.359 / 234.5 |
| MPC bù đúng trễ | Có / 0.018 / 9.5 | Có / 0.022 / 10.7 | Có / 0.027 / 12.0 |

Ở 23 m/s, 0.3 s, bù trễ đổi hoàn thành từ không sang có và CTE 0.359 thành 0.027 m so với MPC không bù. Ở 0.1 s cả hai hoàn thành nhưng MPC bù có jerk 9.5 cao hơn 7.1 m/s³, nên không nói bù luôn cải thiện mọi metric. Toàn lưới có 45 ô: 24 bắt buộc, 12 MPC, 9 MPC bù; 31/45 hoàn thành. MPC bù hoàn thành cả 9 ô trễ dương.

**Safety filter.** V_set=23 m/s, cùng 4 seed eval và tham số đã chọn. Các số là trung vị mọi lượt tại cùng trễ, kể cả lượt hỏng.

| Trễ (s) | Không/có filter: hoàn thành | Không/có: CTE rms (m) | Không/có: jerk settled (m/s³) | Không/có: gia tốc ngang max (m/s²) |
|---:|---|---|---|---|
| 0.0 | 4/4 → 4/4 | 0.240 → 0.240 | 6.124 → 17.802 | 1.076 → 1.076 |
| 0.1 | 4/4 → 4/4 | 0.239 → 0.239 | 6.114 → 24.203 | 1.088 → 1.088 |
| 0.2 | 0/4 → 4/4 | 0.859 → 0.244 | 311.494 → 49.105 | 71.524 → 3.165 |
| 0.3 | 0/4 → 4/4 | 1.020 → 0.304 | 228.595 → 66.002 | 49.619 → 3.322 |

Ở 0 s, chỉ một bước phanh khẩn trong 2/4 lượt đã tăng jerk trung vị, không tăng tỷ lệ hoàn thành. Ở 0.3 s, filter chặn lái 614–629 bước/lượt, cứu được việc rời đường nhưng vẫn vượt ngưỡng êm và gia tốc ngang thực 3.0 m/s². Công thức giới hạn `atan(3L/v²)` là ràng buộc tức thời của **lệnh**, chưa xử lý dự đoán v/độ trễ; không phải chứng minh bất biến an toàn của cả hệ.

![So sánh safety filter trên seed eval](../../src/av/figures/eval_safety.png)

Hai hình được tạo trực tiếp từ `results/delay_sweep.csv` và `results/eval.csv` bằng `src/av/figures/plot.py`. Không chạy bonus tier vì chưa có mã eval chính thức của Key Coach; không thay bằng mã tự đặt và không nhận điểm tier.

## Tái lập và tình trạng nộp

Môi trường đã chạy: Windows, Python **3.14.7**, NumPy **2.5.5**, pytest **9.2.0**, Matplotlib **3.11.2**. Matplotlib chỉ dùng vẽ hình; mô phỏng dùng NumPy. Không sửa test, runner, verifier, grid, seed, scaffold hoặc AV-SIM. Giữ nguyên `LICENSE`/`NOTICE`. Mọi sửa code thuật toán nằm trong khối TODO/BONUS của hai file `solution.py`.

Từ môi trường Python có `numpy pytest matplotlib`, chạy theo thứ tự; **không chạy lại predict** vì đã khóa:

```powershell
cd src/av
python -m pytest -q -p no:cacheprovider
python run_lab.py all --mpc --safety --mssv 2A202604075
python figures/plot.py
python verify.py --rerun
cd ../robot
python -m pytest -q -p no:cacheprovider
python run_all.py all --astar --noise --mssv 2A202604075
python figures/plot.py
python verify.py --rerun
cd ../..
```

Chạy lại runner tạo lượt mới trong nhật ký và ghi kết quả tự động; không chỉnh JSON/CSV thủ công. Thời gian lập kế hoạch Robot đo bằng đồng hồ có thể thay đổi giữa máy/lượt, verifier bỏ qua trường này khi so chạy lại. Môi trường `.venv/` tạm của tác vụ được xóa sau kiểm tra, không thuộc bài nộp.

- Tên fork đúng mẫu `K5-L3-Track4-DAY25-PhamDuyThanh-2A202604075-AV`; kiểm GitHub API không đăng nhập xác nhận `private=false`, `fork=true`.
- Một báo cáo đúng tên `2A202604075_PhamDuyThanh.md`; thông tin cá nhân và MSSV khớp cả hai nhánh.
- `verify.py --rerun`: **AV 56/56 PASS**, **Robot 50/50 PASS**, exit code 0 ở cả hai; gồm **25/25 test AV** và **17/17 test Robot**. Bằng chứng: [log AV](../../src/av/figures/verify.txt) và [log Robot](../../src/robot/figures/verify.txt).
- Có đủ solution, JSON, CSV, nhật ký, script và bốn hình PNG dưới 500 KB/hình. Ảnh bị ignore theo starter; dùng `git add -f` đúng các ảnh trong `src/av/figures/` và `src/robot/figures/` để đưa đủ vào commit, như hướng dẫn nộp.
- Nộp trực tuyến: sau khi push, dùng URL fork ở đầu báo cáo để nộp LMS trước **23:59 11/12/2026 (UTC+7)**. Việc gửi link trên LMS do học viên thực hiện.
- Phần bảo vệ miệng 15 điểm và xác nhận phạm vi dùng AI theo thông báo Key Coach phải do học viên thực hiện; báo cáo này không thay cho bảo vệ.

Gợi ý tự ôn bảo vệ: tăng ld thường giảm độ nhạy nhưng tăng cắt góc; PID chặn tích phân bằng `i_limit`; jerk toàn lượt chịu bước nhảy FIFO; A* tối ưu trên lưới không bảo đảm đường xe bám được; RRT* phải cập nhật cost toàn cây con sau rewire. Cần đọc và tự giải thích code trước khi nộp.

**Đánh giá sẵn sàng:** hồ sơ đáp ứng kiểm tra kỹ thuật của cả hai nhánh. Sau khi push, kiểm tra báo cáo và bốn hình trên fork Public trước khi gửi link LMS. Các lệnh dưới đây đưa đủ file, gồm ảnh bị ignore, vào vùng chờ commit để tái hiện bước chuẩn bị nộp:

```powershell
git add -- src/av/av_lab/solution.py src/av/results.json src/av/results/ src/av/figures/plot.py src/av/figures/verify.txt src/robot/robot_lab/solution.py src/robot/results.json src/robot/results/ src/robot/figures/plot.py src/robot/figures/verify.txt report/individual/2A202604075_PhamDuyThanh.md
git add -f -- src/av/figures/delay_cte.png src/av/figures/eval_safety.png src/robot/figures/phase_map.png src/robot/figures/planner_matrix.png
git diff --cached --stat
```

## Ghi nhận hỗ trợ

Dùng **OpenAI Codex** để đọc đề/quy tắc, đề xuất và ghi dự đoán ban đầu, triển khai toàn bộ TODO/bonus đã nêu, chạy kiểm thử/thí nghiệm, chẩn đoán parking, vẽ biểu đồ và soạn báo cáo từ số đo. Đây là nội dung được AI hỗ trợ tạo; không khai là tự viết độc lập. Tài liệu tham khảo trực tiếp là README, RULES, RUBRIC, mẫu báo cáo, test và mã given của lab; AV-SIM của anh Nguyễn Mậu Dũng, MIT, giữ nguyên ghi công trong repo. Không dùng dữ liệu thật hay bài của học viên khác. Học viên cần kiểm tra quy định AI của lớp và chịu trách nhiệm giải thích mọi dòng code.

# Nhánh phụ: Robot

Họ tên **Phạm Duy Thành**, MSSV **2A202604075**, cùng fork và báo cáo với nhánh chính. Nguồn số đo: `src/robot/results.json`, `results/matrix.csv`, `results/phase.csv`, `results/noise.csv`. Mô phỏng NumPy 2D, robot tròn bán kính 0.2 m, unicycle 20 Hz; giới hạn v=0.8 m/s, w=2 rad/s, gia tốc dọc 1.5 m/s², gia tốc góc 6 rad/s². Thí nghiệm chuẩn dùng **v_ref=0.6 m/s**, 5 seed tuning và 5 seed eval.

## 0. Dự đoán so với kết quả

Dự đoán A/B ghi nguyên văn lúc 11:23:36–11:23:37 trước matrix/phase. Không sửa sau khi xem kết quả.

| TN | Dự đoán | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Dự đoán: A* cộng shortcut ở look-ahead 0.6 m có tỷ lệ tới đích cao và nhanh hơn look-ahead 0.3 m; look-ahead 1 m dễ cắt góc chạm vật cản. RRT* tiếp tục nối lại cây nên thời gian lập kế hoạch lớn hơn A* trên cùng lưới. | A*+shortcut: ld=0.3 m tới 5/5, 13.53 s; ld=0.6 m tới 3/5, 14.33 s. RRT* median plan 354.8 ms so với A* 14.5 ms. | Sai về ld=0.6 m và thời gian tới đích; đúng về nguy cơ cắt góc và chi phí RRT*. | Đường rút ngắn không đảm bảo bộ bám look-ahead lớn giữ được khoảng hở; thời gian TB chỉ tính lượt tới đích nên khác tập mẫu giữa hai ô. |
| B | Dự đoán: hành lang rộng hơn cho phép look-ahead lớn hơn trước khi va chạm. Ở góc 90 độ, độ cắt góc tăng theo look-ahead; khoảng hở cho tâm robot chỉ bằng W/2 trừ bán kính 0.2 m, nên hành lang 0.6 m nhạy hơn hành lang 1.6 m. | Với tâm hành lang, ld lớn nhất đạt 5/5 tuning tăng từ 0.4 m tại W=0.6 m lên 1.4 m tại W=1.6 m. | Đúng xu hướng trong lưới đã đo. | Hành lang rộng tăng dung sai ngang; đây là ranh giới thực nghiệm phụ thuộc góc và rate limit, không phải định luật chỉ phụ thuộc W. |

## 1. Tay máy và lưới chiếm chỗ

FK: `x=l1 cos(q1)+l2 cos(q1+q2)`, `y=l1 sin(q1)+l2 sin(q1+q2)`. IK dùng cosine law, trả None ngoài vành khuyên; chọn dấu q2 theo khuỷu lên/xuống và wrap góc [-pi,pi).

- `arm`: **117/200** điểm với tới được, đúng **117** điểm theo `|0.4-0.3|=0.1 ≤ r ≤ 0.7=0.4+0.3 m`. Sai số FK lớn nhất **3.775166431889533e-16 m**, dưới 1e-6 m.
- Điểm (0.5, 0.2) m có hai nghiệm: khuỷu lên `(q1,q2)=(0.962026,-1.403348)` rad; khuỷu xuống `(-0.201013,1.403348)` rad. `r=sqrt(0.29)=0.538516 m` nằm trong vành khuyên.
- Làm phồng một điểm 0.25 m trên lưới 0.05 m: bán kính 5 ô; đếm `di²+dj² ≤ 25` cho **81 ô** trên lưới đủ lớn, không sát biên. Ở biên số ô giảm do cắt theo khung bản đồ.
- `scan_to_grid` chỉ đánh dấu beam hữu hạn có range nhỏ hơn max_range, biến đổi theo pose, cộng raw hits cũ trên bản sao rồi mới inflate. Không cộng lặp lưới đã inflate; tolerance nhỏ xử lý tọa độ đúng biên ô bị sai số sin/cos.

## 2. Planner × controller (TN A)

5 seed tuning, v_ref=0.6 m/s. Mỗi ô: **tới đích / va chạm trên 5; thời gian TB của lượt tới đích (s)**. Các planner dùng cùng map prior được inflate 0.25 m, res=0.05 m, không dùng SDF thật để chọn lệnh bám.

| Planner | ld=0.3 m | ld=0.6 m | ld=1.0 m | Median plan (ms) | Median max độ cong (1/m) |
|---|---|---|---|---:|---:|
| A* | 5/0; 13.67 | 3/2; 14.40 | 2/3; 15.23 | 14.527 | 14.956 |
| A* + shortcut | 5/0; 13.53 | 3/2; 14.33 | 2/3; 15.20 | 25.950 | 9.149 |
| RRT* | 5/0; 13.73 | 4/1; 14.41 | 3/2; 15.65 | 354.844 | 8.779 |
| RRT* + shortcut | 5/0; 13.68 | 5/0; 14.08 | 3/2; 15.63 | 349.494 | 8.968 |

Plan/độ cong không đổi theo ld trong cùng seed×planner vì lập đường một lần rồi dùng ba controller. Mỗi ô trên có 5 lượt, không phải tổng của cả hàng.

Runner chọn **A* + shortcut, ld=0.3 m**: ưu tiên tỷ lệ tới đích, rồi thời gian TB, rồi tuple cấu hình. Trên **5 seed eval**, tới đích **5/5**, không va chạm; thời gian TB **12.750 s**, CTE rms trung vị **0.0318125939243676 m**, khoảng hở nhỏ nhất **0.05913882008330018 m**. Không chọn lại tham số bằng eval. Robot chỉ chạy một lần mỗi phần, `solution_sha=baa8ac901748`.

Trên 5 seed tuning, median A* mở rộng **2135 ô** (248–3198), median RRT* thêm cây đạt **960 node** (867–992). Không so trực tiếp một ô A* với một node RRT* về chi phí; mỗi RRT* còn xét lân cận, kiểm đoạn và rewire/cập nhật cost cây con. Ở cùng phòng tuning, RRT* plan median 354.844/14.527 ≈ **24.4 lần** A*, trong khi số node nhỏ hơn số ô mở rộng. RRT* giữ vòng lặp sau lần đầu gặp goal và chỉ dùng rng được truyền vào. Sai khác 349.494 và 354.844 ms có thể do nhiễu đồng hồ; không kết luận shortcut làm lập kế hoạch RRT* nhanh hơn.

Với A*+shortcut, ld=0.3 m cho min clearance 0.048264 m trên tuning, còn ld=0.6 m cho **-0.014112 m**, tức đã chạm vào vật cản. Chênh biên lập kế hoạch so với thân robot chỉ `0.25-0.20=0.05 m`; cắt góc lớn hơn 5 cm có thể xóa biên đó. Tại v=0.6 m/s và w_max=2 rad/s, bán kính quay khi không giảm tốc là `R=v/w_max=0.30 m`; controller phải hạ v khi w bão hòa để giữ tỷ lệ v/w, nhưng rate limit vẫn tạo quá độ. Max độ cong tham chiếu cao (9.149 1/m sau shortcut, trung vị) và ld lớn khiến đường điều khiển khác đường đã kiểm trống, giải thích tại sao rút ngắn đường không đảm bảo tránh va chạm.

![Ma trận planner và thời gian tính](../../src/robot/figures/planner_matrix.png)

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

5 seed tuning, đường tham chiếu là **tâm hành lang**, v_ref=0.6 m/s. Các ô là số lượt tới đích trên 5; cột eval dùng cấu hình đã chọn riêng trên tuning của từng W.

| W (m) \ ld (m) | 0.2 | 0.4 | 0.6 | 0.8 | 1.0 | 1.2 | 1.4 | ld chọn (m) | Eval |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 0.6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0.4 | 5/5 |
| 0.8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0.6 | 5/5 |
| 1.0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0.8 | 5/5 |
| 1.2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1.0 | 5/5 |
| 1.4 | 5 | 5 | 5 | 5 | 5 | 5 | 2 | 1.2 | 5/5 |
| 1.6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1.2 | 5/5 |

Trong lưới này, biên **đạt đủ 5/5 tuning** gần đúng `ld ≲ W - 0.2 m`: ví dụ W=0.6 m chỉ tới ld=0.4 m, W=1.2 m tới ld=1.0 m. Tại W=1.6 m, giới hạn quét 1.4 m vẫn đạt 5/5, nên chưa xác định biên thật phía trên. Không suy ra rằng mọi điểm dưới đường này đều an toàn cho mọi seed/góc.

Giải thích hình học minh họa góc 90°: nối điểm cách góc a trên hai nhánh vuông góc tạo đoạn chéo có độ lệch cực đại tới nhánh gần nhất bằng a/2; nếu hai đầu cách nhau ld thì a=ld/sqrt(2), độ lệch là `ld/(2sqrt(2))`. Với W=0.6 m, tâm chỉ có biên `W/2-0.2=0.1 m`; ld=0.6 m cho độ lệch đoạn chéo khoảng **0.212 m > 0.1 m**. Đây là mô hình đoạn chéo để thấy cơ chế cắt góc, không phải quỹ đạo pure pursuit chính xác; robot thực đi cung và rate limit, target phụ thuộc pose, nên không dùng công thức này thay bảng đo.

| W (m) | ld chọn (m) | Eval tới đích | Thời gian TB (s) | CTE rms trung vị (m) | Min clearance (m) |
|---:|---:|---|---:|---:|---:|
| 0.6 | 0.4 | 5/5 | 19.890 | 0.029 | 0.012 |
| 0.8 | 0.6 | 5/5 | 19.600 | 0.052 | 0.044 |
| 1.0 | 0.8 | 5/5 | 19.380 | 0.084 | 0.059 |
| 1.2 | 1.0 | 5/5 | 19.140 | 0.124 | 0.056 |
| 1.4 | 1.2 | 5/5 | 18.960 | 0.157 | 0.066 |
| 1.6 | 1.2 | 5/5 | 18.960 | 0.157 | 0.166 |

Ld chọn tăng theo W rồi giữ ở 1.2 m. Tại W=1.6 m, cả ld=1.2 và 1.4 m đều 5/5 tuning nhưng thời gian TB lần lượt **19.18 và 19.27 s**, nên runner chọn 1.2 m theo metric thời gian. Không ép quy tắc chọn phải lấy ld lớn nhất.

Quan hệ có thể sai khi góc gắt hơn, hai đoạn quay gần nhau hoặc tăng v khiến giới hạn gia tốc góc quan trọng hơn. Thí nghiệm thêm đề xuất (chưa chạy, không dùng chọn cấu hình nộp): cùng seed tuning, đổi góc 110–140° hoặc v_ref=0.8 m/s trong script riêng, giữ W×ld, đo lại success/min clearance và so với bảng chuẩn. Không coi đây là số đo đã có.

![Ranh giới theo đường tâm và đường A*](../../src/robot/figures/phase_map.png)

## 4. Giới hạn

1. Robot là đĩa 0.2 m, không trượt bánh, không động lực học và pose đầu vào chính xác. Khoảng hở eval chỉ 0.012 m tại W=0.6 m, ld=0.4 m; sai số pose vài cm có thể đổi kết quả.
2. Mỗi cấu hình chỉ 5 seed, grid 0.05 m, ld bước 0.2 m, W bước 0.2 m. Biên thành công nằm giữa các ô và phụ thuộc góc 60–110°/chiều dài đoạn, không xác nhận ngoài mẫu.
3. Smoothing chỉ shortcut, không tối ưu giới hạn độ cong/clearance cho controller. LiDAR 180 beam, map raw-hit chỉ tích lũy và coi unknown là free; không có xóa bằng ray hay xác suất occupancy, nên quét nhiễu có thể tạo vật cản giả. Thời gian plan còn phụ thuộc máy.

Diffusion planner nếu học đường mượt và xa tường hơn có thể dịch ranh giới, nhưng controller vẫn nhắm target cách ld và bị giới hạn w/gia tốc. Giữ nguyên tham chiếu thì TN B không tự thay đổi. Cần so trên cùng seed tuning/eval, W, ld, v_ref và kiểm lại success/clearance; không lấy đường ngắn làm đại diện cho an toàn.

## 5. Bonus

**Bản đồ tự dựng và lập lại kế hoạch.** Robot bắt đầu grid trống từ bounds, chỉ nhận vật cản qua `lidar_scan`; thêm raw hits, inflate 0.25 m, A* lại mỗi 1 s. Không đọc SDF thật để chọn lệnh; SDF/va chạm dùng trong cảm biến của given và để chấm/dừng sau bước. Nếu ô hiện tại/đích bị inflate chặn thì xóa đĩa cục bộ đúng yêu cầu đề. Mỗi trạng thái được sinh bởi `unicycle_step` bắt đầu tại rest, không dịch chuyển pose trực tiếp.

5 seed tuning, ld=0.6 m, v_ref=0.6 m/s:

| Nhiễu range (m) | Tới đích | Va chạm | Thời gian TB lượt tới đích (s) | Min clearance (m) |
|---:|---|---:|---:|---:|
| 0.00 | 3/5 | 2 | 14.383 | -0.006641 |
| 0.02 | 3/5 | 2 | 14.383 | -0.004145 |
| 0.05 | 3/5 | 2 | 14.383 | -0.002318 |
| 0.10 | 3/5 | 2 | 14.167 | -0.014695 |

So đúng cùng 5 seed tuning và ld=0.6 m, v_ref=0.6 m/s: A* prior map trong TN A cũng đạt 3/5, thời gian TB 14.400 s; không suy ra tự lập map tốt hơn vì mẫu chỉ 5 và tập lượt thành công có thể khác. Noise 0.10 m không làm tỷ lệ tổng giảm ở mẫu này, nhưng có thể đổi seed nào hỏng và độ lấn vật cản.

Ví dụ seed **17174350532283990409**, noise **0 m**, status=`collision` tại **9.400 s**, min clearance **-0.0049036189501205085 m**, **10** lần replan, **411** ô raw-hit. Giả thuyết: biên 5 cm và A* góc gãy chưa đủ cho pure pursuit ld=0.6 m; map chưa đầy đủ cũng có thể góp phần. Đây là suy luận từ kết quả, chưa chứng minh tách nguyên nhân; không đổ lỗi cho nhiễu vì trường hợp này không có nhiễu.

**Đường A* trong hành lang**, cùng v_ref=0.6 m/s, tuning; các ô là số lượt tới đích trên 5:

| W (m) \ ld (m) | 0.2 | 0.4 | 0.6 | 0.8 | 1.0 | 1.2 | 1.4 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0.6 | 5 | 3 | 0 | 0 | 0 | 0 | 0 |
| 0.8 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |
| 1.0 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |
| 1.2 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
| 1.4 | 5 | 4 | 1 | 0 | 0 | 0 | 0 |
| 1.6 | 5 | 4 | 1 | 1 | 1 | 0 | 0 |

Ví dụ W=1.2 m, ld=0.4 m: A* 1/5 so với tâm hành lang 5/5. Đường A* tối ưu chiều dài trên grid dễ đi sát biên inflate và có góc gãy; bề rộng tăng không đảm bảo đường A* giữ cùng khoảng hở hoặc topology. Vì vậy ranh giới đơn giản ở mục 3 không còn áp dụng cho A*. Không dùng bảng bonus này chọn lại cấu hình chính.

Hình Robot được tạo từ CSV bằng `src/robot/figures/plot.py`; có trục, đơn vị, nhãn số và chú thích, mỗi PNG dưới 500 KB.

## Ghi nhận hỗ trợ và so sánh hai nhánh

Dùng OpenAI Codex cho các bước triển khai, dự đoán, kiểm thử, thí nghiệm, biểu đồ và báo cáo như đã công khai ở nhánh AV. Đọc mã given của lab để hiểu quy ước x/y của grid và giới hạn unicycle; không thay đổi given/test. Việc nắm code và bảo vệ vẫn thuộc trách nhiệm học viên.

**So sánh có điều kiện:** AV đường trống, pure pursuit, v_set=23 m/s: CTE rms 0.023 m tại trễ 0.2 s còn hoàn thành, nhưng 0.440 m tại 0.3 s rồi rời đường. Robot đường tâm, W=1.0 m, v_ref=0.6 m/s: ld=0.8 m đạt 5/5 tuning, tăng lên 1.0 m chỉ đạt 1/5; trên eval với cấu hình chọn ld=0.8 m, CTE trung vị 0.084 m. Hai nhánh đều cho thấy đường tham chiếu hợp lệ chưa đủ: AV chịu lệnh áp dụng muộn, Robot chịu cắt góc/rate limit và khoảng hở. Không so trực tiếp trị số CTE để xếp nhánh nào tốt hơn vì tốc độ, hình học, cách tổng hợp và định nghĩa CTE khác nhau (tâm làn gần nhất ở AV, polyline tham chiếu ở Robot).
