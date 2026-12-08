# Báo cáo Day 22 · Nhánh Robot · Nhận thức 3D

Họ tên: Tran Tung Lam  ·  MSSV: 2A202603893  ·  Ngày: 08/12/2026

Số liệu lấy từ `src/robot/results.json`, `src/robot/results/*.csv` và `src/robot/results/ground_choice.json` (sinh bằng `python run_all.py all` và `python run_all.py ground --seeds 5 6 7 8 9 --threshold 0.1 --eps 0.4 --out results/ground_choice.json`). Số làm tròn 4 chữ số thập phân.

## 1. Depth và median scaling

| predictor `noisy` | AbsRel | RMSE (m) | δ1 | scale |
|---|---|---|---|---|
| none | 0.2000 | 1.1610 | 0.4993 | 1.0000 |
| median | 0.0419 | 0.2994 | 1.0000 | 1.2671 |

Sai số 3D sau căn chỉnh: `xyz_median_m` = 0.1503, `xyz_p95_m` = 0.6909 (predictor `noisy`, căn `lsq_depth` trên toàn bộ GT).

- **Sai bao nhiêu mét:** kể cả sau khi căn tỉ lệ bằng GT, 95 % điểm 3D sai dưới 0.69 m, một nửa số điểm sai dưới 0.15 m. Nhiễu 5 % là nhiễu *tương đối*, nên sai số tính bằng mét tăng theo khoảng cách. Ở tường cách khoảng 9 m, 5 % đã là khoảng 0.45 m, nhân thêm độ dài tia ở mép ảnh, nên đuôi p95 lớn gấp khoảng 4,6 lần median. Với robot, vật ở xa có thể lệch tới gần 0.7 m. Vật ở gần (1.3–2 m) chỉ lệch vài cm.
- **Vì sao chấm có median scaling:** một ảnh đơn không chứa thông tin về thang đo tuyệt đối. Nếu mọi khoảng cách đều nhân 0.8 thì ảnh vẫn y hệt. Predictor `noisy` đúng là lệch tỉ lệ 0.8, nên hàng `none` có AbsRel = |0.8g − g|/g = 0.2000 và δ1 chỉ 0.4993. Nhân `scale = median(gt)/median(pred)` = 1.2671 (≈ 1/0.8 = 1.25) loại bỏ phần lệch thang đo đó, chỉ còn chấm *hình dạng* của depth: AbsRel giảm từ 0.2000 xuống 0.0419, chính là mức nhiễu 5 %. Nhờ vậy có thể so các mô hình với nhau theo giao thức KITTI/monodepth2.
- **Vì sao số sau median không phải độ chính xác khi chạy thật:** hệ số 1.2671 được tính bằng `median(gt)` của chính khung đang chấm. Khi robot chạy thật không có GT, nên nó chỉ có hàng `none`: AbsRel 0.2000, RMSE 1.1610 m, chỉ 49.9 % pixel nằm trong ngưỡng δ1. Muốn đạt mức 0.04 thì phải có nguồn thang đo khác (LiDAR thưa, stereo, chiều cao camera đã biết...). Ngoài ra scale còn đổi theo từng cảnh, nên một hệ số cố định cũng không giữ được số 0.0419.

## 2. Mô hình tương đối và điểm thưa

| predictor `relative` | AbsRel | δ1 |
|---|---|---|
| none | 0.7454 | 0.0000 |
| median | 0.1222 | 0.9434 |
| lsq_depth | 0.0786 | 0.9241 |
| lsq_disparity | 0.0397 | 1.0000 |

**Vì sao `lsq_disparity` tốt hơn hẳn:** predictor `relative` sinh `d = a/z + b` (a = 3, b = 0.2), tức là đúng tới một phép affine *trên inverse depth*. Nếu chỉ nghịch đảo rồi dùng thì ra `1/d = z/(a + b·z)`. Hàm này phi tuyến theo z, bị nén lại ở xa vì số hạng b·z, nên hàng `none` sai 74.5 % và không pixel nào đạt δ1. `median` chỉ nhân một hệ số, nên không bù được độ dời b: AbsRel 0.1222. `lsq_depth` có thêm độ dời nhưng vẫn là đường thẳng theo z, còn quan hệ thật là cong, nên sai có hệ thống ở hai đầu gần/xa: AbsRel 0.0786, và δ1 còn thấp hơn median (0.9241). `lsq_disparity` khớp `s·d + t ≈ 1/gt`, đúng mô hình đã sinh dữ liệu. Nó khôi phục được a, b (s = 0.3297 ≈ 1/3), nên chỉ còn lại nhiễu 5 %: AbsRel 0.0397, bằng đúng mức của `noisy` sau lsq (0.0397).

**Mô hình metric** (ví dụ Depth Anything V2 Metric) đã cho depth theo mét. Nếu nó chỉ lệch thang đo thì median scaling hay `lsq_depth` là đủ, không cần khớp trên disparity. Như thấy ở predictor `noisy`, `lsq_disparity` 0.0397 gần như bằng `median` 0.0419. Khi báo cáo mô hình metric nên ghi cả hàng `none`, vì đó là con số dùng được khi không có GT.

**2b.** Căn chỉnh chỉ bằng điểm LiDAR thưa (`sparse_align`, predictor `relative`, trung bình seed 0–4):

| căn bằng | % pixel | AbsRel | xyz_p95 (m) |
|---|---|---|---|
| gt_dense | 90.98 | 0.0397 | 0.6929 |
| sparse, mỗi 6 hàng | 7.54 | 0.0397 | 0.6933 |
| sparse, mỗi 12 hàng | 3.76 | 0.0398 | 0.6946 |
| sparse, mỗi 24 hàng | 1.88 | 0.0399 | 0.6944 |

Giảm từ 91 % xuống 1.88 % pixel, AbsRel chỉ tăng 0.0002 (0.0397 → 0.0399), còn `xyz_p95_m` gần như đứng yên (0.693 → 0.694 m). Lý do: chỉ có hai ẩn s, t, và nhiễu của predictor giả lập độc lập giữa các pixel, nên khoảng 1 400 điểm neo ở mức 1.88 % đã ước lượng s, t gần như chính xác. Phương sai của ước lượng giảm theo 1/√N, và ở mức này đã nhỏ hơn nhiều so với nhiễu 5 % mỗi pixel.

**Mật độ thấp nhất chấp nhận được:** trên khung giả lập, **1.88 % (mỗi 24 hàng)** là đủ, vì sai khác so với GT dày chỉ khoảng 0.0002 AbsRel và 1–2 mm ở p95. Khi chuyển sang robot thật, tôi sẽ giữ **khoảng 3.8 % (mỗi 12 hàng)** làm biên an toàn, và đo lại như ở Bước 2d.

**Vì sao kết luận có thể không giữ trên dữ liệu thật:**
1. Sai số của mô hình thật *có tương quan theo không gian*, ví dụ sai cả một vùng tường không kết cấu, sai ở mép vật, sai ở vật phản quang. Lấy trung bình trên nhiều điểm không triệt tiêu được loại sai số này như với nhiễu độc lập.
2. Điểm LiDAR thật chỉ rơi trên vài vòng quét, thường dồn ở mặt sàn và ở gần. Các điểm neo không phủ hết dải độ sâu, nên t (hay shift trên disparity) ước lượng kém cho vùng xa.
3. Còn có sai lệch hiệu chuẩn ngoại (extrinsic) và đồng bộ thời gian giữa LiDAR với camera, thị sai tạo điểm "sai pixel" ở mép vật, và điểm thiếu trên bề mặt tối hoặc bóng.

## 3. Ngưỡng mặt đường

Sweep seed 0–4 (các chỉ số mặt đường không phụ thuộc `eps`, nên giống nhau cho cả ba giá trị eps):

| threshold | ground_recall | object_points_lost | low_obstacle_points_lost |
|---|---|---|---|
| 0.1 | 0.9665 | 0.0270 | 0.2286 |
| 0.15 | 0.9883 | 0.0505 | 0.4390 |
| 0.2 | 0.9957 | 0.0759 | 0.5866 |
| 0.3 | 0.9999 | 0.1291 | 0.9798 |

**Đánh đổi:** tăng `threshold` làm dải "mặt đường" dày hơn. Mặt đường hơi dốc và hơi cong được ăn trọn hơn: `ground_recall` tăng 0.9665 → 0.9999, ít mảnh đường sót lại thành cụm giả, nên precision tăng và F1 tốt nhất nằm ở 0.3. Đổi lại, phần chân của mọi vật nằm trong dải đó cũng bị xoá. `object_points_lost` tăng gần 5 lần (0.0270 → 0.1291). `low_obstacle_points_lost` tăng 0.2286 → 0.9798, vì chướng ngại thấp chỉ cao 0.2–0.35 m: với ngưỡng 0.3 m gần như toàn bộ vật biến mất trước bước gom cụm. Ngưỡng nhỏ thì ngược lại: giữ được vật thấp, nhưng phần đường cong nằm ngoài ±0.1 m bị giữ lại, sinh ra nhiều cụm rác (34–82 box/khung).

**Ngưỡng tôi chấp nhận cho robot phải tránh vật thấp: 0.1 m.** Đây là ngưỡng duy nhất giữ được hơn 3/4 số điểm của chướng ngại thấp (mất 22.9 % trên seed 0–4, 27.3 % trên seed 5–9). Như vậy vật vẫn còn đủ điểm để DBSCAN tạo cụm. Từ 0.15 trở lên đã mất 44 % hoặc hơn, ngưỡng 0.3 mất 98 %. Robot đâm vào vật mà nó đã xoá thì precision cao cũng không có ý nghĩa. Box thừa do mảnh đường sót lại thì có thể lọc ở bước sau (chiều cao box, phân loại), còn điểm đã bị xoá thì không lấy lại được.

## 4. DBSCAN và box

**Số box nhiều hơn số nhãn:** với cấu hình mặc định (0.15 / 0.6) trên seed 5–9, mỗi khung có 38.2 box so với 9.2 box nhãn. Trong 191 box dự đoán chỉ có 37 TP, còn lại 154 FP. Nguyên nhân:
1. Chỉ ô tô và người có nhãn. Cột, tường và chướng ngại thấp vẫn là vật thật, vẫn thành cụm và thành box, nên đều tính là FP.
2. Mặt đường cong không vừa với một mặt phẳng duy nhất. Các dải đường nằm ngoài ±threshold thành những cụm giả.
3. Tường dài và vật ở xa bị **tách** thành nhiều cụm.

Sweep cho thấy rõ cơ chế 2: ở threshold 0.1, eps 0.6 có 82.2 box/khung, còn ở threshold 0.3, eps 0.8 chỉ còn 14.6.

**Khi nào DBSCAN gộp hoặc tách:** DBSCAN nối hai điểm khi chúng cách nhau ≤ `eps` (và đủ `min_points` lân cận).
- **Gộp:** hai vật cách nhau dưới `eps`, như người đứng sát ô tô, hai xe đỗ sát cạnh nhau, xe sát tường. Khi đó chúng thành một cụm, box lớn hơn cả hai vật nên IoU với từng nhãn thấp, mất 1–2 TP và thêm 1 FP. Mảnh đường sót lại cũng có thể nối chân hai vật thành một.
- **Tách:** khoảng cách giữa các vòng quét lớn hơn `eps`, thường gặp ở vật xa hoặc bị che một phần (chỉ thấy hai đầu xe). Một xe khi đó thành 2–3 mảnh, mỗi mảnh có IoU < 0.3. Điều này thấy được khi giảm eps: ở cấu hình tôi chọn (eps 0.4), recall trên seed 5–9 giảm từ 0.8043 xuống 0.6304, vì xe ở xa bị tách vụn.
- Ngoài ra box thẳng trục bao quanh một xe xoay và chỉ thấy được hình chữ L có IoU thấp với box nhãn xoay. Vì vậy `mean_iou` chỉ khoảng 0.47–0.50 kể cả khi ghép đúng.

**`eps` theo khoảng cách:** với LiDAR quay, khoảng cách giữa hai điểm kề nhau xấp xỉ r·Δθ. Ví dụ bước góc dọc khoảng 0.4° cho khoảng cách 0.07 m ở 10 m, 0.14 m ở 20 m, 0.28 m ở 40 m (giữa hai vòng quét trên mặt phẳng còn xa hơn nhiều). Vì vậy `eps` nên **tăng tuyến tính theo khoảng cách**, ví dụ `eps(r) = max(eps0, k·r)` với k khoảng 2–3 lần bước góc (radian). Cách làm: chia vùng theo bán kính và dùng eps riêng cho từng vùng, hoặc gom cụm trong toạ độ cầu/range-image theo góc. eps nhỏ ở gần để tách người khỏi xe, eps lớn ở xa để không vỡ vụn vật thưa điểm. `min_points` cũng nên giảm theo khoảng cách vì số điểm trên vật giảm khoảng 1/r².

## 5. Stereo và ảnh thật

Cấu hình chọn trên seed 0–4 theo luật "xyz_p95 nhỏ nhất trong các cấu hình có độ phủ ≥ 0.8": **numDisparities 32, blockSize 7**. Trên seed 0–4: độ phủ 0.8922, AbsRel 0.0435, xyz_p95 0.6845 m.

| SGBM (chọn trên seed 0–4) | numDisparities | blockSize | độ phủ | AbsRel | xyz_p95 (m) |
|---|---|---|---|---|---|
| seed 5–9, có kết cấu | 32 | 7 | 0.8935 | 0.0428 | 0.6708 |
| seed 5–9, không kết cấu | 32 | 7 | 0.7721 | 0.2884 | 4.7306 |

Lý do chọn: `numDisparities` đặt độ sâu gần nhất đo được, z_min = f·B/numD = 207.8 × 0.12 / 32 = 0.78 m. Với 16 thì z_min = 1.56 m, trong khi hộp gần nhất cách khoảng 1.3 m. Khi đó SGBM ghép sai ở vật gần, AbsRel 0.074–0.084 dù độ phủ cao (0.92). Với 48 thì không thêm độ chính xác (AbsRel 0.043–0.047), lại mất độ phủ (0.845), vì dải 48 px bên trái ảnh không có điểm tương ứng. `blockSize` 7 cân bằng giữa nhiễu (block 3: p95 0.742) và hiện tượng "phình mép vật" (block 9: p95 0.700). Trên seed 5–9 số gần như giữ nguyên (AbsRel 0.0428, độ phủ 0.894), nên cấu hình không bị khớp quá vào tập tuning.

| TUM (8 khung, RMSE m / xyz_p95 m) | 1 % | 5 % | 10 % |
|---|---|---|---|
| nearest: RMSE / xyz_p95 | 0.1453 / 0.1414 | 0.0922 / 0.0539 | 0.0718 / 0.0329 |
| linear: RMSE / xyz_p95 | 0.1268 / 0.2621 | 0.0811 / 0.1179 | 0.0639 / 0.0718 |

**Vì sao ảnh không kết cấu hỏng:** SGBM tìm pixel tương ứng bằng cách so khối cường độ dọc theo cùng hàng. Trên mặt màu phẳng, mọi vị trí dọc hàng đều có chi phí ghép gần như bằng nhau, nên không có cực tiểu rõ ràng. Thành phần làm mượt P1/P2 khi đó kéo disparity từ mép vật lan vào giữa mặt phẳng, cho ra giá trị sai nhưng vẫn "hợp lệ". Kết quả: độ phủ chỉ giảm từ 0.89 xuống 0.77, nhưng AbsRel tăng gần 7 lần (0.2884) và p95 lên 4.73 m. Điều nguy hiểm là phần lớn pixel sai *không bị đánh dấu NaN*: robot nhận một depth trông đầy đủ nhưng sai vài mét. Kết cấu world-anchored cho mỗi khối một "vân tay" riêng, nên ghép trở lại đúng.

**Vì sao RMSE và p95 xếp hạng ngược nhau trên TUM:** `linear` có RMSE thấp hơn ở mọi mật độ (ví dụ 0.0639 so với 0.0718 m ở 10 %), vì trên mặt phẳng và mặt cong mượt, nội suy tuyến tính gần đúng hơn lấy giá trị điểm gần nhất (median XYZ 0.0023 so với 0.0036 m). Nhưng tại mép vật, `linear` bắc cầu giữa tiền cảnh và hậu cảnh, tạo ra một dải pixel có depth *ở giữa*. Đó là các điểm "bay" lơ lửng trong khoảng trống, không thuộc vật nào. `nearest` thì luôn trả về depth của một bề mặt có thật: sai ở mép chỉ là một số ít pixel nhận nhầm phía. Dải điểm bay của `linear` rộng hơn nên kéo đuôi lên: p95 cao gấp khoảng 2 lần (0.0718 so với 0.0329 m ở 10 %, 0.2621 so với 0.1414 m ở 1 %). RMSE là trung bình nên bị chi phối bởi phần lớn pixel mượt, còn p95 đo đúng phần đuôi.

**Robot nên tin chỉ số nào:** tin **p95 (`xyz_p95_m`)**. Va chạm và phanh oan đến từ các điểm sai nhiều nhất. Điểm bay của `linear` nằm đúng ở khoảng trống giữa các vật, nơi robot định đi qua, và sẽ thành vật cản ma trong bản đồ chiếm dụng. Vì vậy với robot, `nearest` an toàn hơn dù RMSE kém hơn.

## 6. Đề xuất và rủi ro

| Thiết lập | threshold | eps | P | R | F1 | low lost |
|---|---|---|---|---|---|---|
| mặc định, seed 5–9 | 0.15 | 0.6 | 0.1937 | 0.8043 | 0.3122 | 0.4547 |
| chọn trên seed 0–4, báo trên seed 5–9 | 0.1 | 0.4 | 0.1648 | 0.6304 | 0.2613 | 0.2734 |

Tham khảo, không chọn: cấu hình F1 cao nhất trên seed 0–4 (`threshold` 0.3, `eps` 0.8), trên seed 5–9 đạt P 0.4933, R 0.8043, F1 0.6116 nhưng `low_obstacle_points_lost` 0.9237. Cấu hình chọn có mean IoU 0.4995 trên seed 5–9, và 35.2 box/khung so với 9.2 nhãn. Vì cặp này khác cả cấu hình mặc định lẫn cấu hình F1 cao nhất, số ở trên lấy từ `results/ground_choice.json`.

**Thiết lập chọn: `threshold` = 0.1, `eps` = 0.4.**

**Lý do (chỉ dùng seed 0–4):** tiêu chí của tôi là an toàn trước: robot phải còn nhìn thấy chướng ngại thấp. Bước 1, chọn ngưỡng mặt đường có `low_obstacle_points_lost` nhỏ nhất trên seed 0–4. Đó là threshold 0.1 (0.2286), các ngưỡng khác mất 44–98 %. Bước 2, với ngưỡng đó, chọn `eps` có F1 cao nhất trên seed 0–4: eps 0.4 có F1 0.2308, cao hơn eps 0.6 (0.1203) và eps 0.8 (0.1385). eps nhỏ ít nối các mảnh đường sót lại thành cụm lớn (34.0 box/khung so với 82.2 ở eps 0.6). Seed 5–9 chỉ dùng để báo số sau khi đã chốt cấu hình.

**Đánh đổi chấp nhận:** so với cấu hình mặc định, F1 trên seed 5–9 giảm từ 0.3122 xuống 0.2613 và recall giảm từ 0.8043 xuống 0.6304 (eps 0.4 làm xe ở xa bị tách vụn, xem câu 4). Đổi lại, tỉ lệ điểm của chướng ngại thấp bị xoá giảm từ 0.4547 xuống 0.2734, và điểm của ô tô/người bị xoá giảm từ 0.0681 xuống 0.0412. Cấu hình F1 cao nhất cho F1 gấp đôi nhưng xoá 92 % điểm chướng ngại thấp, nên robot sẽ không thấy chúng. Với robot, bỏ sót vật thấp nghĩa là va chạm, còn box thừa chỉ khiến robot đi chậm hoặc vòng tránh, và có thể lọc ở bước sau (bộ phân loại, lọc theo chiều cao, theo dõi qua nhiều khung). Recall vật ở xa có thể cải thiện bằng eps tăng theo khoảng cách như ở câu 4, mà không cần nâng ngưỡng mặt đường.

**Rủi ro khi chuyển sang dữ liệu thật (KITTI/VinFast):** mặt đất thật không phải một mặt phẳng: có dốc, vỉa hè, gờ giảm tốc, đường cong, cảm biến lắc khi xe hoặc robot chạy. Ngưỡng hẹp 0.1 m với *một* mặt phẳng toàn cục sẽ (a) để lại cả vùng đất lớn ở xa hoặc trên dốc, làm FP tăng vọt, và (b) nếu mặt phẳng fit bị nghiêng theo dốc thì có thể xoá luôn vật thấp nằm ở vùng thấp hơn mặt phẳng. Nhiễu đo của LiDAR thật (2–3 cm) và sai số hiệu chuẩn độ cao cảm biến cũng ăn vào biên 0.1 m. Cần đo lại `low_obstacle_points_lost` và F1 trên ít nhất 20 khung thật, và cân nhắc tách mặt đất cục bộ theo vùng (ví dụ Patchwork++) thay cho một mặt phẳng RANSAC duy nhất.

## Bonus (nếu làm)

Không làm.

## Dùng AI

Đã dùng Claude Code (AI) để viết code TODO trong `src/robot/perc3d/`, chạy test, `run_all.py`. 